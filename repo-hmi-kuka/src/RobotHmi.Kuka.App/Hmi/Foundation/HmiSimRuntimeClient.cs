using System.Text.Json;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Bridge;
using RobotHmi.Abstractions;

namespace RobotController.UI.Hmi.Foundation;

/// <summary>One explicit SIM adapter using the shared session/store and existing correlated transport.</summary>
public sealed class HmiSimRuntimeClient(IIpcClientService ipc,HmiSessionContext session)
{
    private readonly SemaphoreSlim _syncGate = new(1, 1);
    private int _inFlightOps;
    public bool IsSyncInFlight => Volatile.Read(ref _inFlightOps) > 0 && ipc.IsConnected && LastError == null && session.Quality == HmiSourceQuality.Valid;
    public JsonElement? Facts => session.State.Snapshot("hmi")?.Value;
    private long EffectiveMaxAgeMs => ipc is GenericDaemonIpcAdapter ? SafetyBannerGuard.MaxDisconnectReactionMs : 500;
    public bool Fresh => session.Quality==HmiSourceQuality.Valid && session.State.Quality("hmi", EffectiveMaxAgeMs)==HmiSourceQuality.Valid;
    public event Action? Changed;
    public string? LastError {get;private set;}
    public string? CaptureContext => Fresh && Facts is {} f ? string.Join("|",session.State.Generation,
        f.GetProperty("hmi_meta").GetProperty("source_session").GetString(),f.GetProperty("hmi_meta").GetProperty("context_revision"),
        f.GetProperty("model_id").GetString(),f.GetProperty("active_tool_id").GetString(),f.GetProperty("active_base_id").GetString(),
        f.TryGetProperty("active_tool_revision",out var tr)?tr.ToString():"",f.TryGetProperty("active_base_revision",out var br)?br.ToString():"") : null;
    private static bool ValidSnapshot(JsonElement data)
    {
        if(data.ValueKind!=JsonValueKind.Object) return false;
        bool Has(string key,JsonValueKind type)=>data.TryGetProperty(key,out var value) && value.ValueKind==type;
        bool Bool(string key)=>data.TryGetProperty(key,out var value) && value.ValueKind is JsonValueKind.True or JsonValueKind.False;
        string? explicitBackend = null;
        if (data.TryGetProperty("backend_kind", out var bkRaw))
        {
            if (bkRaw.ValueKind != JsonValueKind.String || string.IsNullOrWhiteSpace(bkRaw.GetString())) return false;
            explicitBackend = bkRaw.GetString();
        }
        string? driverFamily = null, executionModel = null;
        bool? hardwareValidated = null;
        if (data.TryGetProperty("driver_family", out var dfEl)) { if (dfEl.ValueKind != JsonValueKind.String) return false; driverFamily = dfEl.GetString(); }
        if (data.TryGetProperty("execution_model", out var emEl)) { if (emEl.ValueKind != JsonValueKind.String) return false; executionModel = emEl.GetString(); }
        if (data.TryGetProperty("hardware_validated", out var hvEl))
        {
            if (hvEl.ValueKind is not (JsonValueKind.True or JsonValueKind.False)) return false;
            hardwareValidated = hvEl.GetBoolean();
        }
        string? driverName = Has("driver_name", JsonValueKind.String) ? data.GetProperty("driver_name").GetString() : null;
        string? resolvedBackend = KukaBackendAndAxisProjection.ResolveBackendKind(driverName, explicitBackend);
        if(!Has("success",JsonValueKind.True) || !data.TryGetProperty("hmi_api",out var api) || !api.TryGetInt32(out var version) || version!=1 ||
            !Has("hmi_meta",JsonValueKind.Object) || driverName is null || resolvedBackend is null ||
            !KukaBackendAndAxisProjection.TryValidateOptionalBackendTuple(resolvedBackend, driverFamily, executionModel, hardwareValidated)) return false;
        if ((explicitBackend is not null || !string.Equals(driverName, "FirmwareSimulator", StringComparison.Ordinal)) &&
            (!data.GetProperty("hmi_meta").TryGetProperty("protocol_major", out var pmEl) || !pmEl.TryGetInt32(out var pm) || pm != 1))
            return false;
        foreach(var key in new[]{"role","sim_mode","execution_state","run_token","hold_token","jog_error","phase","active_tool_id","active_base_id","model_id","sample_frame"})
            if(!Has(key,JsonValueKind.String)) return false;
        if(!KukaBackendAndAxisProjection.IsSupportedRole(data.GetProperty("role").GetString()) ||
            !KukaBackendAndAxisProjection.IsSupportedSimMode(data.GetProperty("sim_mode").GetString()) ||
            data.GetProperty("execution_state").GetString() is not ("IDLE" or "RUNNING" or "PAUSED" or "STEPPING" or "STOPPING" or "STOPPED" or "COMPLETED" or "ERROR")) return false;
        foreach(var key in new[]{"loaded_usable","jog_moving","worker_active","pose_valid"}) if(!Bool(key)) return false;
        foreach(var key in new[]{"stop_fence","jog_fence","current_line"}) if(!data.TryGetProperty(key,out var n) || !n.TryGetUInt64(out _)) return false;
        if(!data.TryGetProperty("loaded",out var loaded) || loaded.ValueKind is not (JsonValueKind.Object or JsonValueKind.Null)) return false;
        if(data.GetProperty("loaded_usable").GetBoolean() && (loaded.ValueKind!=JsonValueKind.Object ||
            !loaded.TryGetProperty("loaded_token",out var token) || token.ValueKind!=JsonValueKind.String || string.IsNullOrWhiteSpace(token.GetString()) ||
            !loaded.TryGetProperty("program_id",out var id) || id.ValueKind!=JsonValueKind.String ||
            !loaded.TryGetProperty("source_sha256",out var hash) || hash.ValueKind!=JsonValueKind.String ||
            !loaded.TryGetProperty("saved_revision",out var revision) || !revision.TryGetInt64(out var rev) || rev<1 ||
            !loaded.TryGetProperty("context_revision",out var context) || !context.TryGetUInt64(out _))) return false;
        if(!Has("joints",JsonValueKind.Array) || !KukaBackendAndAxisProjection.TryValidateJoints3To11(data.GetProperty("joints"), out _)) return false;
        if(!Has("tcp_in_base",JsonValueKind.Array) || data.GetProperty("tcp_in_base").GetArrayLength()!=6 || data.GetProperty("tcp_in_base").EnumerateArray().Any(v=>!v.TryGetDouble(out var d) || !double.IsFinite(d))) return false;
        foreach(var key in new[]{"tools","bases"})
            if(!Has(key,JsonValueKind.Array) || data.GetProperty(key).EnumerateArray().Any(v=>v.ValueKind!=JsonValueKind.Object ||
                !v.TryGetProperty("id",out var id) || id.ValueKind!=JsonValueKind.String || !v.TryGetProperty("name",out var name) || name.ValueKind!=JsonValueKind.String)) return false;
        if(data.TryGetProperty("weld",out var weld) && !Welding.WeldCoreSimClient.TryParseSnapshot(weld,out _,out _)) return false;
        if(data.TryGetProperty("monitoring",out var monitoring) && !Monitoring.MotionMonitoringValidation.TryParse(monitoring,out _,out _)) return false;
        return data.GetProperty("sample_frame").GetString()=="TCP_IN_BASE" &&
            data.TryGetProperty("workspace",out var workspace) &&
            Workspace.WorkspaceValidation.TryParse(workspace,out _,out _);
    }
    public async Task SyncAsync()
    {
        bool notify = false;
        Interlocked.Increment(ref _inFlightOps);
        await _syncGate.WaitAsync();
        try {
        if(!session.State.IsConnected) return;
        var generation=session.State.Generation;
        try
        {
            var reply=await ipc.SendHmiRequestAsync("HMI_SIM",new {op="SYNC"});
            if(generation!=session.State.Generation) return;
            if(reply==null || reply.Type!="HMI_SIM" || !ValidSnapshot(reply.Payload)) throw new InvalidOperationException("Incomplete or unsupported HMI_SIM v1 snapshot");
            var data=reply.Payload;
            if(!session.State.Accept("hmi",data.GetProperty("hmi_meta").Deserialize<HmiMetadata>(),data))
                throw new InvalidOperationException("HMI source session/sequence/context rejected");
            LastError=null;
        }
        catch(Exception ex)
        {
            if(generation!=session.State.Generation) return;
            session.State.Invalidate("hmi");LastError=ex.Message;
        }
        notify = true;
        } finally { Interlocked.Decrement(ref _inFlightOps); _syncGate.Release(); }
        if (notify && ipc.IsConnected && SynchronizationContext.Current is System.Windows.Threading.DispatcherSynchronizationContext)
            await System.Windows.Threading.Dispatcher.Yield(System.Windows.Threading.DispatcherPriority.Send);
        if (notify) Changed?.Invoke();
    }

    public async Task<JsonElement> SendAsync(string operation,Dictionary<string,object?>? values=null,bool syncAfter=true)
    {
        if((!Fresh && operation is not ("STOP" or "JOG_STOP" or "WELD_STOP")) || Facts is not {} facts || !session.State.IsConnected) throw new InvalidOperationException("Fresh core SIM sync is required");
        if(syncAfter) Interlocked.Increment(ref _inFlightOps);
        try {
        var meta=facts.GetProperty("hmi_meta").Deserialize<HmiMetadata>()!;
        var payload=values is null?new Dictionary<string,object?>():new(values);
        payload["op"]=operation;payload["source_session"]=meta.SourceSession;payload["context_revision"]=meta.ContextRevision;
        var generation=session.State.Generation;
        var reply=await ipc.SendHmiRequestAsync("HMI_SIM",payload);
        if(generation!=session.State.Generation || reply==null || reply.Type!="HMI_SIM") throw new InvalidOperationException("Core outcome UNKNOWN; explicit sync required");
        var result=reply.Payload;
        if(result.ValueKind!=JsonValueKind.Object || !result.TryGetProperty("success",out var ok) || ok.ValueKind!=JsonValueKind.True)
        {
            var rejected=new InvalidOperationException(result.ValueKind==JsonValueKind.Object && result.TryGetProperty("error",out var error)?error.ToString():"Malformed core result");
            // Keep the established exception type. A correlated explicit refusal differs from a lost outcome.
            if(result.ValueKind==JsonValueKind.Object && result.TryGetProperty("success",out var success) && success.ValueKind==JsonValueKind.False)
            {
                rejected.Data["HmiDefinitiveRejection"]=true;
                rejected.Data["HmiDefinitiveReply"]=result.Clone();
            }
            throw rejected;
        }
        if(syncAfter) await SyncAsync(); // Accepted is distinct from readback; caller still compares the actual facts.
        return result.Clone();
        } finally { if(syncAfter) Interlocked.Decrement(ref _inFlightOps); }
    }

    public IReadOnlyList<Kuka8AxisDisplayCell> ProjectKuka8DisplayView()
    {
        if (!Fresh || Facts is not { } f || !f.TryGetProperty("joints", out var jEl) ||
            !KukaBackendAndAxisProjection.TryValidateJoints3To11(jEl, out var joints))
            return KukaBackendAndAxisProjection.ProjectKuka8DisplayView(null, 0);
        ushort mask = 0;
        if (f.TryGetProperty("joint_kind_mask11", out var mEl))
        {
            if (mEl.ValueKind != JsonValueKind.Number || !mEl.TryGetUInt16(out mask) || mask > KukaBackendAndAxisProjection.MaxJointKindMask11)
                return KukaBackendAndAxisProjection.ProjectKuka8DisplayView(null, 0);
        }
        return KukaBackendAndAxisProjection.ProjectKuka8DisplayView(joints, mask);
    }
}
