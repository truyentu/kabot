using System.IO;
using System.Text.Json;
using System.Text.Json.Nodes;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Workspace;

namespace RobotController.Tests.Hmi.Workspace;

public static class WorkspaceTestData
{
    public static JsonNode Json=>JsonNode.Parse(System.Text.Json.JsonSerializer.Serialize(new {
        schema=1,adapter="CONFIG_SIM",capabilities=new {axes=Enumerable.Range(0,6).Select(i=>new{name="A"+(i+1),slot=i,type="rotary",unit="deg"}),frames=new[]{"WORLD"},signals=Array.Empty<object>(),max_records_each=8,units=new{xyz="mm",abc="deg"},modes=new[]{"OFF","INSIDE","OUTSIDE","INSIDE_STOP","OUTSIDE_STOP"},runtime_monitoring=false,safety_rated=false,reteach_external_supported=false},
        catalog_revision=new string('A',64),geometry=new{cartesian=Array.Empty<object>(),axis_specific=Array.Empty<object>()},signals=new{bindings=Array.Empty<object>()},reteach=new{enabled=false,xyz_radius_mm=1,abc_limit_deg=0},geometry_revision=new string('B',64),signals_revision=new string('C',64),reteach_revision=new string('D',64),quality="VALID",error=""}))!;
    public static WorkspaceSnapshot Snapshot {get { WorkspaceValidation.TryParse(JsonSerializer.SerializeToElement(Json),out var result,out var error);return result ?? throw new Exception(error); }}
}

internal sealed class WorkspaceFixture:IDisposable
{
    public long Clock; public long Sequence=10;
    public long ContextRevision=1;
    public Mock<IIpcClientService> Ipc {get;}=new();
    public HmiSessionContext Session {get;}
    public WorkspaceViewModel Vm {get;}
    public JsonNode Facts {get;}
    public List<JsonElement> Requests {get;}=[];
    public TaskCompletionSource<IpcMessage?>? Pending;
    public TaskCompletionSource<IpcMessage?>? PendingSync;
    public Action<JsonElement>? OnSyncRequested;
    public bool ApplyReadback=true;
    public WorkspaceFixture(string role="Expert")
    {
        Facts=JsonNode.Parse(JsonSerializer.Serialize(new{success=true,hmi_api=1,hmi_meta=Meta(),driver_name="FirmwareSimulator",role,sim_mode="T1",loaded=(object?)null,loaded_usable=false,worker_active=false,jog_moving=false,pose_valid=true,virtual_enable=false,start_held=false,execution_state="IDLE",run_token="",hold_token="",jog_error="",phase="NONE",sample_frame="TCP_IN_BASE",stop_fence=0,jog_fence=0,current_line=0,model_id="model",active_tool_id="tool",active_base_id="world",joints=new double[8],tcp_in_base=new double[6],tools=Array.Empty<object>(),bases=Array.Empty<object>(),workspace=WorkspaceTestData.Json}))!;
        Session=new(Ipc.Object,new(HmiMode.Approved,HmiBackendKind.CoreSim,Path.GetTempPath(),"a","b"),a=>a(),new(()=>Clock));
        Session.State.BeginConnection();Session.State.Accept("status",Meta(),JsonSerializer.SerializeToElement(new{ready=true}),true);Publish();
        Ipc.Setup(x=>x.SendHmiRequestAsync("HMI_SIM",It.IsAny<object>(),It.IsAny<CancellationToken>())).Returns((string _,object payload,CancellationToken ct)=>Reply(JsonSerializer.SerializeToElement(payload)));
        Vm=new(Session,new(()=>Clock));
    }
    public HmiMetadata Meta()=>new(){Schema=1,SourceSession="SIM",SourceSequence=++Sequence,ContextRevision=ContextRevision,CapabilityRevision=1,Quality="VALID"};
    public void Publish()
    {
        var meta=Meta();Facts["hmi_meta"]=JsonSerializer.SerializeToNode(meta);Session.State.Accept("hmi",meta,JsonSerializer.SerializeToElement(Facts));
    }
    private Task<IpcMessage?> Reply(JsonElement payload)
    {
        Requests.Add(payload.Clone());var op=payload.GetProperty("op").GetString();
        if(op=="SYNC")
        {
            OnSyncRequested?.Invoke(payload);
            if(PendingSync!=null)return PendingSync.Task;
            return Task.FromResult<IpcMessage?>(SyncMessage());
        }
        if(Pending!=null)return Pending.Task;
        return Task.FromResult<IpcMessage?>(Acceptance(payload));
    }
    public IpcMessage SyncMessage()
    {
        Facts["hmi_meta"]=JsonSerializer.SerializeToNode(Meta());
        return new(){Type="HMI_SIM",Payload=JsonSerializer.SerializeToElement(Facts)};
    }
    public IpcMessage Acceptance(JsonElement payload)
    {
        var domain=payload.GetProperty("op").GetString() switch {"WORKSPACE_SAVE_GEOMETRY"=>"geometry","WORKSPACE_SAVE_SIGNALS"=>"signals",_=>"reteach"};
        var workspace=Facts["workspace"]!.DeepClone();workspace[domain]=JsonNode.Parse(payload.GetProperty(domain).GetRawText());workspace[domain+"_revision"]=new string('E',64);
        if(ApplyReadback)Facts["workspace"]=workspace.DeepClone();
        return new(){Type="HMI_SIM",Payload=JsonSerializer.SerializeToElement(new{success=true,accepted=true,hmi_meta=Meta(),domain,revision=new string('E',64),workspace,adapter="CONFIG_SIM"})};
    }
    public void EditCartesian(){Vm.BeginEdit();Vm.Name="Cell";Vm.XMin="-10";Vm.XMax="10";Vm.YMin="-10";Vm.YMax="10";Vm.ZMin="-10";Vm.ZMax="10";Vm.Validate();Assert.True(Vm.CanSaveGeometry,Vm.ValidationSummary+Vm.DisabledReason);}
    public void Dispose(){Vm.Dispose();Session.Dispose();}
}
