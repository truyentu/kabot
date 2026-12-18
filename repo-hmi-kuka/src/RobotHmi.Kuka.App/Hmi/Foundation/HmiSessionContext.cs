using System.Text.Json;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Bridge;
using RobotHmi.Abstractions;

namespace RobotController.UI.Hmi.Foundation;

/// <summary>Approved shell's sole telemetry owner. Connecting/restoring never sends configuration.</summary>
public sealed class HmiSessionContext : IDisposable
{
    private readonly IIpcClientService _ipc;
    internal IIpcClientService Ipc=>_ipc;
    private readonly HmiLaunchOptions _options;
    private readonly Action<Action> _dispatch;
    private bool _disposed;
    private bool _connecting;
    public ControllerStateStore State { get; }
    public StatusPayload? Status { get; private set; }
    public string? BackendKind { get; private set; }
    public string? DriverFamily { get; private set; }
    public string? ExecutionModel { get; private set; }
    public bool HardwareValidated { get; private set; }
    public KukaControlAuthoritySnapshot? ControlAuthority =>
        _ipc is GenericDaemonIpcAdapter ad ? ad.ControlAuthority : null;
    public bool CanDispatchMutators =>
        State.IsConnected && (_ipc is not GenericDaemonIpcAdapter ad || ad.ControlAuthority.CanDispatchMutators);
    public string BackendDisplayBadge =>
        State.IsConnected && (_ipc is not GenericDaemonIpcAdapter ad || ad.IsConnected)
            ? KukaBackendAndAxisProjection.FormatBackendBadge(BackendKind, HardwareValidated)
            : KukaBackendAndAxisProjection.UnknownBadge;
    public string Message { get; private set; } = "Disconnected — explicit Connect SIM required";
    public HmiSourceQuality Quality => _ipc is GenericDaemonIpcAdapter ad
        ? (!ad.IsConnected ? HmiSourceQuality.Unknown : State.Quality("status", SafetyBannerGuard.MaxDisconnectReactionMs))
        : State.Quality("status");
    public bool IsBusy => _connecting;
    public HmiSimRuntimeClient Runtime { get; }
    public event Action? Changed;

    public HmiSessionContext(IIpcClientService ipc, HmiLaunchOptions options, Action<Action> dispatch,
        ControllerStateStore? state = null)
    {
        _ipc=ipc; _options=options; _dispatch=dispatch; State=state ?? new();
        Runtime=new(ipc,this);
        _ipc.StatusReceived+=OnStatus;
        if (_ipc is GenericDaemonIpcAdapter ad)
        {
            ad.Disconnected+=OnAdapterDisconnected;
            ad.AuthorityChanged+=OnAuthorityChanged;
        }
    }

    public async Task ConnectAsync()
    {
        if (_disposed || _connecting || State.IsConnected) return;
        if (_options.Backend != HmiBackendKind.CoreSim)
        { Message="FEATURE_SIM adapter is not implemented in this milestone"; Changed?.Invoke(); return; }
        _connecting=true; State.BeginConnection(); var generation=State.Generation;
        try
        {
            Message="Connecting CORE_SIM…"; Changed?.Invoke();
            if (!await _ipc.ConnectAsync(_options.RequestAddress,_options.SubscribeAddress))
                throw new InvalidOperationException("Transport connection failed");
            if (_disposed || generation!=State.Generation) { _ipc.Disconnect(); return; }
            var status=await _ipc.GetStatusAsync();
            if (_disposed || generation!=State.Generation) { _ipc.Disconnect(); return; }
            if (status is null || !KukaBackendAndAxisProjection.IsAllowedStatusBackend(status, out var backendKind, out var hardwareValidated))
                throw new InvalidOperationException("Core did not confirm ipc_schema_major=1 and valid backend identity (sim/cia402_hw/smc606_stream); disconnected");
            if (!Accept(status,true)) throw new InvalidOperationException("Initial status snapshot rejected");
            BackendKind = backendKind;
            HardwareValidated = hardwareValidated;
            DriverFamily = status.DriverFamily;
            ExecutionModel = status.ExecutionModel;
            Message=$"{KukaBackendAndAxisProjection.FormatBackendBadge(backendKind, hardwareValidated)} connected — source confirmed";
        }
        catch (Exception ex)
        {
            if (!_disposed && generation==State.Generation)
            { ClearBackendState(); _ipc.Disconnect(); State.Disconnect(); Message=ex.Message; }
        }
        finally { _connecting=false; if (!_disposed) Changed?.Invoke(); }
    }

    private void ClearBackendState()
    {
        Status = null;
        BackendKind = null;
        DriverFamily = null;
        ExecutionModel = null;
        HardwareValidated = false;
    }

    private void OnAdapterDisconnected()
    {
        var generation = State.Generation;
        _dispatch(() =>
        {
            if (!_disposed && !_connecting && generation == State.Generation && State.IsConnected)
                Disconnect();
        });
    }

    private void OnAuthorityChanged(KukaControlAuthoritySnapshot _)
    {
        var generation = State.Generation;
        _dispatch(() =>
        {
            if (!_disposed && generation == State.Generation)
                Changed?.Invoke();
        });
    }

    private bool Accept(StatusPayload status, bool sync=false)
    {
        if (!KukaBackendAndAxisProjection.IsAllowedStatusBackend(status, out var backendKind, out var hardwareValidated))
        {
            if (!sync && State.IsConnected) Disconnect();
            return false;
        }
        if (!State.Accept("status",status.HmiMeta,JsonSerializer.SerializeToElement(status),sync)) return false;
        BackendKind = backendKind;
        HardwareValidated = hardwareValidated;
        DriverFamily = status.DriverFamily;
        ExecutionModel = status.ExecutionModel;
        Status=status; Changed?.Invoke(); return true;
    }

    private void OnStatus(object? sender, StatusPayload status)
    {
        var generation=State.Generation;
        _dispatch(() => { if (!_disposed && generation==State.Generation) Accept(status); });
    }

    public void RefreshQuality()
    {
        if (_disposed) return;
        if (!_connecting && State.IsConnected && _ipc is GenericDaemonIpcAdapter ad && !ad.IsConnected)
        { Disconnect(); return; }
        Changed?.Invoke();
    }
    public void Disconnect()
    {
        ClearBackendState();
        State.Disconnect(); _ipc.Disconnect(); Message="Disconnected — cached values are not live";
        Changed?.Invoke();
    }
    public void Dispose()
    {
        if (_disposed) return; _disposed=true;
        _ipc.StatusReceived-=OnStatus;
        if (_ipc is GenericDaemonIpcAdapter ad)
        {
            ad.Disconnected-=OnAdapterDisconnected;
            ad.AuthorityChanged-=OnAuthorityChanged;
        }
        State.Disconnect(); _ipc.Dispose();
    }
}
