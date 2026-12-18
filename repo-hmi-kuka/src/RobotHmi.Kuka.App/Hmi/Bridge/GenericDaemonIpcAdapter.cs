using System.IO;
using System.Net.Sockets;
using System.Text.Json;
using System.Text.Json.Nodes;
using RobotController.Common.Messages;
using RobotController.UI.Hmi.Foundation;
using RobotHmi.Abstractions;
using RobotHmi.Protocol;

namespace RobotController.UI.Hmi.Bridge;

/// <summary>
/// Standalone SmartHMI IIpcClientService adapter over RobotHmi.Protocol.ZmtpIpcV11Client (pure .NET BCL ZMTP 3.0).
/// Maps the 10 active SmartHMI members, enforces F058 (&lt;= 250 ms disconnect/stale lockout + JOG_STOP),
/// separates non-blocking state lock from transport I/O lock, runs a 25 Hz SUB/F058 watchdog pump,
/// and inherits fail-closed NotSupportedException blocking for all 115 legacy CNC/G-code methods.
/// </summary>
public sealed class GenericDaemonIpcAdapter : UnsupportedLegacyIpcBase
{
    private readonly object _stateLock = new();
    private readonly object _ioLock = new();
    private readonly ZmtpIpcV11Client _client;
    private readonly bool _supportsSchemaNegotiation;
    private readonly KukaMastershipCoordinator _mastership;
    private readonly SafetyBannerGuard _bannerGuard;
    private readonly HmiSimOpTranslator _translator;
    private readonly int _requestTimeoutMs;
    private readonly int _pollTimeoutMs;
    private string _sourceSession;
    private TelemetrySnapshotV11 _lastSnapshot;
    private long _metaSeq;
    private long _contextRevision = 1;
    private long _ioSeq;
    private long _sessionEpoch;
    private bool _jogOrBstepActive;
    private bool _virtualEnable;
    private bool _windowHasFocus = true;
    private bool _deadmanHeld;
    private bool _hardwareValidated;
    private bool _disposed;
    private int _negotiatedMinor, _pendingDisconnectNotify;
    private string _activeModelId = "default_6dof";
    private string? _backendKind;
    private StatusBackendIdentityDto? _backendIdentity;
    private CancellationTokenSource? _pumpCts;
    private Task? _pumpTask;

    public GenericDaemonIpcAdapter(int staleTimeoutMs = SafetyBannerGuard.MaxDisconnectReactionMs, int requestTimeoutMs = 1500, string? clientId = null)
        : this(new ZmtpIpcV11Client(staleTimeoutMs), supportsSchemaNegotiation: true, supportsClientIdentity: true, staleTimeoutMs, requestTimeoutMs, clientId) { }

    public GenericDaemonIpcAdapter(IHmiIpcTransport transport, int staleTimeoutMs = SafetyBannerGuard.MaxDisconnectReactionMs, int requestTimeoutMs = 1500, string? clientId = null)
        : this(new ZmtpIpcV11Client(transport, staleTimeoutMs), transport is ISchemaNegotiableIpcTransport, transport is IIdentityAwareIpcTransport, staleTimeoutMs, requestTimeoutMs, clientId) { }

    private GenericDaemonIpcAdapter(ZmtpIpcV11Client client, bool supportsSchemaNegotiation, bool supportsClientIdentity, int staleTimeoutMs, int requestTimeoutMs, string? clientId)
    {
        _client = client;
        _supportsSchemaNegotiation = supportsSchemaNegotiation;
        _requestTimeoutMs = Math.Clamp(requestTimeoutMs, 50, 15000);
        _client.DefaultRequestTimeoutMs = _requestTimeoutMs;
        _pollTimeoutMs = Math.Clamp(Math.Min(_requestTimeoutMs, staleTimeoutMs), 50, SafetyBannerGuard.MaxDisconnectReactionMs);
        _mastership = new KukaMastershipCoordinator(_client, supportsClientIdentity, clientId);
        _bannerGuard = new SafetyBannerGuard(staleTimeoutMs);
        _sourceSession = NewSessionId();
        _translator = new HmiSimOpTranslator(this);
    }

    private static string NewSessionId() => "kuka-ipc11-" + Guid.NewGuid().ToString("N")[..12];

    public ZmtpIpcV11Client Client => _client;
    internal int PollTimeoutMs => _pollTimeoutMs;
    public SafetyBannerGuard SafetyGuard => _bannerGuard;
    public SafetyBannerEvaluation LastSafetyBanner => _bannerGuard.LastEvaluation;
    public TelemetrySnapshotV11 LastSnapshot { get { lock (_stateLock) return _lastSnapshot; } }
    public string SourceSession { get { lock (_stateLock) return _sourceSession; } }
    public string BackendKind { get { lock (_stateLock) return _backendKind ?? ""; } }
    public StatusBackendIdentityDto? ActiveBackendIdentity { get { lock (_stateLock) return _backendIdentity; } }
    public bool HardwareValidated { get { lock (_stateLock) return _hardwareValidated; } }
    public ControllerCapabilitiesDto? LastCapabilities { get { lock (_stateLock) if (_disposed) return null; return _client.LastCapabilities; } }
    public string LocalClientId => _mastership.LocalClientId;
    public KukaControlAuthoritySnapshot ControlAuthority => _mastership.Snapshot;
    public string NegotiatedSchemaVersion { get { lock (_stateLock) if (_disposed) return ""; return _client.IsConnected ? _client.NegotiatedSchemaVersion : ""; } }
    public bool IsJogOrBstepActive { get { lock (_stateLock) return _jogOrBstepActive; } }
    public bool WindowHasFocus { get { lock (_stateLock) return _windowHasFocus; } }
    public bool DeadmanHeld { get { lock (_stateLock) return _deadmanHeld; } }
    public string ActiveModelId { get { lock (_stateLock) return _activeModelId; } internal set { lock (_stateLock) _activeModelId = value; } }
    internal bool VirtualEnable { get { lock (_stateLock) return _virtualEnable; } set { lock (_stateLock) _virtualEnable = value; } }

    public override bool IsConnected
    {
        get
        {
            lock (_stateLock)
            {
                return !_disposed && _client.IsConnected &&
                       _client.Freshness == ConnectionFreshnessState.ConnectedFresh &&
                       _bannerGuard.LastEvaluation.State is not (SafetyBannerState.UnknownDisconnected or SafetyBannerState.StaleTelemetry);
            }
        }
    }

    public override event EventHandler<StatusPayload>? StatusReceived;
    public event Action? Disconnected;
    public event Action<KukaControlAuthoritySnapshot>? AuthorityChanged;

    internal (bool Connected, ControllerCapabilitiesDto? Capabilities, string SchemaVersion) GetCapabilitySnapshot()
    {
        lock (_stateLock)
        {
            if (_disposed || !_client.IsConnected) return (false, null, "");
            bool fresh = _client.Freshness == ConnectionFreshnessState.ConnectedFresh &&
                         _bannerGuard.LastEvaluation.State is not (SafetyBannerState.UnknownDisconnected or SafetyBannerState.StaleTelemetry);
            return (fresh, fresh ? _client.LastCapabilities : null, fresh ? _client.NegotiatedSchemaVersion : "");
        }
    }

    internal (string DriverName, string BackendKind, StatusBackendIdentityDto? Identity) GetSyncBackendSnapshot()
    {
        lock (_stateLock)
            return (KukaBackendAndAxisProjection.MapDriverNameForBackend(_backendKind), _backendKind ?? "", _backendIdentity);
    }

    internal bool TryExecuteLockedClientIo<T>(Func<ZmtpIpcV11Client, T> action, out T result)
    {
        ArgumentNullException.ThrowIfNull(action);
        result = default!;
        bool ok = false, disc = false, wj = false;
        lock (_ioLock)
        {
            if (!IsConnected) return false;
            try
            {
                result = action(_client);
                if (!_client.IsConnected) { lock (_stateLock) wj = _jogOrBstepActive; disc = true; }
                else { ReconcileLocalLeaseLossIo(); ok = true; }
            }
            catch (Exception ex) when (IsTransportEx(ex))
            {
                lock (_stateLock) wj = _jogOrBstepActive;
                disc = true;
            }
        }
        if (disc) ForceDisconnectFast(wj);
        FlushPendingNotificationsOutsideIoLock();
        return ok;
    }

    public Task<bool> AcquireMastershipAsync(uint? leaseTtlMs = null, CancellationToken cancellationToken = default) =>
        RunAuthorityIoAsync(() => _mastership.AcquireIo(leaseTtlMs, force: false, adminPasscode: null, _requestTimeoutMs), false, cancellationToken);
    public Task<bool> ForceTakeoverMastershipAsync(string adminPasscode, uint? leaseTtlMs = null, CancellationToken cancellationToken = default) =>
        RunAuthorityIoAsync(() => _mastership.AcquireIo(leaseTtlMs, force: true, adminPasscode, _requestTimeoutMs), false, cancellationToken);
    public Task<bool> ReleaseMastershipAsync(CancellationToken cancellationToken = default) =>
        RunAuthorityIoAsync(() => { bool wj; lock (_stateLock) wj = _jogOrBstepActive; if (wj) DispatchEmergencyJogStopIo(); return _mastership.ReleaseIo(_requestTimeoutMs); }, false, cancellationToken);
    public Task<KukaControlAuthoritySnapshot> RefreshControlAuthorityAsync(CancellationToken cancellationToken = default) =>
        RunAuthorityIoAsync(() => { var u = _mastership.RefreshStateIo(_pollTimeoutMs); return (u.Snapshot, u); }, _mastership.Snapshot, cancellationToken, true);

    private Task<T> RunAuthorityIoAsync<T>(Func<(T Value, KukaAuthorityUpdate Update)> ioAction, T fallback, CancellationToken ct, bool snapOnFail = false)
    {
        ct.ThrowIfCancellationRequested();
        return Task.Run(() =>
        {
            KukaAuthorityUpdate upd = default; T val = fallback; bool disc = false, wj = false;
            lock (_ioLock)
            {
                lock (_stateLock) { if (_disposed) return snapOnFail ? (T)(object)_mastership.Snapshot : fallback; wj = _jogOrBstepActive; }
                if (!_client.IsConnected) disc = true;
                else try { (val, upd) = ioAction(); ApplyAuthorityLossIoIfNeeded(in upd); if (!_client.IsConnected) disc = true; }
                     catch (Exception ex) when (IsTransportEx(ex)) { disc = true; }
            }
            if (disc) { ForceDisconnectFast(wj); FlushPendingNotificationsOutsideIoLock(); return snapOnFail ? (T)(object)_mastership.Snapshot : fallback; }
            FlushPendingNotificationsOutsideIoLock();
            return val;
        }, ct);
    }

    public override Task<bool> ConnectAsync(string requestAddress, string subscribeAddress, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        return Task.Run(() =>
        {
            StopSubPump();
            bool disc = false;
            try
            {
            lock (_ioLock)
            {
                long connectEpoch;
                lock (_stateLock)
                {
                    if (_disposed) return false;
                    connectEpoch = ++_sessionEpoch;
                    ResetSessionStateLocked();
                }
                try
                {
                    _mastership.PrepareClientIdentityForConnectIo();
                    string preferredSchema = _supportsSchemaNegotiation ? IpcCodec.SchemaV12 : IpcCodec.SchemaV11;
                    var hello = _client.Connect(requestAddress, subscribeAddress, _requestTimeoutMs, preferredSchema);
                    if (!IpcCodec.TryParseSchemaV1Minor(hello.NegotiatedVersion, out int minor) || minor > 2 ||
                        (minor >= 2 && hello.Capabilities is null))
                    {
                        disc = true;
                        return false;
                    }
                    lock (_stateLock)
                    {
                        if (_disposed || _sessionEpoch != connectEpoch || !_client.IsConnected)
                        {
                            _client.Disconnect();
                            return false;
                        }
                        _sourceSession = NewSessionId();
                        _metaSeq = 0;
                        _contextRevision = 1;
                        _ioSeq = 0;
                        _negotiatedMinor = minor;
                        if (hello.Capabilities?.Backend is { } cb)
                        {
                            _backendIdentity = new StatusBackendIdentityDto(cb.BackendKind, cb.DriverFamily, cb.ExecutionModel, cb.HardwareValidated);
                            _backendKind = KukaBackendAndAxisProjection.NormalizeBackendKind(cb.BackendKind);
                            _hardwareValidated = cb.HardwareValidated;
                        }
                        _mastership.OnConnectedLocked(connectEpoch, hello.Capabilities?.ControlAuthority);
                        StartSubPumpLocked();
                    }
                    return true;
                }
                catch { disc = true; return false; }
            }
            }
            finally { if (disc) ForceDisconnectFast(wasJogging: false); FlushPendingNotificationsOutsideIoLock(); }
        }, cancellationToken);
    }

    public override void Disconnect()
    {
        StopSubPump();
        lock (_stateLock) if (_disposed) return;
        if (_mastership.HasLocalLease && _client.IsConnected && Monitor.TryEnter(_ioLock, 50))
        {
            try { bool jNow; lock (_stateLock) jNow = _jogOrBstepActive; if (jNow) DispatchEmergencyJogStopIo(); _client.ReleaseControlMastership(timeoutMs: Math.Min(_pollTimeoutMs, 150)); }
            catch { }
            finally { Monitor.Exit(_ioLock); }
        }
        bool j; lock (_stateLock) j = _jogOrBstepActive;
        ForceDisconnectFast(j);
    }
    public override void Dispose() { bool j; lock (_stateLock) { if (_disposed) return; j = _jogOrBstepActive; _disposed = true; } ForceDisconnectFast(j); _client.Dispose(); }
    public SafetyBannerEvaluation SetWindowFocus(bool windowHasFocus) { bool dm; lock (_stateLock) dm = _deadmanHeld; return NotifyWindowFocusOrDeadman(windowHasFocus, windowHasFocus && dm); }
    public SafetyBannerEvaluation SetDeadmanHeld(bool deadmanHeld) { bool f; lock (_stateLock) f = _windowHasFocus; return NotifyWindowFocusOrDeadman(f, deadmanHeld); }

    public SafetyBannerEvaluation NotifyWindowFocusOrDeadman(bool windowHasFocus, bool deadmanHeld)
    {
        SafetyBannerEvaluation eval;
        lock (_stateLock)
        {
            if (_disposed) return _bannerGuard.LastEvaluation;
            _windowHasFocus = windowHasFocus;
            _deadmanHeld = deadmanHeld;
            if (!windowHasFocus || !deadmanHeld) _virtualEnable = false;
            eval = _bannerGuard.Evaluate(_client.Freshness, in _lastSnapshot, _jogOrBstepActive, windowHasFocus, deadmanHeld);
        }
        if (eval.MustSendJogStop) DispatchEmergencyJogStopNonBlocking();
        return eval;
    }

    public override Task<StatusPayload?> GetStatusAsync(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        return Task.Run(() =>
        {
            StatusPayload? payload = null;
            bool disc = false, wj = false;
            lock (_ioLock)
            {
                lock (_stateLock) { if (_disposed) return null; wj = _jogOrBstepActive; }
                if (!_client.IsConnected) disc = true;
                else
                {
                    var snap = PollAndEvaluateIo();
                    if (snap.Freshness == ConnectionFreshnessState.ConnectedFresh && snap.Status is not null)
                        payload = BuildStatusPayload(in snap);
                }
            }
            if (disc) ForceDisconnectFast(wj);
            FlushPendingNotificationsOutsideIoLock();
            if (payload is not null) StatusReceived?.Invoke(this, payload);
            return payload;
        }, cancellationToken);
    }

    public override Task<HmiIoSnapshot?> GetIoStateAsync(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        return Task.Run<HmiIoSnapshot?>(() =>
        {
            bool disc = false, wj = false;
            try
            {
            lock (_ioLock)
            {
                if (!IsConnected) return null;
                var snap = PollAndEvaluateIo();
                if (snap.Freshness != ConnectionFreshnessState.ConnectedFresh) return null;
                var bank = TryCallClientIo(c => c.GetDigitalIoBank(), out disc, out wj);
                if (bank is null) return null;
                long seq = Interlocked.Increment(ref _ioSeq);
                bool writePermitted = snap.OperatingMode == CellOperatingMode.ManualT1 &&
                                      !_bannerGuard.LastEvaluation.MotionLocked &&
                                      _mastership.Snapshot.CanDispatchMutators;
                var inputs = new HmiIoChannel[16];
                var outputs = new HmiIoChannel[16];
                for (int i = 0; i < 16; i++)
                {
                    inputs[i] = new HmiIoChannel { Index = i, Name = $"DI_{i + 1:D2}", Owner = i < 4 ? "SYS" : "INPUT" };
                    outputs[i] = new HmiIoChannel { Index = i, Name = $"DO_{i + 1:D2}", Owner = i < 3 ? "SYS" : i < 13 ? "PROCESS" : "SPARE" };
                }
                bool idle = string.Equals(snap.Status?.RunnerState, "IDLE", StringComparison.Ordinal);
                bool procIdle = IsArcOff(in snap);
                string? bk;
                bool hwVal;
                string driver;
                lock (_stateLock)
                {
                    bk = _backendKind;
                    hwVal = _hardwareValidated;
                    driver = KukaBackendAndAxisProjection.MapDriverNameForBackend(_backendKind);
                }
                if (string.IsNullOrEmpty(bk)) return null;
                return new HmiIoSnapshot
                {
                    Success = true,
                    Api = 1,
                    SimulationOnly = !hwVal || string.Equals(bk, KukaBackendAndAxisProjection.BackendSim, StringComparison.Ordinal),
                    Driver = driver,
                    MapValid = true,
                    MapRevision = "SIM-map-r1",
                    Sequence = seq,
                    Inputs = (int)(bank.DigitalInMask64 & 0xFFFFUL),
                    Outputs = (int)(bank.DigitalOutMask64 & 0xFFFFUL),
                    InputChannels = inputs,
                    OutputChannels = outputs,
                    PhysicalState = "UNKNOWN",
                    WritePermitted = writePermitted,
                    ProgramState = idle ? "IDLE" : "NOT_IDLE",
                    ProcessState = procIdle ? "IDLE" : "NOT_IDLE",
                    Metadata = NextMetadata(snap.TimestampMs)
                };
            }
            }
            finally { if (disc) ForceDisconnectFast(wj); FlushPendingNotificationsOutsideIoLock(); }
        }, cancellationToken);
    }

    public override Task<HmiIoWriteResponse?> SetIoOutputAsync(HmiIoWriteRequest request, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(request);
        cancellationToken.ThrowIfCancellationRequested();
        return Task.Run<HmiIoWriteResponse?>(() =>
        {
            bool disc = false, wj = false;
            try
            {
            lock (_ioLock)
            {
                long ts = LastSnapshot.TimestampMs;
                HmiIoWriteResponse Reject(string err) => new()
                {
                    Success = false, Accepted = false, Index = request.Index, Value = request.Value,
                    MapRevision = request.MapRevision, BaseSequence = request.ExpectedSequence,
                    Error = err, Metadata = NextMetadata(ts)
                };
                if (!IsConnected) return Reject("DISCONNECTED");
                if (_bannerGuard.LastEvaluation.MotionLocked) return Reject("SAFETY_MOTION_LOCKED");
                if (!_mastership.Snapshot.CanDispatchMutators) return Reject(ControlAuthorityConstants.ErrorControlAuthorityDenied);
                bool validDir = string.Equals(request.Direction, "DO", StringComparison.OrdinalIgnoreCase) ||
                                string.Equals(request.Direction, "OUTPUT", StringComparison.OrdinalIgnoreCase);
                if (!validDir || request.Index is < 0 or > 63) return Reject("INVALID_OUTPUT_INDEX");
                var mode = LastSnapshot.OperatingMode;
                if (mode != CellOperatingMode.ManualT1)
                    return Reject("MODE_FORBIDDEN_REQUIRES_T1");
                var updated = TryCallClientIo(c => c.SetDigitalOutputSafe(request.Index + 1, request.Value), out disc, out wj);
                if (updated is null) return Reject(disc ? "DISCONNECTED" : RefreshRejectedMutatorErrorIo("OUTPUT_WRITE_REJECTED", ref disc, ref wj));
                return new HmiIoWriteResponse
                {
                    Success = true,
                    Accepted = true,
                    Index = request.Index,
                    Value = updated.Value,
                    MapRevision = request.MapRevision,
                    BaseSequence = request.ExpectedSequence,
                    Metadata = NextMetadata(ts)
                };
            }
            }
            finally { if (disc) ForceDisconnectFast(wj); FlushPendingNotificationsOutsideIoLock(); }
        }, cancellationToken);
    }

    public override Task<BackwardStepResponse?> BackwardStepAsync(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        return Task.Run<BackwardStepResponse?>(() =>
        {
            bool disc = false, wj = false;
            try
            {
            lock (_ioLock)
            {
                if (!IsConnected)
                    return new BackwardStepResponse { Success = false, Error = "DISCONNECTED", State = "UNKNOWN" };
                var snap = LastSnapshot;
                if (_bannerGuard.LastEvaluation.MotionLocked)
                    return new BackwardStepResponse { Success = false, Error = "SAFETY_MOTION_LOCKED", State = "BLOCKED" };
                if (!_mastership.Snapshot.CanDispatchMutators)
                    return new BackwardStepResponse { Success = false, Error = ControlAuthorityConstants.ErrorControlAuthorityDenied, State = "BLOCKED" };
                if (snap.OperatingMode != CellOperatingMode.ManualT1)
                    return new BackwardStepResponse { Success = false, Error = "MODE_FORBIDDEN_REQUIRES_T1", State = "BLOCKED" };
                if (!WindowHasFocus || !DeadmanHeld)
                    return new BackwardStepResponse { Success = false, Error = "ENABLE_OR_FOCUS_REQUIRED", State = "BLOCKED" };
                if (!IsArcOff(in snap))
                    return new BackwardStepResponse { Success = false, Error = "ARC_ACTIVE_FORBIDS_BSTEP", State = "BLOCKED" };
                SetJogOrBstepActive(true);
                var leased = TryCallClientIo(c => c.StepBackwardHoldLease(leaseMs: 200, speedMmS: 50.0, _requestTimeoutMs), out disc, out wj);
                if (leased is null)
                {
                    SetJogOrBstepActive(false);
                    string err = disc ? "DISCONNECTED" : RefreshRejectedMutatorErrorIo("BSTEP_PRECONDITION_OR_REJECTED", ref disc, ref wj);
                    return new BackwardStepResponse { Success = false, Error = err, State = disc ? "UNKNOWN" : "BLOCKED" };
                }
                return new BackwardStepResponse
                {
                    Success = true,
                    State = leased.BstepArrowState,
                    CurrentLine = (int)leased.ActiveSpan.LineNo
                };
            }
            }
            finally { if (disc) ForceDisconnectFast(wj); FlushPendingNotificationsOutsideIoLock(); }
        }, cancellationToken);
    }

    public override Task<IpcMessage?> SendHmiRequestAsync(string type, object payload, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!string.Equals(type, "HMI_SIM", StringComparison.Ordinal))
            return Task.FromResult<IpcMessage?>(null);
        return Task.Run<IpcMessage?>(() =>
        {
            IpcMessage? message = null;
            StatusPayload? freshStatus = null;
            bool disc = false, wj = false;
            try
            {
            lock (_ioLock)
            {
                lock (_stateLock) { if (_disposed) return null; wj = _jogOrBstepActive; }
                if (!_client.IsConnected) { disc = true; return null; }
                try
                {
                    var (responsePayload, polledFresh) = _translator.ExecuteIo(payload);
                    if (!_client.IsConnected) { lock (_stateLock) wj = _jogOrBstepActive; disc = true; return null; }
                    if (responsePayload is null) return null;
                    ReconcileAfterHmiSimResponseIo(responsePayload);
                    var elem = JsonSerializer.Deserialize<JsonElement>(responsePayload.ToJsonString());
                    message = IpcMessage.Create("HMI_SIM", elem);
                    if (polledFresh && _client.Freshness == ConnectionFreshnessState.ConnectedFresh)
                    {
                        var snap = LastSnapshot;
                        if (snap.Freshness == ConnectionFreshnessState.ConnectedFresh && snap.Status is not null)
                            freshStatus = BuildStatusPayload(in snap);
                    }
                }
                catch (Exception ex) when (IsTransportEx(ex))
                {
                    lock (_stateLock) wj = _jogOrBstepActive;
                    disc = true;
                    return null;
                }
            }
            }
            finally { if (disc) ForceDisconnectFast(wj); FlushPendingNotificationsOutsideIoLock(); }
            if (freshStatus is not null) StatusReceived?.Invoke(this, freshStatus);
            return message;
        }, cancellationToken);
    }

    private void SetBackendIdentityLocked(string wireKind, string driverFamily, string executionModel, bool hardwareValidated)
    {
        _backendIdentity = new StatusBackendIdentityDto(wireKind, driverFamily, executionModel, hardwareValidated);
        _backendKind = KukaBackendAndAxisProjection.NormalizeBackendKind(wireKind);
        _hardwareValidated = hardwareValidated;
    }
    private void ClearBackendIdentityLocked() { _backendIdentity = null; _backendKind = null; _hardwareValidated = false; }

    internal TelemetrySnapshotV11 PollAndEvaluateIo()
    {
        long pollEpoch;
        lock (_stateLock) { if (_disposed) return default; pollEpoch = _sessionEpoch; }
        DrainAuthPubEventsIo(maxEvents: 32);
        var snap = _client.PollTelemetrySnapshot(_pollTimeoutMs, includeWave78: true);
        var capBackend = _client.LastCapabilities?.Backend;
        var effFresh = (!_client.IsConnected || snap.Freshness == ConnectionFreshnessState.Disconnected)
            ? ConnectionFreshnessState.Disconnected
            : (snap.Freshness == ConnectionFreshnessState.ConnectedFresh && _client.Freshness == ConnectionFreshnessState.ConnectedFresh
                ? ConnectionFreshnessState.ConnectedFresh : ConnectionFreshnessState.StaleTelemetry);
        var effSnap = snap.Freshness == effFresh ? snap : snap with { Freshness = effFresh };
        SafetyBannerEvaluation eval;
        bool protocolViolation = false;
        lock (_stateLock)
        {
            if (_disposed || _sessionEpoch != pollEpoch) return default;
            _lastSnapshot = effSnap;
            if (effFresh == ConnectionFreshnessState.ConnectedFresh && effSnap.Status is { } st)
            {
                if (st.HasBackendIdentity)
                {
                    bool okTuple = ControllerCapabilitiesCodec.IsValidBackendIdentityTuple(st.BackendKind, st.DriverFamily, st.ExecutionModel, st.HardwareValidated) &&
                        (capBackend is null || (string.Equals(capBackend.BackendKind, st.BackendKind, StringComparison.Ordinal) &&
                         string.Equals(capBackend.DriverFamily, st.DriverFamily, StringComparison.Ordinal) &&
                         string.Equals(capBackend.ExecutionModel, st.ExecutionModel, StringComparison.Ordinal) &&
                         capBackend.HardwareValidated == st.HardwareValidated)) &&
                        KukaBackendAndAxisProjection.NormalizeBackendKind(st.BackendKind) is not null;
                    if (okTuple) SetBackendIdentityLocked(st.BackendKind!, st.DriverFamily!, st.ExecutionModel!, st.HardwareValidated);
                    else { protocolViolation = true; ClearBackendIdentityLocked(); }
                }
                else if (_negotiatedMinor >= 2) { protocolViolation = true; ClearBackendIdentityLocked(); }
                else { _backendIdentity = null; _backendKind = KukaBackendAndAxisProjection.BackendSim; _hardwareValidated = false; }
            }
            else if (effSnap.Freshness == ConnectionFreshnessState.StaleTelemetry && effSnap.Status is null && _client.IsConnected)
            { protocolViolation = true; ClearBackendIdentityLocked(); }
            eval = _bannerGuard.Evaluate(effFresh, in _lastSnapshot, _jogOrBstepActive, _windowHasFocus, _deadmanHeld);
        }

        if (eval.MustSendJogStop || protocolViolation) DispatchEmergencyJogStopIo();
        if (protocolViolation || eval.State == SafetyBannerState.UnknownDisconnected)
        {
            CancelSubPumpNonBlocking();
            lock (_stateLock)
            {
                if (_sessionEpoch == pollEpoch)
                {
                    bool wasJog = _jogOrBstepActive;
                    _sessionEpoch++;
                    ResetSessionStateLocked();
                    if (protocolViolation) _bannerGuard.EvaluateDisconnectEvent(wasJog);
                    _mastership.OnDisconnectedLocked(_sessionEpoch);
                    Volatile.Write(ref _pendingDisconnectNotify, 1);
                }
            }
            try { _client.Disconnect(); } catch { }
            if (protocolViolation) return default;
        }
        return effSnap;
    }

    internal bool RefreshControllerCapabilitiesIo()
    {
        if (!_client.IsConnected) return false;
        long reqEpoch; int minor;
        lock (_stateLock) { if (_disposed) return false; reqEpoch = _sessionEpoch; minor = _negotiatedMinor; }
        if (minor < 2 && _client.LastCapabilities is null) return false;
        var resp = _client.GetControllerCapabilities(_pollTimeoutMs);
        if (resp is null) return false;
        lock (_stateLock)
        {
            if (_disposed || _sessionEpoch != reqEpoch || !_client.IsConnected) return false;
            var cb = resp.Capabilities.Backend;
            SetBackendIdentityLocked(cb.BackendKind, cb.DriverFamily, cb.ExecutionModel, cb.HardwareValidated);
        }
        var capAuth = _mastership.ReconcileFromCapabilities(resp.Capabilities.ControlAuthority);
        ApplyAuthorityLossIoIfNeeded(in capAuth);
        return true;
    }

    internal void SetJogOrBstepActive(bool active) { lock (_stateLock) _jogOrBstepActive = active; }
    internal void BumpContextRevision() { lock (_stateLock) _contextRevision++; }
    internal string DriverNameCurrent() { lock (_stateLock) return KukaBackendAndAxisProjection.MapDriverNameForBackend(_backendKind); }
    internal static bool IsArcOff(in TelemetrySnapshotV11 snap) =>
        !(snap.WeldState?.ArcOn ?? false) && !(snap.WeldState?.ArcCmd ?? false) &&
        !(snap.BurstWeldState?.ArcOn ?? false) && !(snap.BurstWeldState?.ArcCmd ?? false);

    internal HmiMetadata NextMetadata(long sampleMs)
    {
        lock (_stateLock)
        {
            return new HmiMetadata
            {
                Schema = 1,
                SourceSession = _sourceSession,
                SourceSequence = ++_metaSeq,
                ContextRevision = _contextRevision,
                CapabilityRevision = 1,
                Quality = "VALID",
                SampleMonotonicMs = Math.Max(0L, sampleMs),
                ProtocolMajor = 1,
                ProtocolMinor = _negotiatedMinor
            };
        }
    }

    private StatusPayload? BuildStatusPayload(in TelemetrySnapshotV11 snap)
    {
        if (snap.Status is null || !double.IsFinite(snap.Status.SpeedOverride)) return null;
        if (snap.JointPositions is not { } jp) return null;
        var rawQ = jp.Q11 ?? jp.QRad;
        if (rawQ is null || !KukaBackendAndAxisProjection.TryConvertSiJointsToDisplay(rawQ, jp.ActiveJoints, jp.JointKindMask11, out var jointsDisplay))
            return null;
        if (jp.TcpXyzMm is not { Length: 3 } || jp.TcpRpyRad is not { Length: 3 } ||
            !jp.TcpXyzMm.All(double.IsFinite) || !jp.TcpRpyRad.All(double.IsFinite))
            return null;

        string? bk;
        StatusBackendIdentityDto? id;
        int minor;
        string driverName;
        lock (_stateLock)
        {
            bk = _backendKind;
            id = _backendIdentity;
            minor = _negotiatedMinor;
            driverName = KukaBackendAndAxisProjection.MapDriverNameForBackend(_backendKind);
        }
        if (string.IsNullOrEmpty(bk)) return null;
        int ovPct = (int)Math.Round(Math.Clamp(snap.Status.SpeedOverride, 0.0, 1.0) * 100.0);
        var caps = new Dictionary<string, bool>(StringComparer.Ordinal)
        {
            [bk] = true,
            ["status_read"] = true,
            ["jog"] = true,
            ["program"] = true,
            ["weld"] = true,
            ["ipc_v11"] = minor >= 1,
            ["ipc_v12"] = minor >= 2
        };
        return new StatusPayload
        {
            CoreVersion = $"generic-daemon-ipc1{minor}",
            ProtocolVersion = $"1.{minor}",
            ProtocolMajor = 1,
            ProtocolMinor = minor,
            HmiMeta = NextMetadata(snap.TimestampMs),
            DriverName = driverName,
            BackendKind = id?.BackendKind,
            DriverFamily = id?.DriverFamily,
            ExecutionModel = id?.ExecutionModel,
            HardwareValidated = id?.HardwareValidated,
            HmiCapabilities = caps,
            State = snap.Status.RunnerState,
            Mode = KukaBackendAndAxisProjection.ToKukaModeString(snap.OperatingMode),
            Joints = [.. jointsDisplay],
            TcpPosition = [.. jp.TcpXyzMm, .. jp.TcpRpyRad.Select(HmiUnits.RadToDeg)],
            TcpInBase = [.. jp.TcpXyzMm, .. jp.TcpRpyRad.Select(HmiUnits.RadToDeg)],
            ActiveToolId = jp.TcpId,
            ActiveBaseId = jp.FrameId,
            ProgramOverride = ovPct,
            JogOverride = ovPct,
            ManualOverride = ovPct,
            BcoRequired = snap.BurstStatus is { BcoComplete: false },
            BcoReached = snap.BurstStatus is { BcoComplete: true },
            Homed = snap.Status.IsHomed,
            DriveReady = snap.IoState is { EstopActive: false, DriveFaultActive: false },
            ProMode = "#" + (snap.BurstStatus?.StepMode ?? "GO")
        };
    }

    private void StartSubPumpLocked()
    {
        var cts = new CancellationTokenSource();
        _pumpCts = cts;
        _pumpTask = Task.Run(() => SubPumpLoopAsync(cts.Token));
    }

    private void CancelSubPumpNonBlocking()
    {
        CancellationTokenSource? cts;
        lock (_stateLock) { cts = _pumpCts; }
        try { cts?.Cancel(); } catch { }
    }

    private void StopSubPump()
    {
        CancellationTokenSource? cts; Task? task;
        lock (_stateLock) { cts = _pumpCts; _pumpCts = null; task = _pumpTask; _pumpTask = null; }
        try { cts?.Cancel(); } catch { } try { task?.Wait(100); } catch { } try { cts?.Dispose(); } catch { }
    }

    private async Task SubPumpLoopAsync(CancellationToken ct)
    {
        while (!ct.IsCancellationRequested)
        {
            try { await Task.Delay(40, ct).ConfigureAwait(false); }
            catch (OperationCanceledException) { break; }
            if (ct.IsCancellationRequested) break;

            bool gotEvent = false;
            if (Monitor.TryEnter(_ioLock, 0))
            {
                try
                {
                    gotEvent = DrainAuthPubEventsIo(maxEvents: 16, out bool sawAuth);
                    if (!ct.IsCancellationRequested && _client.IsConnected && !sawAuth && _mastership.IsBackgroundRenewalDue())
                    {
                        var u = _mastership.TryBackgroundRenewIo(_pollTimeoutMs);
                        ApplyAuthorityLossIoIfNeeded(in u);
                    }
                }
                catch { }
                finally { Monitor.Exit(_ioLock); }
            }

            FlushPendingNotificationsOutsideIoLock();

            TelemetrySnapshotV11 snap;
            bool jogging, disposed;
            SafetyBannerEvaluation? evalOpt = null;
            var freshness = _client.Freshness;
            lock (_stateLock)
            {
                disposed = _disposed;
                snap = _lastSnapshot;
                jogging = _jogOrBstepActive;
                if (!disposed && snap.Status is not null)
                    evalOpt = _bannerGuard.Evaluate(freshness, in _lastSnapshot, _jogOrBstepActive, _windowHasFocus, _deadmanHeld);
            }
            if (disposed || ct.IsCancellationRequested) break;
            if (freshness == ConnectionFreshnessState.Disconnected || !_client.IsConnected)
            {
                ForceDisconnectFast(jogging, fromPump: true);
                break;
            }
            if (evalOpt is { } eval)
            {
                if (eval.MustSendJogStop) DispatchEmergencyJogStopNonBlocking();
                if (gotEvent && eval.State == SafetyBannerState.SafeReady && BuildStatusPayload(in snap) is { } st)
                    StatusReceived?.Invoke(this, st);
            }
        }
    }

    private void DispatchEmergencyJogStopIo()
    {
        bool wasActive;
        lock (_stateLock) wasActive = _jogOrBstepActive;
        if (!wasActive) return;
        bool sent = false;
        try { if (_client.IsConnected) sent = _client.SendJogStop(_pollTimeoutMs); } catch { }
        lock (_stateLock)
        {
            if (sent || !_client.IsConnected) _jogOrBstepActive = false;
            if (sent && _lastSnapshot.Status is not null)
                _bannerGuard.Evaluate(_client.Freshness, in _lastSnapshot, _jogOrBstepActive, _windowHasFocus, _deadmanHeld);
        }
        _translator.ClearHoldToken();
    }

    private void DispatchEmergencyJogStopNonBlocking()
    {
        _translator.ClearHoldToken();
        if (Monitor.TryEnter(_ioLock, 0))
        {
            try { DispatchEmergencyJogStopIo(); }
            finally { Monitor.Exit(_ioLock); }
        }
        else
        {
            _ = Task.Run(() =>
            {
                if (Monitor.TryEnter(_ioLock, 100))
                {
                    try { DispatchEmergencyJogStopIo(); }
                    finally { Monitor.Exit(_ioLock); }
                }
            });
        }
    }

    private void ForceDisconnectFast(bool wasJogging, bool fromPump = false)
    {
        if (!fromPump) StopSubPump();
        else CancelSubPumpNonBlocking();
        if (wasJogging && Monitor.TryEnter(_ioLock, 0))
        {
            try { DispatchEmergencyJogStopIo(); }
            finally { Monitor.Exit(_ioLock); }
        }
        bool notifyDisconnect;
        lock (_stateLock)
        {
            bool hadSession = _backendKind is not null || _negotiatedMinor > 0 || _lastSnapshot.Status is not null ||
                              _bannerGuard.LastEvaluation.State != SafetyBannerState.UnknownDisconnected;
            _sessionEpoch++;
            ResetSessionStateLocked();
            _bannerGuard.EvaluateDisconnectEvent(wasJogging);
            _mastership.OnDisconnectedLocked(_sessionEpoch);
            notifyDisconnect = hadSession || Interlocked.Exchange(ref _pendingDisconnectNotify, 0) != 0;
        }
        try { _client.Disconnect(); } catch { }
        FlushPendingNotificationsOutsideIoLock();
        if (notifyDisconnect) Disconnected?.Invoke();
    }

    private static bool IsTransportEx(Exception ex) =>
        ex is IOException or SocketException or TimeoutException or EndOfStreamException or InvalidDataException or ObjectDisposedException;

    private bool DrainAuthPubEventsIo(int maxEvents) => DrainAuthPubEventsIo(maxEvents, out _);
    private bool DrainAuthPubEventsIo(int maxEvents, out bool sawAuth)
    {
        bool gotAny = false; sawAuth = false;
        for (int i = 0; i < maxEvents && _client.IsConnected && _client.TryPollPubEvent(out var ev, 0); i++)
        {
            if (ev is null) continue;
            gotAny = true;
            if (ControlAuthorityCodec.IsControlAuthorityEventEnvelope(ev)) sawAuth = true;
        }
        if (sawAuth && _client.IsConnected)
            try { var u = _mastership.RefreshStateIo(_pollTimeoutMs); ApplyAuthorityLossIoIfNeeded(in u); }
            catch (Exception ex) when (IsTransportEx(ex)) { }
        return gotAny;
    }

    private T? TryCallClientIo<T>(Func<ZmtpIpcV11Client, T?> call, out bool disc, out bool wj) where T : class
    {
        disc = false; wj = false;
        try
        {
            var r = call(_client);
            if (!_client.IsConnected) { lock (_stateLock) wj = _jogOrBstepActive; disc = true; return null; }
            return r;
        }
        catch (Exception ex) when (IsTransportEx(ex))
        { lock (_stateLock) wj = _jogOrBstepActive; disc = true; return null; }
    }

    internal string RefreshRejectedMutatorErrorIo(string fallback) { bool d = false, w = false; return RefreshRejectedMutatorErrorIo(fallback, ref d, ref w); }
    private string RefreshRejectedMutatorErrorIo(string fallback, ref bool disc, ref bool wj)
    {
        if (!_client.IsConnected) { lock (_stateLock) wj = _jogOrBstepActive; disc = true; return "DISCONNECTED"; }
        if (!_mastership.Snapshot.Supported) return fallback;
        try
        {
            var u = _mastership.RefreshStateIo(_pollTimeoutMs);
            ApplyAuthorityLossIoIfNeeded(in u, forceCut: !u.Snapshot.CanDispatchMutators);
            if (!_client.IsConnected) { lock (_stateLock) wj = _jogOrBstepActive; disc = true; return "DISCONNECTED"; }
            return !u.Snapshot.CanDispatchMutators || u.LostMastership ? ControlAuthorityConstants.ErrorControlAuthorityDenied : fallback;
        }
        catch (Exception ex) when (IsTransportEx(ex)) { lock (_stateLock) wj = _jogOrBstepActive; disc = true; return "DISCONNECTED"; }
    }

    private void ReconcileAfterHmiSimResponseIo(JsonObject responsePayload)
    {
        bool denied = responsePayload["error"] is JsonValue ev && ev.TryGetValue<string>(out var es) &&
            string.Equals(es, ControlAuthorityConstants.ErrorControlAuthorityDenied, StringComparison.Ordinal);
        if ((denied && _mastership.Snapshot.CanDispatchMutators) || _mastership.NeedsLocalLeaseReconciliation())
        {
            var u = _mastership.RefreshStateIo(_pollTimeoutMs);
            ApplyAuthorityLossIoIfNeeded(in u, forceCut: denied && !u.Snapshot.CanDispatchMutators);
        }
        else if (denied) ApplyAuthorityLossIoIfNeeded(default, forceCut: true);
    }

    private void ReconcileLocalLeaseLossIo() { if (_mastership.NeedsLocalLeaseReconciliation()) { var u = _mastership.RefreshStateIo(_pollTimeoutMs); ApplyAuthorityLossIoIfNeeded(in u); } }

    private void ApplyAuthorityLossIoIfNeeded(in KukaAuthorityUpdate upd, bool forceCut = false)
    {
        if (!upd.LostMastership && !forceCut) return;
        bool wasJog;
        lock (_stateLock)
        {
            wasJog = _jogOrBstepActive;
            _virtualEnable = false; _deadmanHeld = false; _jogOrBstepActive = false; _contextRevision++;
            if (!_disposed && _lastSnapshot.Status is not null)
                _bannerGuard.Evaluate(_client.Freshness, in _lastSnapshot, false, _windowHasFocus, false);
        }
        _translator.ClearMotionTokens();
        if (wasJog && _client.IsConnected) { try { _client.SendJogStop(_pollTimeoutMs); } catch { } }
    }

    private void FlushPendingNotificationsOutsideIoLock()
    {
        if (_mastership.DrainPendingNotify() is { } snap) AuthorityChanged?.Invoke(snap);
        if (Interlocked.Exchange(ref _pendingDisconnectNotify, 0) != 0) Disconnected?.Invoke();
    }

    private void ResetSessionStateLocked()
    {
        _lastSnapshot = default;
        _jogOrBstepActive = false;
        _virtualEnable = false;
        _deadmanHeld = false;
        _hardwareValidated = false;
        _negotiatedMinor = 0;
        _backendKind = null;
        _backendIdentity = null;
        _translator.ResetSessionState();
    }
}
