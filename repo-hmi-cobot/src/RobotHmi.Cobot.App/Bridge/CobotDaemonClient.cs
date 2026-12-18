using System.Diagnostics;
using System.Text.Json.Nodes;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Shell;
using RobotHmi.Protocol;

namespace RobotHmi.Cobot.Bridge;

public sealed record CobotCommandResult(bool Ok, string ErrorCode, string Detail, IpcEnvelopeDto? Envelope = null);

/// <summary>
/// Thread-safe Cobot ipc/1.2 daemon client (backward-compatible ipc/1.0 &amp; ipc/1.1) enforcing strict DAG lock hierarchy
/// (_eventLock -&gt; _deadmanLock -&gt; _deadman._sync -&gt; _ioLock -&gt; _stateLock), 25 Hz SUB/F058 watchdog (&lt;= 250 ms lockout),
/// touchscreen Deadman (&lt; 50 ms JOG_STOP + 100 ms heartbeat), fail-closed #BSTEP gate, dynamic ControllerCapabilities,
/// and decoupled STATUS backend identity honesty (D1-A / D2-A).
/// </summary>
public sealed class CobotDaemonClient : IDisposable
{
    private sealed record PendingBanner(SafetyBannerEvaluation Eval, long Epoch, long BannerSeq);

    private readonly object _deadmanLock = new();
    private readonly object _stateLock = new();
    private readonly object _ioLock = new();
    private readonly object _eventLock = new();
    private readonly ZmtpIpcV11Client _client;
    private readonly bool _supportsSchemaNegotiation;
    private readonly CobotMastershipCoordinator _mastership;
    private readonly SafetyBannerGuard _bannerGuard;
    private readonly JogDeadmanCoordinator _deadman;
    private readonly MonotonicClock _clock = new();
    private readonly Func<long> _nowMs;
    private readonly ConnectionFreshnessTracker _freshness;
    private readonly int _staleTimeoutMs, _requestTimeoutMs, _pollBudgetMs, _pumpIntervalMs;
    private TelemetrySnapshotV11 _lastSnapshot;
    private ControllerCapabilitiesDto? _capabilities;
    private StatusBackendIdentityDto? _lastBackendIdentity;
    private string _negotiatedSchema = IpcCodec.SchemaV11;
    private bool _windowHasFocus = true, _touchDeadmanHeld, _bstepActive, _posHoldActive, _homingActive, _autExtArmed, _clientDisposed, _transportConnected;
    private volatile bool _mirroredDeadmanHeld, _mirroredJogActive;
    private volatile string _lastJogError = "";
    private int _disposed, _jogStopIdleAcked, _pumpWaiters, _pendingAuthDeadmanRelease;
    private long _jogStopDispatchedCount, _sessionEpoch, _bstepGen, _stopRequestSeq, _stopCompletedSeq, _bannerSeq, _telemetrySeq, _capSeq, _lastEmittedBannerSeq, _lastEmittedTelemetrySeq, _lastEmittedCapSeq;
    private PendingBanner? _pendingWireDisconnectBanner;
    private CancellationTokenSource? _pumpCts;
    private Task? _pumpTask;

    private int StopTimeoutMs => Math.Min(_pollBudgetMs, 20);
    private int JogWireTimeoutMs => Math.Min(_pollBudgetMs, 20);
    private int EmergencyStopStaleTimeoutMs => Math.Min(_pollBudgetMs, 50);

    public CobotDaemonClient(int staleTimeoutMs = SafetyBannerGuard.MaxDisconnectReactionMs, int requestTimeoutMs = 2000, string? clientId = null)
        : this(new ZmtpIpcV11Client(staleTimeoutMs), supportsSchemaNegotiation: true, supportsClientIdentity: true, staleTimeoutMs, requestTimeoutMs, null, clientId) { }

    public CobotDaemonClient(IHmiIpcTransport transport, int staleTimeoutMs = SafetyBannerGuard.MaxDisconnectReactionMs, int requestTimeoutMs = 2000, Func<long>? nowMs = null, string? clientId = null)
        : this(new ZmtpIpcV11Client(transport, staleTimeoutMs, nowMs), transport is ISchemaNegotiableIpcTransport, transport is IIdentityAwareIpcTransport, staleTimeoutMs, requestTimeoutMs, nowMs, clientId) { }

    private CobotDaemonClient(ZmtpIpcV11Client client, bool supportsSchemaNegotiation, bool supportsClientIdentity, int staleTimeoutMs, int requestTimeoutMs, Func<long>? nowMs, string? clientId)
    {
        _client = client;
        _supportsSchemaNegotiation = supportsSchemaNegotiation;
        _bannerGuard = new SafetyBannerGuard(staleTimeoutMs);
        _staleTimeoutMs = _bannerGuard.StaleTimeoutMs;
        _nowMs = nowMs ?? _clock.NextMillis;
        _requestTimeoutMs = Math.Clamp(requestTimeoutMs, 50, 15000);
        _client.DefaultRequestTimeoutMs = _requestTimeoutMs;
        _mastership = new CobotMastershipCoordinator(_client, supportsClientIdentity, clientId, _nowMs);
        _pumpIntervalMs = Math.Clamp(_staleTimeoutMs / 6, 15, 40);
        int freshnessTimeoutMs = _staleTimeoutMs > _pumpIntervalMs * 2 ? _staleTimeoutMs - _pumpIntervalMs : Math.Max(1, (_staleTimeoutMs * 3) / 4);
        _freshness = new ConnectionFreshnessTracker(freshnessTimeoutMs);
        int slack = Math.Clamp((_staleTimeoutMs * 11) / 50, 10, 55);
        _pollBudgetMs = Math.Clamp(Math.Min(_requestTimeoutMs, _staleTimeoutMs - _pumpIntervalMs - slack),
            Math.Max(10, Math.Min(40, _staleTimeoutMs / 2)), Math.Min(_requestTimeoutMs, 200));
        _deadman = new JogDeadmanCoordinator(SendJogWireCommand, _nowMs, JogDeadmanCoordinator.DefaultKeepaliveIntervalMs);
    }

    public string LocalClientId => _mastership.LocalClientId;
    public CobotControlAuthoritySnapshot ControlAuthority => _mastership.Snapshot;
    public string NegotiatedSchemaVersion { get { lock (_stateLock) return _negotiatedSchema; } }
    public ControllerCapabilitiesDto? LastCapabilities { get { lock (_stateLock) return Volatile.Read(ref _disposed) == 0 && _transportConnected ? _capabilities : null; } }
    public StatusBackendIdentityDto? LastBackendIdentity { get { lock (_stateLock) return Volatile.Read(ref _disposed) == 0 && _transportConnected ? _lastBackendIdentity : null; } }
    public bool HardwareValidated { get { lock (_stateLock) return Volatile.Read(ref _disposed) == 0 && _transportConnected && _lastBackendIdentity is { HardwareValidated: true }; } }
    public SafetyBannerEvaluation LastSafetyBanner => _bannerGuard.LastEvaluation;
    public TelemetrySnapshotV11 LastSnapshot { get { lock (_stateLock) return _lastSnapshot; } }
    public bool WindowHasFocus { get { lock (_stateLock) return _windowHasFocus; } }
    public DeadmanSwitchPosition TouchDeadmanPosition => _deadman.DeadmanPosition;
    public bool TouchDeadmanHeld { get { lock (_stateLock) return Volatile.Read(ref _disposed) == 0 && _windowHasFocus && _touchDeadmanHeld; } }
    public bool IsJogOrBstepActive { get { bool bs; lock (_stateLock) bs = _bstepActive || _posHoldActive; return _deadman.IsJogActive || bs; } }
    public string LastJogError => _lastJogError;
    public long KeepaliveSentCount => _deadman.KeepaliveSentCount;
    public long JogStopDispatchedCount => Interlocked.Read(ref _jogStopDispatchedCount);
    public long SessionEpoch => Interlocked.Read(ref _sessionEpoch);

    public bool IsConnected
    {
        get
        {
            lock (_stateLock)
                return Volatile.Read(ref _disposed) == 0 && _transportConnected &&
                       _freshness.Evaluate(_nowMs()) == ConnectionFreshnessState.ConnectedFresh &&
                       _lastSnapshot.Freshness == ConnectionFreshnessState.ConnectedFresh &&
                       _bannerGuard.LastEvaluation.State != SafetyBannerState.UnknownDisconnected;
        }
    }

    internal (bool Connected, string SchemaVersion, ControllerCapabilitiesDto? Capabilities) GetCapabilitiesSnapshot()
    {
        lock (_stateLock)
        {
            bool conn = Volatile.Read(ref _disposed) == 0 && _transportConnected &&
                        _freshness.Evaluate(_nowMs()) == ConnectionFreshnessState.ConnectedFresh &&
                        _lastSnapshot.Freshness == ConnectionFreshnessState.ConnectedFresh &&
                        _bannerGuard.LastEvaluation.State != SafetyBannerState.UnknownDisconnected;
            return conn ? (true, _negotiatedSchema, _capabilities) : (false, IpcCodec.SchemaV11, null);
        }
    }

    public string BackendDisplayBadge
    {
        get
        {
            lock (_stateLock)
                return CobotBackendAndCapabilities.FormatBackendBadge(
                    _lastBackendIdentity,
                    _negotiatedSchema,
                    Volatile.Read(ref _disposed) == 0 && _transportConnected &&
                    _bannerGuard.LastEvaluation.State != SafetyBannerState.UnknownDisconnected);
        }
    }

    public event EventHandler<TelemetrySnapshotV11>? TelemetryUpdated;
    public event EventHandler<SafetyBannerEvaluation>? SafetyBannerChanged;
    public event EventHandler<ControllerCapabilitiesDto?>? CapabilitiesUpdated;
    public event EventHandler<CobotControlAuthoritySnapshot>? AuthorityChanged;

    public bool AcquireMastership(uint? leaseTtlMs = null) => RunAuthorityIo(() => _mastership.AcquireIo(leaseTtlMs, false, null, _requestTimeoutMs), false);
    public bool ForceTakeoverMastership(string adminPasscode, uint? leaseTtlMs = null) => RunAuthorityIo(() => _mastership.AcquireIo(leaseTtlMs, true, adminPasscode, _requestTimeoutMs), false);
    public bool ReleaseMastership() => RunAuthorityIo(() => { bool cut = _mastership.HasLocalLease; if (cut) CutMotionIoLocked(); var (ok, upd) = _mastership.ReleaseIo(_requestTimeoutMs); return (ok, cut ? upd with { LostMastership = true } : upd); }, false);
    public CobotControlAuthoritySnapshot RefreshControlAuthority() => RunAuthorityIo(() => { var u = _mastership.RefreshStateIo(_pollBudgetMs); return (u.Snapshot, u); }, _mastership.Snapshot, snapOnFail: true);
    public Task<bool> AcquireMastershipAsync(uint? leaseTtlMs = null, CancellationToken ct = default) => Task.Run(() => AcquireMastership(leaseTtlMs), ct);
    public Task<bool> ForceTakeoverMastershipAsync(string adminPasscode, uint? leaseTtlMs = null, CancellationToken ct = default) => Task.Run(() => ForceTakeoverMastership(adminPasscode, leaseTtlMs), ct);
    public Task<bool> ReleaseMastershipAsync(CancellationToken ct = default) => Task.Run(ReleaseMastership, ct);
    public Task<CobotControlAuthoritySnapshot> RefreshControlAuthorityAsync(CancellationToken ct = default) => Task.Run(RefreshControlAuthority, ct);

    private T RunAuthorityIo<T>(Func<(T Value, CobotAuthorityUpdate Update)> ioAction, T fallback, bool snapOnFail = false)
    {
        PendingBanner? failBanner = null; bool needDeadmanReset = false, needCut = false; T val = fallback;
        lock (_ioLock)
        {
            if (!CheckIoReadyLocked(requireFresh: false, out failBanner, out needDeadmanReset)) val = snapOnFail ? (T)(object)_mastership.Snapshot : fallback;
            else try { (val, var upd) = ioAction(); if (upd.LostMastership) { CutMotionIoLocked(); needCut = true; } if (!_client.IsConnected) { failBanner = ForceDisconnectIoLocked(_mirroredJogActive || GetBstepActiveLocked()); needDeadmanReset = true; val = snapOnFail ? (T)(object)_mastership.Snapshot : fallback; } }
            catch (Exception ex) when (ex is not ArgumentException) { failBanner = ForceDisconnectIoLocked(_mirroredJogActive || GetBstepActiveLocked()); needDeadmanReset = true; val = snapOnFail ? (T)(object)_mastership.Snapshot : fallback; }
        }
        if (needCut && !needDeadmanReset) CutAndSyncDeadmanLocked(releaseDeadman: true);
        FinalizeIoDisconnect(failBanner, needDeadmanReset);
        return val;
    }

    public bool Connect(string repEndpoint, string pubEndpoint)
    {
        if (Volatile.Read(ref _disposed) != 0) return false;
        StopPump();
        ResetDeadmanLocked();
        PendingBanner? connectBanner = null;
        TelemetrySnapshotV11? connectSnap = null;
        long connectTeleSeq = 0, connectCapSeq = 0;
        bool connected = false;
        lock (_ioLock)
        {
            if (_clientDisposed || Volatile.Read(ref _disposed) != 0) return false;
            if ((GetBstepActiveLocked() || HasPendingJogStop()) && _client.IsConnected)
                SendJogStopDirectIoLocked(force: true, out _);
            long epoch;
            lock (_stateLock)
            {
                ResetSessionStateLocked();
                epoch = Interlocked.Increment(ref _sessionEpoch);
            }
            try
            {
                _mastership.PrepareClientIdentityForConnectIo();
                string preferredSchema = _supportsSchemaNegotiation ? IpcCodec.SchemaV12 : IpcCodec.SchemaV11;
                var hello = _client.Connect(repEndpoint, pubEndpoint, _requestTimeoutMs, preferredSchema);
                if (!IpcCodec.TryParseSchemaV1Minor(hello.NegotiatedVersion, out int negMinor) ||
                    (negMinor >= 2 && (hello.Capabilities is null || CobotBackendAndCapabilities.FromCapabilities(hello.Capabilities) is null)))
                {
                    connectBanner = ForceDisconnectIoLocked(wasJogging: false);
                }
                else
                {
                    var helloId = CobotBackendAndCapabilities.FromCapabilities(hello.Capabilities);
                    lock (_stateLock)
                    {
                        _transportConnected = true;
                        _negotiatedSchema = hello.NegotiatedVersion;
                        _capabilities = hello.Capabilities;
                        _lastBackendIdentity = helloId;
                        connectCapSeq = Interlocked.Increment(ref _capSeq);
                        _freshness.MarkConnected(_nowMs());
                        _mastership.OnConnectedLocked(epoch, hello.Capabilities?.ControlAuthority);
                    }
                    var (snap, eval, bannerSeq, teleSeq, _, _, pollDisconnected) = PollAndEvaluateIoLocked();
                    connectSnap = snap; connectTeleSeq = teleSeq;
                    connectBanner = new PendingBanner(eval, Interlocked.Read(ref _sessionEpoch), bannerSeq);
                    if (snap.Freshness != ConnectionFreshnessState.ConnectedFresh)
                    {
                        if (!pollDisconnected) connectBanner = ForceDisconnectIoLocked(wasJogging: false);
                    }
                    else
                    {
                        StartPump(epoch);
                        connected = true;
                    }
                }
            }
            catch { connectBanner = ForceDisconnectIoLocked(wasJogging: false); }
        }
        if (connected) UpdateDeadmanGateLocked();
        else ResetDeadmanLocked();
        if (connectBanner is not null)
            RaiseEventsForEpoch(connectBanner.Epoch, connectBanner.BannerSeq, connectBanner.Eval,
                connected && connectSnap is { Freshness: ConnectionFreshnessState.ConnectedFresh } s ? s : null, connectTeleSeq,
                emitCapabilities: true, capSeq: connectCapSeq);
        FlushAuthorityChanged();
        return connected;
    }

    public void Disconnect()
    {
        if (Volatile.Read(ref _disposed) != 0) return;
        StopPump();
        if (_mastership.HasLocalLease && _client.IsConnected && Monitor.TryEnter(_ioLock, 40))
        {
            try { if (!_clientDisposed && Volatile.Read(ref _disposed) == 0 && _client.IsConnected) { CutMotionIoLocked(); _ = _client.ReleaseControlMastership(timeoutMs: Math.Min(_pollBudgetMs, 120)); } }
            catch { }
            finally { Monitor.Exit(_ioLock); }
        }
        ForceDisconnectForEpoch(null, IsJogOrBstepActive, fromPump: false);
    }

    public void Dispose()
    {
        if (Interlocked.Exchange(ref _disposed, 1) != 0) return;
        StopPump();
        bool wasJog = IsJogOrBstepActive;
        ResetDeadmanLocked();
        lock (_ioLock)
        {
            bool wasBstep, wasHoming;
            lock (_stateLock) { wasBstep = _bstepActive || _posHoldActive; _bstepActive = _posHoldActive = false; wasHoming = _homingActive; }
            if (wasHoming && _client.IsConnected) SendStopHomingBestEffortIoLocked();
            if ((wasJog || wasBstep || HasPendingJogStop()) && _client.IsConnected) SendJogStopDirectIoLocked(force: true, out _);
            try { _client.Disconnect(); } catch { }
            lock (_stateLock)
            {
                Interlocked.Increment(ref _sessionEpoch);
                Interlocked.Increment(ref _bannerSeq);
                ResetSessionStateLocked();
                _bannerGuard.EvaluateDisconnectEvent(wasJog);
            }
            _clientDisposed = true;
            _client.Dispose();
        }
        StopPump();
    }

    public SafetyBannerEvaluation SetTouchDeadmanPosition(DeadmanSwitchPosition pos)
    {
        bool needBstepStop = false;
        long bstepTargetSeq = 0, bstepEpoch = 0;
        lock (_deadmanLock)
        {
            DeadmanSwitchPosition effectivePos;
            lock (_stateLock)
            {
                effectivePos =
                    (Volatile.Read(ref _disposed) != 0 || !_windowHasFocus)
                        ? DeadmanSwitchPosition.Released
                        : (Enum.IsDefined(pos) ? pos : DeadmanSwitchPosition.Released);
                if (effectivePos != DeadmanSwitchPosition.CenterEnabled)
                {
                    _touchDeadmanHeld = false;
                    _mirroredDeadmanHeld = false;
                    needBstepStop = TryClaimBstepStopLocked(out bstepTargetSeq, out bstepEpoch);
                }
            }
            var gate = BuildGateState();
            _deadman.SetDeadmanPosition(effectivePos, gate);
            ApplyPendingDeadmanCutLocked();
            SyncDeadmanMirrorLocked();
        }
        return CompleteReleaseOrFocusTransition(needBstepStop, bstepTargetSeq, bstepEpoch);
    }

    public SafetyBannerEvaluation OnTouchPointerCanceledOrLost() => SetTouchDeadmanPosition(DeadmanSwitchPosition.Released);

    public SafetyBannerEvaluation SetWindowFocus(bool hasFocus)
    {
        bool needBstepStop = false;
        long bstepTargetSeq = 0, bstepEpoch = 0;
        lock (_deadmanLock)
        {
            lock (_stateLock)
            {
                _windowHasFocus = hasFocus;
                if (!hasFocus)
                {
                    _touchDeadmanHeld = false;
                    _mirroredDeadmanHeld = false;
                    needBstepStop = TryClaimBstepStopLocked(out bstepTargetSeq, out bstepEpoch);
                }
            }
            if (!hasFocus) _deadman.OnWindowDeactivated();
            ApplyPendingDeadmanCutLocked();
            SyncDeadmanMirrorLocked();
        }
        return CompleteReleaseOrFocusTransition(needBstepStop, bstepTargetSeq, bstepEpoch);
    }

    public bool TryBeginMixedJointJog(int jointIdx, double deltaDisplayUnit, double t1Scale)
    {
        if (Volatile.Read(ref _disposed) != 0) return false;
        bool started;
        lock (_deadmanLock)
        {
            TelemetrySnapshotV11 snap; bool focus, dmHeld, busy;
            lock (_stateLock) { snap = _lastSnapshot; focus = _windowHasFocus; dmHeld = _touchDeadmanHeld; busy = _bstepActive || _posHoldActive; } _lastJogError = "";
            if (Volatile.Read(ref _disposed) != 0 || !focus || !dmHeld || busy || !_deadman.DeadmanEngaged ||
                _bannerGuard.LastEvaluation.MotionLocked || snap.JointPositions is not { } jp) return false;
            if (!_mastership.Snapshot.CanDispatchMutators) { _lastJogError = ControlAuthorityConstants.ErrorControlAuthorityDenied; return false; }
            if (jointIdx < 0 || jointIdx >= jp.ActiveJoints || !CobotAxisProjection.TryProjectAxes(jp.Q11 ?? jp.QRad, jp.ActiveJoints, jp.JointKindMask11, out _)) return false;
            bool isPrismatic = ((jp.JointKindMask11 >> jointIdx) & 1) != 0;
            started = _deadman.TryBeginMixedJointJog(jointIdx, jp.ActiveJoints, isPrismatic, deltaDisplayUnit, t1Scale, BuildGateState());
            ApplyPendingDeadmanCutLocked();
            SyncDeadmanMirrorLocked();
        }
        FlushPendingWireDisconnectBanner();
        return started;
    }

    public bool TryBeginCartesianJog(double dxMm, double dyMm, double dzMm, double t1Scale) { bool ok = TryBeginCartesianJogCore(dxMm, dyMm, dzMm, t1Scale); FlushPendingWireDisconnectBanner(); return ok; }
    internal bool TryBeginCartesianJogCore(double dxMm, double dyMm, double dzMm, double t1Scale)
    {
        if (Volatile.Read(ref _disposed) != 0) return false;
        bool started;
        lock (_deadmanLock)
        {
            bool focus, dmHeld, busy;
            lock (_stateLock) { focus = _windowHasFocus; dmHeld = _touchDeadmanHeld; busy = _bstepActive || _posHoldActive; } _lastJogError = "";
            if (Volatile.Read(ref _disposed) != 0 || !focus || !dmHeld || busy || !_deadman.DeadmanEngaged ||
                _bannerGuard.LastEvaluation.MotionLocked) return false;
            if (!_mastership.Snapshot.CanDispatchMutators) { _lastJogError = ControlAuthorityConstants.ErrorControlAuthorityDenied; return false; }
            started = _deadman.TryBeginCartesianJog(dxMm, dyMm, dzMm, t1Scale, BuildGateState());
            ApplyPendingDeadmanCutLocked();
            SyncDeadmanMirrorLocked();
        }
        return started;
    }

    public void EndJogHold() { EndJogHoldCore(); FlushPendingWireDisconnectBanner(); }
    internal void EndJogHoldCore()
    {
        bool needBstepStop;
        long bstepTargetSeq, bstepEpoch;
        lock (_deadmanLock)
        {
            lock (_stateLock) needBstepStop = TryClaimBstepStopLocked(out bstepTargetSeq, out bstepEpoch);
            _deadman.EndJogHold("touch_released");
            ApplyPendingDeadmanCutLocked();
            SyncDeadmanMirrorLocked();
        }
        if (needBstepStop && DispatchClaimedBstepStopNonBlocking(bstepTargetSeq, bstepEpoch) is { } discBanner && Interlocked.Read(ref _sessionEpoch) == discBanner.Epoch) Interlocked.Exchange(ref _pendingWireDisconnectBanner, discBanner);
    }

    public TelemetrySnapshotV11 PollNow()
    {
        TelemetrySnapshotV11 snap = default;
        PendingBanner? banner = null;
        long teleSeq = 0;
        bool needCut = false, authCut = false, disconnectedInPoll = false;
        lock (_ioLock)
        {
            if (_clientDisposed || Volatile.Read(ref _disposed) != 0) return default;
            if (!_client.IsConnected)
            {
                if (ShouldDisconnectOutOfBandLocked())
                {
                    banner = ForceDisconnectIoLocked(wasJogging: _mirroredJogActive || GetBstepActiveLocked());
                    disconnectedInPoll = true;
                }
                snap = MakePollFailSnapshot(ConnectionFreshnessState.Disconnected);
            }
            else if (!TryDrainPendingJogStopIoLocked(out var drainFail) && drainFail is not null)
            {
                banner = drainFail;
                disconnectedInPoll = true;
                snap = MakePollFailSnapshot(ConnectionFreshnessState.Disconnected);
            }
            else
            {
                var (polledSnap, eval, bannerSeq, polledTeleSeq, cut, aCut, disc) = PollAndEvaluateIoLocked();
                snap = polledSnap; teleSeq = polledTeleSeq;
                banner = new PendingBanner(eval, Interlocked.Read(ref _sessionEpoch), bannerSeq);
                needCut = cut; authCut = aCut; disconnectedInPoll = disc;
            }
        }
        if (disconnectedInPoll) ResetDeadmanLocked();
        else if (banner is not null)
        {
            if (needCut) CutAndSyncDeadmanLocked(releaseDeadman: authCut);
            UpdateDeadmanGateLocked();
        }
        if (banner is not null)
            RaiseEventsForEpoch(banner.Epoch, banner.BannerSeq, banner.Eval,
                snap.Freshness == ConnectionFreshnessState.ConnectedFresh ? snap : null, teleSeq);
        FlushAuthorityChanged();
        return snap;
    }

    public ControllerCapabilitiesResponseDto? RefreshControllerCapabilities() => RefreshControllerCapabilitiesInternal(requireFresh: true, out _);

    private ControllerCapabilitiesResponseDto? RefreshControllerCapabilitiesInternal(bool requireFresh, out bool disconnected)
    {
        disconnected = false; PendingBanner? failBanner = null; bool needDeadmanReset = false, needCut = false;
        ControllerCapabilitiesResponseDto? result = null; long updatedEpoch = 0, updatedCapSeq = 0;
        lock (_ioLock)
        {
            if (!CheckIoReadyLocked(requireFresh, out failBanner, out needDeadmanReset)) { disconnected = failBanner is not null; }
            else if (!TryDrainPendingJogStopIoLocked(out failBanner)) { needDeadmanReset = disconnected = failBanner is not null; }
            else
            {
                long reqEpoch = Interlocked.Read(ref _sessionEpoch); string negSchema;
                lock (_stateLock) negSchema = _negotiatedSchema;
                if (IpcCodec.TryParseSchemaV1Minor(negSchema, out int negMinor) && negMinor >= 2)
                {
                    try
                    {
                        var resp = _client.GetControllerCapabilities(_requestTimeoutMs);
                        var id = CobotBackendAndCapabilities.FromCapabilities(resp?.Capabilities);
                        bool mismatch = false;
                        if (id is not null) lock (_stateLock)
                            mismatch = (_capabilities is not null && !CobotBackendAndCapabilities.IsBackendIdentityConsistentWithCapabilities(id, _capabilities)) ||
                                       (_lastBackendIdentity is { } prev && !CobotBackendAndCapabilities.AreBackendIdentitiesEqual(prev, id));
                        if (resp is null || id is null || mismatch) { failBanner = HandleProtocolViolationIoLocked(); needDeadmanReset = disconnected = true; }
                        else if (Interlocked.Read(ref _sessionEpoch) == reqEpoch && Volatile.Read(ref _disposed) == 0)
                        {
                            lock (_stateLock)
                                if (Interlocked.Read(ref _sessionEpoch) == reqEpoch && _transportConnected)
                                { _capabilities = resp.Capabilities; _lastBackendIdentity = id; updatedCapSeq = Interlocked.Increment(ref _capSeq); result = resp; updatedEpoch = reqEpoch; }
                            if (result is not null && _mastership.ReconcileFromCapabilities(resp.Capabilities.ControlAuthority).LostMastership)
                            { CutMotionIoLocked(); needCut = true; if (!_client.IsConnected) { failBanner = ForceDisconnectIoLocked(wasJogging: true); needDeadmanReset = disconnected = true; result = null; } }
                        }
                    }
                    catch (Exception ex) when (ex is not ArgumentException)
                    { failBanner = ForceDisconnectIoLocked(wasJogging: _mirroredJogActive || GetBstepActiveLocked() || HasPendingJogStop()); needDeadmanReset = disconnected = true; }
                }
            }
        }
        if (needCut && !needDeadmanReset) CutAndSyncDeadmanLocked(releaseDeadman: true);
        FinalizeIoDisconnect(failBanner, needDeadmanReset);
        if (result is not null && updatedEpoch != 0)
            RaiseEventsForEpoch(updatedEpoch, 0, null, null, 0, emitCapabilities: true, capSeq: updatedCapSeq);
        FlushAuthorityChanged();
        return result;
    }

    public BackwardTraceStateDto? GetBackwardTraceState()
    {
        PendingBanner? failBanner = null;
        bool needDeadmanReset = false;
        BackwardTraceStateDto? result = null;
        lock (_ioLock)
        {
            if (CheckIoReadyLocked(true, out failBanner, out needDeadmanReset))
            {
                try { result = _client.GetBackwardTraceState(_requestTimeoutMs); }
                catch (Exception ex) when (ex is not ArgumentException)
                {
                    failBanner = ForceDisconnectIoLocked(wasJogging: _mirroredJogActive || GetBstepActiveLocked());
                    needDeadmanReset = true;
                }
            }
        }
        FinalizeIoDisconnect(failBanner, needDeadmanReset);
        return result;
    }

    public CobotCommandResult StepBackwardHoldLease(uint leaseMs = 200, double speedMmS = 50.0)
    {
        if (leaseMs is 0 or > 250 || !double.IsFinite(speedMmS) || speedMmS is <= 0.0 or > 250.0)
            return new(false, "INVALID_PAYLOAD", "bstep_lease_or_speed_out_of_range");
        PendingBanner? failBanner = null;
        bool needDeadmanReset = false, needCut = false;
        CobotCommandResult result;
        lock (_ioLock)
        {
            if (!CheckIoReadyLocked(true, out failBanner, out needDeadmanReset))
            { result = new(false, "DISCONNECTED", "not_connected"); goto done; }
            if (_bannerGuard.LastEvaluation.MotionLocked) return new(false, "SAFETY_MOTION_LOCKED", _bannerGuard.LastEvaluation.Reason);
            if (!_mastership.Snapshot.CanDispatchMutators) return new(false, ControlAuthorityConstants.ErrorControlAuthorityDenied, "mastership_required");
            if (HasPendingJogStop() && !DispatchJogStopOnWireIoLocked(out failBanner, out _))
            { needDeadmanReset = failBanner is not null; result = new(false, failBanner is not null ? "DISCONNECTED" : "SAFETY_MOTION_LOCKED", "pending_jog_stop_drain_failed"); goto done; }
            long bstepGen;
            lock (_stateLock)
            {
                if (Volatile.Read(ref _disposed) != 0) return new(false, "DISCONNECTED", "disposed");
                if (_lastSnapshot.OperatingMode != CellOperatingMode.ManualT1) return new(false, "MODE_FORBIDDEN", "bstep_requires_t1");
                if (!_windowHasFocus || !_touchDeadmanHeld) return new(false, "ENABLE_OR_FOCUS_REQUIRED", "touch_deadman_and_focus_required");
                if (!IsArcOff(in _lastSnapshot)) return new(false, "ARC_ACTIVE_FORBIDS_BSTEP", "arc_must_be_off");
                if (_posHoldActive) return new(false, "BUSY", "positioner_jog_active");
                _bstepActive = true;
                bstepGen = Interlocked.Increment(ref _bstepGen);
            }

            try
            {
                var leased = _client.StepBackwardHoldLease(leaseMs, speedMmS, _requestTimeoutMs);
                if (leased is null)
                {
                    lock (_stateLock) _bstepActive = false;
                    result = RefreshRejectedMutatorErrorIoLocked("BSTEP_REJECTED", "daemon_rejected_bstep", out failBanner, out needDeadmanReset, out needCut);
                }
                else
                {
                    bool stillPermitted;
                    lock (_stateLock)
                    {
                        stillPermitted = Volatile.Read(ref _disposed) == 0 && _windowHasFocus && _touchDeadmanHeld &&
                                         _bstepActive && Interlocked.Read(ref _bstepGen) == bstepGen;
                        if (!stillPermitted || leased.AtTraceStart) _bstepActive = false;
                    }
                    if (!stillPermitted)
                    {
                        SendJogStopDirectIoLocked(force: true, out failBanner);
                        if (failBanner is not null)
                        {
                            needDeadmanReset = true;
                            result = new(false, "DISCONNECTED", "jog_stop_failed_during_bstep_release");
                        }
                        else
                        {
                            result = new(false, "ENABLE_OR_FOCUS_REQUIRED", "deadman_or_focus_released_during_bstep");
                        }
                    }
                    else
                    {
                        result = new(true, "", leased.BstepArrowState);
                    }
                }
            }
            catch (Exception ex) when (ex is not ArgumentException)
            {
                lock (_stateLock) _bstepActive = false;
                failBanner = ForceDisconnectIoLocked(wasJogging: true);
                needDeadmanReset = true;
                result = new(false, "DISCONNECTED", ex.Message);
            }
        }
        done:
        if (needCut && !needDeadmanReset) CutAndSyncDeadmanLocked(releaseDeadman: true);
        FinalizeIoDisconnect(failBanner, needDeadmanReset);
        return result;
    }

    public CobotCommandResult CompileAndSelectSkillFlow(string programId, string skillFlowJson, bool bcoConfirmed = true)
    {
        if (!CobotAxisProjection.IsSafeId(programId) || string.IsNullOrWhiteSpace(skillFlowJson))
            return new(false, "INVALID_PAYLOAD", "invalid_program_id_or_skill_flow");
        PendingBanner? failBanner = null;
        bool needDeadmanReset = false, needCut = false;
        CobotCommandResult res;
        lock (_ioLock)
        {
            if (!CheckIoReadyLocked(true, out failBanner, out needDeadmanReset))
            {
                res = new(false, "DISCONNECTED", "not_connected");
            }
            else if (!_mastership.Snapshot.CanDispatchMutators)
            {
                res = new(false, ControlAuthorityConstants.ErrorControlAuthorityDenied, "mastership_required");
            }
            else if (!TryDrainPendingJogStopIoLocked(out failBanner))
            {
                needDeadmanReset = failBanner is not null;
                res = new(false, failBanner is not null ? "DISCONNECTED" : "SAFETY_MOTION_LOCKED", "pending_jog_stop_drain_failed");
            }
            else
            {
                var comp = SendRawSafeLocked("COMPILE_BURST_PROGRAM", new JsonObject
                {
                    ["program_id"] = programId, ["dialect"] = "SKILL_FLOW_JSON", ["skill_flow_json"] = skillFlowJson,
                    ["load_into_orchestrator"] = true, ["bco_confirmed"] = bcoConfirmed
                }, _requestTimeoutMs, out failBanner, out needDeadmanReset, out needCut);
                res = (!comp.Ok || !bcoConfirmed) ? comp : SendRawSafeLocked("SELECT_PROGRAM_BCO", new JsonObject
                {
                    ["program_id"] = programId, ["dialect"] = "SKILL_FLOW_JSON", ["skill_flow_json"] = skillFlowJson,
                    ["bco_confirmed"] = true, ["bco_confirm_only"] = false
                }, _requestTimeoutMs, out failBanner, out needDeadmanReset, out needCut);
            }
        }
        if (needCut && !needDeadmanReset) CutAndSyncDeadmanLocked(releaseDeadman: true);
        FinalizeIoDisconnect(failBanner, needDeadmanReset);
        return res;
    }

    public CobotCommandResult ExecuteMachineTendPickPlace(string skillId, IReadOnlyList<double[]> qKnotsRad, double speedScale = 0.25, ulong digitalOutMask64 = 0, bool autoStart = true)
    {
        if (!CobotAxisProjection.IsSafeId(skillId) || qKnotsRad is null || qKnotsRad.Count < 2 ||
            !double.IsFinite(speedScale) || speedScale is <= 0.0 or > 1.0)
            return new(false, "INVALID_PAYLOAD", "invalid_machine_tend_args");
        var knotsArr = new JsonArray();
        foreach (var k in qKnotsRad)
        {
            if (k is null || k.Length != 11 || !k.All(double.IsFinite))
                return new(false, "INVALID_PAYLOAD", "knot_must_be_11_finite_values");
            var row = new JsonArray();
            foreach (var v in k) row.Add(v);
            knotsArr.Add(row);
        }
        var res = SendCommand("EXECUTE_TYPED_SKILL", new JsonObject
        {
            ["skill_id"] = skillId, ["skill_kind"] = "MACHINE_TEND_PICK_PLACE", ["q_knots_rad"] = knotsArr,
            ["speed_scale"] = speedScale, ["digital_out_mask64"] = digitalOutMask64, ["auto_start"] = autoStart
        });
        if (!res.Ok) return res;
        if (res.Envelope is not { Type: "TYPED_SKILL_EXECUTED" } ||
            res.Envelope.Payload["arc_enabled"] is not JsonValue av ||
            !av.TryGetValue(out bool arcEn) || arcEn)
        {
            _ = SendCommand("WELD_ARC_STOP");
            _ = SendCommand("STOP_JOB");
            return new(false, "SAFETY_INVARIANT_VIOLATION", "machine_tend_must_keep_arc_off", res.Envelope);
        }
        return res;
    }

    public CobotCommandResult SendCommand(string type, JsonObject? payload = null)
    {
        if (string.IsNullOrWhiteSpace(type)) return new(false, "INVALID_PAYLOAD", "empty_command");
        bool isEmergencyStop = CobotMastershipCoordinator.IsEmergencyStopCommand(type, payload);
        bool isReadOnly = CobotMastershipCoordinator.IsReadOnlyCommand(type);
        PendingBanner? failBanner = null;
        bool needDeadmanReset = false, needCut = false;
        CobotCommandResult res;
        lock (_ioLock)
        {
            if (!CheckIoReadyLocked(requireFresh: !isEmergencyStop, out failBanner, out needDeadmanReset))
                res = new(false, "DISCONNECTED", "not_connected");
            else if (!isEmergencyStop && !isReadOnly && !_mastership.Snapshot.CanDispatchMutators)
                res = new(false, ControlAuthorityConstants.ErrorControlAuthorityDenied, "mastership_required");
            else if (!isEmergencyStop && !TryDrainPendingJogStopIoLocked(out failBanner))
            {
                needDeadmanReset = failBanner is not null;
                res = new(false, failBanner is not null ? "DISCONNECTED" : "SAFETY_MOTION_LOCKED", "pending_jog_stop_drain_failed");
            }
            else
            {
                int timeoutMs = type == "STOP_HOMING" ? EmergencyStopStaleTimeoutMs
                    : isEmergencyStop && !IsConnected ? (type == "JOG_STOP" ? StopTimeoutMs : EmergencyStopStaleTimeoutMs)
                    : _requestTimeoutMs;
                res = SendRawSafeLocked(type, payload, timeoutMs, out failBanner, out needDeadmanReset, out needCut);
            }
        }
        if (needCut && !needDeadmanReset) CutAndSyncDeadmanLocked(releaseDeadman: true);
        FinalizeIoDisconnect(failBanner, needDeadmanReset);
        if (res.Ok && string.Equals(type, "SELECT_ROBOT_MODEL", StringComparison.Ordinal))
        {
            _ = RefreshControllerCapabilitiesInternal(requireFresh: false, out bool capDisconnected);
            if (capDisconnected) return new(false, "DISCONNECTED", "capabilities_refresh_failed", res.Envelope);
        }
        return res;
    }

    public CobotCommandResult SetSpeedOverride(double overrideFraction) =>
        !double.IsFinite(overrideFraction) || overrideFraction is < 0.0 or > 1.0
            ? new(false, "INVALID_PAYLOAD", "override_must_be_in_0_1")
            : SendCommand("SET_SPEED_OVERRIDE", new JsonObject { ["override_pct"] = overrideFraction == 0.0 ? 0.0 : overrideFraction });

    public CobotCommandResult SwitchOperationMode(CellOperatingMode mode)
    {
        if (!Enum.IsDefined(mode)) return new(false, "INVALID_PAYLOAD", "invalid_mode");
        if (mode == CellOperatingMode.ManualT2) return new(false, "UNSUPPORTED_MODE", "manual_t2_locked_b24_debt_01");
        if (mode == CellOperatingMode.AutExt) return new(false, "UNSUPPORTED_MODE", "use_configure_aut_ext_cell_b24_debt_01");
        bool autExtOn; lock (_stateLock) autExtOn = _autExtArmed || _lastSnapshot.Wave7 is { Configured: true, AutExtEnabled: true };
        if (mode == CellOperatingMode.Auto && autExtOn)
        {
            var dm = SendCommand("CONFIGURE_AUT_EXT_CELL", new JsonObject { ["aut_ext_enabled"] = false });
            if (!dm.Ok) return dm;
            lock (_stateLock) _autExtArmed = false;
        }
        var res = SendCommand("SET_OPERATION_MODE", new JsonObject { ["mode"] = IpcCodec.ToWireString(mode) });
        if (res.Ok && mode == CellOperatingMode.ManualT1 && autExtOn && SendCommand("CONFIGURE_AUT_EXT_CELL", new JsonObject { ["aut_ext_enabled"] = false }).Ok)
            lock (_stateLock) _autExtArmed = false;
        return res;
    }

    public CobotCommandResult StartHoming(double speedScale = 0.10)
    {
        if (!double.IsFinite(speedScale) || speedScale is <= 0.0 or > 1.0) return new(false, "INVALID_PAYLOAD", "invalid_homing_speed_scale");
        EndJogHold();
        var res = SendCommand("START_HOMING", new JsonObject { ["speed_scale"] = speedScale });
        if (res.Ok) lock (_stateLock) _homingActive = true;
        return res;
    }
    public CobotCommandResult StopHoming()
    {
        var res = SendCommand("STOP_HOMING");
        if (res.Ok) lock (_stateLock) _homingActive = false;
        return res;
    }
    public CobotCommandResult StepCia402DriveState(ushort controlword0x6040, bool dcBusReady = true, bool armSupervision = true)
    {
        if (!dcBusReady || (controlword0x6040 & 0x008F) != 0x000F) EndJogHold();
        return SendCommand("STEP_CIA402_DRIVE_STATE", new JsonObject { ["controlword_0x6040"] = (ulong)controlword0x6040, ["dc_bus_ready"] = dcBusReady, ["arm_supervision"] = armSupervision, ["sim_hw_fault_pin"] = false });
    }
    public CobotCommandResult StartOrResumeJob(bool isPaused, bool allowT1DryRun)
    {
        EndJogHold(); return isPaused ? SendCommand("RESUME_JOB") : SendCommand("START_JOB", new JsonObject { ["allow_t1_dry_run"] = allowT1DryRun });
    }
    public CobotCommandResult SetStepMode(string? stepMode)
    {
        string t = (stepMode ?? "").Trim(), norm = (t.StartsWith('#') ? t[1..] : t).ToUpperInvariant();
        if (norm is not ("GO" or "MSTEP" or "ISTEP")) return new(false, "INVALID_PAYLOAD", "invalid_step_mode");
        if (norm != "GO" && LastSnapshot.Status is { Configured: true } && LastSnapshot.OperatingMode != CellOperatingMode.ManualT1)
            return new(false, "MODE_FORBIDDEN", "step_mode_requires_manual_t1");
        return SendCommand("STEP_MODE_SET", new JsonObject { ["step_mode"] = norm });
    }
    public CobotCommandResult SetWeldDryRun(bool dryRun) => SendCommand("WELD_SET_DRY_RUN", new JsonObject { ["dry_run"] = dryRun });
    public CobotCommandResult SwitchUserRole(HmiUserRole role, string? passcode)
    {
        if (!Enum.IsDefined(role)) return new(false, "INVALID_PAYLOAD", "invalid_role");
        string wire = role switch { HmiUserRole.Expert => "EXPERT", HmiUserRole.SafetyAdmin => "ADMIN", _ => "OPERATOR" };
        return role != HmiUserRole.Operator && string.IsNullOrEmpty(passcode) ? new(false, "INVALID_PAYLOAD", "passcode_required")
            : SendCommand("AUTH_SWITCH_USER_ROLE", new JsonObject { ["role"] = wire, ["passcode"] = role == HmiUserRole.Operator ? "" : passcode! });
    }
    public CobotCommandResult ConfigureAutExtMode(bool enabled)
    {
        if (!enabled) { var d = SendCommand("CONFIGURE_AUT_EXT_CELL", new JsonObject { ["aut_ext_enabled"] = false }); if (d.Ok) lock (_stateLock) _autExtArmed = false; return d; }
        var cfg = SendCommand("CONFIGURE_AUT_EXT_CELL", new JsonObject { ["aut_ext_enabled"] = true });
        if (!cfg.Ok) return cfg;
        lock (_stateLock) _autExtArmed = true;
        if (LastSnapshot.OperatingMode == CellOperatingMode.Auto) return cfg;
        var mr = SendCommand("SET_OPERATION_MODE", new JsonObject { ["mode"] = IpcCodec.ToWireString(CellOperatingMode.Auto) });
        if (mr.Ok) return mr;
        var rb = SendCommand("CONFIGURE_AUT_EXT_CELL", new JsonObject { ["aut_ext_enabled"] = false });
        if (rb.Ok) lock (_stateLock) _autExtArmed = false;
        return rb.Ok ? mr : new(false, mr.ErrorCode, $"{mr.Detail}; aut_ext_rollback_failed:{rb.ErrorCode}", mr.Envelope);
    }

    public ExternalAxesStateDto? GetExternalAxesState() => SendCommand("GET_EXTERNAL_AXES") is { Ok: true } r ? IpcCodec.TryReadExternalAxesState(r.Envelope?.Payload) : null;
    public MultiSeamCadZoneStateDto? GetMultiSeamCadZoneState() => SendCommand("GET_MULTISEAM_CAD_ZONE_STATE") is { Ok: true } r ? IpcCodec.TryReadMultiSeamCadZoneState(r.Envelope?.Payload) : null;
    public CobotCommandResult BeginPositionerAngleMove(double e1Deg, double e2Deg, double speedScale) =>
        !PositionerSupervisionFormatter.IsValidPositionerAngleArgs(e1Deg, e2Deg, speedScale) || speedScale > JogDeadmanCoordinator.MaxManualT1Scale ? new(false, "INVALID_PAYLOAD", "invalid_positioner_angle_args")
            : BeginPositionerHoldIo("SET_POSITIONER_ANGLE", new() { ["e1_rad"] = HmiUnits.DegToRad(e1Deg), ["e2_rad"] = HmiUnits.DegToRad(e2Deg), ["speed_scale"] = speedScale });
    public CobotCommandResult BeginRtcpCoordinatedJog(double dE1Deg, double dE2Deg, double durS = 0.45, double scale = 0.10) =>
        scale > JogDeadmanCoordinator.MaxManualT1Scale || !CadMultiSeamZoneSupervisionFormatter.IsValidCoordinatedJogArgs("LOCKED_TCP_POSITIONER", dE1Deg, dE2Deg, durS, scale, null, null)
            ? new(false, "INVALID_PAYLOAD", "invalid_coordinated_jog_args") : BeginPositionerHoldIo("JOG_RTCP_COORDINATED", new() {
                ["mode"] = "LOCKED_TCP_POSITIONER", ["delta_e1_rad"] = HmiUnits.DegToRad(dE1Deg), ["delta_e2_rad"] = HmiUnits.DegToRad(dE2Deg), ["duration_s"] = durS, ["speed_scale"] = scale });
    private bool IsNonT1Cfg() => LastSnapshot.Status is { Configured: true } && LastSnapshot.OperatingMode != CellOperatingMode.ManualT1;
    public CobotCommandResult RecordWaypoint(string kind, double speedScale = 0.25) =>
        kind is not ("JOINT" or "CARTESIAN") || !double.IsFinite(speedScale) || speedScale is <= 0.0 or > 1.0 ? new(false, "INVALID_PAYLOAD", "invalid_waypoint_args")
            : IsNonT1Cfg() ? new(false, "MODE_FORBIDDEN", "waypoint_requires_manual_t1") : SendCommand("RECORD_WAYPOINT", new() { ["kind"] = kind, ["speed_scale"] = speedScale });
    public CobotCommandResult SaveTeachPath(string jobId, bool clearAfterSave = false) => !CobotAxisProjection.IsSafeId(jobId) ? new(false, "INVALID_PAYLOAD", "invalid_job_id")
        : IsNonT1Cfg() ? new(false, "MODE_FORBIDDEN", "teach_requires_manual_t1") : SendCommand("SAVE_TEACH_PATH", new() { ["job_id"] = jobId, ["clear_after_save"] = clearAfterSave });
    private CobotCommandResult BeginPositionerHoldIo(string type, JsonObject payload) { PendingBanner? fb = null; bool nr = false, nc = false; CobotCommandResult res; lock (_ioLock) {
            if (!CheckIoReadyLocked(true, out fb, out nr)) { res = new(false, "DISCONNECTED", "not_connected"); goto done; }
            if (_bannerGuard.LastEvaluation.MotionLocked) return new(false, "SAFETY_MOTION_LOCKED", _bannerGuard.LastEvaluation.Reason);
            if (!_mastership.Snapshot.CanDispatchMutators) return new(false, ControlAuthorityConstants.ErrorControlAuthorityDenied, "mastership_required");
            if (!TryDrainPendingJogStopIoLocked(out fb)) { nr = fb is not null; res = new(false, fb is not null ? "DISCONNECTED" : "SAFETY_MOTION_LOCKED", "pending_jog_stop_drain_failed"); goto done; }
            long gen; lock (_stateLock) { if (Volatile.Read(ref _disposed) != 0) return new(false, "DISCONNECTED", "disposed");
                if (_lastSnapshot.OperatingMode != CellOperatingMode.ManualT1) return new(false, "MODE_FORBIDDEN", "positioner_jog_requires_t1");
                if (!_windowHasFocus || !_touchDeadmanHeld) return new(false, "ENABLE_OR_FOCUS_REQUIRED", "touch_deadman_and_focus_required");
                if (_mirroredJogActive || _bstepActive || _posHoldActive) return new(false, "BUSY", "jog_already_active"); _posHoldActive = true; gen = Interlocked.Increment(ref _bstepGen); }
            res = SendRawSafeLocked(type, payload, Math.Min(_requestTimeoutMs, _pollBudgetMs), out fb, out nr, out nc);
            if (!res.Ok) { lock (_stateLock) _posHoldActive = false; if (fb is null) _lastJogError = string.IsNullOrEmpty(res.Detail) ? res.ErrorCode : $"{res.ErrorCode}: {res.Detail}"; }
            else { bool ok; lock (_stateLock) { ok = Volatile.Read(ref _disposed) == 0 && _windowHasFocus && _touchDeadmanHeld && _posHoldActive && Interlocked.Read(ref _bstepGen) == gen; if (!ok) _posHoldActive = false; }
                if (!ok) { SendJogStopDirectIoLocked(force: true, out fb); nr = fb is not null; res = new(false, fb is not null ? "DISCONNECTED" : "ENABLE_OR_FOCUS_REQUIRED", "released_in_flight"); } else _lastJogError = ""; } }
        done: if (nc && !nr) CutAndSyncDeadmanLocked(releaseDeadman: true); FinalizeIoDisconnect(fb, nr); return res; }

    public static bool IsArcOff(in TelemetrySnapshotV11 snap) =>
        snap.Freshness == ConnectionFreshnessState.ConnectedFresh &&
        (snap.WeldState is { Configured: true } || snap.BurstWeldState is { Configured: true }) &&
        !(snap.WeldState?.ArcOn ?? false) && !(snap.WeldState?.ArcCmd ?? false) &&
        !(snap.BurstWeldState?.ArcOn ?? false) && !(snap.BurstWeldState?.ArcCmd ?? false) &&
        !(snap.BurstStatus?.ArcEnableCmd ?? false) &&
        !(snap.Wave8?.SkillArcEnabled ?? false);

    private IpcEnvelopeDto? SendJogWireCommand(string type, JsonObject? payload)
    {
        bool isStop = type == "JOG_STOP", isKeepalive = type == "JOG_KEEPALIVE";
        if (isStop) _mirroredJogActive = false;
        long stopEpoch = Interlocked.Read(ref _sessionEpoch);
        int tryMs = (isStop || isKeepalive) ? 5 : 10;
        if (!Monitor.TryEnter(_ioLock, tryMs))
        {
            if (isStop) EnqueueGuaranteedJogStop(Interlocked.Increment(ref _stopRequestSeq), stopEpoch);
            return null;
        }
        try
        {
            if (_clientDisposed || Volatile.Read(ref _disposed) != 0) return null;
            if (!_client.IsConnected)
            {
                if (ShouldDisconnectOutOfBandLocked())
                    Interlocked.Exchange(ref _pendingWireDisconnectBanner, ForceDisconnectIoLocked(wasJogging: true));
                return null;
            }
            if (isStop)
            {
                _ = DispatchJogStopOnWireIoLocked(out var stopFailBanner, out var stopEnv);
                if (stopFailBanner is not null) Interlocked.Exchange(ref _pendingWireDisconnectBanner, stopFailBanner);
                return stopEnv;
            }
            var wireSw = Stopwatch.StartNew();
            if (type is "JOG_JOINT" or "JOG_CARTESIAN")
            {
                if (GetBstepActiveLocked()) return null;
                if (!_mastership.Snapshot.CanDispatchMutators) { _lastJogError = ControlAuthorityConstants.ErrorControlAuthorityDenied; return null; }
            }
            if (type is "JOG_JOINT" or "JOG_CARTESIAN" && HasPendingJogStop())
            {
                bool drained = DispatchJogStopOnWireIoLocked(out var drainFailBanner, out _);
                if (drainFailBanner is not null) { Interlocked.Exchange(ref _pendingWireDisconnectBanner, drainFailBanner); return null; }
                if (!drained) return null;
            }
            int rpcTimeoutMs = isKeepalive ? StopTimeoutMs : Math.Max(5, JogWireTimeoutMs - (int)wireSw.ElapsedMilliseconds);
            var env = _client.SendRaw(type, payload, rpcTimeoutMs);
            if (!env.IsOk && (string.Equals(env.ErrorCode, ControlAuthorityConstants.ErrorControlAuthorityDenied, StringComparison.Ordinal) || _mastership.NeedsLocalLeaseReconciliation()))
            {
                _mirroredJogActive = false;
                var u = _mastership.RefreshStateIo(StopTimeoutMs);
                if (u.LostMastership || !u.Snapshot.CanDispatchMutators) { CutMotionIoLocked(); Interlocked.Exchange(ref _pendingAuthDeadmanRelease, 1); }
                if (!_client.IsConnected) { Interlocked.Exchange(ref _pendingWireDisconnectBanner, ForceDisconnectIoLocked(wasJogging: true)); return null; }
            }
            if (type is "JOG_JOINT" or "JOG_CARTESIAN")
            {
                if (env.IsOk) { _mirroredJogActive = true; Volatile.Write(ref _jogStopIdleAcked, 0); _lastJogError = ""; }
                else _lastJogError = string.IsNullOrEmpty(env.ErrorDetail) ? env.ErrorCode : $"{env.ErrorCode}: {env.ErrorDetail}";
            }
            return env;
        }
        catch (Exception ex) when (ex is not ArgumentException)
        {
            Interlocked.Exchange(ref _pendingWireDisconnectBanner, ForceDisconnectIoLocked(wasJogging: true));
            return null;
        }
        finally { Monitor.Exit(_ioLock); }
    }

    private void EnqueueGuaranteedJogStop(long targetSeq, long epoch)
    {
        _ = Task.Run(() =>
        {
            PendingBanner? failBanner = null;
            lock (_ioLock)
            {
                if (_clientDisposed || !_client.IsConnected || Interlocked.Read(ref _sessionEpoch) != epoch) return;
                if (Interlocked.Read(ref _stopCompletedSeq) >= targetSeq) return;
                _ = DispatchJogStopOnWireIoLocked(out failBanner, out _);
            }
            if (failBanner is not null)
            {
                ResetDeadmanLocked();
                RaiseEventsForEpoch(failBanner.Epoch, failBanner.BannerSeq, failBanner.Eval, null);
                FlushAuthorityChanged();
            }
        });
    }

    private CobotCommandResult SendRawSafeLocked(string type, JsonObject? payload, int timeoutMs, out PendingBanner? failBanner, out bool needDeadmanReset, out bool needCut)
    {
        failBanner = null; needDeadmanReset = false; needCut = false;
        try
        {
            var env = _client.SendRaw(type, payload, timeoutMs);
            if (!env.IsOk && (string.Equals(env.ErrorCode, ControlAuthorityConstants.ErrorControlAuthorityDenied, StringComparison.Ordinal) || _mastership.NeedsLocalLeaseReconciliation()))
            {
                var u = _mastership.RefreshStateIo(_pollBudgetMs);
                if (u.LostMastership || !u.Snapshot.CanDispatchMutators) { CutMotionIoLocked(); needCut = true; }
                if (!_client.IsConnected) { failBanner = ForceDisconnectIoLocked(wasJogging: _mirroredJogActive || GetBstepActiveLocked()); needDeadmanReset = true; return new(false, "DISCONNECTED", "transport_disconnected"); }
            }
            return env.IsOk ? new(true, "", "", env) : new(false, env.ErrorCode, env.ErrorDetail, env);
        }
        catch (Exception ex) when (ex is not ArgumentException)
        {
            failBanner = ForceDisconnectIoLocked(wasJogging: _mirroredJogActive || GetBstepActiveLocked());
            needDeadmanReset = true;
            return new(false, "DISCONNECTED", ex.Message);
        }
    }

    private (TelemetrySnapshotV11 Snap, SafetyBannerEvaluation Eval, long BannerSeq, long TeleSeq, bool NeedDeadmanCut, bool AuthLostCut, bool Disconnected) PollAndEvaluateIoLocked(bool initialBurstEvt = false, bool initialAuthEvt = false, Stopwatch? tickSw = null)
    {
        var sw = tickSw ?? Stopwatch.StartNew();
        TelemetrySnapshotV11 snap;
        bool valid, sawSafetyEvt, sawAuthEvt, protocolViolation;
        long pollEnd;
        try { (snap, valid, pollEnd, sawSafetyEvt, sawAuthEvt, protocolViolation) = PollTelemetryWithWave78IoLocked(initialBurstEvt, initialAuthEvt, sw); }
        catch (Exception ex) when (ex is not ArgumentException)
        {
            var disc = ForceDisconnectIoLocked(wasJogging: _mirroredJogActive || GetBstepActiveLocked());
            return (MakePollFailSnapshot(ConnectionFreshnessState.Disconnected), disc.Eval, disc.BannerSeq, Interlocked.Read(ref _telemetrySeq), true, false, true);
        }
        Volatile.Write(ref _jogStopIdleAcked, 0);
        if (protocolViolation)
        {
            var disc = HandleProtocolViolationIoLocked();
            return (MakePollFailSnapshot(ConnectionFreshnessState.Disconnected), disc.Eval, disc.BannerSeq, Interlocked.Read(ref _telemetrySeq), true, false, true);
        }
        bool authLostCut = false;
        if (sawAuthEvt && _client.IsConnected)
        {
            int remAuth = (int)(_pollBudgetMs - sw.ElapsedMilliseconds), authBudget = valid ? Math.Max(StopTimeoutMs, remAuth) : Math.Min(StopTimeoutMs, remAuth);
            if (authBudget >= 10)
            {
                try { var u = _mastership.RefreshStateIo(authBudget); if (u.LostMastership) { CutMotionIoLocked(); authLostCut = true; } }
                catch (Exception ex) when (ex is not ArgumentException) { var disc = ForceDisconnectIoLocked(_mirroredJogActive || GetBstepActiveLocked()); return (MakePollFailSnapshot(ConnectionFreshnessState.Disconnected), disc.Eval, disc.BannerSeq, Interlocked.Read(ref _telemetrySeq), true, true, true); }
                if (!_client.IsConnected) { var disc = ForceDisconnectIoLocked(_mirroredJogActive || GetBstepActiveLocked()); return (MakePollFailSnapshot(ConnectionFreshnessState.Disconnected), disc.Eval, disc.BannerSeq, Interlocked.Read(ref _telemetrySeq), true, true, true); }
            }
        }
        SafetyBannerEvaluation eval;
        long bannerSeq, teleSeq;
        bool wasHoming;
        lock (_stateLock)
        {
            wasHoming = _homingActive;
            if (valid)
            {
                _freshness.RecordValidMessage(pollEnd);
                snap = snap with { Freshness = _freshness.Evaluate(pollEnd) };
                if (CobotBackendAndCapabilities.TryExtractStatusBackendIdentity(snap.Status, out var stId) && stId is not null)
                    _lastBackendIdentity = stId;
            }
            else if (snap.Freshness == ConnectionFreshnessState.Disconnected) { _transportConnected = false; _freshness.MarkDisconnected(); }
            else _freshness.MarkConnected(_nowMs());
            _lastSnapshot = snap;
            if (valid) { _homingActive = string.Equals(snap.Status?.RunnerState, "HOMING", StringComparison.OrdinalIgnoreCase); _autExtArmed = snap.Wave7 is { Configured: true, AutExtEnabled: true }; }
            teleSeq = Interlocked.Increment(ref _telemetrySeq);
            var freshness = _transportConnected ? _freshness.Evaluate(valid ? pollEnd : _nowMs()) : ConnectionFreshnessState.Disconnected;
            eval = _bannerGuard.Evaluate(freshness, in _lastSnapshot, _mirroredJogActive || _bstepActive || _posHoldActive, _windowHasFocus, _touchDeadmanHeld);
            bannerSeq = Interlocked.Increment(ref _bannerSeq);
        }
        bool needWireStop = eval.MustSendJogStop || (sawSafetyEvt && (_mirroredJogActive || GetBstepActiveLocked()));
        bool needCut = needWireStop || sawSafetyEvt || authLostCut;
        bool disconnected = false;
        if (wasHoming && eval.State is SafetyBannerState.StaleTelemetry or SafetyBannerState.UnknownDisconnected && _client.IsConnected)
            SendStopHomingBestEffortIoLocked();
        if (needWireStop)
        {
            SendJogStopDirectIoLocked(force: true, out var stopFailBanner);
            if (stopFailBanner is not null)
            {
                eval = stopFailBanner.Eval; bannerSeq = stopFailBanner.BannerSeq;
                snap = MakePollFailSnapshot(ConnectionFreshnessState.Disconnected); disconnected = true;
            }
        }
        if (!disconnected && eval.State == SafetyBannerState.UnknownDisconnected)
        {
            var disc = ForceDisconnectIoLocked(wasJogging: needWireStop);
            eval = disc.Eval; bannerSeq = disc.BannerSeq;
            snap = MakePollFailSnapshot(ConnectionFreshnessState.Disconnected); disconnected = true;
        }
        return (snap, eval, bannerSeq, teleSeq, needCut, authLostCut, disconnected);
    }

    // Single-pass 6-RPC telemetry poll under ONE shared deadline (<= _pollBudgetMs <= 155 ms at 250 ms stale timeout).
    // Never updates _freshness until PollAndEvaluateIoLocked acquires _stateLock after all 6 RPCs + schema + guard + elapsed <= _staleTimeoutMs pass.
    private (TelemetrySnapshotV11 Snap, bool Valid, long PollEndMs, bool SawSafetyEvt, bool SawAuthEvt, bool ProtocolViolation) PollTelemetryWithWave78IoLocked(bool initialBurstEvt, bool initialAuthEvt, Stopwatch sw)
    {
        bool sawBurstEvt = initialBurstEvt, sawSafetyEvt = false, sawAuthEvt = initialAuthEvt;
        (TelemetrySnapshotV11, bool, long, bool, bool, bool) Fail(bool checkConn = true, bool protoViolation = false) =>
            (MakePollFailSnapshot(protoViolation || (checkConn && !_client.IsConnected) ? ConnectionFreshnessState.Disconnected : ConnectionFreshnessState.StaleTelemetry), false, 0, sawSafetyEvt, sawAuthEvt, protoViolation);
        if (!_client.IsConnected) return Fail();
        long pollStart = _nowMs();
        for (int i = 0; i < 64 && _client.TryPollPubEvent(out var ev, 0); i++)
        {
            if (IpcCodec.IsBurstEventEnvelope(ev)) sawBurstEvt = true;
            if (ev is { Type: "SAFETY_EVENT" }) sawSafetyEvt = true;
            if (ControlAuthorityCodec.IsControlAuthorityEventEnvelope(ev)) sawAuthEvt = true;
        }
        if (!_client.IsConnected) return Fail();

        var stEnv = _client.SendRaw("GET_STATUS", null, _pollBudgetMs);
        if (stEnv is not { Type: "STATUS", IsOk: true }) return Fail();
        if (IpcCodec.TryReadStatus(stEnv.Payload) is not { } st ||
            !IpcCodec.TryParseOperatingMode(st.OperationMode, out var opMode) ||
            !CobotBackendAndCapabilities.TryExtractStatusBackendIdentity(st, out var stBackendId))
            return Fail(protoViolation: true);
        string negSchema; ControllerCapabilitiesDto? caps;
        lock (_stateLock) { negSchema = _negotiatedSchema; caps = _capabilities; }
        if (IpcCodec.TryParseSchemaV1Minor(negSchema, out int negMinor) && negMinor >= 2 && stBackendId is null)
            return Fail(protoViolation: true);
        if (stBackendId is not null && !CobotBackendAndCapabilities.IsBackendIdentityConsistentWithCapabilities(stBackendId, caps))
            return Fail(protoViolation: true);
        var burstExt = IpcCodec.TryReadBurstStatusExtension(stEnv.Payload);
        if ((stEnv.Payload.ContainsKey("active_span") || stEnv.Payload.ContainsKey("orchestrator_state") || stEnv.Payload.ContainsKey("bstep_arrow_state")) && burstExt is null)
            return Fail(false);

        IoStateSnapshotDto? io = null; JointPositionsDto? jp = null;
        WeldStateSnapshotDto? ws = null; BurstWeldStateDto? bws = null;
        Wave7CellSplineStateDto? w7 = null; Wave8CellOpsStateDto? w8 = null;
        if (st.Configured)
        {
            int t = ComputeRemainingPollRpcTimeoutMs(sw);
            if (t <= 0) return Fail(false);
            var ioEnv = _client.SendRaw("GET_IO_STATE", null, t);
            if (ioEnv is not { Type: "IO_STATE", IsOk: true } || (io = IpcCodec.TryReadIoState(ioEnv.Payload)) is null) return Fail();

            if ((t = ComputeRemainingPollRpcTimeoutMs(sw)) <= 0) return Fail(false);
            var jpEnv = _client.SendRaw("GET_JOINT_POSITIONS", null, t);
            if (jpEnv is not { Type: "JOINT_POSITIONS", IsOk: true } || (jp = IpcCodec.TryReadJointPositions(jpEnv.Payload)) is null) return Fail();

            if ((t = ComputeRemainingPollRpcTimeoutMs(sw)) <= 0) return Fail(false);
            var wsEnv = _client.SendRaw("GET_WELD_STATE", null, t);
            if (wsEnv is { Type: "WELD_STATE", IsOk: true })
            {
                if ((bws = IpcCodec.TryReadBurstWeldState(wsEnv.Payload)) is null && (ws = IpcCodec.TryReadWeldState(wsEnv.Payload)) is null) return Fail(false);
            }
            else if (wsEnv is not { Type: "ERROR", ErrorCode: "UNSUPPORTED_COMMAND" }) return Fail();

            if ((t = ComputeRemainingPollRpcTimeoutMs(sw)) <= 0) return Fail(false);
            var w7Env = _client.SendRaw("GET_WAVE7_CELL_SPLINE_STATE", null, t);
            if (w7Env is { Type: "WAVE7_CELL_SPLINE_STATE", IsOk: true }) { if ((w7 = IpcCodec.TryReadWave7CellSplineState(w7Env.Payload)) is null) return Fail(false); }
            else if (w7Env is not { Type: "ERROR", ErrorCode: "UNSUPPORTED_COMMAND" }) return Fail();

            if ((t = ComputeRemainingPollRpcTimeoutMs(sw)) <= 0) return Fail(false);
            var w8Env = _client.SendRaw("GET_WAVE8_CELL_OPS_STATE", null, t);
            if (w8Env is { Type: "WAVE8_CELL_OPS_STATE", IsOk: true }) { if ((w8 = IpcCodec.TryReadWave8CellOpsState(w8Env.Payload)) is null) return Fail(false); }
            else if (w8Env is not { Type: "ERROR", ErrorCode: "UNSUPPORTED_COMMAND" }) return Fail();
        }
        if (!_client.IsConnected) return Fail();
        long pollEnd = _nowMs();
        if (sw.ElapsedMilliseconds > _staleTimeoutMs || pollEnd < pollStart || pollEnd - pollStart > _staleTimeoutMs) return Fail(false);
        if (!_client.Guard.TryAccept(stEnv.TsMs, io?.LastFeedbackSeq, stEnv.Payload, out ulong epoch, out ulong seq, out _)) return Fail(false);
        return (new TelemetrySnapshotV11(stEnv.SchemaVersion, epoch, seq, stEnv.TsMs, ConnectionFreshnessState.ConnectedFresh,
            opMode, st, burstExt, io, jp, ws, bws, w7, w8, sawBurstEvt), true, pollEnd, sawSafetyEvt, sawAuthEvt, false);
    }

    private int ComputeRemainingPollRpcTimeoutMs(Stopwatch sw)
    {
        long rem = _pollBudgetMs - sw.ElapsedMilliseconds;
        int minUseful = Math.Min(55, Math.Max(15, _pollBudgetMs / 3));
        return rem < minUseful ? 0 : (int)rem;
    }

    private TelemetrySnapshotV11 MakePollFailSnapshot(ConnectionFreshnessState state) =>
        new(_client.NegotiatedSchemaVersion, _client.Guard.CurrentSessionEpoch, _client.Guard.CurrentMonotonicSeq,
            _nowMs(), state, CellOperatingMode.ManualT1, null, null, null, null, null, null, null, null, false);

    private JogSafetyGateState BuildGateState()
    {
        TelemetrySnapshotV11 s; bool f; ConnectionFreshnessState freshness;
        lock (_stateLock)
        {
            s = _lastSnapshot;
            f = _windowHasFocus;
            freshness = GetLocalFreshnessLocked();
        }
        bool ok = Volatile.Read(ref _disposed) == 0 && f && _mastership.Snapshot.CanDispatchMutators && s.Status is { Configured: true } && s.IoState is { Configured: true };
        string runner = (Volatile.Read(ref _jogStopIdleAcked) != 0 && s.Status?.RunnerState == "JOGGING")
            ? "IDLE" : (s.Status?.RunnerState ?? "");
        return new JogSafetyGateState(ok, s.Status?.OperationMode ?? "", runner,
            freshness, s.IoState is { Configured: true }, s.IoState?.EstopActive ?? true,
            (s.IoState?.DriveFaultActive ?? true) || (s.IoState?.DriveFaultLatched ?? false));
    }

    private SafetyBannerEvaluation EvaluateBannerFromState(bool fromPump = false)
    {
        if (Volatile.Read(ref _disposed) != 0) return _bannerGuard.LastEvaluation;
        SafetyBannerEvaluation eval;
        long evalEpoch, bannerSeq;
        lock (_stateLock)
        {
            if (Volatile.Read(ref _disposed) != 0) return _bannerGuard.LastEvaluation;
            evalEpoch = Interlocked.Read(ref _sessionEpoch);
            eval = _bannerGuard.Evaluate(GetLocalFreshnessLocked(), in _lastSnapshot, _mirroredJogActive || _bstepActive || _posHoldActive, _windowHasFocus, _touchDeadmanHeld);
            bannerSeq = Interlocked.Increment(ref _bannerSeq);
        }
        if (eval.MustSendJogStop)
        {
            CutAndSyncDeadmanLocked(fromPump);
            bool needBstepStop; long bstepTargetSeq, bstepEpoch;
            lock (_stateLock) needBstepStop = TryClaimBstepStopLocked(out bstepTargetSeq, out bstepEpoch);
            if (needBstepStop && DispatchClaimedBstepStopNonBlocking(bstepTargetSeq, bstepEpoch) is { } discPending)
            { eval = discPending.Eval; evalEpoch = discPending.Epoch; bannerSeq = discPending.BannerSeq; }
            else
            {
                bool disconnectedNow;
                lock (_stateLock) disconnectedNow = !_transportConnected;
                if (disconnectedNow && Interlocked.Read(ref _sessionEpoch) != evalEpoch)
                    return _bannerGuard.LastEvaluation;
            }
        }
        RaiseEventsForEpoch(evalEpoch, bannerSeq, eval, null, fromPump: fromPump);
        FlushAuthorityChanged(fromPump: fromPump);
        return eval;
    }

    private void RaiseEventsForEpoch(long emitEpoch, long bannerSeq, SafetyBannerEvaluation? banner, TelemetrySnapshotV11? snap, long teleSeq = 0, bool fromPump = false, bool emitCapabilities = false, long capSeq = 0)
    {
        if (banner is null && snap is null && !emitCapabilities) return;
        bool lockTaken = false;
        try
        {
            if (fromPump)
            {
                while (!lockTaken)
                {
                    if (Volatile.Read(ref _disposed) != 0 || Interlocked.Read(ref _sessionEpoch) != emitEpoch || Volatile.Read(ref _pumpWaiters) != 0)
                        return;
                    Monitor.TryEnter(_eventLock, 5, ref lockTaken);
                }
            }
            else Monitor.Enter(_eventLock, ref lockTaken);

            if (Volatile.Read(ref _disposed) != 0 || Interlocked.Read(ref _sessionEpoch) != emitEpoch) return;
            bool emittedDisconnect = false;
            if (banner is not null && bannerSeq > _lastEmittedBannerSeq && bannerSeq >= Interlocked.Read(ref _bannerSeq))
            {
                _lastEmittedBannerSeq = bannerSeq;
                emittedDisconnect = banner.State == SafetyBannerState.UnknownDisconnected;
                SafetyBannerChanged?.Invoke(this, banner);
            }
            if (snap is { Freshness: ConnectionFreshnessState.ConnectedFresh } s &&
                teleSeq > _lastEmittedTelemetrySeq &&
                teleSeq >= Interlocked.Read(ref _telemetrySeq) &&
                Volatile.Read(ref _disposed) == 0 &&
                Interlocked.Read(ref _sessionEpoch) == emitEpoch)
            {
                bool freshNow;
                lock (_stateLock)
                    freshNow = _transportConnected &&
                               _bannerGuard.LastEvaluation.State != SafetyBannerState.UnknownDisconnected &&
                               GetLocalFreshnessLocked() == ConnectionFreshnessState.ConnectedFresh;
                if (freshNow)
                {
                    _lastEmittedTelemetrySeq = teleSeq;
                    TelemetryUpdated?.Invoke(this, s);
                }
            }
            if ((emitCapabilities || emittedDisconnect) && Volatile.Read(ref _disposed) == 0 && Interlocked.Read(ref _sessionEpoch) == emitEpoch)
            {
                if (emittedDisconnect) { _lastEmittedCapSeq = Math.Max(_lastEmittedCapSeq, Interlocked.Read(ref _capSeq)); CapabilitiesUpdated?.Invoke(this, null); }
                else if (capSeq > _lastEmittedCapSeq && capSeq >= Interlocked.Read(ref _capSeq))
                {
                    ControllerCapabilitiesDto? currentCaps; bool connNow;
                    lock (_stateLock) { connNow = _transportConnected && _bannerGuard.LastEvaluation.State != SafetyBannerState.UnknownDisconnected; currentCaps = connNow ? _capabilities : null; }
                    if (connNow && Interlocked.Read(ref _sessionEpoch) == emitEpoch) { _lastEmittedCapSeq = capSeq; CapabilitiesUpdated?.Invoke(this, currentCaps); }
                }
            }
        }
        finally { if (lockTaken) Monitor.Exit(_eventLock); }
    }

    private void StartPump(long sessionEpoch)
    {
        var cts = new CancellationTokenSource();
        var token = cts.Token;
        var task = Task.Factory.StartNew(() => SubPumpLoop(token, sessionEpoch), CancellationToken.None, TaskCreationOptions.LongRunning, TaskScheduler.Default);
        CancellationTokenSource? oldCts; Task? oldTask;
        lock (_stateLock) { oldCts = _pumpCts; oldTask = _pumpTask; _pumpCts = cts; _pumpTask = task; }
        if (oldCts is not null)
        {
            try { oldCts.Cancel(); } catch { }
            if (oldTask is null || oldTask.IsCompleted) { try { oldCts.Dispose(); } catch { } }
            else _ = oldTask.ContinueWith(_ => { try { oldCts.Dispose(); } catch { } }, TaskScheduler.Default);
        }
    }

    private void StopPump()
    {
        CancellationTokenSource? cts; Task? task;
        lock (_stateLock) { cts = _pumpCts; _pumpCts = null; task = _pumpTask; _pumpTask = null; }
        try { cts?.Cancel(); } catch { }
        bool finished = true;
        if (task is not null && Task.CurrentId != task.Id)
        {
            Interlocked.Increment(ref _pumpWaiters);
            try { finished = task.Wait(500); }
            catch { finished = true; }
            finally { Interlocked.Decrement(ref _pumpWaiters); }
        }
        if (cts is not null)
        {
            if (finished) { try { cts.Dispose(); } catch { } }
            else _ = task?.ContinueWith(_ => { try { cts.Dispose(); } catch { } }, TaskScheduler.Default);
        }
    }

    private void SubPumpLoop(CancellationToken ct, long sessionEpoch)
    {
        int nextWaitMs = _pumpIntervalMs;
        while (!ct.IsCancellationRequested && Volatile.Read(ref _disposed) == 0 && Interlocked.Read(ref _sessionEpoch) == sessionEpoch)
        {
            if (ct.WaitHandle.WaitOne(nextWaitMs)) break;
            if (ct.IsCancellationRequested || Volatile.Read(ref _disposed) != 0 || Interlocked.Read(ref _sessionEpoch) != sessionEpoch) break;
            TelemetrySnapshotV11? polledSnap = null;
            SafetyBannerEvaluation? polledEval = null;
            long polledBannerSeq = 0, polledTeleSeq = 0, postIoEpoch = sessionEpoch;
            bool needCut = false, authCut = false, disconnectedInPoll = false;
            if (Monitor.TryEnter(_ioLock, 0))
            {
                try
                {
                    if (!_clientDisposed && Volatile.Read(ref _disposed) == 0 && Interlocked.Read(ref _sessionEpoch) == sessionEpoch)
                    {
                        bool initialBurstEvt = false, initialAuthEvt = false;
                        for (int i = 0; i < 16 && _client.TryPollPubEvent(out var ev, 0); i++)
                        {
                            if (IpcCodec.IsBurstEventEnvelope(ev)) initialBurstEvt = true;
                            if (ev is { Type: "SAFETY_EVENT" }) needCut = true;
                            if (ControlAuthorityCodec.IsControlAuthorityEventEnvelope(ev)) initialAuthEvt = true;
                        }
                        if (needCut && (_mirroredJogActive || GetBstepActiveLocked()))
                        {
                            SendJogStopDirectIoLocked(force: true, out var pubStopFailBanner);
                            if (pubStopFailBanner is not null)
                            {
                                polledEval = pubStopFailBanner.Eval; polledBannerSeq = pubStopFailBanner.BannerSeq;
                                postIoEpoch = pubStopFailBanner.Epoch; disconnectedInPoll = true;
                            }
                        }
                        if (!disconnectedInPoll)
                        {
                            if (_client.IsConnected)
                            {
                                if (!TryDrainPendingJogStopIoLocked(out var drainFail) && drainFail is not null)
                                {
                                    polledEval = drainFail.Eval; polledBannerSeq = drainFail.BannerSeq; postIoEpoch = drainFail.Epoch;
                                    disconnectedInPoll = true;
                                }
                                else
                                {
                                    var tickSw = Stopwatch.StartNew();
                                    var r = PollAndEvaluateIoLocked(initialBurstEvt, initialAuthEvt, tickSw);
                                    polledSnap = r.Snap; polledEval = r.Eval; polledBannerSeq = r.BannerSeq; polledTeleSeq = r.TeleSeq;
                                    needCut |= r.NeedDeadmanCut; authCut |= r.AuthLostCut; disconnectedInPoll = r.Disconnected;
                                    postIoEpoch = Interlocked.Read(ref _sessionEpoch);
                                    int renBudget = (int)(_pollBudgetMs - tickSw.ElapsedMilliseconds);
                                    if (!disconnectedInPoll && _client.IsConnected && !initialAuthEvt && renBudget >= 30 && _mastership.IsBackgroundRenewalDue())
                                    {
                                        if (_mastership.TryBackgroundRenewIo(renBudget).LostMastership) { CutMotionIoLocked(); needCut = authCut = true; }
                                        if (!_client.IsConnected) { var disc = ForceDisconnectIoLocked(_mirroredJogActive || GetBstepActiveLocked()); polledEval = disc.Eval; polledBannerSeq = disc.BannerSeq; postIoEpoch = disc.Epoch; disconnectedInPoll = true; }
                                    }
                                }
                            }
                            else
                            {
                                var disc = ForceDisconnectIoLocked(wasJogging: _mirroredJogActive || GetBstepActiveLocked());
                                polledEval = disc.Eval; polledBannerSeq = disc.BannerSeq; postIoEpoch = disc.Epoch;
                                disconnectedInPoll = true;
                            }
                        }
                    }
                }
                catch (Exception ex) when (ex is not ArgumentException)
                {
                    var disc = ForceDisconnectIoLocked(wasJogging: _mirroredJogActive || GetBstepActiveLocked());
                    polledEval = disc.Eval; polledBannerSeq = disc.BannerSeq; postIoEpoch = disc.Epoch;
                    disconnectedInPoll = true;
                }
                finally { Monitor.Exit(_ioLock); }
            }
            if (Volatile.Read(ref _disposed) != 0) break;
            if (disconnectedInPoll)
            {
                ResetDeadmanLocked();
                RaiseEventsForEpoch(postIoEpoch, polledBannerSeq, polledEval, null, fromPump: true);
                FlushAuthorityChanged(fromPump: true);
                break;
            }
            if (Interlocked.Read(ref _sessionEpoch) != sessionEpoch) break;
            if (needCut) CutAndSyncDeadmanLocked(fromPump: true, releaseDeadman: authCut);
            if (polledEval is not null) UpdateDeadmanGateLocked(fromPump: true);
            TickKeepaliveLocked(fromPump: true);
            if (Volatile.Read(ref _disposed) != 0 || Interlocked.Read(ref _sessionEpoch) != sessionEpoch) break;
            if (polledEval is not null)
                RaiseEventsForEpoch(sessionEpoch, polledBannerSeq, polledEval,
                    polledSnap is { Freshness: ConnectionFreshnessState.ConnectedFresh } fs ? fs : null, polledTeleSeq, fromPump: true);
            FlushAuthorityChanged(fromPump: true);
            if (Volatile.Read(ref _disposed) != 0 || Interlocked.Read(ref _sessionEpoch) != sessionEpoch) break;
            bool transportConnected; ConnectionFreshnessState freshness;
            lock (_stateLock) { transportConnected = _transportConnected; freshness = GetLocalFreshnessLocked(); }
            if (!transportConnected || freshness == ConnectionFreshnessState.Disconnected)
            {
                ForceDisconnectForEpoch(sessionEpoch, IsJogOrBstepActive, fromPump: true);
                break;
            }
            if (polledEval is null)
            {
                _ = EvaluateBannerFromState(fromPump: true);
                nextWaitMs = Math.Min(_pumpIntervalMs, 10);
            }
            else nextWaitMs = _pumpIntervalMs;
        }
    }

    private bool DispatchJogStopOnWireIoLocked(out PendingBanner? failBanner, out IpcEnvelopeDto? reply)
    {
        failBanner = null; reply = null;
        if (_clientDisposed || !_client.IsConnected) return false;
        long reqBeforeSend = Interlocked.Read(ref _stopRequestSeq);
        try
        {
            var env = _client.SendRaw("JOG_STOP", null, StopTimeoutMs);
            reply = env;
            if (env is { Type: "JOG_STOP_ACK", IsOk: true })
            {
                Interlocked.Increment(ref _jogStopDispatchedCount);
                if (env.Payload["runner_state"] is JsonValue rv &&
                    rv.TryGetValue(out string? rs) && string.Equals(rs, "IDLE", StringComparison.Ordinal))
                    Volatile.Write(ref _jogStopIdleAcked, 1);
                AdvanceStopCompletedSeqIoLocked(reqBeforeSend);
                return true;
            }
            if (env is { Type: "ERROR", ErrorCode: "FAULT_LATCHED" })
            {
                // Daemon is already in FAULT_LATCHED (safe halt): keep TCP session alive for fault ack, do not fabricate JOG_STOP count.
                AdvanceStopCompletedSeqIoLocked(reqBeforeSend);
                return false;
            }
            failBanner = ForceDisconnectIoLocked(wasJogging: true);
            return false;
        }
        catch (Exception ex) when (ex is not ArgumentException)
        {
            failBanner = ForceDisconnectIoLocked(wasJogging: true);
            return false;
        }
    }

    private void SendJogStopDirectIoLocked(bool force, out PendingBanner? failBanner)
    {
        failBanner = null;
        bool hadBstep;
        lock (_stateLock) { hadBstep = _bstepActive || _posHoldActive; _bstepActive = _posHoldActive = false; }
        bool hadJog = _mirroredJogActive;
        _mirroredJogActive = false;
        if (!force && !hadBstep && !hadJog) return;
        _ = DispatchJogStopOnWireIoLocked(out failBanner, out _);
    }

    private bool TryClaimBstepStopLocked(out long targetSeq, out long epoch)
    {
        if (!_bstepActive && !_posHoldActive) { targetSeq = 0; epoch = 0; return false; }
        _bstepActive = _posHoldActive = false;
        epoch = Interlocked.Read(ref _sessionEpoch);
        targetSeq = Interlocked.Increment(ref _stopRequestSeq);
        return true;
    }

    private PendingBanner? DispatchClaimedBstepStopNonBlocking(long targetSeq, long epoch)
    {
        PendingBanner? failBanner = null;
        if (Monitor.TryEnter(_ioLock, 5))
        {
            try
            {
                if (!_clientDisposed &&
                    Interlocked.Read(ref _sessionEpoch) == epoch &&
                    Interlocked.Read(ref _stopCompletedSeq) < targetSeq)
                {
                    if (!_client.IsConnected)
                    {
                        if (ShouldDisconnectOutOfBandLocked())
                            failBanner = ForceDisconnectIoLocked(wasJogging: true);
                    }
                    else _ = DispatchJogStopOnWireIoLocked(out failBanner, out _);
                }
            }
            finally { Monitor.Exit(_ioLock); }
        }
        else EnqueueGuaranteedJogStop(targetSeq, epoch);
        if (failBanner is not null) ResetDeadmanLocked();
        return failBanner;
    }

    private PendingBanner HandleProtocolViolationIoLocked()
    {
        bool activeMotion = _mirroredJogActive || GetBstepActiveLocked() || HasPendingJogStop();
        bool wasHoming; lock (_stateLock) wasHoming = _homingActive;
        if (wasHoming && _client.IsConnected) SendStopHomingBestEffortIoLocked();
        PendingBanner? stopFail = null;
        if (activeMotion && _client.IsConnected) SendJogStopDirectIoLocked(force: true, out stopFail);
        return stopFail ?? ForceDisconnectIoLocked(wasJogging: activeMotion);
    }

    private PendingBanner ForceDisconnectIoLocked(bool wasJogging)
    {
        CancellationTokenSource? cts;
        lock (_stateLock) { Interlocked.Increment(ref _sessionEpoch); cts = _pumpCts; }
        try { cts?.Cancel(); } catch { }
        try { _client.Disconnect(); } catch { }
        lock (_stateLock)
        {
            long epoch = Interlocked.Read(ref _sessionEpoch);
            ResetSessionStateLocked();
            var eval = _bannerGuard.EvaluateDisconnectEvent(wasJogging);
            return new PendingBanner(eval, epoch, Interlocked.Increment(ref _bannerSeq));
        }
    }

    private void ForceDisconnectForEpoch(long? expectedEpoch, bool wasJogging, bool fromPump)
    {
        if (Volatile.Read(ref _disposed) != 0) return;
        if (!fromPump) StopPump();
        if (Volatile.Read(ref _disposed) != 0) return;
        if (expectedEpoch is { } exp && Interlocked.Read(ref _sessionEpoch) != exp) return;
        bool needWireStopFirst;
        lock (_stateLock) needWireStopFirst = wasJogging || _mirroredJogActive || _bstepActive || _posHoldActive || _homingActive || HasPendingJogStop();
        if (expectedEpoch is null && !needWireStopFirst && Volatile.Read(ref _disposed) == 0) { try { _client.Disconnect(); } catch { } }
        PendingBanner? discPending = null;
        bool disconnected = false;
        lock (_ioLock)
        {
            if (expectedEpoch is { } exp2 && Interlocked.Read(ref _sessionEpoch) != exp2) return;
            if (_clientDisposed || Volatile.Read(ref _disposed) != 0) return;
            bool activeMotion = wasJogging || _mirroredJogActive || GetBstepActiveLocked();
            bool wasHoming; lock (_stateLock) wasHoming = _homingActive;
            if (wasHoming && _client.IsConnected) SendStopHomingBestEffortIoLocked();
            if ((activeMotion || HasPendingJogStop()) && _client.IsConnected) SendJogStopDirectIoLocked(force: true, out _);
            try { _client.Disconnect(); } catch { }
            lock (_stateLock)
            {
                long discEpoch = Interlocked.Increment(ref _sessionEpoch);
                ResetSessionStateLocked();
                var eval = _bannerGuard.EvaluateDisconnectEvent(activeMotion);
                discPending = new PendingBanner(eval, discEpoch, Interlocked.Increment(ref _bannerSeq));
            }
            disconnected = true;
        }
        if (!disconnected) return;
        ResetDeadmanLocked();
        if (discPending is not null) RaiseEventsForEpoch(discPending.Epoch, discPending.BannerSeq, discPending.Eval, null, fromPump: fromPump);
        FlushAuthorityChanged(fromPump: fromPump);
    }

    private SafetyBannerEvaluation CompleteReleaseOrFocusTransition(bool needBstepStop, long bstepTargetSeq, long bstepEpoch)
    {
        var failBanner = needBstepStop ? DispatchClaimedBstepStopNonBlocking(bstepTargetSeq, bstepEpoch) : null;
        var wireBanner = Interlocked.Exchange(ref _pendingWireDisconnectBanner, null);
        if (wireBanner is not null && Interlocked.Read(ref _sessionEpoch) != wireBanner.Epoch) wireBanner = null;
        if (wireBanner is not null) ResetDeadmanLocked();
        if ((failBanner ?? wireBanner) is { } discBanner)
        {
            RaiseEventsForEpoch(discBanner.Epoch, discBanner.BannerSeq, discBanner.Eval, null);
            FlushAuthorityChanged();
            return discBanner.Eval;
        }
        return EvaluateBannerFromState();
    }

    private void ResetDeadmanLocked() { lock (_deadmanLock) { _deadman.OnWindowDeactivated(); SyncDeadmanMirrorLocked(); } }
    private void UpdateDeadmanGateLocked(bool fromPump = false) => RunDeadmanOpLocked(() => _deadman.UpdateGateState(BuildGateState()), fromPump);
    private void CutAndSyncDeadmanLocked(bool fromPump = false, bool releaseDeadman = false) =>
        RunDeadmanOpLocked(releaseDeadman ? _deadman.OnWindowDeactivated : _deadman.OnSafetyEventOrFault, fromPump);
    private void TickKeepaliveLocked(bool fromPump = false) => RunDeadmanOpLocked(() => _deadman.TickKeepalive(BuildGateState()), fromPump);

    private void ApplyPendingDeadmanCutLocked() { if (Volatile.Read(ref _pendingWireDisconnectBanner) is not null || Interlocked.Exchange(ref _pendingAuthDeadmanRelease, 0) != 0) _deadman.OnWindowDeactivated(); }

    private void RunDeadmanOpLocked(Action op, bool fromPump = false)
    {
        lock (_deadmanLock)
        {
            op();
            ApplyPendingDeadmanCutLocked();
            SyncDeadmanMirrorLocked();
        }
        FlushPendingWireDisconnectBanner(fromPump);
    }

    internal void FlushPendingWireDisconnectBanner(bool fromPump = false)
    {
        var banner = Interlocked.Exchange(ref _pendingWireDisconnectBanner, null);
        if (banner is not null && Interlocked.Read(ref _sessionEpoch) == banner.Epoch)
        {
            ResetDeadmanLocked();
            RaiseEventsForEpoch(banner.Epoch, banner.BannerSeq, banner.Eval, null, fromPump: fromPump);
        }
        FlushAuthorityChanged(fromPump);
    }

    private void SyncDeadmanMirrorLocked()
    {
        bool engaged = _deadman.DeadmanEngaged;
        bool jog = _deadman.IsJogActive;
        lock (_stateLock)
        {
            bool effectiveHeld = Volatile.Read(ref _disposed) == 0 && engaged && _windowHasFocus;
            _touchDeadmanHeld = effectiveHeld;
            _mirroredDeadmanHeld = effectiveHeld;
            _mirroredJogActive = jog;
        }
    }

    private bool HasPendingJogStop() => Interlocked.Read(ref _stopCompletedSeq) < Interlocked.Read(ref _stopRequestSeq);

    private bool TryDrainPendingJogStopIoLocked(out PendingBanner? failBanner)
    {
        failBanner = null;
        for (int i = 0; i < 2 && HasPendingJogStop(); i++)
        {
            _ = DispatchJogStopOnWireIoLocked(out failBanner, out _);
            if (failBanner is not null || !_client.IsConnected) return false;
        }
        return !HasPendingJogStop();
    }

    private void AdvanceStopCompletedSeqIoLocked(long reqSeq)
    {
        if (reqSeq > Interlocked.Read(ref _stopCompletedSeq))
            Interlocked.Exchange(ref _stopCompletedSeq, reqSeq);
    }

    private ConnectionFreshnessState GetLocalFreshnessLocked() =>
        _transportConnected ? _freshness.Evaluate(_nowMs()) : ConnectionFreshnessState.Disconnected;

    private bool CheckIoReadyLocked(bool requireFresh, out PendingBanner? failBanner, out bool needDeadmanReset)
    {
        failBanner = null; needDeadmanReset = false;
        if (_clientDisposed || Volatile.Read(ref _disposed) != 0) return false;
        if (!_client.IsConnected)
        {
            if (ShouldDisconnectOutOfBandLocked())
            {
                failBanner = ForceDisconnectIoLocked(wasJogging: _mirroredJogActive || GetBstepActiveLocked());
                needDeadmanReset = true;
            }
            return false;
        }
        return !requireFresh || IsConnected;
    }

    private void FinalizeIoDisconnect(PendingBanner? failBanner, bool needDeadmanReset)
    {
        if (needDeadmanReset) ResetDeadmanLocked();
        if (failBanner is not null) RaiseEventsForEpoch(failBanner.Epoch, failBanner.BannerSeq, failBanner.Eval, null);
        FlushAuthorityChanged();
    }

    private void CutMotionIoLocked()
    {
        bool hadJog = _mirroredJogActive, hadBstep, hadHoming;
        lock (_stateLock) { hadBstep = _bstepActive || _posHoldActive; hadHoming = _homingActive; _bstepActive = _posHoldActive = _touchDeadmanHeld = _mirroredDeadmanHeld = false; }
        _mirroredJogActive = false;
        if (hadHoming && _client.IsConnected) SendStopHomingBestEffortIoLocked();
        if ((hadJog || hadBstep || HasPendingJogStop()) && _client.IsConnected) { try { _ = _client.SendJogStop(StopTimeoutMs); } catch { } }
    }

    private CobotCommandResult RefreshRejectedMutatorErrorIoLocked(string fallbackCode, string fallbackDetail, out PendingBanner? failBanner, out bool needDeadmanReset, out bool needCut)
    {
        failBanner = null; needDeadmanReset = needCut = false;
        if (!_client.IsConnected) { failBanner = ForceDisconnectIoLocked(_mirroredJogActive || GetBstepActiveLocked()); needDeadmanReset = true; return new(false, "DISCONNECTED", "transport_disconnected"); }
        if (!_mastership.Snapshot.Supported) return new(false, fallbackCode, fallbackDetail);
        try
        {
            var u = _mastership.RefreshStateIo(_pollBudgetMs);
            if (u.LostMastership || !u.Snapshot.CanDispatchMutators) { CutMotionIoLocked(); needCut = true; }
            if (!_client.IsConnected) { failBanner = ForceDisconnectIoLocked(_mirroredJogActive || GetBstepActiveLocked()); needDeadmanReset = true; return new(false, "DISCONNECTED", "transport_disconnected"); }
            return (!u.Snapshot.CanDispatchMutators || u.LostMastership) ? new(false, ControlAuthorityConstants.ErrorControlAuthorityDenied, string.IsNullOrEmpty(u.Snapshot.LastErrorDetail) ? "mastership_required" : u.Snapshot.LastErrorDetail) : new(false, fallbackCode, fallbackDetail);
        }
        catch (Exception ex) when (ex is not ArgumentException) { failBanner = ForceDisconnectIoLocked(_mirroredJogActive || GetBstepActiveLocked()); needDeadmanReset = true; return new(false, "DISCONNECTED", ex.Message); }
    }

    private void FlushAuthorityChanged(bool fromPump = false)
    {
        if (Volatile.Read(ref _disposed) != 0) { _ = _mastership.DrainPendingNotify(); return; }
        if (!_mastership.HasPendingNotify) return;
        bool lockTaken = false;
        try
        {
            if (fromPump) { while (!lockTaken) { if (Volatile.Read(ref _disposed) != 0 || Volatile.Read(ref _pumpWaiters) != 0) return; Monitor.TryEnter(_eventLock, 5, ref lockTaken); } }
            else Monitor.Enter(_eventLock, ref lockTaken);
            if (Volatile.Read(ref _disposed) == 0 && _mastership.DrainPendingNotify() is not null) AuthorityChanged?.Invoke(this, _mastership.Snapshot);
        }
        finally { if (lockTaken) Monitor.Exit(_eventLock); }
    }

    private bool ShouldDisconnectOutOfBandLocked()
    {
        lock (_stateLock)
            return _transportConnected || _bannerGuard.LastEvaluation.State != SafetyBannerState.UnknownDisconnected;
    }

    private bool GetBstepActiveLocked() { lock (_stateLock) return _bstepActive || _posHoldActive; }

    private void SendStopHomingBestEffortIoLocked() { try { if (_client.SendRaw("STOP_HOMING", null, EmergencyStopStaleTimeoutMs) is { IsOk: true }) lock (_stateLock) _homingActive = false; } catch { } }

    private void ResetSessionStateLocked()
    {
        _lastSnapshot = default;
        _capabilities = null;
        _lastBackendIdentity = null;
        _negotiatedSchema = IpcCodec.SchemaV11;
        _bstepActive = _posHoldActive = false; _lastJogError = "";
        _homingActive = false; _autExtArmed = false;
        _touchDeadmanHeld = false;
        _mirroredDeadmanHeld = false;
        _mirroredJogActive = false;
        _transportConnected = false;
        _freshness.MarkDisconnected();
        Interlocked.Increment(ref _telemetrySeq);
        Interlocked.Increment(ref _capSeq);
        AdvanceStopCompletedSeqIoLocked(Interlocked.Read(ref _stopRequestSeq));
        Interlocked.Exchange(ref _pendingWireDisconnectBanner, null);
        Interlocked.Exchange(ref _pendingAuthDeadmanRelease, 0);
        Volatile.Write(ref _jogStopIdleAcked, 0);
        _mastership.OnDisconnectedLocked(Interlocked.Read(ref _sessionEpoch));
    }
}
