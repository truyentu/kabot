using System.Diagnostics;
using System.Text.Json.Nodes;
using RobotHmi.Abstractions;
using RobotHmi.Protocol;

namespace RobotHmi.Studio.Bridge;

public sealed record StudioCommandResult(bool Ok, string ErrorCode, string Detail, IpcEnvelopeDto? Envelope = null);

/// <summary>
/// Thread-safe Studio ipc/1.1 daemon session enforcing _ioLock -> _stateLock, 25 Hz SUB/F058 watchdog (&lt;= 250 ms),
/// sticky [SIM]/[HW — CiA-402] badge, and typed OLP / ADR-010 SkillTemplate / Data Flywheel Canary RPCs.
/// </summary>
public sealed class StudioDaemonSession : IDisposable
{
    public const string BadgeDisconnected = "[DISCONNECTED]";
    public const string BadgeSim = "[SIM]";
    public const string BadgeHwCia402 = "[HW — CiA-402]";

    private readonly object _stateLock = new();
    private readonly object _ioLock = new();
    private readonly object _eventLock = new();
    private readonly ZmtpIpcV11Client _client;
    private readonly SafetyBannerGuard _bannerGuard;
    private readonly MonotonicClock _clock = new();
    private readonly ConnectionFreshnessTracker _freshness;
    private readonly int _staleTimeoutMs, _requestTimeoutMs, _pollBudgetMs, _pumpIntervalMs;
    private TelemetrySnapshotV11 _lastSnapshot;
    private bool _windowHasFocus = true, _detectedCia402Hw, _clientDisposed, _transportConnected;
    private int _disposed, _pumpWaiters;
    private long _sessionEpoch;
    private CancellationTokenSource? _pumpCts;
    private Task? _pumpTask;

    public StudioDaemonSession(int staleTimeoutMs = SafetyBannerGuard.MaxDisconnectReactionMs, int requestTimeoutMs = 3000)
        : this(new ZmtpIpcV11Client(staleTimeoutMs), staleTimeoutMs, requestTimeoutMs) { }

    public StudioDaemonSession(IHmiIpcTransport transport, int staleTimeoutMs = SafetyBannerGuard.MaxDisconnectReactionMs, int requestTimeoutMs = 3000)
        : this(new ZmtpIpcV11Client(transport, staleTimeoutMs), staleTimeoutMs, requestTimeoutMs) { }

    private StudioDaemonSession(ZmtpIpcV11Client client, int staleTimeoutMs, int requestTimeoutMs)
    {
        _client = client;
        _bannerGuard = new SafetyBannerGuard(staleTimeoutMs);
        _staleTimeoutMs = _bannerGuard.StaleTimeoutMs;
        _freshness = new ConnectionFreshnessTracker(_staleTimeoutMs);
        _requestTimeoutMs = Math.Clamp(requestTimeoutMs, 100, 20000);
        _client.DefaultRequestTimeoutMs = _requestTimeoutMs;
        _pumpIntervalMs = Math.Clamp(_staleTimeoutMs / 6, 15, 40);
        int slack = Math.Clamp((_staleTimeoutMs * 11) / 50, 10, 55);
        _pollBudgetMs = Math.Clamp(Math.Min(_requestTimeoutMs, _staleTimeoutMs - _pumpIntervalMs - slack),
            Math.Max(10, Math.Min(40, _staleTimeoutMs / 2)), Math.Min(_requestTimeoutMs, 200));
    }

    public string NegotiatedSchemaVersion => _client.NegotiatedSchemaVersion;
    public SafetyBannerEvaluation LastSafetyBanner => _bannerGuard.LastEvaluation;
    public TelemetrySnapshotV11 LastSnapshot { get { lock (_stateLock) return _lastSnapshot; } }
    public bool WindowHasFocus { get { lock (_stateLock) return _windowHasFocus; } }
    public bool IsConnected
    {
        get
        {
            lock (_stateLock)
                return Volatile.Read(ref _disposed) == 0 && _transportConnected &&
                       _freshness.Evaluate(_clock.NextMillis()) == ConnectionFreshnessState.ConnectedFresh &&
                       _lastSnapshot.Freshness == ConnectionFreshnessState.ConnectedFresh &&
                       _bannerGuard.LastEvaluation.State != SafetyBannerState.UnknownDisconnected;
        }
    }
    public string BackendDisplayBadge
    {
        get
        {
            lock (_stateLock)
                return Volatile.Read(ref _disposed) != 0 || !_transportConnected ||
                       _bannerGuard.LastEvaluation.State == SafetyBannerState.UnknownDisconnected
                    ? BadgeDisconnected : (_detectedCia402Hw ? BadgeHwCia402 : BadgeSim);
        }
    }

    public event EventHandler<TelemetrySnapshotV11>? TelemetryUpdated;
    public event EventHandler<SafetyBannerEvaluation>? SafetyBannerChanged;

    public bool Connect(string repEndpoint, string pubEndpoint)
    {
        if (Volatile.Read(ref _disposed) != 0) return false;
        StopPump();
        SafetyBannerEvaluation? connectBanner = null;
        TelemetrySnapshotV11? connectSnap = null;
        bool connected = false;
        long emitEpoch = 0;
        lock (_ioLock)
        {
            if (_clientDisposed || Volatile.Read(ref _disposed) != 0) return false;
            long epoch;
            lock (_stateLock)
            {
                epoch = Interlocked.Increment(ref _sessionEpoch);
                ResetSessionStateLocked();
            }
            try
            {
                var hello = _client.Connect(repEndpoint, pubEndpoint, _requestTimeoutMs, IpcCodec.SchemaV11);
                if (!hello.NegotiatedVersion.StartsWith("ipc/1.", StringComparison.Ordinal))
                {
                    connectBanner = ForceDisconnectIoLocked();
                }
                else
                {
                    lock (_stateLock)
                    {
                        _transportConnected = true;
                        _freshness.MarkConnected(_clock.NextMillis());
                    }
                    var (snap, eval, pollDisconnected) = PollAndEvaluateIoLocked();
                    connectSnap = snap; connectBanner = eval;
                    if (snap.Freshness != ConnectionFreshnessState.ConnectedFresh)
                    {
                        if (!pollDisconnected) connectBanner = ForceDisconnectIoLocked();
                    }
                    else { StartPump(epoch); connected = true; }
                }
            }
            catch { connectBanner = ForceDisconnectIoLocked(); }
            emitEpoch = Interlocked.Read(ref _sessionEpoch);
        }
        RaiseEventsForEpoch(emitEpoch, connectBanner,
            connected && connectSnap is { Freshness: ConnectionFreshnessState.ConnectedFresh } s ? s : null);
        return connected;
    }

    public void Disconnect() => ForceDisconnectForEpoch(null, fromPump: false);

    public void Dispose()
    {
        if (Interlocked.Exchange(ref _disposed, 1) != 0) return;
        StopPump();
        lock (_ioLock)
        {
            try { _client.Disconnect(); } catch { }
            lock (_stateLock)
            {
                Interlocked.Increment(ref _sessionEpoch);
                ResetSessionStateLocked();
                _bannerGuard.EvaluateDisconnectEvent(wasJogging: false);
            }
            _clientDisposed = true;
            _client.Dispose();
        }
        StopPump();
    }

    public void SetWindowFocus(bool hasFocus)
    {
        lock (_stateLock) _windowHasFocus = hasFocus;
        EvaluateBannerFromState();
    }

    public TelemetrySnapshotV11 PollNow()
    {
        TelemetrySnapshotV11 snap = default;
        SafetyBannerEvaluation? eval = null;
        long polledEpoch = 0;
        lock (_ioLock)
        {
            if (_clientDisposed || Volatile.Read(ref _disposed) != 0) return default;
            if (!_client.IsConnected)
            {
                bool alreadyDisconnected;
                lock (_stateLock) alreadyDisconnected = !_transportConnected && _bannerGuard.LastEvaluation.State == SafetyBannerState.UnknownDisconnected;
                if (!alreadyDisconnected)
                {
                    eval = ForceDisconnectIoLocked();
                    polledEpoch = Interlocked.Read(ref _sessionEpoch);
                }
            }
            else
            {
                (snap, eval, _) = PollAndEvaluateIoLocked();
                polledEpoch = Interlocked.Read(ref _sessionEpoch);
            }
        }
        RaiseEventsForEpoch(polledEpoch, eval,
            snap.Freshness == ConnectionFreshnessState.ConnectedFresh ? snap : null);
        return snap;
    }

    public StudioCommandResult SendCommand(string type, JsonObject? payload = null, int? timeoutMs = null)
    {
        if (string.IsNullOrWhiteSpace(type)) return new(false, "INVALID_PAYLOAD", "empty_command");
        SafetyBannerEvaluation? bannerToRaise = null;
        StudioCommandResult result;
        long cmdEpoch = 0;
        lock (_ioLock)
        {
            if (_clientDisposed || Volatile.Read(ref _disposed) != 0 || !EnsureFreshIfConnectedIoLocked(out bannerToRaise))
            {
                result = new(false, "DISCONNECTED", "not_connected");
            }
            else
            {
                try
                {
                    var env = _client.SendRaw(type, payload, timeoutMs ?? _requestTimeoutMs);
                    result = env.IsOk ? new(true, "", "", env) : new(false, env.ErrorCode, env.ErrorDetail, env);
                }
                catch (Exception ex) when (ex is not ArgumentException)
                {
                    bannerToRaise = ForceDisconnectIoLocked();
                    result = new(false, "DISCONNECTED", ex.Message);
                }
            }
            cmdEpoch = Interlocked.Read(ref _sessionEpoch);
        }
        if (bannerToRaise is not null) RaiseEventsForEpoch(cmdEpoch, bannerToRaise, null);
        return result;
    }

    public StudioCommandResult SwitchOperationMode(CellOperatingMode mode) =>
        !Enum.IsDefined(mode) ? new(false, "INVALID_PAYLOAD", "invalid_mode")
            : SendCommand("SET_OPERATION_MODE", new JsonObject { ["mode"] = IpcCodec.ToWireString(mode) });

    // CAD-to-Seam & Multi-Seam & RTCP OLP (exact daemon wire names: EXTRACT_CAD_WELD_SEAMS, REVIEW_CAD_SEAM_PROPOSALS, PLAN_MULTISEAM_WELD_JOB, OPTIMIZE_RTCP_WELD_JOB)
    public StudioCommandResult ExtractCadWeldSeams(string workpieceFrameId, string cadPreset = "gusset_box", double cadScale = 0.30, double minSeamLengthMm = 8.0, double minOpennessDeg = 35.0, bool onlyAccessible = false)
    {
        if (string.IsNullOrWhiteSpace(workpieceFrameId) || string.IsNullOrWhiteSpace(cadPreset) ||
            !double.IsFinite(cadScale) || cadScale is <= 0.0 or > 100.0 ||
            !double.IsFinite(minSeamLengthMm) || minSeamLengthMm is <= 0.0 or > 10000.0 ||
            !double.IsFinite(minOpennessDeg) || minOpennessDeg is < 0.0 or > 180.0)
            return new(false, "INVALID_PAYLOAD", "invalid_cad_extract_args");
        return SendCommand("EXTRACT_CAD_WELD_SEAMS", new JsonObject
        {
            ["workpiece_frame_id"] = workpieceFrameId, ["cad_preset"] = cadPreset, ["cad_scale"] = cadScale,
            ["min_seam_length_mm"] = minSeamLengthMm, ["min_openness_deg"] = minOpennessDeg, ["only_accessible"] = onlyAccessible
        }, 6000);
    }

    public StudioCommandResult ReviewCadSeamProposals(string proposalId, string decision, IReadOnlyList<string>? selectedSeamIds = null)
    {
        if (string.IsNullOrWhiteSpace(proposalId) || decision is not ("accept" or "reject"))
            return new(false, "INVALID_PAYLOAD", "invalid_cad_review_args");
        var pl = new JsonObject { ["proposal_id"] = proposalId, ["decision"] = decision };
        if (selectedSeamIds is { Count: > 0 }) { var a = new JsonArray(); foreach (var id in selectedSeamIds) a.Add(id); pl["selected_seam_ids"] = a; }
        return SendCommand("REVIEW_CAD_SEAM_PROPOSALS", pl, 6000);
    }

    public StudioCommandResult PlanMultiSeamWeldJob(string jobId, string sequenceMode = "OPTIMAL_TSP", double bridgeClearanceMm = 55.0, double standoffMm = 22.0, int minBridgeSteps = 180, double travelSpeedMmS = 65.0)
    {
        if (string.IsNullOrWhiteSpace(jobId) || string.IsNullOrWhiteSpace(sequenceMode) ||
            !double.IsFinite(bridgeClearanceMm) || bridgeClearanceMm is <= 0.0 or > 2000.0 ||
            !double.IsFinite(standoffMm) || standoffMm is <= 0.0 or > 500.0 || minBridgeSteps <= 0 ||
            !double.IsFinite(travelSpeedMmS) || travelSpeedMmS is <= 0.0 or > 5000.0)
            return new(false, "INVALID_PAYLOAD", "invalid_multiseam_plan_args");
        return SendCommand("PLAN_MULTISEAM_WELD_JOB", new JsonObject
        {
            ["job_id"] = jobId, ["sequence_mode"] = sequenceMode, ["bridge_clearance_mm"] = bridgeClearanceMm,
            ["standoff_mm"] = standoffMm, ["min_bridge_steps"] = minBridgeSteps, ["travel_speed_mm_s"] = travelSpeedMmS
        }, 12000);
    }

    public StudioCommandResult OptimizeRtcpWeldJob(string jobId, IReadOnlyList<double[]> seamPointsWpMm, double[] seamNormalWp, double travelSpeedMmS = 45.0, double standoffMm = 28.0)
    {
        if (string.IsNullOrWhiteSpace(jobId) || seamPointsWpMm is null || seamPointsWpMm.Count < 2 || seamNormalWp is not { Length: 3 } || !seamNormalWp.All(double.IsFinite) ||
            !double.IsFinite(travelSpeedMmS) || travelSpeedMmS is <= 0.0 or > 5000.0 || !double.IsFinite(standoffMm) || standoffMm is <= 0.0 or > 500.0)
            return new(false, "INVALID_PAYLOAD", "invalid_rtcp_args");
        double nLen = Math.Sqrt(seamNormalWp[0] * seamNormalWp[0] + seamNormalWp[1] * seamNormalWp[1] + seamNormalWp[2] * seamNormalWp[2]);
        if (!double.IsFinite(nLen) || nLen < 1e-6) return new(false, "INVALID_PAYLOAD", "zero_seam_normal");
        var pts = new JsonArray();
        foreach (var p in seamPointsWpMm) { if (p is not { Length: 3 } || !p.All(double.IsFinite)) return new(false, "INVALID_PAYLOAD", "invalid_seam_pt"); pts.Add(new JsonArray(p[0], p[1], p[2])); }
        return SendCommand("OPTIMIZE_RTCP_WELD_JOB", new JsonObject
        {
            ["job_id"] = jobId, ["seam_points_wp_mm"] = pts,
            ["seam_normal_wp"] = new JsonArray(seamNormalWp[0], seamNormalWp[1], seamNormalWp[2]),
            ["travel_speed_mm_s"] = travelSpeedMmS, ["standoff_mm"] = standoffMm
        }, 12000);
    }

    // ADR-010 SkillTemplate & Bounded Autonomy RPCs (all fail-closed on transport drop or malformed wire frame)
    public SkillTemplateRecordDto? RegisterSkillTemplate(string templateId, string skillFlowJson, string workpieceFrameId, SkillPoseEnvelopeDto? env = null, IReadOnlyList<string>? approvedHashes = null)
        => ExecuteTypedIoSafe(() => _client.RegisterSkillTemplate(templateId, skillFlowJson, workpieceFrameId, env, approvedHashes), null);

    public (bool Ok, SkillTemplateEnvelopeVerifyDto? Verification, string ErrorCode, string Detail) VerifySkillTemplateEnvelope(string templateId)
        => ExecuteTypedIoSafe(() => _client.VerifySkillTemplateEnvelope(templateId, 12000), (false, null, "DISCONNECTED", "not_connected"));

    public SkillTemplateRecordDto? FreezeSkillTemplate(string templateId, bool preview3dConfirmed, bool operatorFreezeConfirmed)
        => ExecuteTypedIoSafe(() => _client.FreezeSkillTemplate(templateId, preview3dConfirmed, operatorFreezeConfirmed, 12000), null);

    public SkillTemplateStateDto? GetSkillTemplateState(string? templateId = null, string? workpieceFrameId = null)
        => ExecuteTypedIoSafe(() => _client.GetSkillTemplateState(templateId, workpieceFrameId), null);

    public AutonomyCycleCallResultDto RunApprovedSkillAutonomous(string templateId, double[]? offsetXyz = null, double[]? offsetRpy = null, string? beadQaPreset = null)
        => ExecuteTypedIoSafe(() => _client.RunApprovedSkillAutonomous(templateId, offsetXyz, offsetRpy, null, 25000, 20000, beadQaPreset),
            new(false, "DISCONNECTED", "not_connected", null, 0, 0));

    // Data Flywheel & Canary Governance RPCs (all fail-closed on transport drop or malformed wire frame)
    public DataPlaneStateDto? GetDataPlaneState()
    {
        var r = SendCommand("GET_DATAPLANE_STATE");
        return r.Ok ? IpcCodec.TryReadDataPlaneState(r.Envelope?.Payload) : null;
    }
    public ModelRegistryStateDto? GetModelRegistry() => ExecuteTypedIoSafe(() => _client.GetModelRegistry(), null);
    public ModelRegistryStateDto? RegisterCanaryModel(bool operatorConfirmed, string modelId, string modelVersion, string manifestSha256, string validationSha256, bool safetyRegPassed, double rmsMm, double intervRate)
        => ExecuteTypedIoSafe(() => _client.RegisterCanaryModel(operatorConfirmed, modelId, modelVersion, manifestSha256, validationSha256, safetyRegPassed, rmsMm, intervRate), null);
    public CanaryShadowModeDto? SetCanaryShadowMode(bool enabled, uint budgetMs = 120)
        => ExecuteTypedIoSafe(() => _client.SetCanaryShadowMode(enabled, budgetMs), null);
    public ModelRegistryStateDto? PromoteCanaryModel(bool operatorConfirmed, double maxRmsMm = 0.5, double maxInterv = 0.20)
        => ExecuteTypedIoSafe(() => _client.PromoteCanaryModel(operatorConfirmed, maxRmsMm, maxInterv), null);
    public ModelRegistryStateDto? RollbackModel(bool operatorConfirmed)
        => ExecuteTypedIoSafe(() => _client.RollbackModel(operatorConfirmed), null);

    private T ExecuteTypedIoSafe<T>(Func<T> call, T disconnectedFallback)
    {
        SafetyBannerEvaluation? bannerToRaise = null;
        T result;
        long cmdEpoch = 0;
        lock (_ioLock)
        {
            if (_clientDisposed || Volatile.Read(ref _disposed) != 0 || !EnsureFreshIfConnectedIoLocked(out bannerToRaise))
            {
                result = disconnectedFallback;
            }
            else
            {
                try { result = call(); }
                catch (Exception ex) when (ex is not ArgumentException)
                {
                    bannerToRaise = ForceDisconnectIoLocked();
                    result = disconnectedFallback;
                }
            }
            cmdEpoch = Interlocked.Read(ref _sessionEpoch);
        }
        if (bannerToRaise is not null) RaiseEventsForEpoch(cmdEpoch, bannerToRaise, null);
        return result;
    }

    private bool EnsureFreshIfConnectedIoLocked(out SafetyBannerEvaluation? eval)
    {
        eval = null;
        if (Volatile.Read(ref _disposed) != 0) return false;
        if (!_client.IsConnected)
        {
            bool alreadyDisconnected;
            lock (_stateLock) alreadyDisconnected = !_transportConnected && _bannerGuard.LastEvaluation.State == SafetyBannerState.UnknownDisconnected;
            if (!alreadyDisconnected) eval = ForceDisconnectIoLocked();
            return false;
        }
        if (IsConnected) return true;
        var (snap, ev, _) = PollAndEvaluateIoLocked(out bool windowExceeded);
        if (snap.Freshness == ConnectionFreshnessState.StaleTelemetry && windowExceeded && _client.IsConnected)
            (snap, ev, _) = PollAndEvaluateIoLocked(out _);
        eval = ev;
        return snap.Freshness == ConnectionFreshnessState.ConnectedFresh && IsConnected;
    }

    private (TelemetrySnapshotV11 Snap, SafetyBannerEvaluation Eval, bool Disconnected) PollAndEvaluateIoLocked()
        => PollAndEvaluateIoLocked(out _);

    private (TelemetrySnapshotV11 Snap, SafetyBannerEvaluation Eval, bool Disconnected) PollAndEvaluateIoLocked(out bool windowExceeded)
    {
        windowExceeded = false;
        TelemetrySnapshotV11 snap;
        try
        {
            snap = PollTelemetryWithWave78IoLocked(out windowExceeded);
        }
        catch (Exception ex) when (ex is not ArgumentException)
        {
            return (default, ForceDisconnectIoLocked(), true);
        }
        SafetyBannerEvaluation eval;
        lock (_stateLock)
        {
            _lastSnapshot = snap;
            if (snap.Wave8 is { Cia402Armed: true } or { Cia402FaultLatched: true }) _detectedCia402Hw = true;
            var freshness = _transportConnected ? _freshness.Evaluate(_clock.NextMillis()) : ConnectionFreshnessState.Disconnected;
            eval = _bannerGuard.Evaluate(freshness, in _lastSnapshot, false, _windowHasFocus, false);
        }
        if (eval.State == SafetyBannerState.UnknownDisconnected)
        {
            eval = ForceDisconnectIoLocked();
            return (snap with { Freshness = ConnectionFreshnessState.Disconnected }, eval, true);
        }
        return (snap, eval, false);
    }

    // Single-pass 6-RPC telemetry poll under ONE shared deadline (<= _pollBudgetMs < _staleTimeoutMs).
    // Guarantees F058 <= 250 ms across all 6 RPCs (no 4x timeout multiplication and no 12-RPC B25-DEBT-01 amplification),
    // and updates _freshness ONLY after all 6 RPCs, schema checks, and TelemetryEpochSeqGuard succeed.
    private TelemetrySnapshotV11 PollTelemetryWithWave78IoLocked(out bool windowExceeded)
    {
        windowExceeded = false;
        if (!_client.IsConnected) return FailPoll(ref windowExceeded, false);
        long pollStart = _clock.NextMillis();
        var sw = Stopwatch.StartNew();

        bool sawBurstEvt = false;
        for (int i = 0; i < 64 && _client.TryPollPubEvent(out var ev, 0); i++)
            if (IpcCodec.IsBurstEventEnvelope(ev)) sawBurstEvt = true;
        if (!_client.IsConnected) return FailPoll(ref windowExceeded, false);

        var stEnv = _client.SendRaw("GET_STATUS", null, _pollBudgetMs);
        if (stEnv is not { Type: "STATUS", IsOk: true } || IpcCodec.TryReadStatus(stEnv.Payload) is not { } st ||
            !IpcCodec.TryParseOperatingMode(st.OperationMode, out var opMode))
            return FailPoll(ref windowExceeded, false);
        var burstExt = IpcCodec.TryReadBurstStatusExtension(stEnv.Payload);
        if ((stEnv.Payload.ContainsKey("active_span") || stEnv.Payload.ContainsKey("orchestrator_state") || stEnv.Payload.ContainsKey("bstep_arrow_state")) && burstExt is null)
            return FailPoll(ref windowExceeded, false);

        IoStateSnapshotDto? io = null; JointPositionsDto? jp = null;
        WeldStateSnapshotDto? ws = null; BurstWeldStateDto? bws = null;
        Wave7CellSplineStateDto? w7 = null; Wave8CellOpsStateDto? w8 = null;
        if (st.Configured)
        {
            int t = ComputeRemainingPollRpcTimeoutMs(sw);
            if (t <= 0) return FailPoll(ref windowExceeded, true);
            var ioEnv = _client.SendRaw("GET_IO_STATE", null, t);
            if (ioEnv is not { Type: "IO_STATE", IsOk: true } || (io = IpcCodec.TryReadIoState(ioEnv.Payload)) is null)
                return FailPoll(ref windowExceeded, false);

            if ((t = ComputeRemainingPollRpcTimeoutMs(sw)) <= 0) return FailPoll(ref windowExceeded, true);
            var jpEnv = _client.SendRaw("GET_JOINT_POSITIONS", null, t);
            if (jpEnv is not { Type: "JOINT_POSITIONS", IsOk: true } || (jp = IpcCodec.TryReadJointPositions(jpEnv.Payload)) is null)
                return FailPoll(ref windowExceeded, false);

            if ((t = ComputeRemainingPollRpcTimeoutMs(sw)) <= 0) return FailPoll(ref windowExceeded, true);
            var wsEnv = _client.SendRaw("GET_WELD_STATE", null, t);
            if (wsEnv is { Type: "WELD_STATE", IsOk: true })
            {
                bws = IpcCodec.TryReadBurstWeldState(wsEnv.Payload);
                if (bws is null && (ws = IpcCodec.TryReadWeldState(wsEnv.Payload)) is null)
                    return FailPoll(ref windowExceeded, false);
            }
            else if (wsEnv is not { Type: "ERROR", ErrorCode: "UNSUPPORTED_COMMAND" })
                return FailPoll(ref windowExceeded, false);

            if ((t = ComputeRemainingPollRpcTimeoutMs(sw)) <= 0) return FailPoll(ref windowExceeded, true);
            var w7Env = _client.SendRaw("GET_WAVE7_CELL_SPLINE_STATE", null, t);
            if (w7Env is { Type: "WAVE7_CELL_SPLINE_STATE", IsOk: true })
            {
                if ((w7 = IpcCodec.TryReadWave7CellSplineState(w7Env.Payload)) is null)
                    return FailPoll(ref windowExceeded, false);
            }
            else if (w7Env is not { Type: "ERROR", ErrorCode: "UNSUPPORTED_COMMAND" })
                return FailPoll(ref windowExceeded, false);

            if ((t = ComputeRemainingPollRpcTimeoutMs(sw)) <= 0) return FailPoll(ref windowExceeded, true);
            var w8Env = _client.SendRaw("GET_WAVE8_CELL_OPS_STATE", null, t);
            if (w8Env is { Type: "WAVE8_CELL_OPS_STATE", IsOk: true })
            {
                if ((w8 = IpcCodec.TryReadWave8CellOpsState(w8Env.Payload)) is null)
                    return FailPoll(ref windowExceeded, false);
            }
            else if (w8Env is not { Type: "ERROR", ErrorCode: "UNSUPPORTED_COMMAND" })
                return FailPoll(ref windowExceeded, false);
        }

        if (!_client.IsConnected) return FailPoll(ref windowExceeded, false);
        long pollEnd = _clock.NextMillis();
        if (sw.ElapsedMilliseconds > _staleTimeoutMs || pollEnd - pollStart > _staleTimeoutMs)
            return FailPoll(ref windowExceeded, true);
        if (!_client.Guard.TryAccept(stEnv.TsMs, io?.LastFeedbackSeq, stEnv.Payload, out ulong epoch, out ulong seq, out _))
            return FailPoll(ref windowExceeded, false);
        _freshness.RecordValidMessage(pollEnd);
        return new TelemetrySnapshotV11(stEnv.SchemaVersion, epoch, seq, stEnv.TsMs, _freshness.Evaluate(pollEnd),
            opMode, st, burstExt, io, jp, ws, bws, w7, w8, sawBurstEvt);
    }

    private int ComputeRemainingPollRpcTimeoutMs(Stopwatch sw)
    {
        long rem = _pollBudgetMs - sw.ElapsedMilliseconds;
        int minUseful = Math.Min(55, Math.Max(15, _pollBudgetMs / 3));
        return rem < minUseful ? 0 : (int)rem;
    }

    private TelemetrySnapshotV11 FailPoll(ref bool windowExceeded, bool timedOut)
    {
        bool connected = _client.IsConnected;
        long now = _clock.NextMillis();
        if (!connected)
        {
            _freshness.MarkDisconnected();
            return new(_client.NegotiatedSchemaVersion, _client.Guard.CurrentSessionEpoch, _client.Guard.CurrentMonotonicSeq,
                now, ConnectionFreshnessState.Disconnected, CellOperatingMode.ManualT1, null, null, null, null, null, null, null, null, false);
        }
        windowExceeded = timedOut;
        _freshness.MarkConnected(now);
        return new(_client.NegotiatedSchemaVersion, _client.Guard.CurrentSessionEpoch, _client.Guard.CurrentMonotonicSeq,
            now, ConnectionFreshnessState.StaleTelemetry, CellOperatingMode.ManualT1, null, null, null, null, null, null, null, null, false);
    }

    private void EvaluateBannerFromState(bool fromPump = false)
    {
        if (Volatile.Read(ref _disposed) != 0) return;
        SafetyBannerEvaluation eval;
        long evalEpoch;
        lock (_stateLock)
        {
            if (Volatile.Read(ref _disposed) != 0) return;
            evalEpoch = Interlocked.Read(ref _sessionEpoch);
            var freshness = _transportConnected ? _freshness.Evaluate(_clock.NextMillis()) : ConnectionFreshnessState.Disconnected;
            eval = _bannerGuard.Evaluate(freshness, in _lastSnapshot, false, _windowHasFocus, false);
        }
        RaiseEventsForEpoch(evalEpoch, eval, null, fromPump);
    }

    private void RaiseEventsForEpoch(long emitEpoch, SafetyBannerEvaluation? banner, TelemetrySnapshotV11? snap, bool fromPump = false)
    {
        if (banner is null && snap is null) return;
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
            else
            {
                Monitor.Enter(_eventLock, ref lockTaken);
            }

            if (Volatile.Read(ref _disposed) != 0 || Interlocked.Read(ref _sessionEpoch) != emitEpoch) return;
            if (banner is not null) SafetyBannerChanged?.Invoke(this, banner);
            if (snap is { Freshness: ConnectionFreshnessState.ConnectedFresh } s &&
                Volatile.Read(ref _disposed) == 0 && Interlocked.Read(ref _sessionEpoch) == emitEpoch)
                TelemetryUpdated?.Invoke(this, s);
        }
        finally
        {
            if (lockTaken) Monitor.Exit(_eventLock);
        }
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
        while (!ct.IsCancellationRequested && Volatile.Read(ref _disposed) == 0 && Interlocked.Read(ref _sessionEpoch) == sessionEpoch)
        {
            if (ct.WaitHandle.WaitOne(_pumpIntervalMs)) break;
            if (ct.IsCancellationRequested || Volatile.Read(ref _disposed) != 0 || Interlocked.Read(ref _sessionEpoch) != sessionEpoch) break;
            TelemetrySnapshotV11? polledSnap = null;
            SafetyBannerEvaluation? polledEval = null;
            bool pollDisconnected = false;
            long postIoEpoch = sessionEpoch;
            if (Monitor.TryEnter(_ioLock, 0))
            {
                try
                {
                    if (!_clientDisposed && Volatile.Read(ref _disposed) == 0 && Interlocked.Read(ref _sessionEpoch) == sessionEpoch)
                    {
                        if (_client.IsConnected)
                        {
                            var r = PollAndEvaluateIoLocked();
                            polledSnap = r.Snap; polledEval = r.Eval; pollDisconnected = r.Disconnected;
                        }
                        else
                        {
                            polledEval = ForceDisconnectIoLocked();
                            pollDisconnected = true;
                        }
                        postIoEpoch = Interlocked.Read(ref _sessionEpoch);
                    }
                }
                catch (Exception ex) when (ex is not ArgumentException)
                {
                    polledEval = ForceDisconnectIoLocked();
                    pollDisconnected = true;
                    postIoEpoch = Interlocked.Read(ref _sessionEpoch);
                }
                finally { Monitor.Exit(_ioLock); }
            }
            if (Volatile.Read(ref _disposed) != 0) break;
            if (pollDisconnected)
            {
                RaiseEventsForEpoch(postIoEpoch, polledEval, null, fromPump: true);
                break;
            }
            if (Interlocked.Read(ref _sessionEpoch) != sessionEpoch) break;
            if (polledEval is not null)
            {
                RaiseEventsForEpoch(sessionEpoch, polledEval,
                    polledSnap is { Freshness: ConnectionFreshnessState.ConnectedFresh } fs ? fs : null, fromPump: true);
            }
            else
            {
                EvaluateBannerFromState(fromPump: true);
            }
        }
    }

    private SafetyBannerEvaluation ForceDisconnectIoLocked()
    {
        CancellationTokenSource? cts;
        lock (_stateLock)
        {
            Interlocked.Increment(ref _sessionEpoch);
            cts = _pumpCts;
        }
        try { cts?.Cancel(); } catch { }
        try { _client.Disconnect(); } catch { }
        lock (_stateLock) { ResetSessionStateLocked(); return _bannerGuard.EvaluateDisconnectEvent(wasJogging: false); }
    }

    private void ForceDisconnectForEpoch(long? expectedEpoch, bool fromPump)
    {
        if (Volatile.Read(ref _disposed) != 0) return;
        if (!fromPump) StopPump();
        if (Volatile.Read(ref _disposed) != 0) return;
        if (expectedEpoch is { } exp && Interlocked.Read(ref _sessionEpoch) != exp) return;
        if (expectedEpoch is null && Volatile.Read(ref _disposed) == 0) { try { _client.Disconnect(); } catch { } }
        SafetyBannerEvaluation? eval = null;
        bool disconnected = false;
        long discEpoch = 0;
        lock (_ioLock)
        {
            if (expectedEpoch is { } exp2 && Interlocked.Read(ref _sessionEpoch) != exp2) return;
            if (_clientDisposed || Volatile.Read(ref _disposed) != 0) return;
            try { _client.Disconnect(); } catch { }
            lock (_stateLock)
            {
                discEpoch = Interlocked.Increment(ref _sessionEpoch);
                ResetSessionStateLocked();
                eval = _bannerGuard.EvaluateDisconnectEvent(wasJogging: false);
            }
            disconnected = true;
        }
        if (disconnected && eval is not null) RaiseEventsForEpoch(discEpoch, eval, null, fromPump);
    }

    private void ResetSessionStateLocked() { _lastSnapshot = default; _detectedCia402Hw = false; _transportConnected = false; _freshness.MarkDisconnected(); }
}
