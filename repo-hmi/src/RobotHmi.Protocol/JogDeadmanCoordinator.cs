using System.Text.Json.Nodes;

namespace RobotHmi.Protocol;

public enum DeadmanSwitchPosition { Released = 0, CenterEnabled = 1, PanicPressed = 2 }

public readonly record struct JogSafetyGateState(
    bool Configured, string OperationMode, string RunnerState, ConnectionFreshnessState Freshness,
    bool HasAuthoritativeIo, bool EstopActive, bool DriveFaultActive)
{
    public bool IsFaultLatched => RunnerState == "FAULT_LATCHED";
    public bool PermitsActiveJog(DeadmanSwitchPosition pos) =>
        pos == DeadmanSwitchPosition.CenterEnabled && Configured && OperationMode == "MANUAL_T1" &&
        Freshness == ConnectionFreshnessState.ConnectedFresh && HasAuthoritativeIo &&
        !IsFaultLatched && !EstopActive && !DriveFaultActive && RunnerState is "IDLE" or "JOGGING";
    public bool PermitsNewJog(DeadmanSwitchPosition pos) => PermitsActiveJog(pos) && RunnerState == "IDLE";
}

public sealed class JogDeadmanCoordinator
{
    public const double MaxManualT1Scale = 0.10, MaxJointStepDeg = 45.0, MaxCartesianStepMm = 100.0;
    public const long DefaultKeepaliveIntervalMs = 100;

    private readonly object _sync = new();
    private readonly Func<string, JsonObject?, IpcEnvelopeDto?> _sendCommand;
    private readonly Func<long> _nowMs;
    private readonly long _keepaliveIntervalMs;
    private DeadmanSwitchPosition _deadmanPos = DeadmanSwitchPosition.Released;
    private bool _jogActive;
    private long _lastKeepaliveMs, _keepaliveSentCount, _emergencyStopSentCount;

    public JogDeadmanCoordinator(Func<string, JsonObject?, IpcEnvelopeDto?> sendCommand, Func<long> nowMs, long keepaliveIntervalMs = DefaultKeepaliveIntervalMs)
    {
        ArgumentNullException.ThrowIfNull(sendCommand);
        ArgumentNullException.ThrowIfNull(nowMs);
        if (keepaliveIntervalMs is <= 0 or >= 250)
            throw new ArgumentOutOfRangeException(nameof(keepaliveIntervalMs), "Keepalive interval must be in (0, 250) ms.");
        _sendCommand = sendCommand; _nowMs = nowMs; _keepaliveIntervalMs = keepaliveIntervalMs;
    }

    public DeadmanSwitchPosition DeadmanPosition { get { lock (_sync) return _deadmanPos; } }
    public bool DeadmanEngaged { get { lock (_sync) return _deadmanPos == DeadmanSwitchPosition.CenterEnabled; } }
    public bool IsJogActive { get { lock (_sync) return _jogActive; } }
    public long KeepaliveSentCount { get { lock (_sync) return _keepaliveSentCount; } }
    public long EmergencyStopSentCount { get { lock (_sync) return _emergencyStopSentCount; } }

    public void UpdateGateState(JogSafetyGateState gate)
    { lock (_sync) { if (_jogActive && !gate.PermitsActiveJog(_deadmanPos)) CutActiveJogLocked(); } }

    public void SetDeadmanPosition(DeadmanSwitchPosition pos, JogSafetyGateState gate)
    {
        lock (_sync)
        {
            _deadmanPos = Enum.IsDefined(pos) ? pos : DeadmanSwitchPosition.Released;
            if (_jogActive && !gate.PermitsActiveJog(_deadmanPos)) CutActiveJogLocked();
        }
    }

    public bool TryBeginJointJog(int jointIdx, double deltaDeg, double t1Scale, JogSafetyGateState gate)
        => TryBeginMixedJointJog(jointIdx, 6, isPrismatic: false, deltaDeg, t1Scale, gate);

    public bool TryBeginMixedJointJog(int jointIdx, int activeJoints, bool isPrismatic, double deltaDisplayUnit, double t1Scale, JogSafetyGateState gate)
    {
        double maxStep = isPrismatic ? MaxCartesianStepMm : MaxJointStepDeg;
        if (activeJoints is < 3 or > 11 || jointIdx < 0 || jointIdx >= activeJoints ||
            !double.IsFinite(deltaDisplayUnit) || deltaDisplayUnit == 0.0 || Math.Abs(deltaDisplayUnit) > maxStep || !IsValidT1Scale(t1Scale))
            return false;
        double deltaWire = isPrismatic ? HmiUnits.MmToMeters(deltaDisplayUnit) : HmiUnits.DegToRad(deltaDisplayUnit);
        lock (_sync)
        {
            if (_jogActive || !gate.PermitsNewJog(_deadmanPos)) return false;
            return DispatchJogStartLocked("JOG_JOINT", new JsonObject { ["joint_idx"] = jointIdx, ["delta_rad"] = deltaWire, ["speed_scale"] = t1Scale });
        }
    }

    public bool TryBeginCartesianJog(double dxMm, double dyMm, double dzMm, double t1Scale, JogSafetyGateState gate)
    {
        if (!double.IsFinite(dxMm) || !double.IsFinite(dyMm) || !double.IsFinite(dzMm) || !IsValidT1Scale(t1Scale)) return false;
        double norm = Math.Sqrt(dxMm * dxMm + dyMm * dyMm + dzMm * dzMm);
        if (!double.IsFinite(norm) || norm <= 0.0 || norm > MaxCartesianStepMm) return false;
        lock (_sync)
        {
            if (_jogActive || !gate.PermitsNewJog(_deadmanPos)) return false;
            return DispatchJogStartLocked("JOG_CARTESIAN", new JsonObject { ["dx_mm"] = dxMm, ["dy_mm"] = dyMm, ["dz_mm"] = dzMm, ["speed_scale"] = t1Scale });
        }
    }

    public void EndJogHold(string reason = "button_released") { _ = reason; lock (_sync) { if (_jogActive) CutActiveJogLocked(); } }
    public void OnWindowDeactivated() { lock (_sync) { _deadmanPos = DeadmanSwitchPosition.Released; if (_jogActive) CutActiveJogLocked(); } }
    public void OnSafetyEventOrFault() { lock (_sync) { if (_jogActive) CutActiveJogLocked(); } }

    public void TickKeepalive(JogSafetyGateState gate)
    {
        lock (_sync)
        {
            if (!_jogActive) return;
            long now = _nowMs();
            if (!gate.PermitsActiveJog(_deadmanPos) || now < 0 || now < _lastKeepaliveMs) { CutActiveJogLocked(); return; }
            if ((now - _lastKeepaliveMs) < _keepaliveIntervalMs) return;
            try { if (_sendCommand("JOG_KEEPALIVE", null) is { IsOk: true }) { _lastKeepaliveMs = now; _keepaliveSentCount++; return; } }
            catch { }
            CutActiveJogLocked();
        }
    }

    private static bool IsValidT1Scale(double s) => double.IsFinite(s) && s > 0.0 && s <= MaxManualT1Scale;

    private bool DispatchJogStartLocked(string cmdType, JsonObject payload)
    {
        try
        {
            long now = _nowMs();
            if (now >= 0 && _sendCommand(cmdType, payload) is { IsOk: true }) { _jogActive = true; _lastKeepaliveMs = now; return true; }
        }
        catch { }
        _jogActive = false; return false;
    }

    private void CutActiveJogLocked()
    { _jogActive = false; try { _ = _sendCommand("JOG_STOP", null); _emergencyStopSentCount++; } catch { } }
}
