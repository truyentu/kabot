using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotHmi.Abstractions;

public enum ScenePickKind { None = 0, Entity = 1, MeshEdge = 2, GizmoHandle = 3, WeldSeam = 4, Obstacle = 5 }

public sealed class ScenePickEventArgs : EventArgs
{
    public string NodeId { get; }
    public string? Tag { get; }
    public ScenePickKind PickKind { get; }
    public Vec3d WorldPointMm { get; }
    public Vec3d WorldNormal { get; }
    public int TriangleIndex { get; }
    public SourceSpanDto? SourceSpan { get; }

    public ScenePickEventArgs(string nodeId, ScenePickKind pickKind, Vec3d worldPointMm, Vec3d worldNormal,
        int triangleIndex = -1, string? tag = null, SourceSpanDto? sourceSpan = null)
    {
        if (string.IsNullOrWhiteSpace(nodeId)) throw new ArgumentException("NodeId must be non-empty.", nameof(nodeId));
        if (!Enum.IsDefined(pickKind)) throw new ArgumentOutOfRangeException(nameof(pickKind), "Invalid ScenePickKind.");
        if (!worldPointMm.IsFinite || !worldNormal.IsFinite) throw new ArgumentException("Pick coordinates must be finite.");
        if (triangleIndex < -1) throw new ArgumentOutOfRangeException(nameof(triangleIndex), "TriangleIndex must be >= -1.");
        NodeId = nodeId; PickKind = pickKind; WorldPointMm = worldPointMm; WorldNormal = worldNormal;
        TriangleIndex = triangleIndex; Tag = tag; SourceSpan = sourceSpan;
    }
}

public interface IScene3DViewportAdapter
{
    void SyncSceneGraph(in ImmutableSceneGraphSnapshot graph);
    void SetHighlightSpan(in SourceSpanDto activeSpan);
    event EventHandler<ScenePickEventArgs>? EntityPicked;
}

public enum SafetyBannerState { UnknownDisconnected = 0, StaleTelemetry = 1, FaultOrEstop = 2, SafeReady = 3 }

public sealed record SafetyBannerEvaluation(SafetyBannerState State, string BannerText, bool MotionLocked, bool MustSendJogStop, string Reason);

public sealed class SafetyBannerGuard
{
    public const int MaxDisconnectReactionMs = 250;
    public const string UnknownDisconnectedBanner = "UNKNOWN / DISCONNECTED — MOTION LOCKED";
    public const string StaleTelemetryBanner = "UNKNOWN / STALE TELEMETRY — MOTION LOCKED";

    private readonly int _staleTimeoutMs;
    private volatile SafetyBannerEvaluation _lastEvaluation =
        new(SafetyBannerState.UnknownDisconnected, UnknownDisconnectedBanner, true, false, "INITIAL_DISCONNECTED");
    public SafetyBannerEvaluation LastEvaluation => _lastEvaluation;

    public SafetyBannerGuard(int staleTimeoutMs = MaxDisconnectReactionMs)
    {
        if (staleTimeoutMs <= 0 || staleTimeoutMs > 5000)
            throw new ArgumentOutOfRangeException(nameof(staleTimeoutMs), "Stale timeout must be in 1..5000 ms.");
        _staleTimeoutMs = staleTimeoutMs;
    }

    public int StaleTimeoutMs => _staleTimeoutMs;

    public SafetyBannerEvaluation Evaluate(ConnectionFreshnessState freshness, in TelemetrySnapshotV11 snapshot,
        bool isJogging, bool windowHasFocus, bool deadmanHeld, Action? dispatchJogStop = null)
    {
        bool jogStopNeeded = false;
        SafetyBannerEvaluation eval;
        bool configured = snapshot.Status is { Configured: true };
        bool ioOk = snapshot.IoState is { Configured: true };

        if (!Enum.IsDefined(freshness) || !Enum.IsDefined(snapshot.Freshness) ||
            freshness == ConnectionFreshnessState.Disconnected || snapshot.Freshness == ConnectionFreshnessState.Disconnected)
        {
            jogStopNeeded = isJogging;
            string reason = (!Enum.IsDefined(freshness) || !Enum.IsDefined(snapshot.Freshness)) ? "INVALID_FRESHNESS_STATE" : "CONNECTION_LOST";
            eval = new(SafetyBannerState.UnknownDisconnected, UnknownDisconnectedBanner, true, jogStopNeeded, reason);
        }
        else if (freshness != ConnectionFreshnessState.ConnectedFresh || snapshot.Freshness != ConnectionFreshnessState.ConnectedFresh || !configured || !ioOk)
        {
            jogStopNeeded = isJogging;
            string staleReason = (freshness != ConnectionFreshnessState.ConnectedFresh || snapshot.Freshness != ConnectionFreshnessState.ConnectedFresh)
                ? "TELEMETRY_STALE" : !configured ? "UNCONFIGURED" : snapshot.IoState is null ? "MISSING_IO_STATE" : "IO_UNCONFIGURED";
            eval = new(SafetyBannerState.StaleTelemetry, StaleTelemetryBanner, true, jogStopNeeded, staleReason);
        }
        else if (DetectSafetyFaultReason(in snapshot) is { } faultReason)
        {
            jogStopNeeded = isJogging;
            eval = new(SafetyBannerState.FaultOrEstop, $"FAULT / LOCKED ({faultReason})", true, jogStopNeeded, faultReason);
        }
        else if (isJogging && (!windowHasFocus || !deadmanHeld))
        {
            jogStopNeeded = true;
            string reason = !windowHasFocus ? "FOCUS_LOST" : "DEADMAN_RELEASED";
            eval = new(SafetyBannerState.SafeReady, $"JOG HALTED ({reason})", true, true, reason);
        }
        else
        {
            eval = new(SafetyBannerState.SafeReady, $"SAFE READY ({snapshot.OperatingMode})", false, false, "OK");
        }

        _lastEvaluation = eval;
        if (jogStopNeeded) { try { dispatchJogStop?.Invoke(); } catch { } }
        return eval;
    }

    public SafetyBannerEvaluation EvaluateDisconnectEvent(bool wasJogging, Action? dispatchJogStop = null)
    {
        var eval = new SafetyBannerEvaluation(SafetyBannerState.UnknownDisconnected, UnknownDisconnectedBanner, true, wasJogging, "SUDDEN_DISCONNECT");
        _lastEvaluation = eval;
        if (wasJogging) { try { dispatchJogStop?.Invoke(); } catch { } }
        return eval;
    }

    private static string? DetectSafetyFaultReason(in TelemetrySnapshotV11 s)
    {
        if (!Enum.IsDefined(s.OperatingMode)) return "INVALID_OPERATING_MODE";
        var io = s.IoState!;
        if (io.EstopActive) return "ESTOP_ACTIVE";
        if (io.DriveFaultActive || io.DriveFaultLatched || io.DriveFaultPinActive) return "DRIVE_FAULT";
        if (string.Equals(s.Status?.RunnerState, "FAULT_LATCHED", StringComparison.Ordinal)) return "FAULT_LATCHED";
        if (io.SafetyVerdict is not ("ACCEPT" or "CLAMP")) return "SAFETY_VERDICT_" + (string.IsNullOrEmpty(io.SafetyVerdict) ? "UNKNOWN" : io.SafetyVerdict);
        if (string.Equals(s.BurstStatus?.OrchestratorState, "FAULTED", StringComparison.Ordinal)) return "BURST_ORCHESTRATOR_FAULTED";
        if (string.Equals(s.WeldState?.WeldState, "FAULT_LATCHED", StringComparison.Ordinal) ||
            string.Equals(s.BurstWeldState?.WeldState, "FAULT_LATCHED", StringComparison.Ordinal)) return "WELD_FAULT_LATCHED";
        if (s.Wave7 is { } w7)
        {
            if (w7.PayloadCorrupt) return "PAYLOAD_CORRUPT";
            if (!w7.PayloadGateOk) return "PAYLOAD_GATE_BLOCKED";
            if (!w7.UserSafClosed) return "USER_SAF_OPEN";
        }
        if (s.Wave8 is { } w8)
        {
            if (w8.LogbookCorrupt) return "LOGBOOK_CORRUPT";
            if (w8.RobStopLatched) return "ROB_STOP_LATCHED";
            if (w8.SubmitHasConflict) return "SUBMIT_OUT_CONFLICT";
            if (w8.BeadRejectLatched) return "BEAD_REJECT_LATCHED";
            if (w8.Cia402Armed && !w8.Cia402OperationEnabled) return "CIA402_NOT_OP_ENABLED";
        }
        return null;
    }
}
