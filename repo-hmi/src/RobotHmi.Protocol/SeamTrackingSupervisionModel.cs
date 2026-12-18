using System.Globalization;

namespace RobotHmi.Protocol;

public sealed record SeamTrackingStateDto(
    bool Configured, bool AllowSeamOffset, bool Enabled, bool RequireArcOn,
    string TrackingState, string ActiveIkSolver, string ActiveWristType, string JointPreset,
    bool PerceptionOnline, double LateralOffsetMm, double HeightOffsetMm, double[] AppliedOffsetBaseMm,
    bool ClampedEnvelope, bool Clamped20Pct, double Confidence, uint LostFrames);

public static class SeamTrackingSupervisionFormatter
{
    public const string UnknownBadge = "SEAM TRACK: UNKNOWN", UnknownSolverBadge = "IK: UNKNOWN";
    public const string UnknownReadout = "SEAM TRACK: UNKNOWN (TELEMETRY OFFLINE / STALE)\nIK SOLVER: UNKNOWN | OFFSET: ---";

    public static string FormatSolverBadge(bool freshAndConfigured, SeamTrackingStateDto? s)
    {
        if (!freshAndConfigured || s is not { Configured: true }) return UnknownSolverBadge;
        return s.ActiveIkSolver == "UNCONFIGURED"
            ? "IK: MULTI-AXIS"
            : $"IK: {s.ActiveIkSolver} [{s.ActiveWristType.ToUpperInvariant()}]";
    }

    public static string FormatBadge(bool freshAndConfigured, SeamTrackingStateDto? s)
    {
        if (!freshAndConfigured || s is not { Configured: true }) return UnknownBadge;
        return s.TrackingState switch
        {
            "FAULT_ABORTED" => "SEAM TRACK: FAULT ABORT!",
            "PERCEPTION_OFFLINE" => "SEAM TRACK: PERCEPTION OFFLINE (DECAY 0)",
            "LOST_DECAY" => "SEAM TRACK: LOST (DECAY)",
            "TRACKING" => s.Clamped20Pct ? "SEAM TRACK: TRACKING [CLAMP 20%]" : (s.ClampedEnvelope ? "SEAM TRACK: TRACKING [CLAMP]" : "SEAM TRACK: TRACKING"),
            "ARMED" => "SEAM TRACK: ARMED",
            _ => s.AllowSeamOffset ? "SEAM TRACK: OFF" : "SEAM TRACK: NOT ALLOWED"
        };
    }

    public static string FormatReadout(bool freshAndConfigured, SeamTrackingStateDto? s)
    {
        if (!freshAndConfigured || s is not { Configured: true }) return UnknownReadout;
        return string.Format(CultureInfo.InvariantCulture,
            "STATE: {0} | PRESET: {1} | PERC: {2} (CONF {3:F2}, LOST {4})\n{5} | SENS: [{6:+0.00;-0.00;+0.00}, {7:+0.00;-0.00;+0.00}]mm | APP: [{8:+0.00;-0.00;+0.00}, {9:+0.00;-0.00;+0.00}, {10:+0.00;-0.00;+0.00}]mm",
            s.TrackingState, s.JointPreset, s.PerceptionOnline ? "ONLINE" : "OFFLINE", s.Confidence, s.LostFrames,
            FormatSolverBadge(true, s), s.LateralOffsetMm, s.HeightOffsetMm,
            s.AppliedOffsetBaseMm[0], s.AppliedOffsetBaseMm[1], s.AppliedOffsetBaseMm[2]);
    }

    public static bool IsValidSeamTrackArgs(string? jointPreset, double maxLateralMm, double maxHeightMm,
        double maxStepRateMmS, double maxStaleMs, double[]? seamTangentBase, double[]? surfaceNormalBase)
    {
        static bool TryUnit(double[] v, out double ux, out double uy, out double uz)
        {
            ux = uy = uz = 0.0;
            if (v.Length != 3 || !double.IsFinite(v[0]) || !double.IsFinite(v[1]) || !double.IsFinite(v[2]) ||
                Math.Abs(v[0]) > 1e5 || Math.Abs(v[1]) > 1e5 || Math.Abs(v[2]) > 1e5) return false;
            double n = Math.Sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
            if (!double.IsFinite(n) || n <= 1e-6) return false;
            ux = v[0] / n; uy = v[1] / n; uz = v[2] / n;
            return true;
        }
        if (jointPreset is not ("v_groove" or "lap" or "fillet" or "auto") ||
            !double.IsFinite(maxLateralMm) || maxLateralMm is <= 0.0 or > 5.0 ||
            !double.IsFinite(maxHeightMm) || maxHeightMm is <= 0.0 or > 5.0 ||
            !double.IsFinite(maxStepRateMmS) || maxStepRateMmS is <= 0.0 or > 50.0 ||
            !double.IsFinite(maxStaleMs) || maxStaleMs is < 10.0 or > 500.0) return false;
        double tx = 0, ty = 0, tz = 0, nx = 0, ny = 0, nz = 0;
        if (seamTangentBase is not null && !TryUnit(seamTangentBase, out tx, out ty, out tz)) return false;
        if (surfaceNormalBase is not null && !TryUnit(surfaceNormalBase, out nx, out ny, out nz)) return false;
        return seamTangentBase is null || surfaceNormalBase is null || Math.Abs(tx * nx + ty * ny + tz * nz) < (1.0 - 1e-6);
    }
}
