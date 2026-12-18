using System.Globalization;
using RobotHmi.Protocol;

namespace RobotHmi.Cobot.Bridge;

public sealed record CobotAxisReadout(int Index, string Label, bool Configured, bool IsPrismatic, double DisplayValue, string Unit, string DisplayText);

/// <summary>
/// Fail-closed N-DOF (3..11) mixed Revolute/Prismatic axis projection for Cobot HMI.
/// Converts SI (rad / m) to display (deg / mm) strictly via HmiUnits (F059 = 0) and renders "—" for unconfigured slots.
/// </summary>
public static class CobotAxisProjection
{
    public const int MinJoints = 3, MaxJoints = 11;
    public const string UnconfiguredSlotText = "—";

    public static bool TryProjectAxes(double[]? qSi, int activeJoints, ushort jointKindMask11, out CobotAxisReadout[] slots)
    {
        slots = [];
        if (qSi is null || activeJoints is < MinJoints or > MaxJoints || qSi.Length < activeJoints || qSi.Length > MaxJoints) return false;
        if (jointKindMask11 >= (1 << activeJoints)) return false;
        // Enforce M2-DEBT-02 fail-closed zero-tail on inactive slots
        for (int i = activeJoints; i < qSi.Length; i++)
            if (!double.IsFinite(qSi[i]) || qSi[i] != 0.0) return false;
        var list = new CobotAxisReadout[MaxJoints];
        for (int i = 0; i < MaxJoints; i++)
        {
            string label = i < 6 ? $"J{i + 1}" : $"E{i - 5}";
            if (i >= activeJoints)
            {
                list[i] = new CobotAxisReadout(i, label, false, false, double.NaN, "", UnconfiguredSlotText);
                continue;
            }
            double raw = qSi[i];
            if (!double.IsFinite(raw) || Math.Abs(raw) > 1e6) return false;
            bool isPrismatic = ((jointKindMask11 >> i) & 1) != 0;
            double disp = isPrismatic ? HmiUnits.MetersToMm(raw) : HmiUnits.RadToDeg(raw);
            string unit = isPrismatic ? "mm" : "deg";
            string text = string.Create(CultureInfo.InvariantCulture, $"{disp:F2} {unit}");
            list[i] = new CobotAxisReadout(i, label, true, isPrismatic, disp, unit, text);
        }
        slots = list;
        return true;
    }

    public static bool TryConvertDisplayDeltaToSi(double displayDelta, bool isPrismatic, out double wireSi)
    {
        wireSi = 0.0;
        double cap = isPrismatic ? JogDeadmanCoordinator.MaxCartesianStepMm : JogDeadmanCoordinator.MaxJointStepDeg;
        if (!double.IsFinite(displayDelta) || displayDelta == 0.0 || Math.Abs(displayDelta) > cap) return false;
        wireSi = isPrismatic ? HmiUnits.MmToMeters(displayDelta) : HmiUnits.DegToRad(displayDelta);
        return double.IsFinite(wireSi);
    }

    public static bool IsSafeId(string? id)
    {
        if (string.IsNullOrWhiteSpace(id) || id.Length > 64) return false;
        foreach (char c in id) if (!(char.IsAsciiLetterOrDigit(c) || c is '_' or '-')) return false;
        return true;
    }
}
