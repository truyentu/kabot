using System.Globalization;
using System.Text.Json;
using RobotController.Common.Messages;
using RobotHmi.Protocol;

namespace RobotController.UI.Hmi.Foundation;

public sealed record Kuka8AxisDisplayCell(string SlotName, bool Configured, double? Value, string Unit, string DisplayText);

/// <summary>
/// Removes the 3 legacy Foundation hard-locks fail-closed:
/// (1) ipc_schema_major==1 &amp; decoupled backend_kind in {"sim","cia402_hw","smc606_stream"} with hardware_validated honesty gating;
/// (2) sim_mode in {"T1","T2","AUT","AUT_EXT"}; (3) joints[3..11] mixed deg/mm + "—" projection.
/// </summary>
public static class KukaBackendAndAxisProjection
{
    public const string BackendSim = "sim", BackendCia402Hw = "cia402_hw", BackendSmc606Stream = "smc606_stream";
    public const string SimBadge = "[SIM]", Cia402Badge = "[HW — CiA-402]", UnvalidatedCia402Badge = "[UNVALIDATED — CiA-402]";
    public const string Smc606Badge = "[HW — SMC606]", UnvalidatedSmc606Badge = "[UNVALIDATED — SMC606]", UnknownBadge = "[UNKNOWN]";
    public const ushort MaxJointKindMask11 = 0x07FF;
    private static readonly string[] Kuka8Slots = ["A1", "A2", "A3", "A4", "A5", "A6", "E1", "E2"];

    public static string? NormalizeBackendKind(string? rawBackendKind) => rawBackendKind switch
    {
        BackendSim or ControllerCapabilityConstants.BackendSimulated => BackendSim,
        BackendCia402Hw or ControllerCapabilityConstants.BackendEtherCatCia402 => BackendCia402Hw,
        BackendSmc606Stream or ControllerCapabilityConstants.BackendSmc606Stream => BackendSmc606Stream,
        _ => null
    };

    public static string? ToWireBackendKind(string? normalizedOrWireBackendKind) =>
        NormalizeBackendKind(normalizedOrWireBackendKind) switch
        {
            BackendSim => ControllerCapabilityConstants.BackendSimulated,
            BackendCia402Hw => ControllerCapabilityConstants.BackendEtherCatCia402,
            BackendSmc606Stream => ControllerCapabilityConstants.BackendSmc606Stream,
            _ => null
        };

    public static string MapDriverNameForBackend(string? normalizedOrWireBackendKind) =>
        NormalizeBackendKind(normalizedOrWireBackendKind) switch
        {
            BackendCia402Hw => "CiA402Drive",
            BackendSmc606Stream => "Smc606IecDrive",
            _ => "SimulatedDrive"
        };

    public static string? ResolveBackendKind(string? driverName, string? explicitBackendKind = null)
    {
        string? fromDriver = driverName switch
        {
            "FirmwareSimulator" or "SimulatedDrive" or ControllerCapabilityConstants.DriverSimulatedDrive => BackendSim,
            "CiA402Drive" or "CiA-402" or ControllerCapabilityConstants.DriverEtherCatCia402 => BackendCia402Hw,
            "Smc606IecDrive" or ControllerCapabilityConstants.DriverSmc606Iec => BackendSmc606Stream,
            _ => null
        };
        if (!string.IsNullOrWhiteSpace(explicitBackendKind))
        {
            string? normalized = NormalizeBackendKind(explicitBackendKind);
            if (normalized is null) return null;
            if (!string.IsNullOrWhiteSpace(driverName) && fromDriver != normalized) return null;
            return normalized;
        }
        return fromDriver;
    }

    public static string FormatBackendBadge(string? backendKind, bool hardwareValidated = false) =>
        NormalizeBackendKind(backendKind) switch
        {
            BackendSim => hardwareValidated ? UnknownBadge : SimBadge,
            BackendCia402Hw => hardwareValidated ? Cia402Badge : UnvalidatedCia402Badge,
            BackendSmc606Stream => hardwareValidated ? Smc606Badge : UnvalidatedSmc606Badge,
            _ => UnknownBadge
        };

    public static bool TryValidateOptionalBackendTuple(
        string? resolvedBackend, string? driverFamily, string? executionModel, bool? hardwareValidated)
    {
        if (resolvedBackend is null) return false;
        bool hasAny = driverFamily is not null || executionModel is not null || hardwareValidated.HasValue;
        if (!hasAny) return true;
        if (string.IsNullOrWhiteSpace(driverFamily) || string.IsNullOrWhiteSpace(executionModel) || !hardwareValidated.HasValue)
            return false;
        string? wireBackend = ToWireBackendKind(resolvedBackend);
        return wireBackend is not null &&
               ControllerCapabilitiesCodec.IsValidBackendIdentityTuple(wireBackend, driverFamily, executionModel, hardwareValidated.Value);
    }

    public static bool HasExplicitProtocolMajorOne(StatusPayload? status)
    {
        if (status is null) return false;
        if (status.ProtocolMajor == ProtocolVersionInfo.ExpectedProtocolMajor) return true;
        if (status.HmiMeta?.ProtocolMajor == ProtocolVersionInfo.ExpectedProtocolMajor) return true;
        return ProtocolVersionInfo.TryParseMajorMinor(status.ProtocolVersion, out int maj, out _) &&
               maj == ProtocolVersionInfo.ExpectedProtocolMajor;
    }

    public static bool IsAllowedStatusBackend(StatusPayload? status, out string? backendKind) =>
        IsAllowedStatusBackend(status, out backendKind, out _);

    public static bool IsAllowedStatusBackend(StatusPayload? status, out string? backendKind, out bool hardwareValidated)
    {
        backendKind = null;
        hardwareValidated = false;
        if (status?.HmiMeta?.IsValid != true) return false;
        if (!ProtocolVersionInfo.ValidateStatusCompatibility(status).Compatible) return false;
        // Generic daemon backends (SimulatedDrive / CiA402Drive / Smc606IecDrive) must explicitly advertise ipc_schema_major == 1.
        if (!string.Equals(status.DriverName, "FirmwareSimulator", StringComparison.Ordinal) &&
            !HasExplicitProtocolMajorOne(status))
            return false;

        bool hasExplicitIdentity = status.BackendKind is not null || status.DriverFamily is not null ||
                                   status.ExecutionModel is not null || status.HardwareValidated.HasValue;
        if (hasExplicitIdentity)
        {
            if (string.IsNullOrWhiteSpace(status.BackendKind) || string.IsNullOrWhiteSpace(status.DriverFamily) ||
                string.IsNullOrWhiteSpace(status.ExecutionModel) || !status.HardwareValidated.HasValue ||
                !ControllerCapabilitiesCodec.IsValidBackendIdentityTuple(
                    status.BackendKind, status.DriverFamily, status.ExecutionModel, status.HardwareValidated.Value))
                return false;
            backendKind = ResolveBackendKind(status.DriverName, status.BackendKind);
            hardwareValidated = status.HardwareValidated.Value;
        }
        else
        {
            // ipc/1.2+ status payloads MUST include the 4-field backend identity tuple; never silently downgrade.
            if (status.ProtocolMinor >= 2 || status.HmiMeta?.ProtocolMinor >= 2 ||
                (ProtocolVersionInfo.TryParseMajorMinor(status.ProtocolVersion, out int maj, out int min) && maj == 1 && min >= 2))
                return false;
            backendKind = ResolveBackendKind(status.DriverName);
            hardwareValidated = false;
        }

        if (backendKind is null || status.HmiCapabilities is null || !status.HmiCapabilities.GetValueOrDefault(backendKind))
        {
            backendKind = null;
            hardwareValidated = false;
            return false;
        }
        return true;
    }

    public static bool IsSupportedSimMode(string? mode) => mode is "T1" or "T2" or "AUT" or "AUT_EXT";
    public static bool IsSupportedRole(string? role) => role is "Operator" or "Expert" or "SafetyAdmin";

    public static string ToKukaModeString(CellOperatingMode mode) => mode switch
    {
        CellOperatingMode.ManualT1 => "T1",
        CellOperatingMode.ManualT2 => "T2",
        CellOperatingMode.Auto => "AUT",
        CellOperatingMode.AutExt => "AUT_EXT",
        _ => "T1"
    };

    public static bool TryParseKukaMode(string? modeText, out CellOperatingMode mode)
    {
        switch (modeText?.Trim().ToUpperInvariant())
        {
            case "T1" or "MANUAL_T1": mode = CellOperatingMode.ManualT1; return true;
            case "T2" or "MANUAL_T2": mode = CellOperatingMode.ManualT2; return true;
            case "AUT" or "AUTO": mode = CellOperatingMode.Auto; return true;
            case "AUT_EXT" or "EXT": mode = CellOperatingMode.AutExt; return true;
            default: mode = CellOperatingMode.ManualT1; return false;
        }
    }

    public static bool TryValidateJoints3To11(JsonElement array, out double[] joints)
    {
        joints = [];
        if (array.ValueKind != JsonValueKind.Array || array.GetArrayLength() is < 3 or > 11) return false;
        var result = new double[array.GetArrayLength()];
        int i = 0;
        foreach (var item in array.EnumerateArray())
        {
            if (item.ValueKind != JsonValueKind.Number || !item.TryGetDouble(out double d) || !double.IsFinite(d)) return false;
            result[i++] = d;
        }
        joints = result;
        return true;
    }

    public static bool TryConvertSiJointsToDisplay(ReadOnlySpan<double> qSi, int activeJoints, ushort jointKindMask11, out double[] display)
    {
        display = [];
        if (activeJoints is < 3 or > 11 || qSi.Length < activeJoints || jointKindMask11 > MaxJointKindMask11)
            return false;
        var result = new double[activeJoints];
        for (int i = 0; i < activeJoints; i++)
        {
            if (!double.IsFinite(qSi[i])) return false;
            result[i] = ((jointKindMask11 >> i) & 1) != 0 ? HmiUnits.MetersToMm(qSi[i]) : HmiUnits.RadToDeg(qSi[i]);
            if (!double.IsFinite(result[i])) return false;
        }
        display = result;
        return true;
    }

    public static double[] ConvertSiJointsToDisplay(ReadOnlySpan<double> qSi, int activeJoints, ushort jointKindMask11) =>
        TryConvertSiJointsToDisplay(qSi, activeJoints, jointKindMask11, out var display)
            ? display
            : throw new System.IO.InvalidDataException($"Invalid SI joint vector (activeJoints={activeJoints}, len={qSi.Length}, mask=0x{jointKindMask11:X}).");

    public static IReadOnlyList<Kuka8AxisDisplayCell> ProjectKuka8DisplayView(IReadOnlyList<double>? jointsDisplay, ushort jointKindMask11)
    {
        bool validMask = jointKindMask11 <= MaxJointKindMask11;
        var cells = new Kuka8AxisDisplayCell[8];
        int count = (!validMask || jointsDisplay is null) ? 0 : Math.Min(jointsDisplay.Count, 8);
        for (int i = 0; i < 8; i++)
        {
            if (i < count && double.IsFinite(jointsDisplay![i]))
            {
                string unit = ((jointKindMask11 >> i) & 1) != 0 ? "mm" : "deg";
                double val = jointsDisplay[i];
                cells[i] = new(Kuka8Slots[i], true, val, unit, string.Create(CultureInfo.InvariantCulture, $"{val:F2} {unit}"));
            }
            else cells[i] = new(Kuka8Slots[i], false, null, "", "—");
        }
        return cells;
    }
}
