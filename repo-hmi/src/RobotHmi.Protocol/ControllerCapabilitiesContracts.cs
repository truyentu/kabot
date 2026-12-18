using System.Text.Json;
using System.Text.Json.Nodes;

namespace RobotHmi.Protocol;

/// <summary>Canonical wire constants for ipc/1.2 controller capabilities and decoupled backend identity (KABOT-IPC-CAPS-U3 / SDK v0.1.5).</summary>
public static class ControllerCapabilityConstants
{
    public const string BackendSimulated = "SIMULATED";
    public const string BackendEtherCatCia402 = "ETHERCAT_CIA402";
    public const string BackendSmc606Stream = "SMC606_STREAM";

    public const string DriverSimulatedDrive = "SIMULATED_DRIVE";
    public const string DriverEtherCatCia402 = "ETHERCAT_CIA402";
    public const string DriverSmc606Iec = "SMC606_IEC";

    public const string ExecutionCyclicSetpoint = "CYCLIC_SETPOINT";
    public const string ExecutionSegmentStream = "SEGMENT_STREAM";

    public const string KinematicsUnconfigured = "UNCONFIGURED";
    public const string KinematicsLegacy6rDh = "LEGACY_6R_DH";
    public const string KinematicsUrdfNdof = "URDF_NDOF";

    public const string RoleModelDaemonGlobal = "DAEMON_GLOBAL_ROLE";
    public const string RoleModelLeaseScoped = "LEASE_SCOPED_ROLE";
}

public sealed record StatusBackendIdentityDto(
    string BackendKind, string DriverFamily, string ExecutionModel, bool HardwareValidated)
{
    public bool IsSimulation => BackendKind == ControllerCapabilityConstants.BackendSimulated;
}

public sealed record ControllerMorphologyCapabilitiesDto(
    bool Configured, string ActiveModelId, string RobotName, string KinematicsFamily,
    int ArmDof, int NumJoints, int NumExternalAxes, uint JointKindMask11,
    bool Supports5DofPlusE1, bool SupportsLegacy8DofPositionerRpc);

public sealed record ControllerProcessCapabilitiesDto(
    bool ArcWelding, bool LiveArcExecutionAuthorized, bool LaserSeamTracking,
    bool Laser3DProcessing, bool StagedWeldJob, bool HybridBurstIr, bool BoundedAutonomy);

public sealed record ControllerBackendCapabilitiesDto(
    string BackendKind, string DriverFamily, string ExecutionModel,
    bool IsSimulation, bool HardwareValidated, bool Cia402SimSupervisionPresent);

public sealed record ControllerAuthorityCapabilitiesDto(
    string RoleModel, HmiUserRoleWire CurrentUserRole, bool ExclusiveMastershipEnforced,
    bool StudioAllowlistServerEnforced, bool HardwareSafetyOwned, CellOperatingMode OperationMode,
    bool MastershipLeaseSupported = false, bool MastershipStrictMode = false, bool MastershipActive = false,
    string MastershipClientId = "", string MastershipClientKind = "", uint MastershipLeaseTtlMs = 0u, ulong MastershipEpoch = 0UL);

public sealed record ControllerCapabilitiesDto(
    ControllerMorphologyCapabilitiesDto Morphology,
    ControllerProcessCapabilitiesDto Process,
    ControllerBackendCapabilitiesDto Backend,
    ControllerAuthorityCapabilitiesDto ControlAuthority);

public sealed record ControllerCapabilitiesResponseDto(
    string SchemaMaxVersion, ControllerCapabilitiesDto Capabilities);

/// <summary>Fail-closed ipc/1.2 codec for 4-group ControllerCapabilities and flat STATUS backend identity (D2-A).</summary>
public static class ControllerCapabilitiesCodec
{
    public static bool IsValidBackendIdentityTuple(
        string? backendKind, string? driverFamily, string? executionModel, bool hardwareValidated)
        => backendKind switch
        {
            ControllerCapabilityConstants.BackendSimulated =>
                driverFamily == ControllerCapabilityConstants.DriverSimulatedDrive &&
                executionModel == ControllerCapabilityConstants.ExecutionCyclicSetpoint &&
                !hardwareValidated,
            ControllerCapabilityConstants.BackendEtherCatCia402 =>
                driverFamily == ControllerCapabilityConstants.DriverEtherCatCia402 &&
                executionModel == ControllerCapabilityConstants.ExecutionCyclicSetpoint,
            ControllerCapabilityConstants.BackendSmc606Stream =>
                driverFamily == ControllerCapabilityConstants.DriverSmc606Iec &&
                executionModel == ControllerCapabilityConstants.ExecutionSegmentStream,
            _ => false
        };

    /// <summary>
    /// Parses optional flat backend identity fields on a STATUS payload.
    /// Returns true with identity=null when all 4 keys are absent (legacy ipc/1.0 or ipc/1.1 server).
    /// Returns false (fail-closed) if any subset is missing, malformed, or violates cross-field backend invariants.
    /// </summary>
    public static bool TryReadOptionalStatusBackendIdentity(JsonObject? p, out StatusBackendIdentityDto? identity)
    {
        identity = null;
        if (p is null) return false;
        bool hasBk = p.ContainsKey("backend_kind");
        bool hasDf = p.ContainsKey("driver_family");
        bool hasEm = p.ContainsKey("execution_model");
        bool hasHv = p.ContainsKey("hardware_validated");
        if (!hasBk && !hasDf && !hasEm && !hasHv) return true;
        if (!hasBk || !hasDf || !hasEm || !hasHv) return false;
        if (!TryNonEmptyStr(p, "backend_kind", out var bk) ||
            !TryNonEmptyStr(p, "driver_family", out var df) ||
            !TryNonEmptyStr(p, "execution_model", out var em) ||
            !TryBool(p, "hardware_validated", out bool hv) ||
            !IsValidBackendIdentityTuple(bk, df, em, hv))
            return false;
        identity = new StatusBackendIdentityDto(bk, df, em, hv);
        return true;
    }

    public static ControllerCapabilitiesDto? TryReadCapabilities(JsonObject? o)
    {
        if (o is null ||
            o["morphology"] is not JsonObject mObj || TryReadMorphology(mObj) is not { } morph ||
            o["process"] is not JsonObject pObj || TryReadProcess(pObj, morph.Configured) is not { } proc ||
            o["backend"] is not JsonObject bObj || TryReadBackend(bObj) is not { } back ||
            o["control_authority"] is not JsonObject aObj || TryReadAuthority(aObj) is not { } auth ||
            (back.IsSimulation && proc.LiveArcExecutionAuthorized))
            return null;
        return new ControllerCapabilitiesDto(morph, proc, back, auth);
    }

    public static ControllerCapabilitiesResponseDto? TryReadCapabilitiesResponse(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) ||
            !TryNonEmptyStr(p, "schema_max_version", out var smv) ||
            !IpcCodec.TryParseSchemaV1Minor(smv, out int sm) || sm < 2 ||
            p["capabilities"] is not JsonObject capsObj ||
            TryReadCapabilities(capsObj) is not { } caps)
            return null;
        return new ControllerCapabilitiesResponseDto(smv, caps);
    }

    private static ControllerMorphologyCapabilitiesDto? TryReadMorphology(JsonObject o)
    {
        if (!TryBool(o, "configured", out bool cfg) ||
            !TryStr(o, "active_model_id", out var mid) || !Wave8SupervisionFormatter.IsSafeText(mid, 128, allowEmpty: true) ||
            !TryStr(o, "robot_name", out var rname) || !Wave8SupervisionFormatter.IsSafeText(rname, 128, allowEmpty: true) ||
            !TryNonEmptyStr(o, "kinematics_family", out var kfam) ||
            !TryNonNegInt(o, "arm_dof", out int armDof) ||
            !TryNonNegInt(o, "num_joints", out int numJoints) ||
            !TryNonNegInt(o, "num_external_axes", out int numExt) ||
            !IpcCodec.TryUlong(o["joint_kind_mask11"], out ulong maskUl) || maskUl > uint.MaxValue ||
            !TryBool(o, "supports_5dof_plus_e1", out bool sup5e1) ||
            !TryBool(o, "supports_legacy_8dof_positioner_rpc", out bool sup8Pos))
            return null;

        uint mask = (uint)maskUl;
        if (!cfg)
        {
            if (mid.Length != 0 || rname.Length != 0 ||
                kfam != ControllerCapabilityConstants.KinematicsUnconfigured ||
                armDof != 0 || numJoints != 0 || numExt != 0 || mask != 0u || sup5e1 || sup8Pos)
                return null;
        }
        else
        {
            if (mid.Length == 0 || rname.Length == 0 ||
                kfam is not (ControllerCapabilityConstants.KinematicsLegacy6rDh or ControllerCapabilityConstants.KinematicsUrdfNdof) ||
                armDof is < 3 or > 7 || numJoints is < 3 or > 11 || numExt is < 0 or > 5 ||
                armDof + numExt != numJoints || mask >= (1u << numJoints))
                return null;
            if (kfam == ControllerCapabilityConstants.KinematicsLegacy6rDh &&
                (armDof != 6 || numJoints is < 6 or > 8 || mask != 0u))
                return null;
            if (sup5e1 != (armDof == 5 && numExt == 1 && numJoints == 6))
                return null;
            if (sup8Pos && (kfam != ControllerCapabilityConstants.KinematicsLegacy6rDh || numExt < 1 || numJoints != 8))
                return null;
        }

        return new ControllerMorphologyCapabilitiesDto(
            cfg, mid, rname, kfam, armDof, numJoints, numExt, mask, sup5e1, sup8Pos);
    }

    private static ControllerProcessCapabilitiesDto? TryReadProcess(JsonObject o, bool configured)
    {
        if (!TryBool(o, "arc_welding", out bool arcWeld) ||
            !TryBool(o, "live_arc_execution_authorized", out bool liveArc) ||
            !TryBool(o, "laser_seam_tracking", out bool seamTrack) ||
            !TryBool(o, "laser_3d_processing", out bool laser3d) ||
            !TryBool(o, "staged_weld_job", out bool stagedWeld) ||
            !TryBool(o, "hybrid_burst_ir", out bool hybridBurst) ||
            !TryBool(o, "bounded_autonomy", out bool boundedAut))
            return null;
        if ((liveArc && !arcWeld) || (!configured && seamTrack))
            return null;
        return new ControllerProcessCapabilitiesDto(
            arcWeld, liveArc, seamTrack, laser3d, stagedWeld, hybridBurst, boundedAut);
    }

    private static ControllerBackendCapabilitiesDto? TryReadBackend(JsonObject o)
    {
        if (!TryNonEmptyStr(o, "backend_kind", out var bk) ||
            !TryNonEmptyStr(o, "driver_family", out var df) ||
            !TryNonEmptyStr(o, "execution_model", out var em) ||
            !TryBool(o, "is_simulation", out bool isSim) ||
            !TryBool(o, "hardware_validated", out bool hwVal) ||
            !TryBool(o, "cia402_sim_supervision_present", out bool cia402Sim) ||
            !IsValidBackendIdentityTuple(bk, df, em, hwVal) ||
            isSim != (bk == ControllerCapabilityConstants.BackendSimulated))
            return null;
        return new ControllerBackendCapabilitiesDto(bk, df, em, isSim, hwVal, cia402Sim);
    }

    private static ControllerAuthorityCapabilitiesDto? TryReadAuthority(JsonObject o)
        => TryReadAuthorityPayload(o, requireLeaseFields: false);

    internal static ControllerAuthorityCapabilitiesDto? TryReadAuthorityPayload(JsonObject o, bool requireLeaseFields)
    {
        if (!TryNonEmptyStr(o, "role_model", out var roleModel) || !IpcCodec.IsValidMessageType(roleModel) ||
            !TryNonEmptyStr(o, "current_user_role", out var roleStr) || !IpcCodec.TryParseUserRole(roleStr, out var role) ||
            !TryBool(o, "exclusive_mastership_enforced", out bool mastership) ||
            !TryBool(o, "studio_allowlist_server_enforced", out bool studioAllowlist) ||
            !TryBool(o, "hardware_safety_owned", out bool hwSafetyOwned) ||
            !TryNonEmptyStr(o, "operation_mode", out var modeStr) || !IpcCodec.TryParseOperatingMode(modeStr, out var opMode))
            return null;

        int leaseKeys = (o.ContainsKey("mastership_lease_supported") ? 1 : 0) + (o.ContainsKey("mastership_strict_mode") ? 1 : 0) +
            (o.ContainsKey("mastership_active") ? 1 : 0) + (o.ContainsKey("mastership_client_id") ? 1 : 0) +
            (o.ContainsKey("mastership_client_kind") ? 1 : 0) + (o.ContainsKey("mastership_lease_ttl_ms") ? 1 : 0) +
            (o.ContainsKey("mastership_epoch") ? 1 : 0);
        if (leaseKeys == 0) return requireLeaseFields ? null : new(roleModel, role, mastership, studioAllowlist, hwSafetyOwned, opMode);
        if (leaseKeys != 7 || !TryBool(o, "mastership_lease_supported", out bool leaseSup) || !TryBool(o, "mastership_strict_mode", out bool strict) ||
            !TryBool(o, "mastership_active", out bool active) || !TryStr(o, "mastership_client_id", out var cid) || !TryStr(o, "mastership_client_kind", out var ckStr) ||
            !IpcCodec.TryUlong(o["mastership_lease_ttl_ms"], out ulong ttlUl) || ttlUl > uint.MaxValue || !IpcCodec.TryUlong(o["mastership_epoch"], out ulong epoch))
            return null;
        if ((!leaseSup && (strict || active || mastership || epoch != 0UL)) || mastership != (strict || active) ||
            roleModel != (mastership ? ControllerCapabilityConstants.RoleModelLeaseScoped : ControllerCapabilityConstants.RoleModelDaemonGlobal))
            return null;
        if (active ? (!leaseSup || !ControlAuthorityCodec.IsSafeClientId(cid) || !ControlAuthorityCodec.TryParseClientKind(ckStr, out var ck) ||
                      !ControlAuthorityCodec.IsLeaseHolderClientKind(ck) || !ControlAuthorityCodec.IsValidLeaseTtlMs((uint)ttlUl) || epoch == 0UL)
                   : (cid.Length != 0 || ckStr.Length != 0 || ttlUl != 0UL))
            return null;
        return new(roleModel, role, mastership, studioAllowlist, hwSafetyOwned, opMode, leaseSup, strict, active, cid, ckStr, (uint)ttlUl, epoch);
    }

    private static bool IsPayloadOk(JsonObject p) => !p.ContainsKey("ok") || (TryBool(p, "ok", out bool ok) && ok);
    private static bool TryBool(JsonObject p, string k, out bool v) { v = false; return p[k] is JsonValue jv && jv.TryGetValue(out v); }
    private static bool TryStr(JsonObject p, string k, out string v) { v = ""; return p[k] is JsonValue jv && jv.TryGetValue<string>(out var s) && (v = s) is not null; }
    private static bool TryNonEmptyStr(JsonObject p, string k, out string v) => TryStr(p, k, out v) && v.Length > 0;
    private static bool TryNonNegInt(JsonObject p, string k, out int v)
    {
        v = 0;
        if (p[k] is not JsonValue jv) return false;
        if (jv.TryGetValue(out JsonElement je))
            return je.ValueKind == JsonValueKind.Number && je.TryGetInt64(out long lv) && lv is >= 0 and <= int.MaxValue && (v = (int)lv) >= 0;
        if (!IpcCodec.TryUlong(jv, out ulong ul) || ul > int.MaxValue) return false;
        v = (int)ul;
        return true;
    }
}
