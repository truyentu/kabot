using System.Text.Json.Nodes;
using RobotHmi.Protocol;

namespace RobotHmi.MockServer;

public sealed partial class DeterministicMockCellState
{
    private readonly string _backendKind;
    private readonly string _driverFamily;
    private readonly string _executionModel;
    private readonly bool _allowSeamOffset;

    private static (bool Configured, string ModelId, int ActiveJoints, int ArmDof, ushort Mask11) SanitizeInitialMorphology(MockServerOptions o)
    {
        bool validId = Wave8SupervisionFormatter.IsSafeText(o.InitialModelId, 128, allowEmpty: false);
        int armDof = Math.Clamp(o.ArmDof, 3, 7);
        int activeJoints = Math.Clamp(o.ActiveJoints, armDof, Math.Min(11, armDof + 5));
        ushort mask = (ushort)(o.JointKindMask11 & ((1 << activeJoints) - 1));
        return (o.StartConfigured && validId, validId ? o.InitialModelId : "", activeJoints, armDof, mask);
    }

    private static bool IsValidModelSelectionIds(string mid, string tcpId)
        => Wave8SupervisionFormatter.IsSafeText(mid, 128, allowEmpty: false) &&
           Wave8SupervisionFormatter.IsSafeText(tcpId, 128, allowEmpty: false);

    private static (string Kind, string Driver, string ExecModel) NormalizeMockBackend(string? rawKind)
        => rawKind switch
        {
            ControllerCapabilityConstants.BackendEtherCatCia402 =>
                (ControllerCapabilityConstants.BackendEtherCatCia402,
                 ControllerCapabilityConstants.DriverEtherCatCia402,
                 ControllerCapabilityConstants.ExecutionCyclicSetpoint),
            ControllerCapabilityConstants.BackendSmc606Stream =>
                (ControllerCapabilityConstants.BackendSmc606Stream,
                 ControllerCapabilityConstants.DriverSmc606Iec,
                 ControllerCapabilityConstants.ExecutionSegmentStream),
            _ =>
                (ControllerCapabilityConstants.BackendSimulated,
                 ControllerCapabilityConstants.DriverSimulatedDrive,
                 ControllerCapabilityConstants.ExecutionCyclicSetpoint)
        };

    private static string NegotiateSchemaV1(string? reqVersion)
    {
        if (!IpcCodec.TryParseSchemaV1Minor(reqVersion, out int minor)) return IpcCodec.SchemaV10;
        return minor switch
        {
            0 => IpcCodec.SchemaV10,
            1 => IpcCodec.SchemaV11,
            _ => IpcCodec.SchemaV12
        };
    }

    private bool IsMockSeamTrackingAllowed()
        => _configured && _allowSeamOffset && _armDof == 6 && _activeJoints == 6 && _jointMask11 == 0;

    private JsonObject BuildHelloAckPayload(string negotiatedVersion, string clientVersion) => new()
    {
        ["negotiated_version"] = negotiatedVersion,
        ["server_max_version"] = IpcCodec.SchemaV12,
        ["client_version"] = clientVersion,
        ["supported_schemas"] = new JsonArray(IpcCodec.SchemaV10, IpcCodec.SchemaV11, IpcCodec.SchemaV12),
        ["capabilities"] = BuildCapabilitiesObject()
    };

    private JsonObject BuildControllerCapabilitiesPayload() => new()
    {
        ["schema_max_version"] = IpcCodec.SchemaV12,
        ["capabilities"] = BuildCapabilitiesObject()
    };

    private void AugmentStatusBackendIdentity(JsonObject pl)
    {
        pl["backend_kind"] = _backendKind;
        pl["driver_family"] = _driverFamily;
        pl["execution_model"] = _executionModel;
        pl["hardware_validated"] = false;
    }

    private JsonObject BuildCapabilitiesObject()
    {
        JsonObject morph;
        bool seamTrack = false;
        if (!_configured || string.IsNullOrEmpty(_modelId))
        {
            morph = new JsonObject
            {
                ["configured"] = false,
                ["active_model_id"] = "",
                ["robot_name"] = "",
                ["kinematics_family"] = ControllerCapabilityConstants.KinematicsUnconfigured,
                ["arm_dof"] = 0,
                ["num_joints"] = 0,
                ["num_external_axes"] = 0,
                ["joint_kind_mask11"] = 0u,
                ["supports_5dof_plus_e1"] = false,
                ["supports_legacy_8dof_positioner_rpc"] = false
            };
        }
        else
        {
            int numExt = _activeJoints - _armDof;
            bool legacy6r = _armDof == 6 && _activeJoints is >= 6 and <= 8 && _jointMask11 == 0 &&
                            !_modelId.Contains("ndof", StringComparison.OrdinalIgnoreCase) &&
                            !_modelId.Contains("kuka_", StringComparison.OrdinalIgnoreCase) &&
                            !_modelId.Contains("yaskawa_", StringComparison.OrdinalIgnoreCase);
            morph = new JsonObject
            {
                ["configured"] = true,
                ["active_model_id"] = _modelId,
                ["robot_name"] = _modelId,
                ["kinematics_family"] = legacy6r ? ControllerCapabilityConstants.KinematicsLegacy6rDh : ControllerCapabilityConstants.KinematicsUrdfNdof,
                ["arm_dof"] = _armDof,
                ["num_joints"] = _activeJoints,
                ["num_external_axes"] = numExt,
                ["joint_kind_mask11"] = (uint)_jointMask11,
                ["supports_5dof_plus_e1"] = _armDof == 5 && numExt == 1 && _activeJoints == 6,
                ["supports_legacy_8dof_positioner_rpc"] = legacy6r && numExt >= 1 && _activeJoints == 8
            };
            seamTrack = IsMockSeamTrackingAllowed();
        }

        return new JsonObject
        {
            ["morphology"] = morph,
            ["process"] = new JsonObject
            {
                ["arc_welding"] = true,
                ["live_arc_execution_authorized"] = false,
                ["laser_seam_tracking"] = seamTrack,
                ["laser_3d_processing"] = false,
                ["staged_weld_job"] = true,
                ["hybrid_burst_ir"] = true,
                ["bounded_autonomy"] = true
            },
            ["backend"] = new JsonObject
            {
                ["backend_kind"] = _backendKind,
                ["driver_family"] = _driverFamily,
                ["execution_model"] = _executionModel,
                ["is_simulation"] = _backendKind == ControllerCapabilityConstants.BackendSimulated,
                ["hardware_validated"] = false,
                ["cia402_sim_supervision_present"] = true
            },
            ["control_authority"] = BuildControlAuthorityCapabilitiesJson(out _)
        };
    }
}
