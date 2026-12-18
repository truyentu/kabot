using System.Diagnostics;
using System.Runtime.CompilerServices;
using System.Text;
using System.Text.Json.Nodes;
using RobotHmi.MockServer;
using RobotHmi.Protocol;

namespace RobotHmi.SdkTests;

public static class ControllerCapabilitiesSdk015Tests
{
    private static void Check(bool cond, [CallerArgumentExpression(nameof(cond))] string msg = "")
    {
        if (!cond) throw new InvalidOperationException("SDK-015 CAPS TEST FAILED: " + msg);
    }

    public static void RunAll()
    {
        TestBackendIdentityAndStatusCodecFailClosed();
        TestCapabilitiesCodecFourGroupsAndHelloV12Negotiation();
        TestMockServerAndClientV12ParityLifecycle();
        TestLiveCppDaemonIpcV12WireParityIfConfigured();
        Console.WriteLine("[SDK-015-IPC-CAPS] ALL PASSED");
    }

    private sealed class StubTransport(Func<string, string, JsonObject?, IpcEnvelopeDto> handler) : ISchemaNegotiableIpcTransport
    {
        public string SchemaVersion { get; set; } = IpcCodec.SchemaV11;
        public bool IsConnected { get; set; }
        public void Connect(string rep, string pub, int tmo = 2000) => IsConnected = true;
        public void Disconnect() => IsConnected = false;
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? pl = null, int tmo = 1500)
            => !IsConnected ? throw new IOException("disconnected") : handler(SchemaVersion, type, pl);
        public bool TryPollEvent(out IpcEnvelopeDto? env, int tmo = 0) { env = null; return false; }
        public void Dispose() => Disconnect();
    }

    private static JsonObject MakeBaseStatus() => new()
    {
        ["ok"] = true, ["configured"] = true, ["is_homed"] = true, ["speed_override"] = 1.0,
        ["runner_state"] = "IDLE", ["operation_mode"] = "MANUAL_T1", ["job_state"] = "EMPTY",
        ["job_id"] = "", ["current_segment"] = 0, ["total_segments"] = 0, ["recorded_waypoints"] = 0, ["last_violation_code"] = 0
    };

    private static JsonObject MakeValidCapabilitiesJson(bool configured = true) => new()
    {
        ["morphology"] = configured
            ? new JsonObject
            {
                ["configured"] = true, ["active_model_id"] = "kuka_kr10r1420", ["robot_name"] = "KUKA_KR10_R1420",
                ["kinematics_family"] = "URDF_NDOF", ["arm_dof"] = 6, ["num_joints"] = 6, ["num_external_axes"] = 0,
                ["joint_kind_mask11"] = 0u, ["supports_5dof_plus_e1"] = false, ["supports_legacy_8dof_positioner_rpc"] = false
            }
            : new JsonObject
            {
                ["configured"] = false, ["active_model_id"] = "", ["robot_name"] = "",
                ["kinematics_family"] = "UNCONFIGURED", ["arm_dof"] = 0, ["num_joints"] = 0, ["num_external_axes"] = 0,
                ["joint_kind_mask11"] = 0u, ["supports_5dof_plus_e1"] = false, ["supports_legacy_8dof_positioner_rpc"] = false
            },
        ["process"] = new JsonObject
        {
            ["arc_welding"] = true, ["live_arc_execution_authorized"] = false, ["laser_seam_tracking"] = configured,
            ["laser_3d_processing"] = false, ["staged_weld_job"] = true, ["hybrid_burst_ir"] = true, ["bounded_autonomy"] = true
        },
        ["backend"] = new JsonObject
        {
            ["backend_kind"] = "SIMULATED", ["driver_family"] = "SIMULATED_DRIVE", ["execution_model"] = "CYCLIC_SETPOINT",
            ["is_simulation"] = true, ["hardware_validated"] = false, ["cia402_sim_supervision_present"] = true
        },
        ["control_authority"] = new JsonObject
        {
            ["role_model"] = "DAEMON_GLOBAL_ROLE", ["current_user_role"] = "OPERATOR",
            ["exclusive_mastership_enforced"] = false, ["studio_allowlist_server_enforced"] = false,
            ["hardware_safety_owned"] = true, ["operation_mode"] = "MANUAL_T1"
        }
    };

    private static void TestBackendIdentityAndStatusCodecFailClosed()
    {
        // 1. Legacy STATUS without the 4 backend keys falls back cleanly (HasBackendIdentity=false, HardwareValidated=false).
        var legacy = IpcCodec.TryReadStatus(MakeBaseStatus());
        Check(legacy is { HasBackendIdentity: false, BackendKind: "", DriverFamily: "", ExecutionModel: "", HardwareValidated: false });

        // 2. Valid backend tuples parse cleanly.
        var sim = MakeBaseStatus();
        sim["backend_kind"] = "SIMULATED"; sim["driver_family"] = "SIMULATED_DRIVE"; sim["execution_model"] = "CYCLIC_SETPOINT"; sim["hardware_validated"] = false;
        Check(IpcCodec.TryReadStatus(sim) is { HasBackendIdentity: true, BackendKind: "SIMULATED", DriverFamily: "SIMULATED_DRIVE", ExecutionModel: "CYCLIC_SETPOINT", HardwareValidated: false });

        var ec = MakeBaseStatus();
        ec["backend_kind"] = "ETHERCAT_CIA402"; ec["driver_family"] = "ETHERCAT_CIA402"; ec["execution_model"] = "CYCLIC_SETPOINT"; ec["hardware_validated"] = false;
        Check(IpcCodec.TryReadStatus(ec) is { HasBackendIdentity: true, BackendKind: "ETHERCAT_CIA402", DriverFamily: "ETHERCAT_CIA402", ExecutionModel: "CYCLIC_SETPOINT", HardwareValidated: false });
        var ecVal = (JsonObject)ec.DeepClone(); ecVal["hardware_validated"] = true;
        Check(IpcCodec.TryReadStatus(ecVal) is { HasBackendIdentity: true, BackendKind: "ETHERCAT_CIA402", HardwareValidated: true }, "Validated ETHERCAT_CIA402 must parse");

        var smc = MakeBaseStatus();
        smc["backend_kind"] = "SMC606_STREAM"; smc["driver_family"] = "SMC606_IEC"; smc["execution_model"] = "SEGMENT_STREAM"; smc["hardware_validated"] = false;
        Check(IpcCodec.TryReadStatus(smc) is { HasBackendIdentity: true, BackendKind: "SMC606_STREAM", DriverFamily: "SMC606_IEC", ExecutionModel: "SEGMENT_STREAM", HardwareValidated: false });
        var smcVal = (JsonObject)smc.DeepClone(); smcVal["hardware_validated"] = true;
        Check(IpcCodec.TryReadStatus(smcVal) is { HasBackendIdentity: true, BackendKind: "SMC606_STREAM", ExecutionModel: "SEGMENT_STREAM", HardwareValidated: true }, "Validated SMC606_STREAM must parse");

        // 3. Partial key sets must fail closed (null).
        foreach (string missingKey in new[] { "backend_kind", "driver_family", "execution_model", "hardware_validated" })
        {
            var partial = (JsonObject)sim.DeepClone();
            partial.Remove(missingKey);
            Check(IpcCodec.TryReadStatus(partial) is null, $"Partial backend identity missing {missingKey} must fail closed");
        }

        // 4. Malformed types, unknown enums, and cross-field contradictions must fail closed (D2-A).
        var badType = (JsonObject)sim.DeepClone(); badType["hardware_validated"] = "false";
        Check(IpcCodec.TryReadStatus(badType) is null, "Non-bool hardware_validated must fail closed");

        var simHwTrue = (JsonObject)sim.DeepClone(); simHwTrue["hardware_validated"] = true;
        Check(IpcCodec.TryReadStatus(simHwTrue) is null, "SIMULATED with hardware_validated=true must fail closed");

        var simSeg = (JsonObject)sim.DeepClone(); simSeg["execution_model"] = "SEGMENT_STREAM";
        Check(IpcCodec.TryReadStatus(simSeg) is null, "SIMULATED with SEGMENT_STREAM must fail closed");

        var simBadDrv = (JsonObject)sim.DeepClone(); simBadDrv["driver_family"] = "ETHERCAT_CIA402";
        Check(IpcCodec.TryReadStatus(simBadDrv) is null, "SIMULATED with ETHERCAT_CIA402 driver must fail closed");

        var ecSeg = (JsonObject)ec.DeepClone(); ecSeg["execution_model"] = "SEGMENT_STREAM";
        Check(IpcCodec.TryReadStatus(ecSeg) is null, "ETHERCAT_CIA402 with SEGMENT_STREAM must fail closed");

        var smcCyc = (JsonObject)smc.DeepClone(); smcCyc["execution_model"] = "CYCLIC_SETPOINT";
        Check(IpcCodec.TryReadStatus(smcCyc) is null, "SMC606_STREAM with CYCLIC_SETPOINT must fail closed");

        var unk = (JsonObject)sim.DeepClone(); unk["backend_kind"] = "CUSTOM_DRV";
        Check(IpcCodec.TryReadStatus(unk) is null, "Unknown backend_kind must fail closed");

        Check(!ControllerCapabilitiesCodec.TryReadOptionalStatusBackendIdentity(null, out _));
    }

    private static void TestCapabilitiesCodecFourGroupsAndHelloV12Negotiation()
    {
        // 1. Valid configured, unconfigured, 5-DOF+E1, legacy 6R+2, and in-memory primitive widening.
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(MakeValidCapabilitiesJson(true)) is { Morphology: { Configured: true, ArmDof: 6, NumJoints: 6 } });
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(MakeValidCapabilitiesJson(false)) is { Morphology: { Configured: false, KinematicsFamily: "UNCONFIGURED" } });

        var c5e1 = MakeValidCapabilitiesJson(true);
        var m5 = (JsonObject)c5e1["morphology"]!;
        m5["active_model_id"] = "gói_robot_việt_5e1"; m5["robot_name"] = "KABOT 5+1 Việt";
        m5["arm_dof"] = (byte)5; m5["num_joints"] = (ushort)6; m5["num_external_axes"] = (uint)1;
        m5["joint_kind_mask11"] = (ushort)0x07; m5["supports_5dof_plus_e1"] = true;
        ((JsonObject)c5e1["process"]!)["laser_seam_tracking"] = false;
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(c5e1) is { Morphology: { Supports5DofPlusE1: true, JointKindMask11: 7u, ActiveModelId: "gói_robot_việt_5e1" } });

        var c8 = MakeValidCapabilitiesJson(true);
        var m8 = (JsonObject)c8["morphology"]!;
        m8["kinematics_family"] = "LEGACY_6R_DH"; m8["num_joints"] = 8; m8["num_external_axes"] = 2;
        m8["supports_legacy_8dof_positioner_rpc"] = true;
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(c8) is { Morphology: { SupportsLegacy8DofPositionerRpc: true, NumJoints: 8 } });

        // 2. Negative capability invariants (must fail closed).
        var badUnconf = MakeValidCapabilitiesJson(false);
        ((JsonObject)badUnconf["morphology"]!)["active_model_id"] = "stale";
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(badUnconf) is null);

        var badUnconfSeam = MakeValidCapabilitiesJson(false);
        ((JsonObject)badUnconfSeam["process"]!)["laser_seam_tracking"] = true;
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(badUnconfSeam) is null);

        var badSum = MakeValidCapabilitiesJson(true);
        ((JsonObject)badSum["morphology"]!)["num_external_axes"] = 1;
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(badSum) is null);

        var badMask = MakeValidCapabilitiesJson(true);
        ((JsonObject)badMask["morphology"]!)["joint_kind_mask11"] = 64u;
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(badMask) is null);

        var bad5e1Flag = MakeValidCapabilitiesJson(true);
        ((JsonObject)bad5e1Flag["morphology"]!)["supports_5dof_plus_e1"] = true;
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(bad5e1Flag) is null);

        var bad8PosUrdf = MakeValidCapabilitiesJson(true);
        ((JsonObject)bad8PosUrdf["morphology"]!)["num_joints"] = 8;
        ((JsonObject)bad8PosUrdf["morphology"]!)["num_external_axes"] = 2;
        ((JsonObject)bad8PosUrdf["morphology"]!)["supports_legacy_8dof_positioner_rpc"] = true;
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(bad8PosUrdf) is null, "URDF_NDOF cannot claim legacy 8-DOF DH positioner RPC");

        var badLeg5 = MakeValidCapabilitiesJson(true);
        ((JsonObject)badLeg5["morphology"]!)["kinematics_family"] = "LEGACY_6R_DH";
        ((JsonObject)badLeg5["morphology"]!)["arm_dof"] = 5;
        ((JsonObject)badLeg5["morphology"]!)["num_joints"] = 8;
        ((JsonObject)badLeg5["morphology"]!)["num_external_axes"] = 3;
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(badLeg5) is null, "LEGACY_6R_DH requires arm_dof==6");

        var badLegMask = MakeValidCapabilitiesJson(true);
        ((JsonObject)badLegMask["morphology"]!)["kinematics_family"] = "LEGACY_6R_DH";
        ((JsonObject)badLegMask["morphology"]!)["joint_kind_mask11"] = 1u;
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(badLegMask) is null, "LEGACY_6R_DH requires joint_kind_mask11==0");

        var badSimLiveArc = MakeValidCapabilitiesJson(true);
        ((JsonObject)badSimLiveArc["process"]!)["live_arc_execution_authorized"] = true;
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(badSimLiveArc) is null, "SIMULATED backend cannot claim live_arc_execution_authorized=true");

        // Wire JSON float 6.0 / negative -1 for integer fields must fail closed.
        var wireFloatArm = JsonNode.Parse(MakeValidCapabilitiesJson(true).ToJsonString())!.AsObject();
        ((JsonObject)wireFloatArm["morphology"]!)["arm_dof"] = JsonNode.Parse("6.0");
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(wireFloatArm) is null, "Wire JSON float 6.0 for arm_dof must fail closed");
        var wireNegMask = JsonNode.Parse(MakeValidCapabilitiesJson(true).ToJsonString())!.AsObject();
        ((JsonObject)wireNegMask["morphology"]!)["joint_kind_mask11"] = JsonNode.Parse("-1");
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(wireNegMask) is null, "Wire JSON negative -1 for joint_kind_mask11 must fail closed");

        var badLiveArc = MakeValidCapabilitiesJson(true);
        ((JsonObject)badLiveArc["process"]!)["arc_welding"] = false;
        ((JsonObject)badLiveArc["process"]!)["live_arc_execution_authorized"] = true;
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(badLiveArc) is null);

        var badSimFlag = MakeValidCapabilitiesJson(true);
        ((JsonObject)badSimFlag["backend"]!)["is_simulation"] = false;
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(badSimFlag) is null);

        var badSimHw = MakeValidCapabilitiesJson(true);
        ((JsonObject)badSimHw["backend"]!)["hardware_validated"] = true;
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(badSimHw) is null);

        var badRoleModel = MakeValidCapabilitiesJson(true);
        ((JsonObject)badRoleModel["control_authority"]!)["role_model"] = "bad lower";
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(badRoleModel) is null);

        var badCtrlChar = MakeValidCapabilitiesJson(true);
        ((JsonObject)badCtrlChar["morphology"]!)["robot_name"] = "bad\nname";
        Check(ControllerCapabilitiesCodec.TryReadCapabilities(badCtrlChar) is null);

        // 3. CONTROLLER_CAPABILITIES response validation.
        Check(ControllerCapabilitiesCodec.TryReadCapabilitiesResponse(new JsonObject
        {
            ["ok"] = true, ["schema_max_version"] = "ipc/1.2", ["capabilities"] = MakeValidCapabilitiesJson(true)
        }) is { SchemaMaxVersion: "ipc/1.2" });
        Check(ControllerCapabilitiesCodec.TryReadCapabilitiesResponse(new JsonObject
        {
            ["ok"] = true, ["schema_max_version"] = "ipc/1.1", ["capabilities"] = MakeValidCapabilitiesJson(true)
        }) is null, "CONTROLLER_CAPABILITIES requires schema_max_version >= ipc/1.2");
        Check(ControllerCapabilitiesCodec.TryReadCapabilitiesResponse(new JsonObject
        {
            ["ok"] = false, ["schema_max_version"] = "ipc/1.2", ["capabilities"] = MakeValidCapabilitiesJson(true)
        }) is null);

        // 4. HELLO_ACK v1.0 / v1.1 / v1.2 fail-closed rules.
        var h12Ok = new JsonObject
        {
            ["ok"] = true, ["negotiated_version"] = "ipc/1.2", ["server_max_version"] = "ipc/1.2",
            ["client_version"] = "ipc/1.2", ["supported_schemas"] = new JsonArray("ipc/1.0", "ipc/1.1", "ipc/1.2"),
            ["capabilities"] = MakeValidCapabilitiesJson(true)
        };
        Check(IpcCodec.TryReadHelloAck(h12Ok) is { NegotiatedVersion: "ipc/1.2", Capabilities: not null });

        var h12MissingCaps = (JsonObject)h12Ok.DeepClone(); h12MissingCaps.Remove("capabilities");
        Check(IpcCodec.TryReadHelloAck(h12MissingCaps) is null, "ipc/1.2 HELLO_ACK without capabilities must fail closed");
        var h12NullCaps = (JsonObject)h12Ok.DeepClone(); h12NullCaps["capabilities"] = null;
        Check(IpcCodec.TryReadHelloAck(h12NullCaps) is null, "ipc/1.2 HELLO_ACK with null capabilities must fail closed");

        var h11WithCorruptCaps = new JsonObject
        {
            ["ok"] = true, ["negotiated_version"] = "ipc/1.1", ["server_max_version"] = "ipc/1.2",
            ["client_version"] = "ipc/1.1", ["supported_schemas"] = new JsonArray("ipc/1.0", "ipc/1.1", "ipc/1.2"),
            ["capabilities"] = new JsonObject()
        };
        Check(IpcCodec.TryReadHelloAck(h11WithCorruptCaps) is null, "Corrupt capabilities on ipc/1.1 HELLO_ACK must fail closed");
        var h11NullCaps = (JsonObject)h11WithCorruptCaps.DeepClone(); h11NullCaps["capabilities"] = null;
        Check(IpcCodec.TryReadHelloAck(h11NullCaps) is null, "Explicit null capabilities on ipc/1.1 HELLO_ACK must fail closed");

        // SchemaVersion property validation on ZmtpReqClient & InMemoryMockTransport.
        using (var reqCli = new ZmtpReqClient())
        {
            reqCli.SchemaVersion = IpcCodec.SchemaV12;
            Check(reqCli.SchemaVersion == IpcCodec.SchemaV12);
            bool badReqVer = false;
            try { reqCli.SchemaVersion = "ipc/1.3"; } catch (ArgumentException) { badReqVer = true; }
            Check(badReqVer, "ZmtpReqClient.SchemaVersion must reject ipc/1.3");
        }
        using (var trVer = new InMemoryMockTransport())
        {
            trVer.SchemaVersion = IpcCodec.SchemaV12;
            Check(trVer.SchemaVersion == IpcCodec.SchemaV12);
            bool badTrVer = false;
            try { trVer.SchemaVersion = "ipc/1.3"; } catch (ArgumentException) { badTrVer = true; }
            Check(badTrVer, "InMemoryMockTransport.SchemaVersion must reject ipc/1.3");
        }

        // 5. Client ipc/1.2 graceful downgrade against legacy ipc/1.1 server & legacy ipc/1.0 server, plus illegal upgrade rejection.
        using var tLegacy11 = new StubTransport((sv, type, _) => type == "HELLO"
            ? new IpcEnvelopeDto("ipc/1.1", "HELLO_ACK", "c", 10, new JsonObject
            {
                ["ok"] = true, ["negotiated_version"] = "ipc/1.1", ["server_max_version"] = "ipc/1.1",
                ["client_version"] = sv, ["supported_schemas"] = new JsonArray("ipc/1.0", "ipc/1.1")
            })
            : new IpcEnvelopeDto("ipc/1.1", "ERROR", "c", 11, new JsonObject { ["ok"] = false, ["error_code"] = "UNSUPPORTED_COMMAND", ["detail"] = type }));
        using var cDown11 = new ZmtpIpcV11Client(tLegacy11);
        var hDown11 = cDown11.Connect("inmem://r", "inmem://p", 1000, IpcCodec.SchemaV12);
        Check(hDown11 is { NegotiatedVersion: "ipc/1.1", ServerMaxVersion: "ipc/1.1", Capabilities: null } &&
              cDown11.NegotiatedSchemaVersion == "ipc/1.1" && cDown11.LastCapabilities is null &&
              cDown11.GetControllerCapabilities() is null);

        using var tLegacy10 = new StubTransport((_, type, _) =>
            new IpcEnvelopeDto("ipc/1.0", "ERROR", "c", 10, new JsonObject { ["ok"] = false, ["error_code"] = "UNSUPPORTED_COMMAND", ["detail"] = type }));
        using var cDown10 = new ZmtpIpcV11Client(tLegacy10);
        var hDown10 = cDown10.Connect("inmem://r", "inmem://p", 1000, IpcCodec.SchemaV12);
        Check(hDown10 is { NegotiatedVersion: "ipc/1.0", Capabilities: null } && cDown10.NegotiatedSchemaVersion == "ipc/1.0");

        using var tIllegal13 = new StubTransport((sv, _, _) => new IpcEnvelopeDto("ipc/1.3", "HELLO_ACK", "c", 10, new JsonObject
        {
            ["ok"] = true, ["negotiated_version"] = "ipc/1.3", ["server_max_version"] = "ipc/1.3",
            ["client_version"] = sv, ["supported_schemas"] = new JsonArray("ipc/1.0", "ipc/1.1", "ipc/1.2", "ipc/1.3"),
            ["capabilities"] = MakeValidCapabilitiesJson(true)
        }));
        using var cIll = new ZmtpIpcV11Client(tIllegal13);
        bool illThrew = false;
        try { cIll.Connect("inmem://r", "inmem://p", 1000, IpcCodec.SchemaV12); } catch (InvalidDataException) { illThrew = true; }
        Check(illThrew && !cIll.IsConnected && cIll.LastCapabilities is null, "Illegal ipc/1.2 -> ipc/1.3 server upgrade must fail closed");
    }

    private static void TestMockServerAndClientV12ParityLifecycle()
    {
        // 1. InMemoryMockTransport: SIMULATED + AllowSeamOffset=true + morphology/role/mode transitions + PUB burst event.
        using var tr = new InMemoryMockTransport(new MockServerOptions(InitialModelId: "robot_package_e2_valid", AllowSeamOffset: true));
        using var cli = new ZmtpIpcV11Client(tr, staleTimeoutMs: 250);
        var h12 = cli.Connect("inmem://rep", "inmem://pub", 1000, IpcCodec.SchemaV12);
        Check(h12 is { NegotiatedVersion: "ipc/1.2", ServerMaxVersion: "ipc/1.2", SupportedSchemas.Count: 3, Capabilities: not null });
        Check(cli.LastCapabilities == h12.Capabilities);
        Check(h12.Capabilities!.Morphology is { Configured: true, KinematicsFamily: "LEGACY_6R_DH", ArmDof: 6, NumJoints: 6, NumExternalAxes: 0 });
        Check(h12.Capabilities.Process is { ArcWelding: true, LiveArcExecutionAuthorized: false, LaserSeamTracking: true, Laser3DProcessing: false });
        Check(h12.Capabilities.Backend is { BackendKind: "SIMULATED", DriverFamily: "SIMULATED_DRIVE", ExecutionModel: "CYCLIC_SETPOINT", IsSimulation: true, HardwareValidated: false, Cia402SimSupervisionPresent: true });
        Check(h12.Capabilities.ControlAuthority is { RoleModel: "DAEMON_GLOBAL_ROLE", CurrentUserRole: HmiUserRoleWire.Operator, ExclusiveMastershipEnforced: false, StudioAllowlistServerEnforced: true, HardwareSafetyOwned: true, OperationMode: CellOperatingMode.ManualT1, MastershipLeaseSupported: true, MastershipStrictMode: false, MastershipActive: false, MastershipClientId: "", MastershipClientKind: "", MastershipLeaseTtlMs: 0u, MastershipEpoch: 0UL });

        var snap = cli.PollTelemetrySnapshot();
        Check(snap.Freshness == ConnectionFreshnessState.ConnectedFresh &&
              snap.Status is { HasBackendIdentity: true, BackendKind: "SIMULATED", DriverFamily: "SIMULATED_DRIVE", ExecutionModel: "CYCLIC_SETPOINT", HardwareValidated: false });

        // Switch morphology to 5-DOF+E1 -> supports_5dof_plus_e1=true, laser_seam_tracking=false.
        Check(cli.SendRaw("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = "kabot_synth_5dof_e1" }) is { Type: "SELECT_ROBOT_MODEL_ACK", IsOk: true });
        var caps5 = cli.GetControllerCapabilities();
        Check(caps5 is { SchemaMaxVersion: "ipc/1.2" } &&
              caps5.Capabilities.Morphology is { KinematicsFamily: "URDF_NDOF", ArmDof: 5, NumJoints: 6, NumExternalAxes: 1, JointKindMask11: 7u, Supports5DofPlusE1: true, SupportsLegacy8DofPositionerRpc: false } &&
              !caps5.Capabilities.Process.LaserSeamTracking &&
              cli.LastCapabilities == caps5.Capabilities);

        // Switch morphology to legacy 6R+2 (8-DOF) -> supports_legacy_8dof_positioner_rpc=true, laser_seam_tracking=false.
        Check(cli.SendRaw("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = "legacy_6r_pos2_seam" }) is { Type: "SELECT_ROBOT_MODEL_ACK", IsOk: true });
        var caps8 = cli.GetControllerCapabilities();
        Check(caps8 is not null &&
              caps8.Capabilities.Morphology is { KinematicsFamily: "LEGACY_6R_DH", ArmDof: 6, NumJoints: 8, NumExternalAxes: 2, Supports5DofPlusE1: false, SupportsLegacy8DofPositionerRpc: true } &&
              !caps8.Capabilities.Process.LaserSeamTracking);

        // Role + mode change reflected truthfully.
        Check(cli.SwitchUserRole(HmiUserRoleWire.Expert, "kuka_expert") == HmiUserRoleWire.Expert);
        Check(cli.SetOperatingMode(CellOperatingMode.Auto));
        var capsAuth = cli.GetControllerCapabilities();
        Check(capsAuth is not null && capsAuth.Capabilities.ControlAuthority is { CurrentUserRole: HmiUserRoleWire.Expert, OperationMode: CellOperatingMode.Auto });

        // PUB burst STATUS envelope carries ipc/1.0 + 4 flat backend fields.
        var pubBurst = tr.State.BuildBurstPubEvent();
        Check(pubBurst.SchemaVersion == "ipc/1.0" && IpcCodec.TryReadStatus(pubBurst.Payload) is { HasBackendIdentity: true, BackendKind: "SIMULATED", HardwareValidated: false });

        // Disconnect clears LastCapabilities immediately; timeout <= 0 throws ArgumentOutOfRangeException.
        bool badTmoThrew = false;
        try { _ = cli.GetControllerCapabilities(0); } catch (ArgumentOutOfRangeException) { badTmoThrew = true; }
        Check(badTmoThrew, "GetControllerCapabilities(0) must throw ArgumentOutOfRangeException");
        cli.Disconnect();
        Check(cli.LastCapabilities is null);

        // MAJOR-1 regression (InMemory): SuddenDisconnect immediately fails-closed LastCapabilities to null (even before & after PollTelemetrySnapshot).
        Check(cli.Connect("inmem://rep", "inmem://pub", 1000, IpcCodec.SchemaV12).Capabilities is not null && cli.LastCapabilities is not null);
        tr.Faults.Inject(MockFaultScenario.SuddenDisconnect);
        Check(cli.LastCapabilities is null, "SuddenDisconnect must immediately null out LastCapabilities");
        var deadSnap = cli.PollTelemetrySnapshot();
        Check(deadSnap.Freshness == ConnectionFreshnessState.Disconnected && cli.Freshness == ConnectionFreshnessState.Disconnected && cli.LastCapabilities is null);
        tr.Faults.Clear();

        // MAJOR-1 regression (TCP ZmtpMockServer): server sudden disconnect/stop clears LastCapabilities via TryPollPubEvent & PollTelemetrySnapshot.
        using (var srvTcpDrop = new ZmtpMockServer(new MockServerOptions()))
        {
            srvTcpDrop.Start();
            using var cliTcpDrop = new ZmtpIpcV11Client(staleTimeoutMs: 250);
            Check(cliTcpDrop.Connect(srvTcpDrop.RepEndpoint, srvTcpDrop.PubEndpoint, 2000, IpcCodec.SchemaV12).Capabilities is not null);
            Check(cliTcpDrop.PollTelemetrySnapshot().Freshness == ConnectionFreshnessState.ConnectedFresh && cliTcpDrop.LastCapabilities is not null);
            srvTcpDrop.Dispose();
            Thread.Sleep(50);
            var tcpDead = cliTcpDrop.PollTelemetrySnapshot(timeoutMs: 300);
            Check(tcpDead.Freshness == ConnectionFreshnessState.Disconnected && !cliTcpDrop.IsConnected && cliTcpDrop.LastCapabilities is null,
                "TCP sudden disconnect must clear LastCapabilities fail-closed");
        }

        // MAJOR-2 regression: Disconnect() racing inside in-flight GET_CONTROLLER_CAPABILITIES (or reconnecting to ipc/1.1) MUST NOT resurrect stale capabilities.
        ZmtpIpcV11Client? raceCli = null;
        bool triggerDisconnectInCaps = false;
        using (var tRace = new StubTransport((sv, type, _) =>
        {
            if (type == "HELLO")
                return new IpcEnvelopeDto(sv, "HELLO_ACK", "c", 10, sv == IpcCodec.SchemaV12
                    ? new JsonObject { ["ok"] = true, ["negotiated_version"] = "ipc/1.2", ["server_max_version"] = "ipc/1.2", ["client_version"] = sv, ["supported_schemas"] = new JsonArray("ipc/1.0", "ipc/1.1", "ipc/1.2"), ["capabilities"] = MakeValidCapabilitiesJson(true) }
                    : new JsonObject { ["ok"] = true, ["negotiated_version"] = "ipc/1.1", ["server_max_version"] = "ipc/1.1", ["client_version"] = sv, ["supported_schemas"] = new JsonArray("ipc/1.0", "ipc/1.1") });
            if (type == "GET_CONTROLLER_CAPABILITIES")
            {
                if (triggerDisconnectInCaps)
                {
                    triggerDisconnectInCaps = false;
                    // Reconnect to a legacy ipc/1.1 server (Capabilities == null) mid-flight!
                    raceCli!.Connect("inmem://r2", "inmem://p2", 1000, IpcCodec.SchemaV11);
                }
                return new IpcEnvelopeDto("ipc/1.2", "CONTROLLER_CAPABILITIES", "c", 11, new JsonObject { ["ok"] = true, ["schema_max_version"] = "ipc/1.2", ["capabilities"] = MakeValidCapabilitiesJson(true) });
            }
            return new IpcEnvelopeDto(sv, "ERROR", "c", 12, new JsonObject { ["ok"] = false, ["error_code"] = "UNSUPPORTED_COMMAND" });
        }))
        {
            raceCli = new ZmtpIpcV11Client(tRace);
            using (raceCli)
            {
                Check(raceCli.Connect("inmem://r1", "inmem://p1", 1000, IpcCodec.SchemaV12).Capabilities is not null);
                triggerDisconnectInCaps = true;
                _ = raceCli.GetControllerCapabilities();
                Check(raceCli.NegotiatedSchemaVersion == IpcCodec.SchemaV11 && raceCli.LastCapabilities is null,
                    "In-flight GetControllerCapabilities from session 1 must NOT leak into reconnected ipc/1.1 session 2");
            }
        }

        // End-to-end PollTelemetrySnapshot fail-closed when GET_STATUS returns partial or contradictory backend identity.
        string badStatusMode = "partial";
        using (var tBadSt = new StubTransport((sv, type, _) => type switch
        {
            "HELLO" => new IpcEnvelopeDto("ipc/1.2", "HELLO_ACK", "c", 10, new JsonObject { ["ok"] = true, ["negotiated_version"] = "ipc/1.2", ["server_max_version"] = "ipc/1.2", ["client_version"] = sv, ["supported_schemas"] = new JsonArray("ipc/1.0", "ipc/1.1", "ipc/1.2"), ["capabilities"] = MakeValidCapabilitiesJson(true) }),
            "GET_STATUS" => new IpcEnvelopeDto("ipc/1.2", "STATUS", "c", 11, badStatusMode == "partial"
                ? new JsonObject { ["ok"] = true, ["configured"] = true, ["is_homed"] = true, ["speed_override"] = 1.0, ["runner_state"] = "IDLE", ["operation_mode"] = "MANUAL_T1", ["job_state"] = "EMPTY", ["backend_kind"] = "SIMULATED" }
                : new JsonObject { ["ok"] = true, ["configured"] = true, ["is_homed"] = true, ["speed_override"] = 1.0, ["runner_state"] = "IDLE", ["operation_mode"] = "MANUAL_T1", ["job_state"] = "EMPTY", ["backend_kind"] = "SIMULATED", ["driver_family"] = "SIMULATED_DRIVE", ["execution_model"] = "CYCLIC_SETPOINT", ["hardware_validated"] = true }),
            _ => new IpcEnvelopeDto("ipc/1.2", "ERROR", "c", 12, new JsonObject { ["ok"] = false, ["error_code"] = "UNSUPPORTED_COMMAND" })
        }))
        {
            using var cliBadSt = new ZmtpIpcV11Client(tBadSt, staleTimeoutMs: 250);
            Check(cliBadSt.Connect("inmem://r", "inmem://p", 1000, IpcCodec.SchemaV12).Capabilities is not null);
            var sPart = cliBadSt.PollTelemetrySnapshot();
            Check(sPart.Freshness == ConnectionFreshnessState.StaleTelemetry && cliBadSt.Freshness == ConnectionFreshnessState.StaleTelemetry && sPart.Status is null);
            badStatusMode = "contradictory";
            var sCont = cliBadSt.PollTelemetrySnapshot();
            Check(sCont.Freshness == ConnectionFreshnessState.StaleTelemetry && cliBadSt.Freshness == ConnectionFreshnessState.StaleTelemetry && sCont.Status is null);
        }

        // MockServer StartConfigured=false -> UNCONFIGURED -> SELECT_ROBOT_MODEL -> configured=true; invalid model_id rejected; out-of-range options clamped safely.
        using (var trUnconf = new InMemoryMockTransport(new MockServerOptions(StartConfigured: false, ActiveJoints: 11, ArmDof: 4, JointKindMask11: 0xFFFF)))
        using (var cliUnconf = new ZmtpIpcV11Client(trUnconf))
        {
            var hu = cliUnconf.Connect("inmem://r", "inmem://p", 1000, IpcCodec.SchemaV12);
            Check(hu.Capabilities is { Morphology: { Configured: false, KinematicsFamily: "UNCONFIGURED", ArmDof: 0 }, Process.LaserSeamTracking: false });
            Check(cliUnconf.SendRaw("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = "" }) is { Type: "ERROR", ErrorCode: "INVALID_PAYLOAD" });
            Check(cliUnconf.SendRaw("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = "bad\nmodel" }) is { Type: "ERROR", ErrorCode: "INVALID_PAYLOAD" });
            Check(cliUnconf.SendRaw("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = "robot_package_e2_valid" }) is { Type: "SELECT_ROBOT_MODEL_ACK", IsOk: true });
            var cu = cliUnconf.GetControllerCapabilities();
            Check(cu is not null && cu.Capabilities.Morphology is { Configured: true, ArmDof: 4, NumJoints: 9, NumExternalAxes: 5 } && cu.Capabilities.Morphology.JointKindMask11 < (1u << 9));
        }

        // 2. TCP ZmtpMockServer with SMC606_STREAM backend -> SEGMENT_STREAM, SMC606_IEC, IsSimulation=false, HardwareValidated=false.
        using var srvSmc = new ZmtpMockServer(new MockServerOptions(BackendKind: "SMC606_STREAM"));
        srvSmc.Start();
        using var cliSmc = new ZmtpIpcV11Client(staleTimeoutMs: 500);
        var hSmc = cliSmc.Connect(srvSmc.RepEndpoint, srvSmc.PubEndpoint, 2000, IpcCodec.SchemaV12);
        Check(hSmc.NegotiatedVersion == "ipc/1.2" &&
              hSmc.Capabilities!.Backend is { BackendKind: "SMC606_STREAM", DriverFamily: "SMC606_IEC", ExecutionModel: "SEGMENT_STREAM", IsSimulation: false, HardwareValidated: false });
        var stSmc = cliSmc.PollTelemetrySnapshot();
        Check(stSmc.Status is { HasBackendIdentity: true, BackendKind: "SMC606_STREAM", DriverFamily: "SMC606_IEC", ExecutionModel: "SEGMENT_STREAM", HardwareValidated: false });
        cliSmc.Disconnect();
        Check(cliSmc.LastCapabilities is null);

        // 3. Unknown BackendKind in MockServerOptions fails closed to SIMULATED.
        using var trUnk = new InMemoryMockTransport(new MockServerOptions(BackendKind: "BOGUS_BACKEND"));
        using var cliUnk = new ZmtpIpcV11Client(trUnk);
        var hUnk = cliUnk.Connect("inmem://r", "inmem://p", 1000, IpcCodec.SchemaV12);
        Check(hUnk.Capabilities!.Backend is { BackendKind: "SIMULATED", DriverFamily: "SIMULATED_DRIVE", ExecutionModel: "CYCLIC_SETPOINT", IsSimulation: true, HardwareValidated: false });
    }

    private static void TestLiveCppDaemonIpcV12WireParityIfConfigured()
    {
        string? daemonExe = Environment.GetEnvironmentVariable("ROBOTHMI_DAEMON_EXE");
        string? pkgDir = Environment.GetEnvironmentVariable("ROBOTHMI_PACKAGES_DIR");
        if (string.IsNullOrWhiteSpace(daemonExe) || !File.Exists(daemonExe) || string.IsNullOrWhiteSpace(pkgDir) || !Directory.Exists(pkgDir))
            return;

        string root = Path.Combine(Path.GetTempPath(), $"sdk015_live_{Environment.ProcessId}_{DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()}");
        string jobs = Path.Combine(root, "jobs"), tools = Path.Combine(root, "tools"), data = Path.Combine(root, "data");
        string ready = Path.Combine(root, "ready.json"), stop = Path.Combine(root, "daemon.stop");
        Directory.CreateDirectory(jobs); Directory.CreateDirectory(tools); Directory.CreateDirectory(data);
        bool hasKuka = File.Exists(Path.Combine(pkgDir, "kuka_kr10r1420.yaml"));
        string initModel = hasKuka ? "kuka_kr10r1420" : "robot_package_e2_valid";

        var psi = new ProcessStartInfo(daemonExe)
        {
            WorkingDirectory = Path.GetDirectoryName(daemonExe)!,
            UseShellExecute = false,
            CreateNoWindow = true
        };
        foreach (string a in new[]
        {
            "--rep", "tcp://127.0.0.1:0", "--pub", "tcp://127.0.0.1:0",
            "--packages-dir", pkgDir, "--initial-model", initModel,
            "--jobs-dir", jobs, "--tools-dir", tools, "--data-root", data,
            "--ready-file", ready, "--stop-file", stop,
            "--cycle-sleep-us", "250", "--pub-heartbeat-cycles", "5", "--pub-joint-cycles", "5", "--max-runtime-ms", "60000"
        })
            psi.ArgumentList.Add(a);

        using var proc = Process.Start(psi) ?? throw new InvalidOperationException("Failed to start C++ robotcontroller_daemon");
        try
        {
            var sw = Stopwatch.StartNew();
            while (!File.Exists(ready) && sw.ElapsedMilliseconds < 8000) Thread.Sleep(25);
            Check(File.Exists(ready), "C++ daemon ready.json created");
            var rj = JsonNode.Parse(File.ReadAllText(ready, Encoding.UTF8))!.AsObject();
            string repEp = rj["rep_endpoint"]!.GetValue<string>(), pubEp = rj["pub_endpoint"]!.GetValue<string>();

            // A. Default ipc/1.1 client (D1-A backward compat) negotiates ipc/1.1, sees server_max ipc/1.2 + capabilities.
            using (var cli11 = new ZmtpIpcV11Client(staleTimeoutMs: 1000))
            {
                var h11 = cli11.Connect(repEp, pubEp, 3000);
                Check(h11 is { NegotiatedVersion: "ipc/1.1", ServerMaxVersion: "ipc/1.2", Capabilities: not null } &&
                      h11.SupportedSchemas.Contains("ipc/1.0") && h11.SupportedSchemas.Contains("ipc/1.1") && h11.SupportedSchemas.Contains("ipc/1.2"));
                Check(cli11.LastCapabilities == h11.Capabilities);
                cli11.Disconnect();
                Check(cli11.LastCapabilities is null);
            }

            // B. ipc/1.2 client verifies HELLO_ACK, GET_CONTROLLER_CAPABILITIES, REP GET_STATUS, live PUB STATUS/JOINT_TELEMETRY, and role/mode updates.
            using var cli12 = new ZmtpIpcV11Client(staleTimeoutMs: 1000);
            var h12 = cli12.Connect(repEp, pubEp, 3000, IpcCodec.SchemaV12);
            Check(h12 is { NegotiatedVersion: "ipc/1.2", ServerMaxVersion: "ipc/1.2", Capabilities: not null });
            var caps = h12.Capabilities!;
            Check(caps.Morphology.Configured && caps.Morphology.ActiveModelId == initModel &&
                  caps.Morphology.ArmDof == 6 && caps.Morphology.NumJoints == 6 && caps.Morphology.NumExternalAxes == 0 &&
                  !caps.Morphology.Supports5DofPlusE1 && !caps.Morphology.SupportsLegacy8DofPositionerRpc);
            if (hasKuka)
            {
                Check(caps.Morphology.KinematicsFamily == "URDF_NDOF" && caps.Process.LaserSeamTracking);
            }
            Check(caps.Process is { ArcWelding: true, LiveArcExecutionAuthorized: false, Laser3DProcessing: false, StagedWeldJob: true, HybridBurstIr: true, BoundedAutonomy: true });
            Check(caps.Backend is { BackendKind: "SIMULATED", DriverFamily: "SIMULATED_DRIVE", ExecutionModel: "CYCLIC_SETPOINT", IsSimulation: true, HardwareValidated: false, Cia402SimSupervisionPresent: true });
            Check(caps.ControlAuthority is { RoleModel: "DAEMON_GLOBAL_ROLE", CurrentUserRole: HmiUserRoleWire.Operator, ExclusiveMastershipEnforced: false, StudioAllowlistServerEnforced: true, HardwareSafetyOwned: true, OperationMode: CellOperatingMode.ManualT1, MastershipLeaseSupported: true, MastershipStrictMode: false, MastershipActive: false, MastershipClientId: "", MastershipClientKind: "", MastershipLeaseTtlMs: 0u, MastershipEpoch: 0UL });

            var gcaps = cli12.GetControllerCapabilities();
            Check(gcaps is { SchemaMaxVersion: "ipc/1.2" } && gcaps.Capabilities == caps);

            var snap = cli12.PollTelemetrySnapshot(includeWave78: true);
            Check(snap.Freshness == ConnectionFreshnessState.ConnectedFresh &&
                  snap.Status is { HasBackendIdentity: true, BackendKind: "SIMULATED", DriverFamily: "SIMULATED_DRIVE", ExecutionModel: "CYCLIC_SETPOINT", HardwareValidated: false });

            // Verify live PUB STATUS (ipc/1.0 + 4 flat backend fields) & PUB JOINT_TELEMETRY (ipc/1.1).
            bool sawPubStatus = false, sawPubJoint = false;
            var swPub = Stopwatch.StartNew();
            while (swPub.ElapsedMilliseconds < 4000 && (!sawPubStatus || !sawPubJoint))
            {
                if (!cli12.TryPollPubEvent(out var ev, 50) || ev is null) continue;
                if (!sawPubStatus && ev.Type == "STATUS")
                {
                    sawPubStatus = true;
                    Check(ev.SchemaVersion == "ipc/1.0");
                    var pubSt = IpcCodec.TryReadStatus(ev.Payload);
                    Check(pubSt is { HasBackendIdentity: true, BackendKind: "SIMULATED", DriverFamily: "SIMULATED_DRIVE", ExecutionModel: "CYCLIC_SETPOINT", HardwareValidated: false });
                }
                else if (!sawPubJoint && ev.Type == "JOINT_TELEMETRY")
                {
                    sawPubJoint = true;
                    Check(ev.SchemaVersion == "ipc/1.1");
                }
            }
            Check(sawPubStatus && sawPubJoint, $"Live PUB parity failed: status={sawPubStatus} joint={sawPubJoint}");

            // Role + mode transition reflected live via GET_CONTROLLER_CAPABILITIES.
            Check(cli12.SwitchUserRole(HmiUserRoleWire.Expert, "kuka_expert") == HmiUserRoleWire.Expert);
            Check(cli12.SetOperatingMode(CellOperatingMode.Auto));
            var gcaps2 = cli12.GetControllerCapabilities();
            Check(gcaps2 is not null &&
                  gcaps2.Capabilities.ControlAuthority is { CurrentUserRole: HmiUserRoleWire.Expert, OperationMode: CellOperatingMode.Auto, ExclusiveMastershipEnforced: false, StudioAllowlistServerEnforced: true, HardwareSafetyOwned: true, MastershipLeaseSupported: true, MastershipStrictMode: false, MastershipActive: false });
            Check(cli12.LastCapabilities == gcaps2!.Capabilities);

            cli12.Disconnect();
            Check(cli12.LastCapabilities is null);
            Console.WriteLine("[SDK-015-IPC-CAPS] Live C++ daemon ipc/1.2 wire parity PASSED");
        }
        finally
        {
            try { File.WriteAllText(stop, "stop", Encoding.ASCII); if (!proc.WaitForExit(5000)) { proc.Kill(true); proc.WaitForExit(2000); } } catch { }
            try { if (Directory.Exists(root)) Directory.Delete(root, recursive: true); } catch { }
        }
    }
}
