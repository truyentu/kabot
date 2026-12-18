using System.IO;
using System.Text.Json;
using System.Text.Json.Nodes;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.Tests.Hmi.Workspace;
using RobotController.UI.Hmi.ExternalCalibration;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.Tests.Hmi.ExternalCalibration;

public static class ExternalCalibrationTestData
{
    public static JsonNode StationJson(
        string savedRev = "cccccccccccccccccccccccccccccccccccccccccccccccccccccccccccccccc",
        string appliedRev = "cccccccccccccccccccccccccccccccccccccccccccccccccccccccccccccccc",
        string d500RootRev = "1111111111111111111111111111111111111111111111111111111111111111",
        bool d500OffsetValid = false) =>
        JsonNode.Parse(JsonSerializer.Serialize(new
        {
            adapter = "CONFIG_SIM",
            catalog_revision = "cat_rev_1",
            error = "",
            saved_revision = savedRev,
            applied_revision = appliedRev,
            execution_ready = true,
            units = new object[]
            {
                new
                {
                    id = "positioner_d500",
                    name = "D500 Positioner",
                    type = "positioner_2axis",
                    registry_active = false,
                    config_supported = true,
                    axes = new object[]
                    {
                        new { slot = 6, name = "E1", type = "rotary", unit = "deg", min = -135.0, max = 135.0 },
                        new { slot = 7, name = "E2", type = "rotary", unit = "deg", min = -360.0, max = 360.0 }
                    }
                },
                new
                {
                    id = "turntable_1",
                    name = "Turntable 1-Axis",
                    type = "turntable",
                    registry_active = false,
                    config_supported = true,
                    axes = new object[]
                    {
                        new { slot = 6, name = "E1", type = "rotary", unit = "deg", min = -360.0, max = 360.0 }
                    }
                },
                new
                {
                    id = "track_custom_1",
                    name = "Linear Track E1",
                    type = "linear_track",
                    registry_active = false,
                    config_supported = true,
                    axes = new object[]
                    {
                        new { slot = 6, name = "E1", type = "linear", unit = "mm", min = 0.0, max = 5000.0 }
                    }
                }
            },
            saved = new
            {
                schema = 1,
                station_id = "CELL_SIM_01",
                version = 1,
                catalog_revision = "cat_rev_1",
                included = Array.Empty<string>(),
                policy = "INDEPENDENT",
                unit_id = "",
                frames = new Dictionary<string, object>
                {
                    ["positioner_d500"] = new
                    {
                        root_parent = "WORLD",
                        root = new[] { 1500.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
                        root_revision = d500RootRev,
                        root_provenance = "CONFIG_NUMERIC",
                        offset_parent = "EXTERNAL_FLANGE",
                        offset = d500OffsetValid ? new[] { 25.4, -12.8, 85.0, 45.0, -6.0, 3.5 } : null,
                        offset_root_revision = d500OffsetValid ? d500RootRev : "",
                        offset_valid = d500OffsetValid
                    },
                    ["turntable_1"] = new
                    {
                        root_parent = "WORLD",
                        root = new[] { 1000.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
                        root_revision = "2222222222222222222222222222222222222222222222222222222222222222",
                        root_provenance = "CONFIG_NUMERIC",
                        offset_parent = "EXTERNAL_FLANGE",
                        offset = (double[]?)null,
                        offset_root_revision = "",
                        offset_valid = false
                    }
                }
            },
            applied = new
            {
                schema = 1,
                station_id = "CELL_SIM_01",
                version = 1,
                catalog_revision = "cat_rev_1",
                included = Array.Empty<string>(),
                policy = "INDEPENDENT",
                unit_id = ""
            }
        }))!;

    public static JsonNode ExternalCalibJson(long version = 1, string? revision = null) =>
        JsonNode.Parse(JsonSerializer.Serialize(new
        {
            adapter = "CONFIG_SIM",
            initialized = true,
            error = "",
            version,
            revision = revision ?? new string('D', 64),
            policy_revision = new string('E', 64),
            tolerances = new
            {
                min_tool_distance_mm = 8.0,
                min_base_distance_mm = 50.0,
                min_angle_deg = 2.5,
                max_error_mm = 5.0
            },
            fixed_tools = new object[]
            {
                new
                {
                    id = "fixed_tool_1",
                    slot = 1,
                    name = "Stationary Torch 1",
                    parent_frame = "WORLD",
                    pose = new[] { 800.0, -150.0, 420.0, 90.0, 0.0, 0.0 },
                    xyz_known = true,
                    abc_known = true,
                    abc_mode = "CONFIG_DEFAULT",
                    provenance = "CONFIG_DEFAULT",
                    revision = new string('1', 64)
                },
                new
                {
                    id = "fixed_tool_2",
                    slot = 2,
                    name = "Fixed Adhesive Nozzle 2",
                    parent_frame = "WORLD",
                    pose = new[] { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
                    xyz_known = false,
                    abc_known = false,
                    abc_mode = "UNSET",
                    provenance = "UNSET",
                    revision = new string('2', 64)
                }
            },
            carried_workpieces = new object[]
            {
                new
                {
                    id = "workpiece_flange_1",
                    slot = 1,
                    name = "Carried Coupon 1",
                    parent_frame = "ROBOT_FLANGE",
                    pose = new[] { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
                    xyz_known = false,
                    abc_known = false,
                    method = "UNSET",
                    provenance = "UNSET",
                    fixed_tool_id = "fixed_tool_1",
                    fixed_tool_revision = "",
                    fixed_tool_valid = false,
                    rms_mm = (double?)null,
                    max_error_mm = (double?)null,
                    revision = new string('3', 64)
                }
            },
            external_tools = new object[]
            {
                new
                {
                    id = "ext_tool_1",
                    slot = 1,
                    name = "D500 External Tool 1",
                    parent_frame = "EXTERNAL_FLANGE",
                    unit_id = "positioner_d500",
                    pose = new[] { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 },
                    xyz_known = false,
                    abc_known = false,
                    abc_mode = "UNSET",
                    provenance = "UNSET",
                    root_revision = "",
                    root_valid = false,
                    revision = new string('4', 64)
                }
            },
            pin_configs = new Dictionary<string, object>
            {
                ["positioner_d500"] = new
                {
                    unit_id = "positioner_d500",
                    sysvar = "$ET1_TPINFL",
                    parent_frame = "EXTERNAL_FLANGE",
                    pin_mm = new[] { 250.0, 0.0, 120.0 },
                    provenance = "CONFIG_DEFAULT",
                    revision = new string('5', 64)
                },
                ["turntable_1"] = new
                {
                    unit_id = "turntable_1",
                    sysvar = "$ET2_TPINFL",
                    parent_frame = "EXTERNAL_FLANGE",
                    pin_mm = new[] { 200.0, 0.0, 80.0 },
                    provenance = "CONFIG_DEFAULT",
                    revision = new string('6', 64)
                }
            },
            linear_unit = new
            {
                unit_id = "track_custom_1",
                name = "Linear Track E1",
                sysvar = "$ET1_TFLA3",
                parent_frame = "ERSYSROOT",
                axis_range_mm = new[] { 0.0, 5000.0 },
                rail_sign = 1,
                pose_tfla3 = new[] { 0.0, 0.0, 356.0, 0.0, 0.0, 0.0 },
                xyz_known = true,
                abc_known = true,
                provenance = "CONFIG_DEFAULT",
                rms_mm = (double?)null,
                max_error_mm = (double?)null,
                roll_observable = false,
                drift_jog_supported = false,
                base0_status = "LOCKED_R06_NO_REWRITE",
                revision = new string('7', 64)
            },
            capabilities = new
            {
                tool_direction = "#X",
                tool_direction_mutable = false,
                spline_supported = false,
                ipo_mode_tcp_supported = false,
                external_jog_supported = false,
                base0_auto_rewrite_supported = false,
                fixed_tool_supported = true,
                carried_workpiece_supported = true,
                measured_root_4pin_supported = true,
                nonzero_e_offset_supported = true,
                external_tool_supported = true,
                rail_robroot_supported = true
            },
            session = (object?)null
        }))!;
}

internal sealed class ExternalCalibrationFixture : IDisposable
{
    public long Clock = 0;
    public long Sequence = 30;
    public long ContextRevision = 1;
    private int _revTick = 1;

    public Mock<IIpcClientService> Ipc { get; } = new();
    public HmiSessionContext Session { get; }
    public ExternalCalibrationViewModel Vm { get; }
    public JsonNode Facts { get; }
    public List<JsonElement> Requests { get; } = [];
    public TaskCompletionSource<IpcMessage?>? Pending;
    public TaskCompletionSource<IpcMessage?>? PendingSync;
    public string? RejectNextMessage;

    public ExternalCalibrationFixture(string role = "Expert", string mode = "T1")
    {
        Facts = JsonNode.Parse(JsonSerializer.Serialize(new
        {
            success = true,
            hmi_api = 1,
            hmi_meta = Meta(),
            driver_name = "FirmwareSimulator",
            role,
            sim_mode = mode,
            loaded = (object?)null,
            loaded_usable = false,
            worker_active = false,
            jog_moving = false,
            pose_valid = true,
            virtual_enable = false,
            start_held = false,
            execution_state = "IDLE",
            run_token = "",
            hold_token = "",
            jog_error = "",
            phase = "NONE",
            sample_frame = "TCP_IN_BASE",
            stop_fence = 0,
            jog_fence = 0,
            current_line = 0,
            model_id = "ma2010",
            active_tool_id = "welding_torch",
            active_tool_name = "MIG Welding Torch",
            active_base_id = "welding_table",
            active_base_name = "Welding Table",
            joints = new double[8],
            tcp_in_base = new double[6],
            tools = new object[]
            {
                new { id = "welding_torch", name = "MIG Welding Torch", xyz_known = true, abc_known = true, revision = new string('9', 64) },
                new { id = "gripper_2finger", name = "2-Finger Gripper", xyz_known = true, abc_known = true, revision = new string('8', 64) }
            },
            bases = Array.Empty<object>(),
            workspace = WorkspaceTestData.Json,
            station = ExternalCalibrationTestData.StationJson(),
            external_calibration = ExternalCalibrationTestData.ExternalCalibJson()
        }))!;

        Session = new(Ipc.Object, new(HmiMode.Approved, HmiBackendKind.CoreSim, Path.GetTempPath(), "a", "b"), a => a(), new(() => Clock));
        Session.State.BeginConnection();
        Session.State.Accept("status", Meta(), JsonSerializer.SerializeToElement(new { ready = true }), true);
        Publish();

        Ipc.Setup(x => x.SendHmiRequestAsync("HMI_SIM", It.IsAny<object>(), It.IsAny<CancellationToken>()))
            .Returns((string _, object payload, CancellationToken _) => Reply(JsonSerializer.SerializeToElement(payload)));
        Vm = new(Session, new(() => Clock));
    }

    public HmiMetadata Meta() => new()
    {
        Schema = 1,
        SourceSession = "SIM",
        SourceSequence = ++Sequence,
        ContextRevision = ContextRevision,
        CapabilityRevision = 1,
        Quality = "VALID"
    };

    public void Publish()
    {
        var meta = Meta();
        Facts["hmi_meta"] = JsonSerializer.SerializeToNode(meta);
        Session.State.Accept("hmi", meta, JsonSerializer.SerializeToElement(Facts));
    }

    public IpcMessage SyncMessage()
    {
        Facts["hmi_meta"] = JsonSerializer.SerializeToNode(Meta());
        return new() { Type = "HMI_SIM", Payload = JsonSerializer.SerializeToElement(Facts) };
    }

    private Task<IpcMessage?> Reply(JsonElement payload)
    {
        Requests.Add(payload.Clone());
        var op = payload.GetProperty("op").GetString()!;
        if (op == "SYNC")
        {
            if (PendingSync != null) return PendingSync.Task;
            return Task.FromResult<IpcMessage?>(SyncMessage());
        }
        if (Pending != null) return Pending.Task;
        if (RejectNextMessage != null)
        {
            var err = RejectNextMessage;
            RejectNextMessage = null;
            return Task.FromResult<IpcMessage?>(new()
            {
                Type = "HMI_SIM",
                Payload = JsonSerializer.SerializeToElement(new { success = false, accepted = false, error = err, hmi_meta = Meta() })
            });
        }

        if (op is "EXT_CAL_NUMERIC_SAVE" or "EXT_CAL_PIN_SAVE" or "EXT_CAL_SAVE")
        {
            var nextVer = Facts["external_calibration"]!["version"]!.GetValue<long>() + 1;
            var nextRev = (++_revTick).ToString("X").PadLeft(64, 'F');
            Facts["external_calibration"]!["version"] = nextVer;
            Facts["external_calibration"]!["revision"] = nextRev;
            if (op == "EXT_CAL_NUMERIC_SAVE" &&
                payload.GetProperty("target_kind").GetString() == "FIXED_TOOL_NUMERIC")
            {
                var pose = payload.GetProperty("pose");
                Facts["external_calibration"]!["fixed_tools"]![0]!["name"] = payload.GetProperty("name").GetString();
                Facts["external_calibration"]!["fixed_tools"]![0]!["pose"] = JsonNode.Parse(pose.GetRawText());
            }
            return Task.FromResult<IpcMessage?>(new()
            {
                Type = "HMI_SIM",
                Payload = JsonSerializer.SerializeToElement(new
                {
                    success = true,
                    accepted = true,
                    domain = "external_calibration",
                    version = nextVer,
                    revision = nextRev,
                    hmi_meta = Meta()
                })
            });
        }

        return Task.FromResult<IpcMessage?>(new()
        {
            Type = "HMI_SIM",
            Payload = JsonSerializer.SerializeToElement(new { success = true, accepted = true, token = "tok-1", required = 2, hmi_meta = Meta() })
        });
    }

    public void Dispose()
    {
        Vm.Dispose();
        Session.Dispose();
    }
}
