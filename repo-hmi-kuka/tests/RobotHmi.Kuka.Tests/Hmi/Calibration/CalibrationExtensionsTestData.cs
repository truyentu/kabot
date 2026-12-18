using System.IO;
using System.Text.Json;
using System.Text.Json.Nodes;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.Tests.Hmi.Workspace;
using RobotController.UI.Hmi.Calibration;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.Tests.Hmi.Calibration;

public static class CalibrationExtensionsTestData
{
    public static JsonNode PolicyJson(
        double minTool = 8.0,
        double minBase = 50.0,
        double minAngle = 2.5,
        double maxError = 5.0,
        long version = 1,
        string? revision = null) =>
        JsonNode.Parse(JsonSerializer.Serialize(new
        {
            adapter = "CONFIG_SIM",
            initialized = true,
            error = "",
            version,
            revision = revision ?? new string('C', 64),
            tolerances = new
            {
                min_tool_distance_mm = minTool,
                min_base_distance_mm = minBase,
                min_angle_deg = minAngle,
                max_error_mm = maxError
            },
            defaults = new
            {
                min_tool_distance_mm = 8.0,
                min_base_distance_mm = 50.0,
                min_angle_deg = 2.5,
                max_error_mm = 5.0
            },
            ranges = new
            {
                distance_min_mm = 0.0,
                distance_max_mm = 200.0,
                angle_min_deg = 0.0,
                angle_max_deg = 360.0
            },
            capabilities = new
            {
                config_sim_only = true,
                physical_metrology_certified = false,
                fixed_tool_supported = false,
                rail_robroot_supported = false,
                measured_root_supported = false,
                external_tool_supported = false,
                nonzero_e_capture_supported = false,
                legacy_six_point_aliased = false,
                legacy_four_point_aliased = false
            }
        }))!;
}

internal sealed class CalibrationExtensionsFixture : IDisposable
{
    public long Clock = 0;
    public long Sequence = 20;
    public long ContextRevision = 1;
    private int _revTick = 1;

    public Mock<IIpcClientService> Ipc { get; } = new();
    public HmiSessionContext Session { get; }
    public CalibrationExtensionsViewModel Vm { get; }
    public JsonNode Facts { get; }
    public List<JsonElement> Requests { get; } = [];
    public TaskCompletionSource<IpcMessage?>? Pending;
    public TaskCompletionSource<IpcMessage?>? PendingSync;
    public bool ApplyReadback = true;
    public string? RejectNextMessage;

    public CalibrationExtensionsFixture(
        string role = "Expert",
        string mode = "T1",
        double minTool = 8.0,
        double minBase = 50.0,
        double minAngle = 2.5,
        double maxError = 5.0)
    {
        var toolRev1 = new string('1', 64);
        var toolRev2 = new string('2', 64);
        var baseRev1 = new string('3', 64);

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
            active_tool_name = "Welding Torch",
            active_base_id = "welding_table",
            active_base_name = "Welding Table",
            joints = new double[8],
            tcp_in_base = new double[6],
            tools = new object[]
            {
                new { id = "welding_torch", name = "Welding Torch", revision = toolRev1, provenance = "CATALOG_SEED", xyz_known = true, abc_known = true, data = new { tcp = new { x = 120.0, y = 0.0, z = 230.0, rx = 0.0, ry = 45.0, rz = 0.0 } } },
                new { id = "gripper_2finger", name = "Gripper 2F", revision = toolRev2, provenance = "CATALOG_SEED", xyz_known = true, abc_known = true, data = new { tcp = new { x = 23.0, y = -17.0, z = 231.0, rx = 0.0, ry = 0.0, rz = 0.0 } } }
            },
            bases = new object[]
            {
                new { id = "welding_table", name = "Welding Table", revision = baseRev1, provenance = "CATALOG_SEED", xyz_known = true, abc_known = true, frame = new { x = 120.0, y = -80.0, z = 250.0, rx = 0.0, ry = 0.0, rz = 0.0 } }
            },
            workspace = WorkspaceTestData.Json,
            calibration_policy = CalibrationExtensionsTestData.PolicyJson(minTool, minBase, minAngle, maxError)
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

    private Task<IpcMessage?> Reply(JsonElement payload)
    {
        Requests.Add(payload.Clone());
        var op = payload.GetProperty("op").GetString();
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
            return Task.FromResult<IpcMessage?>(new IpcMessage
            {
                Type = "HMI_SIM",
                Payload = JsonSerializer.SerializeToElement(new { success = false, error = err })
            });
        }
        return Task.FromResult<IpcMessage?>(Acceptance(payload));
    }

    public IpcMessage SyncMessage()
    {
        Facts["hmi_meta"] = JsonSerializer.SerializeToNode(Meta());
        return new() { Type = "HMI_SIM", Payload = JsonSerializer.SerializeToElement(Facts) };
    }

    public IpcMessage Acceptance(JsonElement payload)
    {
        var op = payload.GetProperty("op").GetString()!;
        var pol = Facts["calibration_policy"]!.DeepClone();
        var revHex = (_revTick++).ToString("X").PadLeft(64, 'E');

        if (op == "CAL_POLICY_SAVE")
        {
            var t = payload.GetProperty("tolerances");
            pol["version"] = pol["version"]!.GetValue<long>() + 1;
            pol["revision"] = revHex;
            pol["tolerances"]!["min_tool_distance_mm"] = t.GetProperty("min_tool_distance_mm").GetDouble();
            pol["tolerances"]!["min_base_distance_mm"] = t.GetProperty("min_base_distance_mm").GetDouble();
            pol["tolerances"]!["min_angle_deg"] = t.GetProperty("min_angle_deg").GetDouble();
            pol["tolerances"]!["max_error_mm"] = t.GetProperty("max_error_mm").GetDouble();
        }

        if (ApplyReadback) Facts["calibration_policy"] = pol.DeepClone();
        return new()
        {
            Type = "HMI_SIM",
            Payload = JsonSerializer.SerializeToElement(new
            {
                success = true,
                accepted = true,
                domain = "policy",
                revision = revHex,
                hmi_meta = Meta(),
                calibration_policy = pol
            })
        };
    }

    public void Dispose()
    {
        Vm.Dispose();
        Session.Dispose();
    }
}
