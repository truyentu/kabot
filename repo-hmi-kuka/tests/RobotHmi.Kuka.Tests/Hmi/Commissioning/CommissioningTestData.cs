using System.IO;
using System.Text.Json;
using System.Text.Json.Nodes;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.Tests.Hmi.Workspace;
using RobotController.UI.Hmi.Commissioning;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.Tests.Hmi.Commissioning;

public static class CommissioningTestData
{
    public static JsonNode Json(bool withD500 = true, string autoState = "IDLE")
    {
        var limAxes = new List<object>
        {
            new { name = "A1", slot = 0, type = "rotary", unit = "deg", source_scope = "MA2010", mech_min = -180.0, mech_max = 180.0, negative = -180.0, positive = 180.0, current = 0.0 },
            new { name = "A2", slot = 1, type = "rotary", unit = "deg", source_scope = "MA2010", mech_min = -105.0, mech_max = 155.0, negative = -105.0, positive = 155.0, current = 0.0 },
            new { name = "A3", slot = 2, type = "rotary", unit = "deg", source_scope = "MA2010", mech_min = -86.0, mech_max = 160.0, negative = -86.0, positive = 160.0, current = 0.0 },
            new { name = "A4", slot = 3, type = "rotary", unit = "deg", source_scope = "MA2010", mech_min = -150.0, mech_max = 150.0, negative = -150.0, positive = 150.0, current = 0.0 },
            new { name = "A5", slot = 4, type = "rotary", unit = "deg", source_scope = "MA2010", mech_min = -135.0, mech_max = 90.0, negative = -135.0, positive = 90.0, current = 0.0 },
            new { name = "A6", slot = 5, type = "rotary", unit = "deg", source_scope = "MA2010", mech_min = -210.0, mech_max = 210.0, negative = -210.0, positive = 210.0, current = 0.0 }
        };
        var masAxes = new List<object>
        {
            new { name = "A1", slot = 0, type = "rotary", unit = "deg", source_scope = "MA2010", state = "MASTERED_SIM", provenance = "SIM_POLICY_BASELINE", cascade_parent = "" },
            new { name = "A2", slot = 1, type = "rotary", unit = "deg", source_scope = "MA2010", state = "MASTERED_SIM", provenance = "SIM_POLICY_BASELINE", cascade_parent = "" },
            new { name = "A3", slot = 2, type = "rotary", unit = "deg", source_scope = "MA2010", state = "MASTERED_SIM", provenance = "SIM_POLICY_BASELINE", cascade_parent = "" },
            new { name = "A4", slot = 3, type = "rotary", unit = "deg", source_scope = "MA2010", state = "MASTERED_SIM", provenance = "SIM_POLICY_BASELINE", cascade_parent = "" },
            new { name = "A5", slot = 4, type = "rotary", unit = "deg", source_scope = "MA2010", state = "MASTERED_SIM", provenance = "SIM_POLICY_BASELINE", cascade_parent = "" },
            new { name = "A6", slot = 5, type = "rotary", unit = "deg", source_scope = "MA2010", state = "MASTERED_SIM", provenance = "SIM_POLICY_BASELINE", cascade_parent = "" }
        };
        if (withD500)
        {
            limAxes.Add(new { name = "E1", slot = 6, type = "rotary", unit = "deg", source_scope = "STATION_R09:positioner_d500", mech_min = -180.0, mech_max = 180.0, negative = -180.0, positive = 180.0, current = 0.0 });
            limAxes.Add(new { name = "E2", slot = 7, type = "rotary", unit = "deg", source_scope = "STATION_R09:positioner_d500", mech_min = -360.0, mech_max = 360.0, negative = -360.0, positive = 360.0, current = 0.0 });
            masAxes.Add(new { name = "E1", slot = 6, type = "rotary", unit = "deg", source_scope = "STATION_R09:positioner_d500", state = "UNMASTERED", provenance = "UNREFERENCED", cascade_parent = "" });
            masAxes.Add(new { name = "E2", slot = 7, type = "rotary", unit = "deg", source_scope = "STATION_R09:positioner_d500", state = "UNMASTERED", provenance = "UNREFERENCED", cascade_parent = "" });
        }

        return JsonNode.Parse(JsonSerializer.Serialize(new
        {
            adapter = "CONFIG_SIM",
            quality = "VALID",
            error = "",
            model_id = "ma2010",
            pose_valid = true,
            limits_version = 1,
            limits_revision = new string('A', 64),
            mastering_version = 1,
            mastering_revision = new string('B', 64),
            software_limits = new
            {
                active = true,
                safety_rated = false,
                axes = limAxes
            },
            auto_detection = new
            {
                state = autoState,
                sample_ticks = autoState == "IDLE" ? 0 : 120,
                motion_ticks = autoState == "IDLE" ? 0 : 45,
                completed_runs = autoState == "IDLE" ? 0 : 1,
                observed_programs = autoState == "IDLE" ? Array.Empty<string>() : new[] { "Seam1" },
                running_extrema = autoState == "RUNNING"
                    ? limAxes.Select((dynamic a) => (object)new { name = (string)a.name, slot = (int)a.slot, unit = (string)a.unit, min = -20.0, current = 5.0, max = 35.0 }).ToArray()
                    : Array.Empty<object>(),
                draft_from_end = autoState == "ENDED_DRAFT"
                    ? limAxes.Select((dynamic a) => (object)new { name = (string)a.name, slot = (int)a.slot, unit = (string)a.unit, min = -20.0, max = 35.0 }).ToArray()
                    : Array.Empty<object>()
            },
            mastering = new
            {
                axes = masAxes,
                audit_log = Array.Empty<object>()
            },
            capabilities = new
            {
                emd_connected = false,
                emd_range_state = "DISCONNECTED",
                emd_range_figure_label = "EMD in reference notch",
                emd_range_table_label = "EMD in mastering range",
                semd_available = false,
                memd_available = false,
                dial_available = false,
                x32_ethercat_available = false,
                mames_hardware_verified = false,
                a6_line_mark_applicable = false,
                load_offset_deviation_deg = (double?)null,
                load_offset_deviation_inc = (double?)null,
                legacy_homing_ignored = true,
                pose_valid_separate_from_mastering = true,
                software_limits_stay_active_when_unmastered = true,
                startup_safety_bypass_available = false,
                profisafe_available = false
            }
        }))!;
    }
}

internal sealed class CommissioningFixture : IDisposable
{
    public long Clock = 0;
    public long Sequence = 10;
    public long ContextRevision = 1;
    private int _revTick = 1;
    public Mock<IIpcClientService> Ipc { get; } = new();
    public HmiSessionContext Session { get; }
    public CommissioningViewModel Vm { get; }
    public JsonNode Facts { get; }
    public List<JsonElement> Requests { get; } = [];
    public TaskCompletionSource<IpcMessage?>? Pending;
    public TaskCompletionSource<IpcMessage?>? PendingSync;
    public bool ApplyReadback = true;

    public CommissioningFixture(string role = "Expert", bool withD500 = true, string autoState = "IDLE", bool withProgram = false)
    {
        object? loadedObj = withProgram
            ? new { loaded_token = "SIM-load-1", program_id = "Seam1", source_sha256 = new string('1', 64), saved_revision = 1, context_revision = 1 }
            : null;
        Facts = JsonNode.Parse(JsonSerializer.Serialize(new
        {
            success = true,
            hmi_api = 1,
            hmi_meta = Meta(),
            driver_name = "FirmwareSimulator",
            role,
            sim_mode = "T1",
            loaded = loadedObj,
            loaded_usable = withProgram,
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
            active_tool_id = "tool_default",
            active_base_id = "world",
            joints = new double[8],
            tcp_in_base = new double[6],
            tools = Array.Empty<object>(),
            bases = Array.Empty<object>(),
            workspace = WorkspaceTestData.Json,
            commissioning = CommissioningTestData.Json(withD500, autoState)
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
        var comm = Facts["commissioning"]!.DeepClone();
        var revHex = (_revTick++).ToString("X").PadLeft(64, 'D');
        string domain = "limits";

        if (op == "COMMISSIONING_LIMITS_SAVE")
        {
            domain = "limits";
            comm["limits_revision"] = revHex;
            var incoming = payload.GetProperty("axes").EnumerateArray().ToArray();
            var arr = comm["software_limits"]!["axes"]!.AsArray();
            for (var i = 0; i < arr.Count; i++)
            {
                arr[i]!["negative"] = incoming[i].GetProperty("negative").GetDouble();
                arr[i]!["positive"] = incoming[i].GetProperty("positive").GetDouble();
            }
            comm["auto_detection"]!["state"] = "IDLE";
            comm["auto_detection"]!["draft_from_end"] = new JsonArray();
        }
        else if (op == "COMMISSIONING_UNMASTER")
        {
            domain = "mastering";
            comm["mastering_revision"] = revHex;
            var axis = payload.GetProperty("axis").GetString()!;
            var casc = CommissioningValidation.PredictUnmasterCascade(axis);
            foreach (var a in comm["mastering"]!["axes"]!.AsArray())
            {
                var name = a!["name"]!.GetValue<string>();
                if (name == axis) { a["state"] = "INVALIDATED_UNMASTER"; a["cascade_parent"] = ""; a["provenance"] = "MANUAL_UNMASTER"; }
                else if (casc.Contains(name)) { a["state"] = "INVALIDATED_CASCADE"; a["cascade_parent"] = axis; a["provenance"] = "WRIST_CASCADE"; }
            }
            var audit = comm["mastering"]!["audit_log"]!.AsArray();
            audit.Add(JsonSerializer.SerializeToNode(new { seq = audit.Count + 1, axis, cascaded_axes = casc, limits_kept_active = true, zero_motion = true, role = "Expert", mode = "T1" }));
        }
        else if (op == "COMMISSIONING_AUTO_START")
        {
            domain = "auto_detection";
            comm["auto_detection"]!["state"] = "RUNNING";
            comm["auto_detection"]!["sample_ticks"] = 10;
            comm["auto_detection"]!["motion_ticks"] = 5;
            var runArr = new JsonArray();
            foreach (var a in comm["software_limits"]!["axes"]!.AsArray())
                runArr.Add(JsonSerializer.SerializeToNode(new { name = a!["name"]!.GetValue<string>(), slot = a["slot"]!.GetValue<int>(), unit = a["unit"]!.GetValue<string>(), min = -30.0, current = 5.0, max = 45.0 }));
            comm["auto_detection"]!["running_extrema"] = runArr;
        }
        else if (op == "COMMISSIONING_AUTO_END")
        {
            domain = "auto_detection";
            comm["auto_detection"]!["state"] = "ENDED_DRAFT";
            var endArr = new JsonArray();
            foreach (var a in comm["software_limits"]!["axes"]!.AsArray())
                endArr.Add(JsonSerializer.SerializeToNode(new { name = a!["name"]!.GetValue<string>(), slot = a["slot"]!.GetValue<int>(), unit = a["unit"]!.GetValue<string>(), min = -30.0, max = 45.0 }));
            comm["auto_detection"]!["draft_from_end"] = endArr;
        }
        else if (op == "COMMISSIONING_AUTO_CANCEL")
        {
            domain = "auto_detection";
            comm["auto_detection"]!["state"] = "IDLE";
            comm["auto_detection"]!["draft_from_end"] = new JsonArray();
        }

        if (ApplyReadback) Facts["commissioning"] = comm.DeepClone();
        var body = new Dictionary<string, object?>
        {
            ["success"] = true,
            ["accepted"] = true,
            ["adapter"] = "CONFIG_SIM",
            ["hmi_meta"] = Meta(),
            ["domain"] = domain,
            ["commissioning"] = comm
        };
        if (domain is "limits" or "mastering") body["revision"] = revHex;
        return new() { Type = "HMI_SIM", Payload = JsonSerializer.SerializeToElement(body) };
    }

    public void Dispose()
    {
        Vm.Dispose();
        Session.Dispose();
    }
}
