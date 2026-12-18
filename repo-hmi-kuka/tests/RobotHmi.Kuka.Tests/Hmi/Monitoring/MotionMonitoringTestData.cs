using System.IO;
using System.Text.Json;
using System.Text.Json.Nodes;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.Tests.Hmi.Workspace;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Monitoring;

namespace RobotController.Tests.Hmi.Monitoring;

public static class MotionMonitoringTestData
{
    public static readonly string SampleProgramSha = new('1', 64);

    public static JsonNode Json(bool withProgram = true, string kcpMonState = "MonOff") =>
        JsonNode.Parse(JsonSerializer.Serialize(new
        {
            adapter = "CONFIG_SIM",
            schema = 1,
            quality = "VALID",
            error = "",
            warmup_revision = new string('A', 64),
            collision_revision = new string('B', 64),
            torque_revision = new string('C', 64),
            warmup = new
            {
                enabled = false,
                warmup_time_min = 30.0,
                cooldown_time_min = 120.0,
                current_limit_pct = 95.0,
                min_factor_pct = 60.0,
                slew_rate_pct_per_s = 5.0
            },
            warmup_telemetry = new
            {
                effective_state = "DISABLED",
                out_of_range_fields = Array.Empty<string>(),
                cold_reset_required = false,
                displayed_pov_pct = 100,
                internal_factor_pct = (double?)null,
                motor_current_sensor_available = false,
                servo_thermal_state = "UNKNOWN",
                eligible_scope = "PTP / PTP-CP in AUT / AUT EXT only (LIN, CIRC, Spline, T1 excluded)",
                live_retiming_supported = false,
                events = new[]
                {
                    new { @class = "MONITORING_ACTIVE", count = 0, status = "UNAVAILABLE" },
                    new { @class = "MONITORING_INACTIVE", count = 0, status = "UNAVAILABLE" },
                    new { @class = "CONTROLLING_ACTIVE", count = 0, status = "UNAVAILABLE" },
                    new { @class = "CONTROLLING_INACTIVE", count = 0, status = "UNAVAILABLE" }
                }
            },
            collision = new
            {
                program_id = withProgram ? "Seam1" : "",
                program_sha256 = withProgram ? SampleProgramSha : "",
                stored_program_sha256 = withProgram ? SampleProgramSha : "",
                invalidation_state = withProgram ? "PINNED_VALID" : "NO_PROGRAM",
                current_line = withProgram ? 5 : 0,
                current_pointer_tm_id = withProgram ? "TM3" : "",
                kcp_mon_state = withProgram ? kcpMonState : "MonOff",
                plc_mon_state = "GRAY_OUTSIDE_AUT_EXT",
                dynamics_feedback_available = false,
                status_color = "RED",
                learning_state = "UNLEARNED_NO_SENSOR",
                stop_reaction_status = "DEFERRED_STOP1_BUG16",
                handler_status = "DEFERRED_TM_USERACTION_M24",
                unmonitored_scopes = new[]
                {
                    "T1 mode",
                    "External axes E1/E2",
                    "HOME / global motions",
                    "Backward motion (BWD)",
                    "Initial ~700 ms motion start"
                },
                blocks = withProgram
                    ? new object[]
                    {
                        new { tm_id = "", line = 2, motion_kind = "PTP", point_name = "HOME", cd_enabled = false, torque_offset = (int?)null, impact_offset = (int?)null, block_state = "HOME_POINT" },
                        new { tm_id = "TM1", line = 3, motion_kind = "PTP", point_name = "P1", cd_enabled = true, torque_offset = (int?)20, impact_offset = (int?)30, block_state = "UNMONITORED_NO_DYNAMICS" },
                        new { tm_id = "TM2", line = 4, motion_kind = "LIN", point_name = "P2", cd_enabled = true, torque_offset = (int?)20, impact_offset = (int?)30, block_state = "UNMONITORED_NO_DYNAMICS" },
                        new { tm_id = "TM3", line = 5, motion_kind = "PTP", point_name = "P1", cd_enabled = true, torque_offset = (int?)20, impact_offset = (int?)30, block_state = "UNMONITORED_NO_DYNAMICS" },
                        new { tm_id = "", line = 6, motion_kind = "LIN", point_name = "P3", cd_enabled = false, torque_offset = (int?)null, impact_offset = (int?)null, block_state = "CD_FALSE" }
                    }
                    : Array.Empty<object>()
            },
            torque = new
            {
                program_id = withProgram ? "Seam1" : "",
                program_sha256 = withProgram ? SampleProgramSha : "",
                axis_limits_pct = new[] { 200, 200, 200, 200, 200, 200 },
                runtime_active_limits_pct = new[] { 200, 200, 200, 200, 200, 200 },
                torqmon_time_ms = 0,
                coll_enable = true,
                torq_diff_pct = new double?[] { null, null, null, null, null, null },
                torq_diff_reset_allowed = false,
                torque_sensor_available = false,
                has_active_limits = false,
                cd_conflict_active = withProgram && kcpMonState == "MonOn",
                last_reset_reason = "INIT"
            }
        }))!;

    public static MonitoringSnapshot Snapshot(bool withProgram = true, string kcpMonState = "MonOff")
    {
        Assert.True(
            MotionMonitoringValidation.TryParse(
                JsonSerializer.SerializeToElement(Json(withProgram, kcpMonState)),
                out var snap,
                out var err),
            err);
        return snap!;
    }
}

internal sealed class MotionMonitoringFixture : IDisposable
{
    public long Clock;
    public long Sequence = 10;
    public long ContextRevision = 1;
    private int _revTick = 1;
    public Mock<IIpcClientService> Ipc { get; } = new();
    public HmiSessionContext Session { get; }
    public MotionMonitoringViewModel Vm { get; }
    public JsonNode Facts { get; }
    public List<JsonElement> Requests { get; } = [];
    public TaskCompletionSource<IpcMessage?>? Pending;
    public TaskCompletionSource<IpcMessage?>? PendingSync;
    public Action<JsonElement>? OnSyncRequested;
    public bool ApplyReadback = true;

    public MotionMonitoringFixture(string role = "Expert", bool withProgram = false, string kcpMonState = "MonOff")
    {
        object? loadedObj = withProgram
            ? new
            {
                loaded_token = "SIM-load-1",
                program_id = "Seam1",
                source_sha256 = MotionMonitoringTestData.SampleProgramSha,
                saved_revision = 1,
                context_revision = 1
            }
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
            current_line = withProgram ? 5 : 0,
            model_id = "ma2010",
            active_tool_id = "tool_default",
            active_base_id = "world",
            joints = new double[8],
            tcp_in_base = new double[6],
            tools = Array.Empty<object>(),
            bases = Array.Empty<object>(),
            workspace = WorkspaceTestData.Json,
            monitoring = MotionMonitoringTestData.Json(withProgram, kcpMonState)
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
            OnSyncRequested?.Invoke(payload);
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
        var mon = Facts["monitoring"]!.DeepClone();
        var revHex = (_revTick++).ToString("X").PadLeft(64, 'E');
        string domain;
        if (op == "WARMUP_POLICY_SAVE")
        {
            domain = "warmup";
            var w = JsonNode.Parse(payload.GetProperty("warmup").GetRawText())!;
            var wasEnabled = mon["warmup"]!["enabled"]!.GetValue<bool>();
            var nextEnabled = w["enabled"]!.GetValue<bool>();
            mon["warmup"] = w;
            mon["warmup_revision"] = revHex;
            var oor = new JsonArray();
            if (w["warmup_time_min"]!.GetValue<double>() <= 0) oor.Add("warmup_time_min");
            if (w["cooldown_time_min"]!.GetValue<double>() <= 0) oor.Add("cooldown_time_min");
            var curr = w["current_limit_pct"]!.GetValue<double>();
            if (curr <= 0 || curr > 100) oor.Add("current_limit_pct");
            var mf = w["min_factor_pct"]!.GetValue<double>();
            if (mf < 0 || mf > 100) oor.Add("min_factor_pct");
            if (w["slew_rate_pct_per_s"]!.GetValue<double>() <= 0) oor.Add("slew_rate_pct_per_s");
            mon["warmup_telemetry"]!["out_of_range_fields"] = oor;
            mon["warmup_telemetry"]!["effective_state"] = !nextEnabled ? "DISABLED" : (oor.Count > 0 ? "INACTIVE_OUT_OF_RANGE" : "ARMED_CONFIG_ONLY");
            if (!wasEnabled && nextEnabled) mon["warmup_telemetry"]!["cold_reset_required"] = true;
            else if (!nextEnabled) mon["warmup_telemetry"]!["cold_reset_required"] = false;
        }
        else if (op == "COLLISION_OFFSET_SAVE")
        {
            domain = "collision";
            mon["collision_revision"] = revHex;
            mon["collision"]!["invalidation_state"] = "PINNED_VALID";
            foreach (var off in payload.GetProperty("offsets").EnumerateArray())
            {
                var tmId = off.GetProperty("tm_id").GetString();
                foreach (var b in mon["collision"]!["blocks"]!.AsArray())
                {
                    if (b!["tm_id"]!.GetValue<string>() == tmId)
                    {
                        b["torque_offset"] = off.GetProperty("torque_offset").GetInt32();
                        b["impact_offset"] = off.GetProperty("impact_offset").GetInt32();
                    }
                }
            }
        }
        else if (op == "COLLISION_TOGGLE_KCP")
        {
            domain = "collision";
            mon["collision_revision"] = revHex;
            var nextState = payload.GetProperty("kcp_mon_state").GetString()!;
            mon["collision"]!["kcp_mon_state"] = nextState;
            mon["torque"]!["cd_conflict_active"] = nextState == "MonOn";
        }
        else
        {
            domain = "torque";
            mon["torque_revision"] = revHex;
            var t = payload.GetProperty("torque");
            var limNode = JsonNode.Parse(t.GetProperty("axis_limits_pct").GetRawText())!;
            mon["torque"]!["axis_limits_pct"] = limNode.DeepClone();
            mon["torque"]!["runtime_active_limits_pct"] = limNode.DeepClone();
            mon["torque"]!["torqmon_time_ms"] = t.GetProperty("torqmon_time_ms").GetInt32();
            mon["torque"]!["coll_enable"] = t.GetProperty("coll_enable").GetBoolean();
            mon["torque"]!["has_active_limits"] = t.GetProperty("axis_limits_pct").EnumerateArray().Any(v => v.GetInt32() < 200);
            mon["torque"]!["last_reset_reason"] = "SAVED";
        }
        if (ApplyReadback) Facts["monitoring"] = mon.DeepClone();
        return new()
        {
            Type = "HMI_SIM",
            Payload = JsonSerializer.SerializeToElement(new
            {
                success = true,
                accepted = true,
                adapter = "CONFIG_SIM",
                hmi_meta = Meta(),
                domain,
                revision = revHex,
                monitoring = mon
            })
        };
    }

    public void Dispose()
    {
        Vm.Dispose();
        Session.Dispose();
    }
}
