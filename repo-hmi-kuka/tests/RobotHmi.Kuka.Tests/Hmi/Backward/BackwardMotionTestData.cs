using System.IO;
using System.Text.Json;
using System.Text.Json.Nodes;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.Tests.Hmi.Workspace;
using RobotController.UI.Hmi.Backward;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.Tests.Hmi.Backward;

public static class BackwardMotionTestData
{
    public static JsonNode BackwardConfigJson(
        long savedVersion = 1,
        string? savedRev = null,
        bool savedEnable = true,
        int savedMovements = 30,
        bool savedWarning = false,
        long reloadedVersion = 1,
        string? reloadedRev = null,
        bool reloadedEnable = true,
        int reloadedMovements = 30,
        bool reloadedWarning = false,
        bool forwardCycle = false,
        string latchState = "IDLE",
        string dryrunOutcome = "NONE",
        bool programSelected = false,
        int eligibleMotions = 0,
        int excludedStmts = 0)
    {
        var sRev = savedRev ?? new string('A', 64);
        var rRev = reloadedRev ?? sRev;
        bool pendingReload = sRev != rRev;
        string Xml(bool en, int mv, bool bw) =>
            $"<BACKWARD_STEP ENABLE=\"{(en ? "true" : "false")}\" MOVEMENTS=\"{mv}\" BACKWARD_WARNING=\"{(bw ? "true" : "false")}\"/>";

        return JsonNode.Parse(JsonSerializer.Serialize(new
        {
            adapter = "CONFIG_SIM",
            storage_file = "HmiBackward/backward_config.yaml",
            error = "",
            saved_version = savedVersion,
            saved_revision = sRev,
            reloaded_version = reloadedVersion,
            reloaded_revision = rRev,
            pending_cold_reload = pendingReload,
            activation_state = pendingReload ? "PENDING_COLD_START_RELOAD" : "IN_SYNC_COLD_BOOT",
            saved = new
            {
                enable = savedEnable,
                movements = savedMovements,
                backward_warning = savedWarning,
                explicit_override_present = savedMovements != 30 || !savedEnable || savedWarning,
                krc_xml_preview = Xml(savedEnable, savedMovements, savedWarning)
            },
            reloaded = new
            {
                enable = reloadedEnable,
                movements = reloadedMovements,
                backward_warning = reloadedWarning,
                explicit_override_present = reloadedMovements != 30 || !reloadedEnable || reloadedWarning,
                krc_xml_preview = Xml(reloadedEnable, reloadedMovements, reloadedWarning)
            },
            defaults = new
            {
                enable = true,
                movements = 30,
                backward_warning = false,
                krc_xml_preview = Xml(true, 30, false)
            },
            fig_6_20_example = new
            {
                enable = true,
                movements = 20,
                backward_warning = true,
                krc_xml_preview = Xml(true, 20, true),
                note = "KSS 8.3 Fig. 6-20 XML snippet example (not system default)"
            },
            capabilities = new
            {
                config_sim_only = true,
                cold_start_reload_sim_supported = true,
                runtime_backward_execution_supported = false,
                legacy_executor_backward_bridged = false,
                tech_package_fault_reverse_included = false,
                collision_detection_during_backward = false,
                vendor_krc_xml_touched = false,
                deferred_runtime_gate = "M15 (KSS 8.3 §8.12 PDF 270ff)"
            },
            warning_dryrun = new
            {
                forward_cycle_observed = forwardCycle,
                warning_latch_state = latchState,
                last_dryrun_outcome = dryrunOutcome,
                warning_message = latchState == "WARNING_LATCHED_PENDING_ACK" ? "Caution! Robot is moving backwards." : "",
                kss_warning_text = "Caution! Robot is moving backwards.",
                dryrun_count = 0L,
                ack_count = 0L,
                motion_dispatched = false,
                replayed_prior_press = false
            },
            program_eligibility = new
            {
                program_selected = programSelected,
                loaded_program_id = programSelected ? "WELD_BWD.src" : "",
                execution_state = programSelected ? "COMPLETED" : "IDLE",
                eligible_motion_count = eligibleMotions,
                excluded_non_motion_count = excludedStmts,
                approx_or_spline_or_circ_count = 0,
                effective_buffer_cap = reloadedEnable ? Math.Min(eligibleMotions, reloadedMovements) : 0,
                legacy_undo_stack_capacity = 1000,
                legacy_executor_can_backward = programSelected,
                runtime_execution_blocked = true
            },
            fence_reasons = new object[]
            {
                new { id = "FENCE_1_UNIT_FRAME_BUG", title = "Joint-deg vs Cartesian-mm PointExpr mismatch", source_ref = "MotionStep.cpp:1708 / Executor.cpp:1147", detail = "prevPosition stores 8 joint deg while backward() builds Cartesian PointExpr mm.", status = "BLOCKED_UNSAFE" },
                new { id = "FENCE_2_ALL_STMT_UNDO_STACK", title = "1000-entry all-statement undo stack vs 0..60 motion buffer", source_ref = "Executor.hpp:296 / KSS 8.3 §6.16", detail = "Legacy stack records non-motion statements.", status = "M15_PENDING" },
                new { id = "FENCE_3_BLEND_CIRC_SPLINE", title = "Unreversed CIRC, SPLINE, and C_DIS/C_PTP geometry", source_ref = "Executor.cpp:1145", detail = "Synthetic target lacks CIRC/SPLINE/blend reversal.", status = "M15_PENDING" },
                new { id = "FENCE_4_TOOL_BASE_R09_EXT", title = "Missing $TOOL/$BASE revision & R09 E1/E2 snapshot fence", source_ref = "R08 / R09", detail = "Snapshot omits Tool/Base revisions and external axes.", status = "M15_PENDING" },
                new { id = "FENCE_5_IO_SIDE_EFFECTS", title = "I/O bus & weld side-effect divergence", source_ref = "R11 SIM-map-r1", detail = "outputs[128] diverges from shared IOManager.", status = "M15_PENDING" },
                new { id = "FENCE_6_IPC_NO_T1_HOLD_LEASE", title = "Legacy IPC BACKWARD_STEP bypasses T1 250 ms hold lease", source_ref = "IpcProgram.cpp:481", detail = "Missing T1 250ms hold lease and stop_fence.", status = "HARD_FENCED" },
                new { id = "FENCE_7_COLLISION_CD_OFF", title = "Collision detection (CD) inactive during backward motion", source_ref = "KSS 8.3 §6.14 PDF 181", detail = "CD suppression during backward deferred to M15.", status = "M15_PENDING" }
            }
        }))!;
    }
}

internal sealed class BackwardMotionFixture : IDisposable
{
    public long Clock = 0;
    public long Sequence = 40;
    public long ContextRevision = 1;
    private int _revTick = 1;

    public Mock<IIpcClientService> Ipc { get; } = new();
    public HmiSessionContext Session { get; }
    public BackwardMotionViewModel Vm { get; }
    public JsonNode Facts { get; }
    public List<JsonElement> Requests { get; } = [];
    public TaskCompletionSource<IpcMessage?>? Pending;
    public TaskCompletionSource<IpcMessage?>? PendingSync;
    public bool ApplyReadback = true;
    public string? RejectNextMessage;

    public BackwardMotionFixture(string role = "Expert", string mode = "T1")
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
            tools = Array.Empty<object>(),
            bases = Array.Empty<object>(),
            workspace = WorkspaceTestData.Json,
            backward_config = BackwardMotionTestData.BackwardConfigJson()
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
            return Task.FromResult<IpcMessage?>(new IpcMessage
            {
                Type = "HMI_SIM",
                Payload = JsonSerializer.SerializeToElement(new { success = false, accepted = false, error = err })
            });
        }
        return Task.FromResult<IpcMessage?>(HandleOp(op, payload));
    }

    private IpcMessage HandleOp(string op, JsonElement payload)
    {
        var reqId = payload.TryGetProperty("request_id", out var rid) ? rid.GetString() ?? "" : "";
        var bwd = Facts["backward_config"]!.DeepClone().AsObject();

        if (op == "BACKWARD_CONFIG_SAVE")
        {
            var nextRev = (_revTick++).ToString("X").PadLeft(64, 'B');
            bool reset = payload.TryGetProperty("reset_to_defaults", out var rEl) && rEl.ValueKind == JsonValueKind.True;
            bool en = true;
            int mv = 30;
            bool bw = false;
            if (!reset)
            {
                var pol = payload.GetProperty("policy");
                en = pol.GetProperty("enable").GetBoolean();
                mv = pol.GetProperty("movements").GetInt32();
                bw = pol.GetProperty("backward_warning").GetBoolean();
            }
            var reloadedObj = bwd["reloaded"]!.AsObject();
            var rRev = bwd["reloaded_revision"]!.GetValue<string>();
            var rVer = bwd["reloaded_version"]!.GetValue<long>();
            var nextNode = BackwardMotionTestData.BackwardConfigJson(
                savedVersion: bwd["saved_version"]!.GetValue<long>() + 1,
                savedRev: nextRev,
                savedEnable: en,
                savedMovements: mv,
                savedWarning: bw,
                reloadedVersion: rVer,
                reloadedRev: rRev,
                reloadedEnable: reloadedObj["enable"]!.GetValue<bool>(),
                reloadedMovements: reloadedObj["movements"]!.GetValue<int>(),
                reloadedWarning: reloadedObj["backward_warning"]!.GetValue<bool>());
            if (ApplyReadback) Facts["backward_config"] = nextNode.DeepClone();
            return new()
            {
                Type = "HMI_SIM",
                Payload = JsonSerializer.SerializeToElement(new
                {
                    success = true,
                    accepted = true,
                    adapter = "CONFIG_SIM",
                    domain = "backward_config",
                    request_id = reqId,
                    saved_revision = nextRev,
                    reloaded_revision = rRev,
                    pending_cold_reload = nextRev != rRev,
                    motion_dispatched = false,
                    executor_backward_called = false,
                    replayed_prior_press = false,
                    hmi_meta = Meta(),
                    backward_config = nextNode
                })
            };
        }

        if (op == "BACKWARD_CONFIG_RELOAD_SIM")
        {
            var sRev = bwd["saved_revision"]!.GetValue<string>();
            var sVer = bwd["saved_version"]!.GetValue<long>();
            var sObj = bwd["saved"]!.AsObject();
            var nextNode = BackwardMotionTestData.BackwardConfigJson(
                savedVersion: sVer,
                savedRev: sRev,
                savedEnable: sObj["enable"]!.GetValue<bool>(),
                savedMovements: sObj["movements"]!.GetValue<int>(),
                savedWarning: sObj["backward_warning"]!.GetValue<bool>(),
                reloadedVersion: sVer,
                reloadedRev: sRev,
                reloadedEnable: sObj["enable"]!.GetValue<bool>(),
                reloadedMovements: sObj["movements"]!.GetValue<int>(),
                reloadedWarning: sObj["backward_warning"]!.GetValue<bool>());
            nextNode["activation_state"] = "IN_SYNC_COLD_RELOADED_SIM";
            if (ApplyReadback) Facts["backward_config"] = nextNode.DeepClone();
            return new()
            {
                Type = "HMI_SIM",
                Payload = JsonSerializer.SerializeToElement(new
                {
                    success = true,
                    accepted = true,
                    adapter = "CONFIG_SIM",
                    domain = "backward_reload",
                    request_id = reqId,
                    saved_revision = sRev,
                    reloaded_revision = sRev,
                    pending_cold_reload = false,
                    motion_dispatched = false,
                    executor_backward_called = false,
                    replayed_prior_press = false,
                    hmi_meta = Meta(),
                    backward_config = nextNode
                })
            };
        }

        if (op == "BACKWARD_SIM_MARK_FORWARD_CYCLE")
        {
            bwd["warning_dryrun"]!["forward_cycle_observed"] = true;
            bwd["warning_dryrun"]!["warning_latch_state"] = "ARMED_AFTER_FWD";
            if (ApplyReadback) Facts["backward_config"] = bwd.DeepClone();
            return new()
            {
                Type = "HMI_SIM",
                Payload = JsonSerializer.SerializeToElement(new
                {
                    success = true,
                    accepted = true,
                    adapter = "CONFIG_SIM",
                    domain = "backward_dryrun",
                    request_id = reqId,
                    saved_revision = bwd["saved_revision"]!.GetValue<string>(),
                    reloaded_revision = bwd["reloaded_revision"]!.GetValue<string>(),
                    warning_latch_state = "ARMED_AFTER_FWD",
                    motion_dispatched = false,
                    executor_backward_called = false,
                    replayed_prior_press = false,
                    hmi_meta = Meta(),
                    backward_config = bwd
                })
            };
        }

        if (op == "BACKWARD_DRYRUN_PRECHECK")
        {
            var rel = bwd["reloaded"]!.AsObject();
            var wd = bwd["warning_dryrun"]!.AsObject();
            wd["dryrun_count"] = wd["dryrun_count"]!.GetValue<long>() + 1;
            string outcome;
            string warnMsg = "";
            if (!rel["enable"]!.GetValue<bool>()) outcome = "DEACTIVATED_ENABLE_FALSE";
            else if (rel["movements"]!.GetValue<int>() == 0) outcome = "DEACTIVATED_ZERO_BUFFER";
            else if (rel["backward_warning"]!.GetValue<bool>() &&
                     wd["forward_cycle_observed"]!.GetValue<bool>() &&
                     wd["warning_latch_state"]!.GetValue<string>() != "ACKED_NEW_PRESS_REQUIRED")
            {
                wd["warning_latch_state"] = "WARNING_LATCHED_PENDING_ACK";
                wd["warning_message"] = "Caution! Robot is moving backwards.";
                outcome = "WARNING_LATCHED_FIRST_PRESS";
                warnMsg = "Caution! Robot is moving backwards.";
            }
            else
            {
                outcome = "BLOCKED_M15_RUNTIME_GATE";
            }
            wd["last_dryrun_outcome"] = outcome;
            if (ApplyReadback) Facts["backward_config"] = bwd.DeepClone();
            return new()
            {
                Type = "HMI_SIM",
                Payload = JsonSerializer.SerializeToElement(new
                {
                    success = true,
                    accepted = true,
                    adapter = "CONFIG_SIM",
                    domain = "backward_dryrun",
                    request_id = reqId,
                    saved_revision = bwd["saved_revision"]!.GetValue<string>(),
                    reloaded_revision = bwd["reloaded_revision"]!.GetValue<string>(),
                    dryrun_outcome = outcome,
                    warning_latch_state = wd["warning_latch_state"]!.GetValue<string>(),
                    warning_message = warnMsg,
                    motion_dispatched = false,
                    executor_backward_called = false,
                    replayed_prior_press = false,
                    hmi_meta = Meta(),
                    backward_config = bwd
                })
            };
        }

        if (op == "BACKWARD_WARNING_ACK")
        {
            var wd = bwd["warning_dryrun"]!.AsObject();
            wd["ack_count"] = wd["ack_count"]!.GetValue<long>() + 1;
            wd["warning_latch_state"] = "ACKED_NEW_PRESS_REQUIRED";
            wd["last_dryrun_outcome"] = "ACKED_AWAITING_NEW_PRESS";
            wd["warning_message"] = "";
            if (ApplyReadback) Facts["backward_config"] = bwd.DeepClone();
            return new()
            {
                Type = "HMI_SIM",
                Payload = JsonSerializer.SerializeToElement(new
                {
                    success = true,
                    accepted = true,
                    adapter = "CONFIG_SIM",
                    domain = "backward_dryrun",
                    request_id = reqId,
                    saved_revision = bwd["saved_revision"]!.GetValue<string>(),
                    reloaded_revision = bwd["reloaded_revision"]!.GetValue<string>(),
                    warning_latch_state = "ACKED_NEW_PRESS_REQUIRED",
                    dryrun_outcome = "ACKED_AWAITING_NEW_PRESS",
                    motion_dispatched = false,
                    executor_backward_called = false,
                    replayed_prior_press = false,
                    hmi_meta = Meta(),
                    backward_config = bwd
                })
            };
        }

        return new()
        {
            Type = "HMI_SIM",
            Payload = JsonSerializer.SerializeToElement(new { success = false, accepted = false, error = "unknown op: " + op })
        };
    }

    public void Dispose()
    {
        Vm.Dispose();
        Session.Dispose();
    }
}
