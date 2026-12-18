using System.Diagnostics;
using System.Runtime.CompilerServices;
using System.Text.Json;
using System.Text.Json.Nodes;
using Avalonia.Controls;
using Avalonia.Headless.XUnit;
using Avalonia.Interactivity;
using Avalonia.LogicalTree;
using Avalonia.Media;
using Avalonia.Threading;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Autonomy;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.DesignSystem;
using RobotHmi.Cobot.PolyScope;
using RobotHmi.Cobot.Shell;
using RobotHmi.Cobot.TechPacks;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using Xunit;

namespace RobotHmi.Cobot.Tests;

/// <summary>
/// CI-U10 R3 Operator Bounded Autonomy (M8-01..M8-02) &amp; Welding / Machine Tending E7 / Vision 6D &amp; Bead QA
/// TechPack Suite (M8-03..M8-05): Golden G-POS-07/11/12 + G-NEG-01/03/04/06/07/08/10/11/12 +
/// R3 4-Group (Unit + Property + >= 10,500 Fuzz + Real-TCP ZmtpMockServer Timing) + Live 3-Process E2E.
/// </summary>
public sealed class CobotAutonomyAndTechPacksR3Tests
{
    [ModuleInitializer]
    internal static void EnsureThreadPoolHeadroom()
    {
        ThreadPool.GetMinThreads(out int w, out int io);
        if (w < 64 || io < 64) ThreadPool.SetMinThreads(Math.Max(w, 64), Math.Max(io, 64));
    }

    private const string ShaA = "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa";
    private const string ShaB = "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb";
    private const string ShaC = "cccccccccccccccccccccccccccccccccccccccccccccccccccccccccccccccc";
    private const string ShaM = "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";

    private sealed class WireSpyTransport(InMemoryMockTransport inner) : ISchemaNegotiableIpcTransport
    {
        private readonly object _gate = new();
        private readonly List<(string Type, JsonObject? Payload)> _sent = [];
        public Func<string, JsonObject?, IpcEnvelopeDto?>? BeforeSend { get; set; }
        public IReadOnlyList<(string Type, JsonObject? Payload)> SnapshotRequests() { lock (_gate) return [.. _sent]; }
        public void ClearRequests() { lock (_gate) _sent.Clear(); }
        public bool IsConnected => inner.IsConnected;
        public string SchemaVersion { get => inner.SchemaVersion; set => inner.SchemaVersion = value; }
        public void Connect(string repEndpoint, string pubEndpoint, int timeoutMs = 2000) => inner.Connect(repEndpoint, pubEndpoint, timeoutMs);
        public void Disconnect() => inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => inner.TryPollEvent(out envelope, timeoutMs);
        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 1500)
        {
            var copy = payload is null ? null : JsonNode.Parse(payload.ToJsonString()) as JsonObject;
            lock (_gate) _sent.Add((type, copy));
            if (BeforeSend is not null && BeforeSend(type, payload) is { } synthetic) return synthetic;
            return inner.SendRequest(type, correlationId, payload, timeoutMs);
        }
        public void Dispose() => inner.Dispose();
    }

    private sealed class RealTcpStaleTransport : ISchemaNegotiableIpcTransport
    {
        private readonly MonotonicClock _clock = new();
        private readonly ZmtpReqClient _req;
        private readonly ZmtpSubClient _sub = new();
        public volatile bool ReturnStaleStatus;
        public RealTcpStaleTransport() => _req = new ZmtpReqClient(_clock);
        public bool IsConnected => _req.IsConnected && _sub.IsConnected;
        public string SchemaVersion { get => _req.SchemaVersion; set => _req.SchemaVersion = value; }
        public void Connect(string repEndpoint, string pubEndpoint, int timeoutMs = 2000)
        { Disconnect(); try { _sub.Connect(pubEndpoint, timeoutMs); _req.Connect(repEndpoint, timeoutMs); } catch { Disconnect(); throw; } }
        public void Disconnect() { _req.Disconnect(); _sub.Disconnect(); }
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0)
        { bool got = _sub.TryReceive(out envelope, timeoutMs); if (!_sub.IsConnected) _req.Disconnect(); return got; }
        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 1500)
        {
            if (ReturnStaleStatus && type == "GET_STATUS") return Err("BUSY", "simulated_stale_poll");
            try { return _req.Request(type, correlationId, payload, timeoutMs); } catch { Disconnect(); throw; }
        }
        public void Dispose() { _req.Dispose(); _sub.Dispose(); }
    }

    private sealed class StatefulAutonomyBackend
    {
        public string WorkpieceFrameId { get; set; } = "wp_fixture_7";
        public bool PayloadVerified { get; set; } = true;
        public string ActiveModelSha { get; set; } = ShaM;
        public bool AutonomyBeadRejectLatched { get; set; }
        public string AutonomyBeadRejectReason { get; set; } = "NONE";
        public bool Wave8BeadRejectLatched { get; set; }
        public ulong AutonomousPasses { get; set; }
        public ulong TotalCycles { get; set; }
        public bool ReturnBadAutonomyEnvelope { get; set; }
        public bool FailG2Envelope { get; set; }
        public bool FailG6BeadReject { get; set; }
        public bool AckWrongType { get; set; }
        public bool AckOmitLatchedField { get; set; }
        public bool AckKeepLatchedTrue { get; set; }
        public bool StaleTemplateStateLatched { get; set; }
        public bool FailTemplateStateError { get; set; }
        public bool CorruptTemplateStateJson { get; set; }
        public bool FailWorkcell6dState { get; set; }
        public bool MismatchBeadReviewProposalId { get; set; }
        public bool MismatchBeadReviewDecision { get; set; }
        public bool OmitWave8AfterAck { get; set; }
        public int AckAutonomyCount { get; private set; }
        public int ReviewBeadAckDefectCount { get; private set; }
        public int RunAutonomyCount { get; private set; }
        public int TypedSkillCount { get; private set; }
        public bool TypedSkillReturnArcEnabled { get; set; }
        public bool TypedSkillFlipPostArcOn { get; set; }
        public bool WeldArcOn { get; set; }
        public bool WeldDryRun { get; set; }
        public bool WeldGasOk { get; set; } = true;
        public bool WeldPowerFault { get; set; }
        public string WeldStateStr { get; set; } = "IDLE";
        public bool RefuseActiveRecipeDelete { get; set; }
        public bool MalformedCatalogAck { get; set; }
        public bool PerceptionOnline { get; set; } = true;
        public bool HandEyeCorrupt { get; set; }
        public bool HandEyeCalibrated { get; set; } = true;
        public string PoseProposalId { get; set; } = "pose_p1";
        public bool HasPoseProposal { get; set; }
        public string PoseReviewStatus { get; set; } = "none";
        public string PoseCollisionVerdict { get; set; } = "CLEAR";
        public double[] PoseMatrix16 { get; set; } = [1, 0, 0, 460, 0, 1, 0, 12, 0, 0, 1, 255, 0, 0, 0, 1];
        public bool ForcePoseStaleError { get; set; }
        public bool HasBeadProposal { get; set; }
        public string BeadProposalId { get; set; } = "bead_p1";
        public string BeadQualityClass { get; set; } = "PASS_QUALITY";
        public string BeadReviewStatus { get; set; } = "pending";
        public bool BeadReworkPermitted { get; set; }
        public double BeadTravelTrim { get; set; }
        public double BeadWireTrim { get; set; }
        public string BeadDefectReason { get; set; } = "NONE";
        public bool BadBeadReviewEnvelope { get; set; }
        public bool WrongCatalogReplyType { get; set; }
        public bool ReturnFailedNoReport { get; set; }
        public bool ReturnOkMismatchedSha { get; set; }
        public bool UnsupportedTemplateState { get; set; }
        public bool OmitWave8 { get; set; }
        public bool ReturnBadAutonomyCounters { get; set; }
        public bool ReturnSpoofedOkInError { get; set; }
        public bool FailSecondTemplateStateCall { get; set; }
        public bool WrongHandEyeEnvelope { get; set; }
        public Func<string, JsonObject?, IpcEnvelopeDto?>? Hook { get; set; }
        public Dictionary<int, JsonObject> Recipes { get; } = [];
        public Dictionary<int, JsonObject> Weaves { get; } = [];

        public StatefulAutonomyBackend()
        {
            Recipes[1] = MakeRecipeSlotJson(1, "mig_steel", 1UL, 5500, 20.5, 175, 14);
            Weaves[1] = MakeWeaveSlotJson(1, "wv_tri_1", "TRIANGULAR", 1UL, 1.5, 10.0, 0.5);
        }

        public static JsonObject MakeRecipeSlotJson(int slot, string id, ulong rev, double wf, double v, double a, double spd, bool deleted = false) => new()
        {
            ["ok"] = true, ["slot"] = slot, ["recipe_id"] = id, ["default_weave_id"] = "wv_tri_1",
            ["wire_feed_mm_min"] = wf, ["voltage_v"] = v, ["current_a"] = a, ["travel_speed_mm_s"] = spd,
            ["crater_wire_feed_mm_min"] = 0.0, ["crater_voltage_v"] = 0.0,
            ["preflow_ns"] = 50_000_000UL, ["ignition_timeout_ns"] = 2_000_000_000UL, ["crater_fill_ns"] = 0UL, ["postflow_ns"] = 60_000_000UL,
            ["saved_revision"] = rev, ["deleted"] = deleted
        };

        public static JsonObject MakeWeaveSlotJson(int slot, string id, string pat, ulong rev, double amp, double wl, double fig8, bool deleted = false) => new()
        {
            ["ok"] = true, ["slot"] = slot, ["weave_id"] = id, ["weave_type"] = pat == "NONE" ? 0 : pat == "SINUSOIDAL" ? 2 : 1, ["pattern"] = pat,
            ["amplitude_mm"] = amp, ["wavelength_mm"] = wl, ["figure8_ratio"] = fig8,
            ["lateral_dir_base"] = new JsonArray(0.0, 1.0, 0.0), ["saved_revision"] = rev, ["deleted"] = deleted
        };

        public JsonObject MakeTemplateJson(string id, string status, string sha, string wpf, ulong rev = 1UL) => new()
        {
            ["schema"] = "skill-template/1.0", ["template_id"] = id, ["status"] = status,
            ["approved_ts_ms"] = status == "APPROVED_FROZEN" ? 1733500000000L : 0L,
            ["template_sha256"] = status is "DRAFT_PROPOSAL" or "VERIFIED_OFFLINE" ? "" : sha,
            ["skill_flow_canonical_sha256"] = ShaB, ["workpiece_frame_id"] = wpf, ["saved_revision"] = rev,
            ["robot_model_id"] = "robot_package_e2_valid", ["tcp_id"] = "torch_1", ["tcp_revision"] = 3UL,
            ["workpiece_frame_revision"] = 4UL, ["sensor_calibration_id"] = "hand_eye_1", ["sensor_calib_revision"] = 2UL,
            ["workspace_zones_revision"] = 5UL, ["payload_id"] = "torch_payload", ["payload_revision"] = 6UL,
            ["approved_perception_model_hashes"] = new JsonArray(ShaM),
            ["allowed_pose_envelope"] = new JsonObject
            {
                ["dx_max_mm"] = 6.0, ["dy_max_mm"] = 6.0, ["dz_max_mm"] = 4.0,
                ["droll_max_deg"] = 2.0, ["dpitch_max_deg"] = 2.0, ["dyaw_max_deg"] = 3.0
            }
        };

        public IpcEnvelopeDto? Handle(string type, JsonObject? payload)
        {
            if (Hook is not null && Hook(type, payload) is { } hooked) return hooked;
            if (type == "GET_SKILL_TEMPLATE_STATE")
            {
                if (UnsupportedTemplateState) return Err("UNSUPPORTED_COMMAND", "unsupported_in_test");
                if (FailTemplateStateError) return Err("IO_ERROR", "template_state_io_error");
                if (CorruptTemplateStateJson) return Ok("SKILL_TEMPLATE_STATE", new JsonObject { ["corrupt"] = true });
                string reqWpf = payload?["workpiece_frame_id"]?.GetValue<string>() ?? "workpiece";
                if (FailSecondTemplateStateCall && reqWpf == WorkpieceFrameId) return Err("IO_ERROR", "second_tpl_call_failed");
                ulong wpfRev = reqWpf == WorkpieceFrameId ? 4UL : 0UL;
                var templates = new JsonArray
                {
                    MakeTemplateJson("tpl_draft", "DRAFT_PROPOSAL", ShaA, WorkpieceFrameId, 1UL),
                    MakeTemplateJson("tpl_ver", "VERIFIED_OFFLINE", ShaB, WorkpieceFrameId, 1UL),
                    MakeTemplateJson("tpl_frozen", "APPROVED_FROZEN", ShaC, WorkpieceFrameId, 2UL),
                    MakeTemplateJson("tpl_drift", "INVALIDATED_DRIFT", ShaA, WorkpieceFrameId, 1UL)
                };
                return Ok("SKILL_TEMPLATE_STATE", new JsonObject
                {
                    ["configured"] = true, ["autonomous_passes"] = AutonomousPasses, ["total_cycles"] = TotalCycles,
                    ["bead_reject_latched"] = AutonomyBeadRejectLatched || StaleTemplateStateLatched,
                    ["bead_reject_reason"] = AutonomyBeadRejectReason,
                    ["context_pin"] = new JsonObject
                    {
                        ["robot_model_id"] = "robot_package_e2_valid", ["tcp_id"] = "torch_1", ["tcp_revision"] = 3UL,
                        ["workpiece_frame_id"] = reqWpf, ["workpiece_frame_revision"] = wpfRev,
                        ["sensor_calibration_id"] = "hand_eye_1", ["sensor_calib_revision"] = 2UL,
                        ["workspace_zones_revision"] = 5UL, ["payload_id"] = "torch_payload", ["payload_revision"] = 6UL,
                        ["payload_verified"] = PayloadVerified, ["active_perception_model_sha256"] = ActiveModelSha
                    },
                    ["templates"] = templates
                });
            }
            if (type == "RUN_APPROVED_SKILL_AUTONOMOUS")
            {
                RunAutonomyCount++;
                TotalCycles++;
                if (ReturnBadAutonomyEnvelope) return Ok("WRONG_AUTONOMY_TYPE", new JsonObject { ["ok"] = true });
                if (ReturnFailedNoReport) return Err("PREFLIGHT_FAILED", "no_report_attached");
                if (ReturnBadAutonomyCounters)
                {
                    return Ok("APPROVED_SKILL_AUTONOMOUS_RESULT", new JsonObject
                    {
                        ["autonomous_passes"] = 9UL, ["total_cycles"] = 2UL,
                        ["autonomy_report"] = new JsonObject
                        {
                            ["status"] = "OK", ["template_id"] = "tpl_frozen", ["template_sha256"] = ShaC,
                            ["intervention_code"] = "NONE", ["detail"] = "bad_counters",
                            ["trim_clamped"] = false, ["motion_started"] = true, ["arc_cut_safe"] = true, ["perception_attempts"] = 1u, ["shield_violation_code"] = 0u,
                            ["rework_passes_used"] = 1u, ["bead_reject_latched"] = false, ["logbook_audit_us"] = 50.0, ["audit_ts_ns"] = 1234UL,
                            ["applied_wire_feed_trim"] = 0.0, ["applied_voltage_trim"] = 0.0, ["applied_travel_speed_trim"] = 0.0,
                            ["measured_pose_delta"] = new JsonObject { ["dx_mm"] = 0.1, ["dy_mm"] = 0.1, ["dz_mm"] = 0.1, ["droll_deg"] = 0.0, ["dpitch_deg"] = 0.0, ["dyaw_deg"] = 0.0 },
                            ["gates"] = new JsonArray("PASS", "PASS", "PASS", "PASS", "PASS", "PASS", "PASS", "PASS")
                        }
                    });
                }
                if (ReturnSpoofedOkInError)
                {
                    var spoof = new JsonObject
                    {
                        ["status"] = "OK", ["template_id"] = "tpl_frozen", ["template_sha256"] = ShaC,
                        ["intervention_code"] = "NONE", ["detail"] = "spoofed_ok",
                        ["trim_clamped"] = false, ["motion_started"] = true, ["arc_cut_safe"] = true, ["perception_attempts"] = 1u, ["shield_violation_code"] = 0u,
                        ["rework_passes_used"] = 1u, ["bead_reject_latched"] = false, ["logbook_audit_us"] = 50.0, ["audit_ts_ns"] = 1234UL,
                        ["applied_wire_feed_trim"] = 0.0, ["applied_voltage_trim"] = 0.0, ["applied_travel_speed_trim"] = 0.0,
                        ["measured_pose_delta"] = new JsonObject { ["dx_mm"] = 0.1, ["dy_mm"] = 0.1, ["dz_mm"] = 0.1, ["droll_deg"] = 0.0, ["dpitch_deg"] = 0.0, ["dyaw_deg"] = 0.0 },
                        ["gates"] = new JsonArray("PASS", "PASS", "PASS", "PASS", "PASS", "PASS", "PASS", "PASS")
                    };
                    return new(IpcCodec.SchemaV11, "ERROR", "corr", DateTimeOffset.UtcNow.ToUnixTimeMilliseconds(),
                        new JsonObject { ["ok"] = false, ["error_code"] = "PREFLIGHT_FAILED", ["detail"] = "spoof_err", ["autonomy_report"] = spoof });
                }
                if (ReturnOkMismatchedSha)
                {
                    return Ok("APPROVED_SKILL_AUTONOMOUS_RESULT", new JsonObject
                    {
                        ["autonomous_passes"] = 999UL, ["total_cycles"] = 999UL,
                        ["autonomy_report"] = new JsonObject
                        {
                            ["status"] = "OK", ["template_id"] = "tpl_frozen", ["template_sha256"] = ShaA,
                            ["intervention_code"] = "NONE", ["detail"] = "wrong_sha",
                            ["trim_clamped"] = false, ["motion_started"] = true, ["arc_cut_safe"] = true, ["perception_attempts"] = 1u, ["shield_violation_code"] = 0u,
                            ["rework_passes_used"] = 1u, ["bead_reject_latched"] = false, ["logbook_audit_us"] = 50.0, ["audit_ts_ns"] = 1234UL,
                            ["applied_wire_feed_trim"] = 0.0, ["applied_voltage_trim"] = 0.0, ["applied_travel_speed_trim"] = 0.0,
                            ["measured_pose_delta"] = new JsonObject { ["dx_mm"] = 0.1, ["dy_mm"] = 0.1, ["dz_mm"] = 0.1, ["droll_deg"] = 0.0, ["dpitch_deg"] = 0.0, ["dyaw_deg"] = 0.0 },
                            ["gates"] = new JsonArray("PASS", "PASS", "PASS", "PASS", "PASS", "PASS", "PASS", "PASS")
                        }
                    });
                }
                if (FailG2Envelope)
                {
                    var rep = new JsonObject
                    {
                        ["status"] = "POSE_OUTSIDE_APPROVED_ENVELOPE", ["template_id"] = "tpl_frozen", ["template_sha256"] = ShaC,
                        ["intervention_code"] = "POSE_OUTSIDE_APPROVED_ENVELOPE", ["detail"] = "dx_exceeded",
                        ["trim_clamped"] = false, ["motion_started"] = false, ["arc_cut_safe"] = true, ["perception_attempts"] = 1u, ["shield_violation_code"] = 0u,
                        ["rework_passes_used"] = 0u, ["bead_reject_latched"] = false, ["logbook_audit_us"] = 142.5, ["audit_ts_ns"] = 999111222UL,
                        ["applied_wire_feed_trim"] = 0.0, ["applied_voltage_trim"] = 0.0, ["applied_travel_speed_trim"] = 0.0,
                        ["measured_pose_delta"] = new JsonObject { ["dx_mm"] = 9.5, ["dy_mm"] = 1.0, ["dz_mm"] = 0.5, ["droll_deg"] = 0.2, ["dpitch_deg"] = 0.1, ["dyaw_deg"] = 0.3 },
                        ["gates"] = new JsonArray("PASS", "FAIL", "NOT_EVALUATED", "NOT_EVALUATED", "NOT_EVALUATED", "NOT_EVALUATED", "NOT_EVALUATED", "NOT_EVALUATED")
                    };
                    return new(IpcCodec.SchemaV11, "ERROR", "corr", DateTimeOffset.UtcNow.ToUnixTimeMilliseconds(),
                        new JsonObject { ["ok"] = false, ["error_code"] = "PREFLIGHT_FAILED", ["detail"] = "POSE_OUTSIDE_APPROVED_ENVELOPE", ["autonomy_report"] = rep });
                }
                if (FailG6BeadReject)
                {
                    AutonomyBeadRejectLatched = true; AutonomyBeadRejectReason = "UNDERCUT_DEFECT_ISO5817";
                    var rep = new JsonObject
                    {
                        ["status"] = "REWORK_BUDGET_EXHAUSTED_T1_REQUIRED", ["template_id"] = "tpl_frozen", ["template_sha256"] = ShaC,
                        ["intervention_code"] = "REWORK_BUDGET_EXHAUSTED_T1_REQUIRED", ["detail"] = AutonomyBeadRejectReason,
                        ["trim_clamped"] = false, ["motion_started"] = true, ["arc_cut_safe"] = true, ["perception_attempts"] = 2u, ["shield_violation_code"] = 0u,
                        ["rework_passes_used"] = 1u, ["bead_reject_latched"] = true, ["logbook_audit_us"] = 188.0, ["audit_ts_ns"] = 999222333UL,
                        ["applied_wire_feed_trim"] = 0.12, ["applied_voltage_trim"] = -0.08, ["applied_travel_speed_trim"] = 0.05,
                        ["measured_pose_delta"] = new JsonObject { ["dx_mm"] = 1.5, ["dy_mm"] = -1.0, ["dz_mm"] = 0.5, ["droll_deg"] = 0.2, ["dpitch_deg"] = -0.1, ["dyaw_deg"] = 0.4 },
                        ["gates"] = new JsonArray("PASS", "PASS", "PASS", "PASS", "PASS", "FAIL", "NOT_EVALUATED", "NOT_EVALUATED")
                    };
                    return new(IpcCodec.SchemaV11, "ERROR", "corr", DateTimeOffset.UtcNow.ToUnixTimeMilliseconds(),
                        new JsonObject { ["ok"] = false, ["error_code"] = "PREFLIGHT_FAILED", ["detail"] = "REWORK_BUDGET_EXHAUSTED_T1_REQUIRED", ["autonomy_report"] = rep });
                }
                AutonomousPasses++;
                return Ok("APPROVED_SKILL_AUTONOMOUS_RESULT", new JsonObject
                {
                    ["autonomous_passes"] = AutonomousPasses, ["total_cycles"] = TotalCycles,
                    ["autonomy_report"] = new JsonObject
                    {
                        ["status"] = "OK", ["template_id"] = "tpl_frozen", ["template_sha256"] = ShaC,
                        ["intervention_code"] = "NONE", ["detail"] = "ok",
                        ["trim_clamped"] = false, ["motion_started"] = true, ["arc_cut_safe"] = true, ["perception_attempts"] = 1u, ["shield_violation_code"] = 0u,
                        ["rework_passes_used"] = 0u, ["bead_reject_latched"] = false, ["logbook_audit_us"] = 124.7, ["audit_ts_ns"] = 1733500001234567UL,
                        ["applied_wire_feed_trim"] = 0.15, ["applied_voltage_trim"] = -0.10, ["applied_travel_speed_trim"] = 0.08,
                        ["measured_pose_delta"] = new JsonObject { ["dx_mm"] = 3.0, ["dy_mm"] = -1.5, ["dz_mm"] = 1.0, ["droll_deg"] = 0.5, ["dpitch_deg"] = -0.4, ["dyaw_deg"] = 0.6 },
                        ["gates"] = new JsonArray("PASS", "PASS", "PASS", "PASS", "PASS", "PASS", "PASS", "PASS")
                    }
                });
            }
            if (type == "ACK_AUTONOMY_BEAD_REJECT")
            {
                AckAutonomyCount++;
                if (AckWrongType) return Ok("WRONG_ACK_TYPE", new JsonObject { ["bead_reject_latched"] = false });
                if (AckOmitLatchedField) return Ok("AUTONOMY_BEAD_REJECT_ACKED", new JsonObject { ["ok"] = true });
                if (AckKeepLatchedTrue) return Ok("AUTONOMY_BEAD_REJECT_ACKED", new JsonObject { ["bead_reject_latched"] = true });
                AutonomyBeadRejectLatched = false; AutonomyBeadRejectReason = "NONE";
                return Ok("AUTONOMY_BEAD_REJECT_ACKED", new JsonObject { ["bead_reject_latched"] = false });
            }
            if (type == "GET_WAVE8_CELL_OPS_STATE")
            {
                if (OmitWave8) return Err("UNSUPPORTED_COMMAND", "wave8_absent");
                return Ok("WAVE8_CELL_OPS_STATE", SeedPayload("GET_WAVE8_CELL_OPS_STATE", p =>
                {
                    bool hbp = HasBeadProposal && !Wave8BeadRejectLatched;
                    p["configured"] = true; p["perception_configured"] = true; p["perception_online"] = PerceptionOnline;
                    p["bead_reject_latched"] = Wave8BeadRejectLatched; p["bead_defect_reason"] = BeadDefectReason;
                    p["has_bead_proposal"] = hbp; p["bead_proposal_id"] = (hbp || Wave8BeadRejectLatched) ? BeadProposalId : "";
                    p["bead_quality_class"] = Wave8BeadRejectLatched ? "REJECT_DEFECT" : hbp ? "REWORK_CAP_PROPOSAL" : BeadQualityClass;
                    p["bead_review_status"] = (hbp || Wave8BeadRejectLatched) ? "proposal" : BeadReviewStatus is "none" or "accepted" or "rejected" or "defect_acked" ? BeadReviewStatus : "none";
                    p["bead_rework_permitted"] = !Wave8BeadRejectLatched && BeadReworkPermitted;
                    p["bead_seam_id"] = "seam_u10_01"; p["bead_workpiece_frame_id"] = WorkpieceFrameId;
                    p["bead_travel_trim_ratio"] = BeadTravelTrim; p["bead_wire_trim_ratio"] = BeadWireTrim;
                    p["bead_confidence"] = 0.94;
                }));
            }
            if (type == "GET_WELD_STATE")
            {
                return Ok("WELD_STATE", SeedPayload("GET_WELD_STATE", p =>
                {
                    p["configured"] = true; p["weld_feature_enabled"] = true; p["active_recipe_id"] = "mig_steel";
                    p["weld_state"] = WeldStateStr; p["arc_on"] = WeldArcOn; p["arc_cmd"] = WeldArcOn;
                    p["dry_run"] = WeldDryRun; p["gas_pressure_ok"] = WeldGasOk; p["power_source_fault"] = WeldPowerFault;
                    p["requested_wire_feed_mm_min"] = 5500.0; p["requested_voltage_v"] = 20.5;
                    p["requested_current_a"] = 175.0; p["requested_travel_speed_mm_s"] = 14.0;
                    p["measured_wire_feed_mm_min"] = 5480.0; p["measured_voltage_v"] = 20.4; p["measured_current_a"] = 174.0;
                }));
            }
            if (type == "WELD_SET_DRY_RUN") { WeldDryRun = payload?["dry_run"]?.GetValue<bool>() ?? false; return Ok("WELD_DRY_RUN_UPDATED", new JsonObject { ["dry_run"] = WeldDryRun }); }
            if (type == "WELD_ARC_START") { WeldArcOn = true; WeldStateStr = "ARC_ACTIVE"; return Ok("WELD_ARC_STARTED", new JsonObject { ["arc_on"] = true }); }
            if (type == "WELD_ARC_STOP") { WeldArcOn = false; WeldStateStr = "IDLE"; return Ok("WELD_ARC_STOPPED", new JsonObject { ["arc_on"] = false }); }
            if (type == "WELD_ACK_INTERRUPT") return Ok("WELD_INTERRUPT_ACKED", new JsonObject { ["acked"] = true });
            if (type == "PREPARE_SEAM_OVERLAP_RESTART") return Ok("SEAM_OVERLAP_RESTART_READY", new JsonObject { ["ready"] = true });
            if (type == "WELD_RECIPE_CATALOG_LIST")
            {
                var arr = new JsonArray(); foreach (var kv in Recipes.OrderBy(x => x.Key)) arr.Add(JsonNode.Parse(kv.Value.ToJsonString()));
                return Ok("WELD_RECIPE_CATALOG", new JsonObject { ["revision"] = 1UL, ["recipes"] = arr });
            }
            if (type == "WELD_WEAVE_CATALOG_LIST")
            {
                var arr = new JsonArray(); foreach (var kv in Weaves.OrderBy(x => x.Key)) arr.Add(JsonNode.Parse(kv.Value.ToJsonString()));
                return Ok("WELD_WEAVE_CATALOG", new JsonObject { ["revision"] = 1UL, ["weaves"] = arr });
            }
            if (type == "WELD_RECIPE_CATALOG_UPSERT")
            {
                if (MalformedCatalogAck) return Ok("WELD_RECIPE_UPSERTED", new JsonObject { ["bogus"] = true });
                int sl = payload!["slot"]!.GetValue<int>(); ulong er = payload["expected_revision"]!.GetValue<ulong>();
                ulong cur = Recipes.TryGetValue(sl, out var ex) ? ex["saved_revision"]!.GetValue<ulong>() : 0UL;
                if (er != cur) return Err("REVISION_CONFLICT", $"expected={er} actual={cur}");
                var dto = MakeRecipeSlotJson(sl, payload["recipe_id"]!.GetValue<string>(), cur + 1UL,
                    payload["wire_feed_mm_min"]!.GetValue<double>(), payload["voltage_v"]!.GetValue<double>(),
                    payload["current_a"]!.GetValue<double>(), payload["travel_speed_mm_s"]!.GetValue<double>());
                if (WrongCatalogReplyType) return Ok("WELD_RECIPE_CATALOG_UPSERTED", JsonNode.Parse(dto.ToJsonString())!.AsObject());
                Recipes[sl] = dto; return Ok("WELD_RECIPE_UPSERTED", JsonNode.Parse(dto.ToJsonString())!.AsObject());
            }
            if (type == "WELD_RECIPE_CATALOG_DELETE")
            {
                if (RefuseActiveRecipeDelete) return Err("INVALID_STATE", "cannot_delete_active_recipe");
                int sl = payload!["slot"]!.GetValue<int>(); ulong er = payload["expected_revision"]!.GetValue<ulong>();
                ulong cur = Recipes.TryGetValue(sl, out var ex) ? ex["saved_revision"]!.GetValue<ulong>() : 0UL;
                if (er != cur) return Err("REVISION_CONFLICT", "cas_mismatch");
                Recipes.Remove(sl); return Ok("WELD_RECIPE_DELETED", new JsonObject { ["slot"] = sl, ["deleted"] = true, ["saved_revision"] = cur + 1UL });
            }
            if (type == "WELD_WEAVE_CATALOG_UPSERT")
            {
                if (MalformedCatalogAck) return Ok("WELD_WEAVE_UPSERTED", new JsonObject { ["bogus"] = true });
                int sl = payload!["slot"]!.GetValue<int>(); ulong er = payload["expected_revision"]!.GetValue<ulong>();
                ulong cur = Weaves.TryGetValue(sl, out var ex) ? ex["saved_revision"]!.GetValue<ulong>() : 0UL;
                if (er != cur) return Err("REVISION_CONFLICT", "cas_mismatch");
                var dto = MakeWeaveSlotJson(sl, payload["weave_id"]!.GetValue<string>(), payload["pattern"]!.GetValue<string>(), cur + 1UL,
                    payload["amplitude_mm"]!.GetValue<double>(), payload["wavelength_mm"]!.GetValue<double>(), payload["figure8_ratio"]!.GetValue<double>());
                Weaves[sl] = dto; return Ok("WELD_WEAVE_UPSERTED", JsonNode.Parse(dto.ToJsonString())!.AsObject());
            }
            if (type == "WELD_WEAVE_CATALOG_DELETE")
            {
                int sl = payload!["slot"]!.GetValue<int>(); ulong er = payload["expected_revision"]!.GetValue<ulong>();
                ulong cur = Weaves.TryGetValue(sl, out var ex) ? ex["saved_revision"]!.GetValue<ulong>() : 0UL;
                if (er != cur) return Err("REVISION_CONFLICT", "cas_mismatch");
                Weaves.Remove(sl); return Ok("WELD_WEAVE_DELETED", new JsonObject { ["slot"] = sl, ["deleted"] = true, ["saved_revision"] = cur + 1UL });
            }
            if (type == "EXECUTE_TYPED_SKILL")
            {
                TypedSkillCount++;
                if (TypedSkillFlipPostArcOn) WeldArcOn = true;
                return Ok("TYPED_SKILL_EXECUTED", new JsonObject
                {
                    ["skill_type"] = payload?["skill_type"]?.GetValue<string>() ?? "MACHINE_TEND_PICK_PLACE",
                    ["skill_id"] = payload?["skill_id"]?.GetValue<string>() ?? "",
                    ["arc_enabled"] = TypedSkillReturnArcEnabled,
                    ["lifecycle_state"] = "COMPLETED"
                });
            }
            if (type == "GET_WORKCELL_6D_STATE")
            {
                if (FailWorkcell6dState) return Err("IO_ERROR", "workcell_6d_io_error");
                var mat = new JsonArray(); foreach (var v in PoseMatrix16) mat.Add(v);
                return Ok("WORKCELL_6D_STATE", SeedPayload("GET_WORKCELL_6D_STATE", p =>
                {
                    bool heCal = HandEyeCalibrated && !HandEyeCorrupt;
                    p["configured"] = true; p["perception_configured"] = true; p["perception_online"] = PerceptionOnline;
                    p["hand_eye_calibrated"] = heCal; p["hand_eye_corrupt"] = HandEyeCorrupt;
                    p["hand_eye_synced"] = heCal && PerceptionOnline;
                    p["hand_eye_revision"] = 3UL; p["hand_eye_rms_mm"] = 0.24; p["hand_eye_rot_deg"] = 0.12;
                    p["has_pose_proposal"] = HasPoseProposal; p["pose_proposal_id"] = HasPoseProposal ? PoseProposalId : "";
                    p["pose_review_status"] = HasPoseProposal ? "proposal" : (PoseReviewStatus is "none" or "accepted" or "rejected" ? PoseReviewStatus : "none");
                    p["workpiece_frame_id"] = WorkpieceFrameId;
                    p["pose_rms_mm"] = 0.31; p["pose_inlier_ratio"] = 0.92; p["pose_confidence"] = 0.96;
                    p["last_collision_verdict"] = PoseCollisionVerdict; p["T_base_workpiece"] = mat;
                }));
            }
            if (type == "GET_HAND_EYE_STATE")
            {
                if (WrongHandEyeEnvelope) return Ok("WRONG_HAND_EYE_TYPE", new JsonObject { ["calibrated"] = true, ["corrupt"] = false });
                return Ok("HAND_EYE_STATE", new JsonObject
                {
                    ["calibrated"] = HandEyeCalibrated && !HandEyeCorrupt, ["corrupt"] = HandEyeCorrupt,
                    ["revision"] = 3UL, ["rms_residual_mm"] = 0.24, ["max_rot_residual_deg"] = 0.12
                });
            }
            if (type == "GET_SEAM_TRACKING_STATE")
            {
                return Ok("SEAM_TRACKING_STATE", SeedPayload("GET_SEAM_TRACKING_STATE", p =>
                {
                    p["configured"] = true; p["perception_online"] = PerceptionOnline;
                    p["clamped_envelope"] = false; p["clamped_20pct"] = false; p["lateral_offset_mm"] = 0.4;
                }));
            }
            if (type == "LOCATE_WORKPIECE_6D")
            {
                HasPoseProposal = true; PoseReviewStatus = "proposal"; PoseCollisionVerdict = "CLEAR";
                return Ok("WORKPIECE_6D_LOCATED", new JsonObject { ["proposal_id"] = PoseProposalId });
            }
            if (type == "REVIEW_WORKPIECE_POSE")
            {
                if (ForcePoseStaleError) return Err("SCENE_STALE", "scene_moved_during_review");
                string dec = payload?["decision"]?.GetValue<string>() ?? "reject";
                HasPoseProposal = false; PoseReviewStatus = dec == "accept" ? "accepted" : "rejected";
                return Ok("WORKPIECE_POSE_REVIEWED", new JsonObject { ["decision"] = dec });
            }
            if (type == "INSPECT_POSTWELD_BEAD")
            {
                string preset = payload?["bead_preset"]?.GetValue<string>() ?? "iso5817_pass";
                if (preset == "underfill_rework") { HasBeadProposal = true; BeadReviewStatus = "proposal"; BeadQualityClass = "REWORK_CAP_PROPOSAL"; BeadReworkPermitted = true; Wave8BeadRejectLatched = false; BeadTravelTrim = -0.10; BeadWireTrim = 0.12; }
                else if (preset is "undercut_reject" or "cold_lap_reject") { HasBeadProposal = false; BeadReviewStatus = "proposal"; BeadQualityClass = "REJECT_DEFECT"; BeadReworkPermitted = false; Wave8BeadRejectLatched = true; BeadDefectReason = "ISO5817_UNDERCUT"; }
                else { HasBeadProposal = false; BeadReviewStatus = "none"; BeadQualityClass = "PASS_QUALITY"; BeadReworkPermitted = false; Wave8BeadRejectLatched = false; BeadTravelTrim = 0; BeadWireTrim = 0; }
                return Ok("POSTWELD_BEAD_INSPECTED", new JsonObject { ["proposal_id"] = BeadProposalId, ["quality_class"] = BeadQualityClass });
            }
            if (type == "REVIEW_BEAD_INSPECTION")
            {
                if (BadBeadReviewEnvelope) return Ok("WRONG_BEAD_REVIEW", new JsonObject { ["ok"] = true });
                string pid = payload?["proposal_id"]?.GetValue<string>() ?? "";
                string dec = payload?["decision"]?.GetValue<string>() ?? "reject";
                if (pid != BeadProposalId) return Err("PREFLIGHT_STALE", "proposal_id_mismatch");
                HasBeadProposal = false; BeadReviewStatus = dec == "ack_defect" ? "defect_acked" : dec == "accept" ? "accepted" : "rejected";
                if (dec == "ack_defect") { ReviewBeadAckDefectCount++; Wave8BeadRejectLatched = false; BeadDefectReason = "NONE"; if (OmitWave8AfterAck) OmitWave8 = true; }
                return Ok("BEAD_INSPECTION_REVIEWED", new JsonObject
                {
                    ["proposal_id"] = MismatchBeadReviewProposalId ? "wrong_pid" : pid,
                    ["decision"] = MismatchBeadReviewDecision ? "reject" : dec,
                    ["review_status"] = BeadReviewStatus,
                    ["rework_armed"] = dec == "accept"
                });
            }
            if (type == "RESET_SEAM_TRACKING")
            {
                return Ok("SEAM_TRACKING_STATE", SeedPayload("GET_SEAM_TRACKING_STATE", p =>
                {
                    p["configured"] = true; p["perception_online"] = PerceptionOnline;
                    p["clamped_envelope"] = false; p["clamped_20pct"] = false; p["lateral_offset_mm"] = 0.0;
                }));
            }
            return null;
        }
    }

    private static readonly InMemoryMockTransport SchemaSeed = CreateSeed();
    private static InMemoryMockTransport CreateSeed() { var t = new InMemoryMockTransport(new MockServerOptions { StartConfigured = true, StartHomed = true }); t.Connect("inproc://seed-u10-rep", "inproc://seed-u10-pub"); return t; }
    private static JsonObject SeedPayload(string cmd, Action<JsonObject>? patch = null)
    {
        var p = JsonNode.Parse(SchemaSeed.SendRequest(cmd, "seed").Payload.ToJsonString())!.AsObject();
        p["ok"] = true; patch?.Invoke(p); return p;
    }
    private static IpcEnvelopeDto Ok(string type, JsonObject payload) { payload["ok"] = true; return new(IpcCodec.SchemaV11, type, "corr", DateTimeOffset.UtcNow.ToUnixTimeMilliseconds(), payload); }
    private static IpcEnvelopeDto Err(string code, string detail = "") => new(IpcCodec.SchemaV11, "ERROR", "corr", DateTimeOffset.UtcNow.ToUnixTimeMilliseconds(), new JsonObject { ["ok"] = false, ["error_code"] = code, ["detail"] = detail });
    private static void FlushUi() => Dispatcher.UIThread.RunJobs();
    private static SafetyBannerEvaluation SafeEval() => new(SafetyBannerState.SafeReady, "SAFE READY", false, false, "SAFE_READY");
    private static SafetyBannerEvaluation StaleEval() => new(SafetyBannerState.StaleTelemetry, "STALE TELEMETRY", true, false, "STALE_TELEMETRY");
    private static SafetyBannerEvaluation OffEval() => new(SafetyBannerState.UnknownDisconnected, SafetyBannerGuard.UnknownDisconnectedBanner, true, false, "DISCONNECTED");

    private static Wave8CellOpsStateDto MakeWave8(bool percOn = true, bool beadLatched = false, string defect = "NONE", bool hasBead = false, string beadPid = "bead_p1",
        string qClass = "PASS_QUALITY", bool rwPerm = false, double trvTrim = 0, double wireTrim = 0, bool ciaArmed = false, bool ciaOpEn = true)
    {
        bool hbp = hasBead && !beadLatched;
        var j = SeedPayload("GET_WAVE8_CELL_OPS_STATE", p =>
        {
            p["configured"] = true; p["perception_configured"] = true; p["perception_online"] = percOn;
            p["bead_reject_latched"] = beadLatched; p["bead_defect_reason"] = defect;
            p["has_bead_proposal"] = hbp; p["bead_proposal_id"] = (hbp || beadLatched) ? beadPid : "";
            p["bead_quality_class"] = beadLatched ? "REJECT_DEFECT" : hbp ? "REWORK_CAP_PROPOSAL" : qClass;
            p["bead_review_status"] = (hbp || beadLatched) ? "proposal" : "none";
            p["bead_rework_permitted"] = !beadLatched && rwPerm;
            p["bead_seam_id"] = "seam_u10_01"; p["bead_workpiece_frame_id"] = "wp_fixture_7";
            p["bead_travel_trim_ratio"] = trvTrim; p["bead_wire_trim_ratio"] = wireTrim;
            p["bead_confidence"] = 0.95; p["cia402_armed"] = ciaArmed;
            p["cia402_state"] = ciaOpEn ? "OPERATION_ENABLED" : "SWITCHED_ON"; p["cia402_operation_enabled"] = ciaOpEn;
        });
        return IpcCodec.TryReadWave8CellOpsState(j)!;
    }

    private static TelemetrySnapshotV11 MakeSnap(int activeJoints = 6, int armDof = 6, ushort kindMask = 0, double[]? q11 = null,
        CellOperatingMode mode = CellOperatingMode.ManualT1, string runnerState = "IDLE", HmiUserRoleWire role = HmiUserRoleWire.Expert,
        bool arcOn = false, bool dryRun = false, bool gasOk = true, bool pwrFault = false, string weldState = "IDLE",
        bool burstActive = false, bool pausedInSeam = false, bool weldAcked = false, bool overlapReady = false, bool postflow = false,
        bool powerLockedOff = false, bool estop = false, bool includeWeldState = true, Wave8CellOpsStateDto? w8 = null,
        ConnectionFreshnessState fresh = ConnectionFreshnessState.ConnectedFresh)
    {
        double[] q = q11 ?? new double[11];
        double[] mn = Enumerable.Repeat(-3.0, 11).ToArray(), mx = Enumerable.Repeat(3.0, 11).ToArray();
        var st = new StatusSnapshotDto(true, true, 1.0, runnerState, IpcCodec.ToWireString(mode), "EMPTY", "job_u10", 0, 2, 0, 0);
        string orch = burstActive ? "RUNNING_BURST" : pausedInSeam ? "PAUSED" : "IDLE";
        var bs = new BurstStatusExtensionDto(SourceSpanDto.Empty, "HIDDEN", orch, "GO", true, arcOn, postflow, powerLockedOff, dryRun, pausedInSeam, weldAcked, overlapReady, "", role);
        var io = new IoStateSnapshotDto(true, true, estop, false, !estop, 42, "ACCEPT", 0, false, false);
        var jp = new JointPositionsDto(q.Take(6).ToArray(), new double[6], "torch_1", "base", [480, 0, 310], [0, 0, 0], activeJoints, armDof, kindMask, q, new double[11], mn, mx);
        WeldStateSnapshotDto? wd = includeWeldState ? new WeldStateSnapshotDto(true, true, "mig_steel", weldState, pwrFault ? "PWR_FAULT" : "NONE", "NONE", 0, 10, arcOn, arcOn, dryRun, gasOk, pwrFault, pausedInSeam, overlapReady, "seam_u10_01", "wv_tri_1", 1, 5500, 20.5, 175, 14, 5480, 20.4, 174) : null;
        var bw = new BurstWeldStateDto(true, true, "mig_steel", weldState, pwrFault ? "PWR_FAULT" : "NONE", arcOn, arcOn, false, dryRun, false, pausedInSeam, "job_u10", 5500, 20.5, 175, 14);
        return new TelemetrySnapshotV11(IpcCodec.SchemaV11, 1, 10, 1000, fresh, mode, st, bs, io, jp, wd, bw, null, w8 ?? MakeWave8(), false);
    }

    private static (OmniCoreMainWindow Win, CobotDaemonClient Client, WireSpyTransport Spy, InMemoryMockTransport Mock, StatefulAutonomyBackend Backend) CreateHarness(
        HmiUserRole role = HmiUserRole.Expert, int activeJoints = 6, int armDof = 6, ushort kindMask = 0)
    {
        var mock = new InMemoryMockTransport(new MockServerOptions { StartConfigured = true, StartHomed = true, ActiveJoints = activeJoints, ArmDof = armDof, JointKindMask11 = kindMask });
        var spy = new WireSpyTransport(mock);
        var backend = new StatefulAutonomyBackend();
        spy.BeforeSend = backend.Handle;
        var client = new CobotDaemonClient(spy, staleTimeoutMs: 5000, requestTimeoutMs: 1500);
        Assert.True(client.Connect("inproc://u10-rep", "inproc://u10-pub"), "Connect failed");
        var roleRes = role == HmiUserRole.SafetyAdmin ? client.SwitchUserRole(HmiUserRole.SafetyAdmin, "kuka_admin")
            : role == HmiUserRole.Expert ? client.SwitchUserRole(HmiUserRole.Expert, "kuka_expert")
            : client.SwitchUserRole(HmiUserRole.Operator, "");
        Assert.True(roleRes.Ok, $"SwitchUserRole({role}) failed: {roleRes.ErrorCode} {roleRes.Detail}");
        _ = client.PollNow();
        var win = new OmniCoreMainWindow(daemonClient: client);
        win.LoadStandardTechPacks(CobotShellHost.DefaultIpcV11Capabilities);
        win.ShellHost.SetUserRole(role);
        win.SyncNavAccessGates();
        win.Show();
        FlushUi();
        return (win, client, spy, mock, backend);
    }

    // -------------------------------------------------------------------------
    // 1. M8-01 (G-POS-11, G-NEG-04a/b/c/d, G-NEG-10, G-NEG-11, G-NEG-12)
    // -------------------------------------------------------------------------
    [AvaloniaFact]
    public void M8_01_OperatorAutonomyScreen_Templates_ContextPin_Gates_PoseEnvelope_Compact3D_AndAntiBypass()
    {
        var (win, client, spy, mock, backend) = CreateHarness(HmiUserRole.Operator);
        try
        {
            var op = win.OperatorView;
            Assert.True(win.SelectMainTab(PolyScopeMainTab.Operator));
            FlushUi();

            // Ergonomics & anti-bypass checks
            Assert.True(op.RunAutonomousCycleButton.MinWidth >= 220 && op.RunAutonomousCycleButton.MinHeight >= 64);
            Assert.True(op.EmergencyStopButton.Margin.Left >= 24);
            Assert.Equal(8, op.GateLamps.Count);
            Assert.Equal(6, op.PoseDeviationBars.Count);

            // Static & visual anti-bypass check: 0 forbidden actions in UI & src/
            string[] forbidden = ["FREEZE_SKILL_TEMPLATE", "PROMOTE_CANARY_MODEL", "ROLLBACK_MODEL", "OVERRIDE_SAFETY", "BYPASS_SHIELD"];
            foreach (var tb in op.GetSelfAndLogicalDescendants().OfType<TextBlock>())
                foreach (var f in forbidden) Assert.DoesNotContain(f, tb.Text ?? "", StringComparison.OrdinalIgnoreCase);
            foreach (var b in op.GetSelfAndLogicalDescendants().OfType<Button>())
                foreach (var f in forbidden) Assert.DoesNotContain(f, b.Content?.ToString() ?? "", StringComparison.OrdinalIgnoreCase);
            string srcRoot = Path.GetFullPath(Path.Combine(AppContext.BaseDirectory, "..", "..", "..", "..", "..", "src", "RobotHmi.Cobot.App"));
            foreach (var cs in Directory.GetFiles(srcRoot, "*.cs", SearchOption.AllDirectories))
            {
                string txt = File.ReadAllText(cs);
                foreach (var f in forbidden) Assert.DoesNotContain(f, txt, StringComparison.Ordinal);
            }

            // Bring online in AUTO
            Assert.True(client.SwitchOperationMode(CellOperatingMode.Auto).Ok);
            var autoSnap = MakeSnap(mode: CellOperatingMode.Auto, role: HmiUserRoleWire.Operator);
            op.OnLive(SafeEval(), CellOperatingMode.Auto, HmiUserRole.Operator, true, in autoSnap);
            spy.ClearRequests();

            // RefreshState auto-re-queries with template workpiece_frame_id ("wp_fixture_7")
            Assert.True(op.RefreshState());
            Assert.Contains(spy.SnapshotRequests(), r => r.Type == "GET_SKILL_TEMPLATE_STATE" && r.Payload?["workpiece_frame_id"]?.GetValue<string>() == "wp_fixture_7");
            Assert.Equal("tpl_frozen", op.SelectedTemplate?.TemplateId);
            Assert.True(op.IsContextPinMatched);
            Assert.Contains("Ver=True", op.DisplayedContextPin);
            Assert.True(op.RunAutonomousCycleButton.IsEnabled);

            // Non-APPROVED_FROZEN templates dimmed (Opacity < 0.6) and blocked
            var listItems = op.TemplateListBox.ItemsSource!.Cast<Control>().ToList();
            Assert.Equal(4, listItems.Count);
            Assert.True(listItems[0].Opacity < 0.6); // DRAFT_PROPOSAL
            Assert.True(listItems[1].Opacity < 0.6); // VERIFIED_OFFLINE
            Assert.Equal(1.0, listItems[2].Opacity); // APPROVED_FROZEN
            Assert.True(listItems[3].Opacity < 0.6); // INVALIDATED_DRIFT

            // G-NEG-04(b): DRAFT_PROPOSAL & VERIFIED_OFFLINE -> MODE_FORBIDDEN
            Assert.True(op.SelectTemplate("tpl_draft"));
            Assert.False(op.RunAutonomousCycleButton.IsEnabled);
            Assert.Null(op.RunAutonomousCycle());
            Assert.Equal("MODE_FORBIDDEN", op.LastErrorCode);

            Assert.True(op.SelectTemplate("tpl_ver"));
            Assert.Null(op.RunAutonomousCycle());
            Assert.Equal("MODE_FORBIDDEN", op.LastErrorCode);

            // G-NEG-04(d): INVALIDATED_DRIFT -> TEMPLATE_CONTEXT_DRIFT
            Assert.True(op.SelectTemplate("tpl_drift"));
            Assert.Null(op.RunAutonomousCycle());
            Assert.Equal("TEMPLATE_CONTEXT_DRIFT", op.LastErrorCode);

            // G-NEG-04(d): PayloadVerified == false -> PAYLOAD_UNVERIFIED
            Assert.True(op.SelectTemplate("tpl_frozen"));
            backend.PayloadVerified = false;
            Assert.True(op.RefreshState());
            Assert.False(op.IsContextPinMatched);
            Assert.Equal("PAYLOAD_UNVERIFIED", op.ContextDriftReason);
            Assert.False(op.RunAutonomousCycleButton.IsEnabled);
            Assert.Null(op.RunAutonomousCycle());
            Assert.Equal("PAYLOAD_UNVERIFIED", op.LastErrorCode);
            backend.PayloadVerified = true;
            Assert.True(op.RefreshState());
            Assert.True(op.IsContextPinMatched);

            // Model hash drift -> TEMPLATE_CONTEXT_DRIFT:model_hash
            backend.ActiveModelSha = ShaA;
            Assert.True(op.RefreshState());
            Assert.False(op.IsContextPinMatched);
            Assert.Equal("TEMPLATE_CONTEXT_DRIFT:model_hash", op.ContextDriftReason);
            backend.ActiveModelSha = ShaM;
            Assert.True(op.RefreshState());

            // Dry-Run & T1 & CiA-402 not-op-enabled block CanRun
            var drySnap = MakeSnap(mode: CellOperatingMode.Auto, role: HmiUserRoleWire.Operator, dryRun: true);
            op.OnLive(SafeEval(), CellOperatingMode.Auto, HmiUserRole.Operator, true, in drySnap);
            Assert.False(op.RunAutonomousCycleButton.IsEnabled);
            Assert.Null(op.RunAutonomousCycle());
            Assert.Equal("MODE_FORBIDDEN", op.LastErrorCode);

            var ciaBadSnap = MakeSnap(mode: CellOperatingMode.Auto, role: HmiUserRoleWire.Operator, w8: MakeWave8(ciaArmed: true, ciaOpEn: false));
            op.OnLive(SafeEval(), CellOperatingMode.Auto, HmiUserRole.Operator, true, in ciaBadSnap);
            Assert.False(op.RunAutonomousCycleButton.IsEnabled);
            Assert.Null(op.RunAutonomousCycle());
            Assert.Equal("SAFETY_MOTION_LOCKED", op.LastErrorCode);

            // G-POS-11: Happy autonomous cycle -> 8/8 G1..G8 PASS, exact labels, Pose bars, Audit, Compact 3D
            op.OnLive(SafeEval(), CellOperatingMode.Auto, HmiUserRole.Operator, true, in autoSnap);
            var rep = op.RunAutonomousCycle();
            Assert.NotNull(rep);
            Assert.Equal("OK", rep!.Status);
            Assert.Equal(8, rep.Gates.Count);
            string[] expectedGateHeads = ["G1 Ctx", "G2 Env", "G3 Perc", "G4 Trim", "G5 Pre", "G6 BeadQA", "G7 Budget", "G8 Shield"];
            for (int i = 0; i < 8; i++)
            {
                Assert.Contains(expectedGateHeads[i], op.GateLabels[i].Text);
                Assert.Contains("PASS", op.GateLabels[i].Text);
            }
            Assert.Contains("1 / 1", op.DisplayedPasses);
            Assert.Contains("124.7µs", op.DisplayedAudit);
            Assert.Contains("1733500001234567", op.DisplayedAudit);
            Assert.Equal(50.0, op.PoseDeviationBars[0].Value, 1); // dx=3.0 / 6.0 = 50%
            Assert.Equal(0.0, OperatorAutonomyScreenView.ComputeDeviationPct(0.0, 0.0));
            Assert.True(op.CompactViewport.RenderedNodeCount > 0);
            Assert.False(op.IsStaleOverlayVisible);

            // G2 FAIL displays InterventionCode on Gate 2
            backend.FailG2Envelope = true;
            var failRep = op.RunAutonomousCycle();
            Assert.NotNull(failRep);
            Assert.Contains("FAIL:POSE_OUTSIDE_APPROVED_ENVELOPE", op.GateLabels[1].Text);
            Assert.Equal(100.0, op.PoseDeviationBars[0].Value, 1);
            backend.FailG2Envelope = false;

            // Malformed envelope fails closed
            backend.ReturnBadAutonomyEnvelope = true;
            Assert.Null(op.RunAutonomousCycle());
            Assert.Equal("INVALID_AUTONOMY_REPORT", op.LastErrorCode);
            backend.ReturnBadAutonomyEnvelope = false;

            // Multi-DOF FillRobot smoke across 4/5/7/9 DOF (zero crashes!)
            foreach (var (n, arm, mask) in new (int, int, ushort)[] { (4, 4, 0b0100), (5, 5, 0b00111), (7, 7, 0), (9, 6, 0b001_000000) })
            {
                var sNdof = MakeSnap(activeJoints: n, armDof: arm, kindMask: mask, mode: CellOperatingMode.Auto, role: HmiUserRoleWire.Operator);
                op.OnLive(SafeEval(), CellOperatingMode.Auto, HmiUserRole.Operator, true, in sNdof);
                Assert.True(op.CompactViewport.RenderedNodeCount >= n + 1);
            }

            // F058 offline/stale clears 8 gates, 6 pose bars, context pin, 3D scene; Stop ■ stays enabled & sends STOP_JOB
            var staleSnap = MakeSnap(mode: CellOperatingMode.Auto, fresh: ConnectionFreshnessState.StaleTelemetry);
            op.OnLive(StaleEval(), CellOperatingMode.Auto, HmiUserRole.Operator, true, in staleSnap);
            Assert.True(op.IsStaleOverlayVisible);
            Assert.False(op.IsContextPinMatched);
            Assert.Equal("OFFLINE_STALE", op.ContextDriftReason);
            Assert.All(op.GateLabels, l => Assert.Contains("NOT_EVALUATED", l.Text));
            Assert.All(op.PoseDeviationBars, b => Assert.Equal(0.0, b.Value));
            Assert.Equal(0, op.CompactViewport.RenderedNodeCount);
            Assert.True(op.EmergencyStopButton.IsEnabled);
            spy.ClearRequests();
            Assert.True(op.DispatchEmergencyStop().Ok);
            Assert.Contains(spy.SnapshotRequests(), r => r.Type == "STOP_JOB");
        }
        finally { win.Close(); client.Dispose(); mock.Dispose(); }
    }

    // -------------------------------------------------------------------------
    // 2. M8-02 (G-NEG-04e, G-NEG-06)
    // -------------------------------------------------------------------------
    [AvaloniaFact]
    public async Task M8_02_BeadRejectLatch_And_TwoStepT1ExpertToctouRecoveryModal()
    {
        var (win, client, spy, mock, backend) = CreateHarness(HmiUserRole.Expert);
        try
        {
            var op = win.OperatorView;
            var modal = op.BeadRecoveryModal;
            Assert.True(modal.VisualInspectionCheckBox.MinHeight >= 52);
            Assert.True(modal.OperatorResetCheckBox.MinHeight >= 52);
            Assert.False(modal.VisualInspectionCheckBox.IsChecked == true);
            Assert.False(modal.OperatorResetCheckBox.IsChecked == true);

            // Autonomy G6 latch triggers red banner + verbatim text (independent of Wave8 latch)
            backend.AutonomyBeadRejectLatched = true;
            backend.AutonomyBeadRejectReason = "ISO5817_UNDERCUT_G6";
            var latchAutoSnap = MakeSnap(mode: CellOperatingMode.Auto, role: HmiUserRoleWire.Expert, w8: MakeWave8(beadLatched: true, defect: "ISO5817_UNDERCUT_G6"));
            op.OnLive(SafeEval(), CellOperatingMode.Auto, HmiUserRole.Expert, true, in latchAutoSnap);
            Assert.True(op.IsBeadRejectLatched);
            Assert.True(op.IsBeadRejectBannerVisible);

            op.OpenRecoveryModal();
            Assert.True(modal.IsOpen);
            Assert.Contains("ISO5817_UNDERCUT_G6", modal.DisplayedReason);
            Assert.Contains("seam_u10_01", modal.DisplayedSeamId);
            Assert.False(modal.ResetLatchButton.IsEnabled); // AUTO mode + unchecked

            // Check both boxes -> still disabled in AUTO
            modal.VisualInspectionCheckBox.IsChecked = true;
            modal.OperatorResetCheckBox.IsChecked = true;
            Assert.False(modal.ResetLatchButton.IsEnabled);
            Assert.False(await modal.ResetLatchAsync());
            Assert.Equal("T1_MODE_REQUIRED", modal.LastErrorCode);

            // Switch to MANUAL_T1, Operator role -> disabled
            var t1Op = MakeSnap(mode: CellOperatingMode.ManualT1, role: HmiUserRoleWire.Operator, w8: MakeWave8(beadLatched: true, defect: "ISO5817_UNDERCUT_G6"));
            op.OnLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Operator, true, in t1Op);
            Assert.False(modal.ResetLatchButton.IsEnabled);

            // Switch to MANUAL_T1 + Expert + Estop -> disabled
            var t1Est = MakeSnap(mode: CellOperatingMode.ManualT1, role: HmiUserRoleWire.Expert, estop: true, w8: MakeWave8(beadLatched: true, defect: "ISO5817_UNDERCUT_G6"));
            op.OnLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in t1Est);
            Assert.False(modal.ResetLatchButton.IsEnabled);

            // Switch to MANUAL_T1 + Expert + Fresh + !Estop + both checked -> enabled!
            Assert.True(client.SwitchOperationMode(CellOperatingMode.ManualT1).Ok);
            _ = client.PollNow();
            var t1Exp = MakeSnap(mode: CellOperatingMode.ManualT1, role: HmiUserRoleWire.Expert, w8: MakeWave8(beadLatched: true, defect: "ISO5817_UNDERCUT_G6"));
            op.OnLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in t1Exp);
            Assert.True(modal.ResetLatchButton.IsEnabled);

            // TOCTOU (a): Mode switches to AUTO mid-await -> TOCTOU_ABORTED, 0 ACK sent
            int ackBefore = backend.AckAutonomyCount;
            var toctouModePrompt = new FailClosedTwoStepSafetyPrompt((_, _) =>
            {
                Assert.True(client.SwitchOperationMode(CellOperatingMode.Auto).Ok);
                return ValueTask.FromResult((true, true));
            });
            Assert.False(await modal.ResetLatchAsync(toctouModePrompt));
            Assert.Equal("TOCTOU_ABORTED", modal.LastErrorCode);
            Assert.Equal(ackBefore, backend.AckAutonomyCount);
            Assert.True(client.SwitchOperationMode(CellOperatingMode.ManualT1).Ok);
            _ = client.PollNow();

            // TOCTOU (b): Checkbox unchecked mid-await -> TOCTOU_ABORTED, 0 ACK sent
            var toctouUncheckPrompt = new FailClosedTwoStepSafetyPrompt((_, _) =>
            {
                modal.OperatorResetCheckBox.IsChecked = false;
                return ValueTask.FromResult((true, true));
            });
            Assert.False(await modal.ResetLatchAsync(toctouUncheckPrompt));
            Assert.Equal("TOCTOU_ABORTED", modal.LastErrorCode);
            Assert.Equal(ackBefore, backend.AckAutonomyCount);
            modal.OperatorResetCheckBox.IsChecked = true;

            // TOCTOU (c): Disconnect mid-await -> DISCONNECTED, 0 ACK sent
            var toctouDiscPrompt = new FailClosedTwoStepSafetyPrompt((_, _) =>
            {
                client.Disconnect();
                return ValueTask.FromResult((true, true));
            });
            Assert.False(await modal.ResetLatchAsync(toctouDiscPrompt));
            Assert.Equal("DISCONNECTED", modal.LastErrorCode);
            Assert.Equal(ackBefore, backend.AckAutonomyCount);

            // Reconnect cleanly
            Assert.True(client.Connect("inproc://u10-rep", "inproc://u10-pub"));
            Assert.True(client.SwitchUserRole(HmiUserRole.Expert, "kuka_expert").Ok);
            _ = client.PollNow();
            op.OnLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in t1Exp);
            modal.VisualInspectionCheckBox.IsChecked = true;
            modal.OperatorResetCheckBox.IsChecked = true;

            // Fail-closed ACK validation: wrong type / missing bead_reject_latched / still latched
            backend.AckWrongType = true;
            Assert.False(await modal.ResetLatchAsync());
            Assert.Equal("INVALID_ACK_RESPONSE", modal.LastErrorCode);
            Assert.True(modal.IsOpen);
            backend.AckWrongType = false;

            backend.AckOmitLatchedField = true;
            Assert.False(await modal.ResetLatchAsync());
            Assert.Equal("LATCH_STILL_ACTIVE", modal.LastErrorCode);
            Assert.True(modal.IsOpen);
            backend.AckOmitLatchedField = false;

            backend.AckKeepLatchedTrue = true;
            Assert.False(await modal.ResetLatchAsync());
            Assert.Equal("LATCH_STILL_ACTIVE", modal.LastErrorCode);
            Assert.True(modal.IsOpen);
            backend.AckKeepLatchedTrue = false;

            backend.StaleTemplateStateLatched = true;
            Assert.False(await modal.ResetLatchAsync());
            Assert.Equal("LATCH_STILL_ACTIVE", modal.LastErrorCode);
            Assert.True(modal.IsOpen);
            backend.StaleTemplateStateLatched = false;
            backend.AutonomyBeadRejectLatched = true;

            // Happy path (Autonomy-only latch): ACK_AUTONOMY_BEAD_REJECT(true, true) + PollNow + GET_SKILL_TEMPLATE_STATE -> modal closes & op latch clears immediately
            spy.ClearRequests();
            int revBefore = backend.ReviewBeadAckDefectCount;
            Assert.True(await modal.ResetLatchAsync(), $"Recovery failed: {modal.LastErrorCode} {modal.DisplayedError}");
            Assert.False(modal.IsOpen);
            Assert.False(op.IsBeadRejectLatched);
            Assert.False(op.IsBeadRejectBannerVisible);
            var ackReq = Assert.Single(spy.SnapshotRequests(), r => r.Type == "ACK_AUTONOMY_BEAD_REJECT");
            Assert.True(ackReq.Payload!["visual_inspection_confirmed"]!.GetValue<bool>());
            Assert.True(ackReq.Payload!["operator_reset_confirmed"]!.GetValue<bool>());
            Assert.Equal(revBefore, backend.ReviewBeadAckDefectCount);

            // MAJOR-1 (a): Wave8-only latch from INSPECT_POSTWELD_BEAD("undercut_reject") -> M8-02 -> sends ONLY REVIEW_BEAD_INSPECTION(ack_defect), 0 spurious ACK_AUTONOMY_BEAD_REJECT!
            var vv = op.VisionView;
            vv.WorkpieceFrameBox.Text = "wp_fixture_7";
            vv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in t1Exp, CobotShellHost.BadgeSim);
            Assert.True(vv.InspectPostWeldBead("undercut_reject"));
            Assert.True(backend.Wave8BeadRejectLatched);
            Assert.False(backend.AutonomyBeadRejectLatched);
            var sW8Lat = client.PollNow();
            op.OnLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in sW8Lat);
            Assert.True(op.IsBeadRejectLatched);
            op.OpenRecoveryModal();
            modal.VisualInspectionCheckBox.IsChecked = true;
            modal.OperatorResetCheckBox.IsChecked = true;
            int ackBeforeW8 = backend.AckAutonomyCount;
            spy.ClearRequests();
            Assert.True(await modal.ResetLatchAsync(), $"Wave8-only M8-02 recovery failed: {modal.LastErrorCode} {modal.DisplayedError}");
            Assert.False(modal.IsOpen);
            Assert.False(backend.Wave8BeadRejectLatched);
            Assert.Equal(ackBeforeW8, backend.AckAutonomyCount); // 0 spurious ACK_AUTONOMY_BEAD_REJECT
            var revAck = Assert.Single(spy.SnapshotRequests(), r => r.Type == "REVIEW_BEAD_INSPECTION");
            Assert.Equal("ack_defect", revAck.Payload!["decision"]!.GetValue<string>());
            Assert.True(revAck.Payload!["operator_confirmed"]!.GetValue<bool>());

            // MAJOR-1 (b): Dual-latch (BOTH Wave8 AND Autonomy active) -> clears BOTH latches and verifies both false!
            backend.Wave8BeadRejectLatched = true;
            backend.BeadDefectReason = "WAVE8_DUAL_DEFECT";
            backend.AutonomyBeadRejectLatched = true;
            backend.AutonomyBeadRejectReason = "AUTONOMY_DUAL_DEFECT";
            var sDual = client.PollNow();
            op.OnLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in sDual);
            op.OpenRecoveryModal();
            modal.VisualInspectionCheckBox.IsChecked = true;
            modal.OperatorResetCheckBox.IsChecked = true;
            spy.ClearRequests();
            Assert.True(await modal.ResetLatchAsync(), $"Dual-latch recovery failed: {modal.LastErrorCode} {modal.DisplayedError}");
            Assert.False(backend.Wave8BeadRejectLatched);
            Assert.False(backend.AutonomyBeadRejectLatched);
            Assert.Contains(spy.SnapshotRequests(), r => r.Type == "REVIEW_BEAD_INSPECTION" && r.Payload?["decision"]?.GetValue<string>() == "ack_defect");
            Assert.Contains(spy.SnapshotRequests(), r => r.Type == "ACK_AUTONOMY_BEAD_REJECT");

            // MAJOR-1 (c): Neither latch active -> fail-closed NO_DEFECT_LATCH, 0 mutating commands
            op.OpenRecoveryModal();
            modal.VisualInspectionCheckBox.IsChecked = true;
            modal.OperatorResetCheckBox.IsChecked = true;
            spy.ClearRequests();
            Assert.False(await modal.ResetLatchAsync());
            Assert.Equal("NO_DEFECT_LATCH", modal.LastErrorCode);
            Assert.DoesNotContain(spy.SnapshotRequests(), r => r.Type is "REVIEW_BEAD_INSPECTION" or "ACK_AUTONOMY_BEAD_REJECT");
            modal.Close();
        }
        finally { win.Close(); client.Dispose(); mock.Dispose(); }
    }

    // -------------------------------------------------------------------------
    // 3. M8-03 (G-NEG-03, G-NEG-06, G-NEG-09)
    // -------------------------------------------------------------------------
    [AvaloniaFact]
    public void M8_03_WeldAssistantTechPack_ArcStop_CatalogCrudCas_WeaveFigure8_DryRun_AndArcStart()
    {
        var (win, client, spy, mock, backend) = CreateHarness(HmiUserRole.Expert);
        try
        {
            // Dual-route mount
            Assert.True(win.ShellHost.NavigateTo("cobot/weld-assistant"));
            Assert.True(win.ShellHost.NavigateTo("techpack/cobot-welding"));
            var wv = win.OperatorView.WeldView;

            // Pinned WELD ARC STOP >= 140x52 (#DC2626), ALWAYS enabled even when offline/stale
            Assert.True(wv.ArcStopButton.MinWidth >= 140 && wv.ArcStopButton.MinHeight >= 52);
            Assert.Equal(Color.FromRgb(0xDC, 0x26, 0x26), Assert.IsType<SolidColorBrush>(wv.ArcStopButton.Background).Color);
            var stale = MakeSnap(fresh: ConnectionFreshnessState.StaleTelemetry);
            wv.ApplyLiveState(StaleEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in stale);
            Assert.True(wv.ArcStopButton.IsEnabled);
            spy.ClearRequests();
            Assert.True(wv.DispatchArcStop().Ok);
            Assert.Contains(spy.SnapshotRequests(), r => r.Type == "WELD_ARC_STOP");

            // Monitor does not fabricate GasOk:True or 0.0mm/s when WeldState == null
            var noWsSnap = MakeSnap(includeWeldState: false);
            wv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in noWsSnap);
            Assert.Contains("GasOk:—", wv.DisplayedMonitor);
            Assert.Contains("MEAS:—", wv.DisplayedReqVsMeas);

            // Live fresh T1 + Expert -> catalog refresh + CRUD CAS + UP-11 Keypad
            var t1Exp = MakeSnap(mode: CellOperatingMode.ManualT1, role: HmiUserRoleWire.Expert);
            wv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in t1Exp);
            Assert.DoesNotContain("Offline", wv.DisplayedStatus);
            Assert.True(wv.RefreshCatalogs());
            Assert.Single(wv.Recipes);
            Assert.Single(wv.Weaves);
            Assert.True(wv.SelectRecipeSlot(1));
            Assert.NotNull(wv.CurrentPreviewSeam);

            var kp = wv.CreateKeypadForField("wire_feed");
            Assert.NotNull(kp);
            kp!.SetRawInput("6200");
            Assert.True(kp.TryConfirmAndClose());
            Assert.True(wv.CommitKeypadResult("wire_feed", kp));
            Assert.True(wv.SaveRecipeSlot()); // CAS rev 1 -> 2
            Assert.Equal(2UL, wv.Recipes[1].SavedRevision);
            Assert.False(wv.SaveRecipeSlot(er: 1UL));
            Assert.Equal("REVISION_CONFLICT", wv.LastErrorCode);

            // Preserves table on cannot_delete_active_recipe
            backend.RefuseActiveRecipeDelete = true;
            Assert.False(wv.DeleteSelectedRecipeSlot());
            Assert.True(wv.Recipes.ContainsKey(1));
            backend.RefuseActiveRecipeDelete = false;

            // Malformed catalog ack fails closed
            backend.MalformedCatalogAck = true;
            Assert.False(wv.SaveRecipeSlot());
            Assert.Equal("INVALID_CATALOG_RESPONSE", wv.LastErrorCode);
            backend.MalformedCatalogAck = false;

            // FIGURE8 with Figure8Ratio <= 0 rejected IMMEDIATELY on UI (SelectionChanged + SetNumericField + Keypad min + disabled Save/Apply)
            wv.SelectSubTab(1);
            Assert.True(wv.SelectWeaveSlot(1));
            wv.WeavePatternComboBox.SelectedItem = "TRIANGULAR";
            Assert.True(wv.SetNumericField("fig8_ratio", 0.0, "ratio"));
            wv.WeavePatternComboBox.SelectedItem = "FIGURE8";
            Assert.Equal("INVALID_WEAVE_ARGS", wv.LastErrorCode);
            Assert.False(wv.SaveWeaveButton.IsEnabled);
            Assert.False(wv.ApplyWeaveButton.IsEnabled);
            Assert.False(wv.SetNumericField("fig8_ratio", 0.0, "ratio"));
            var fig8Kp = wv.CreateKeypadForField("fig8_ratio");
            Assert.NotNull(fig8Kp);
            fig8Kp!.SetRawInput("0");
            Assert.False(fig8Kp.IsCurrentInputValid);
            Assert.Equal(TouchNumericKeypadDialog.ErrOutOfRange, fig8Kp.CurrentErrorCode);
            Assert.True(wv.SetNumericField("fig8_ratio", 0.45, "ratio"));
            Assert.True(wv.SaveWeaveButton.IsEnabled);
            Assert.True(wv.SaveWeaveSlot());
            Assert.Equal("FIGURE8", wv.Weaves[1].Pattern);

            // WELD_SET_DRY_RUN locks on BurstActive / Paused / Postflow / !T1 / Operator
            foreach (var badSnap in new[]
            {
                MakeSnap(burstActive: true), MakeSnap(pausedInSeam: true), MakeSnap(postflow: true),
                MakeSnap(weldState: "POSTFLOW"), MakeSnap(mode: CellOperatingMode.Auto)
            })
            {
                wv.ApplyLiveState(SafeEval(), badSnap.OperatingMode, HmiUserRole.Expert, true, in badSnap);
                Assert.False(wv.DryRunToggleButton.IsEnabled);
                Assert.False(wv.ToggleDryRun(true));
            }
            wv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Operator, true, in t1Exp);
            Assert.False(wv.DryRunToggleButton.IsEnabled);
            Assert.False(wv.ToggleDryRun(true));
            Assert.Equal("INSUFFICIENT_ROLE", wv.LastErrorCode);

            // Dry-Run ON shows DRY-RUN ACTIVE badge
            wv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in t1Exp);
            Assert.True(wv.ToggleDryRun(true));
            var drySnap = MakeSnap(dryRun: true);
            wv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in drySnap);
            Assert.True(wv.IsDryRunBadgeVisible);

            // Interrupt ack -> Overlap restart sequence
            var pausedSnap = MakeSnap(pausedInSeam: true, weldAcked: false);
            wv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in pausedSnap);
            Assert.True(wv.AckInterruptButton.IsEnabled);
            Assert.False(wv.OverlapRestartButton.IsEnabled);
            Assert.True(wv.AcknowledgeWeldInterrupt());
            var ackedSnap = MakeSnap(pausedInSeam: true, weldAcked: true, overlapReady: false);
            wv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in ackedSnap);
            Assert.True(wv.OverlapRestartButton.IsEnabled);
            Assert.True(wv.PrepareSeamOverlapRestart());

            // WELD_ARC_START: blocked in T1 (MODE_FORBIDDEN), blocked on DryRun/LockOff/!GasOk/PwrFault/FAULT_LATCHED; allowed ONLY in AUTO + Expert + clean
            wv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in t1Exp);
            Assert.False(wv.ArcStartButton.IsEnabled);
            Assert.False(wv.StartManualArc());
            Assert.Equal("MODE_FORBIDDEN", wv.LastErrorCode);

            var autoDry = MakeSnap(mode: CellOperatingMode.Auto, dryRun: true);
            wv.ApplyLiveState(SafeEval(), CellOperatingMode.Auto, HmiUserRole.Expert, true, in autoDry);
            Assert.False(wv.StartManualArc());
            Assert.Equal("ARC_START_LOCKED", wv.LastErrorCode);

            var autoNoGas = MakeSnap(mode: CellOperatingMode.Auto, gasOk: false);
            wv.ApplyLiveState(SafeEval(), CellOperatingMode.Auto, HmiUserRole.Expert, true, in autoNoGas);
            Assert.False(wv.StartManualArc());
            Assert.Equal("WELD_FAULT_LATCHED", wv.LastErrorCode);

            var autoClean = MakeSnap(mode: CellOperatingMode.Auto, gasOk: true, pwrFault: false, dryRun: false, powerLockedOff: false);
            wv.ApplyLiveState(SafeEval(), CellOperatingMode.Auto, HmiUserRole.Expert, true, in autoClean);
            Assert.True(wv.ArcStartButton.IsEnabled);
            Assert.True(wv.StartManualArc());

            // Disconnect clears catalogs & seam preview
            wv.ApplyLiveState(OffEval(), CellOperatingMode.ManualT1, HmiUserRole.Operator, false, in stale);
            Assert.Empty(wv.Recipes);
            Assert.Empty(wv.Weaves);
            Assert.Null(wv.CurrentPreviewSeam);
        }
        finally { win.Close(); client.Dispose(); mock.Dispose(); }
    }

    // -------------------------------------------------------------------------
    // 4. M8-04 (G-POS-12, G-NEG-05, G-NEG-08)
    // -------------------------------------------------------------------------
    [AvaloniaFact]
    public void M8_04_MachineTendingE7_ArcOffEnforced_NdofZeroTail_ThreeLayerInvariant_AndSkillFlowInsert()
    {
        var (win, client, spy, mock, backend) = CreateHarness(HmiUserRole.Expert, activeJoints: 9, armDof: 6, kindMask: 0b001_000000);
        try
        {
            Assert.True(win.ShellHost.NavigateTo("cobot/machine-tending"));
            Assert.True(win.ShellHost.NavigateTo("techpack/cobot-machine-tending"));
            var tv = win.OperatorView.TendingView;

            Assert.True(tv.CaptureStartButton.MinWidth >= 140 && tv.CaptureStartButton.MinHeight >= 48);
            Assert.True(tv.RunPickPlaceButton.MinWidth >= 180 && tv.RunPickPlaceButton.MinHeight >= 56);

            // 9-DOF valid morphology (6R + Track mm + 2R pos + zero tail "—")
            double[] q9 = [0.1, -0.2, 0.3, 0, 0, 0, 0.45, 0.1, -0.1, 0, 0];
            var snap9 = MakeSnap(activeJoints: 9, armDof: 6, kindMask: 0b001_000000, q11: q9, arcOn: false);
            tv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap9);
            Assert.DoesNotContain("Offline", tv.DisplayedStatus);
            Assert.True(tv.IsMorphologyValid);
            Assert.True(tv.IsArcOffVerified);
            Assert.Equal("ArcOn = FALSE Verified", tv.DisplayedArcBadge);
            Assert.True(tv.CaptureStartButton.IsEnabled);
            Assert.True(tv.CaptureKnot(0));

            // ADR-009 zero-tail rejected in SetKnotSi11
            double[] badTail = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0.01, 0];
            Assert.False(tv.SetKnotSi11(1, badTail));
            Assert.Equal("NON_ZERO_INACTIVE_TAIL", tv.LastErrorCode);

            // Corrupt live tail -> IsMorphologyValid == false -> UNKNOWN / STALE (—) & locks Capture/Run
            var badMorphSnap = MakeSnap(activeJoints: 9, armDof: 6, kindMask: 0b001_000000, q11: badTail, arcOn: false);
            tv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in badMorphSnap);
            Assert.False(tv.IsMorphologyValid);
            Assert.False(tv.CaptureStartButton.IsEnabled);
            Assert.False(tv.RunPickPlaceButton.IsEnabled);
            Assert.Contains("UNKNOWN / STALE", tv.KnotListBox.ItemsSource!.Cast<string>().First());
            Assert.Equal("TELEMETRY_INVALID", tv.RunPickPlace().ErrorCode);

            // Restore clean 9-DOF, set speed_scale & digital_out_mask64
            tv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap9);
            var kp = tv.CreateSpeedKeypad();
            kp.SetRawInput("0.40");
            Assert.True(kp.TryConfirmAndClose());
            Assert.True(tv.CommitSpeedKeypad(kp));
            Assert.Equal(0.40, tv.SpeedScale, 3);
            Assert.False(tv.SetSpeedScale(0.0));
            Assert.False(tv.SetSpeedScale(1.2));
            Assert.True(tv.SetDigitalOutMask64(0x14UL));

            // Layer 1 (G-NEG-08): Pre-ArcOn -> ARC_ACTIVE_FORBIDS_MACHINE_TEND, 0 EXECUTE_TYPED_SKILL sent
            var arcSnap = MakeSnap(activeJoints: 9, armDof: 6, kindMask: 0b001_000000, q11: q9, arcOn: true);
            backend.WeldArcOn = true;
            tv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in arcSnap);
            Assert.False(tv.IsArcOffVerified);
            Assert.False(tv.RunPickPlaceButton.IsEnabled);
            int before1 = backend.TypedSkillCount;
            var rL1 = tv.RunPickPlace();
            Assert.False(rL1.Ok);
            Assert.Equal("ARC_ACTIVE_FORBIDS_MACHINE_TEND", rL1.ErrorCode);
            Assert.Equal(before1, backend.TypedSkillCount);
            backend.WeldArcOn = false;

            // Layer 2: RPC response returns arc_enabled:true -> immediate WELD_ARC_STOP + STOP_JOB + SAFETY_INVARIANT_VIOLATION
            tv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap9);
            backend.TypedSkillReturnArcEnabled = true;
            spy.ClearRequests();
            var rL2 = tv.RunPickPlace();
            Assert.False(rL2.Ok);
            Assert.Equal("SAFETY_INVARIANT_VIOLATION", rL2.ErrorCode);
            Assert.Contains(spy.SnapshotRequests(), r => r.Type == "WELD_ARC_STOP");
            Assert.Contains(spy.SnapshotRequests(), r => r.Type == "STOP_JOB");
            backend.TypedSkillReturnArcEnabled = false;

            // Layer 3: Post-PollNow ArcOn becomes true -> immediate WELD_ARC_STOP + STOP_JOB + SAFETY_INVARIANT_VIOLATION
            backend.TypedSkillFlipPostArcOn = true;
            spy.ClearRequests();
            var rL3 = tv.RunPickPlace();
            Assert.False(rL3.Ok);
            Assert.Equal("SAFETY_INVARIANT_VIOLATION", rL3.ErrorCode);
            Assert.Contains(spy.SnapshotRequests(), r => r.Type == "WELD_ARC_STOP");
            Assert.Contains(spy.SnapshotRequests(), r => r.Type == "STOP_JOB");
            backend.TypedSkillFlipPostArcOn = false;
            backend.WeldArcOn = false;
            tv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap9);

            // Happy path (G-POS-12): ArcOn == false, digital_out_mask64 forwarded on wire, Fixture OBB synced
            spy.ClearRequests();
            var rOk = tv.RunPickPlace();
            Assert.True(rOk.Ok, $"E7 RunPickPlace failed: {rOk.ErrorCode} {rOk.Detail}");
            var skReq = Assert.Single(spy.SnapshotRequests(), r => r.Type == "EXECUTE_TYPED_SKILL");
            Assert.Equal(0x14UL, skReq.Payload!["digital_out_mask64"]!.GetValue<ulong>());
            Assert.NotNull(tv.ActiveFixtureObb);

            // SkillFlow insert: repeated calls generate unique IDs sf_e7_grip_1/2 + sf_e7_wait_1/2
            Assert.True(tv.InsertGripperAndWaitIntoProgram(), $"Insert #1 failed: {tv.LastErrorCode}");
            Assert.True(tv.InsertGripperAndWaitIntoProgram(), $"Insert #2 failed: {tv.LastErrorCode}");
            Assert.NotNull(win.PolyScopePanel.TreeModel.FindNode("sf_e7_grip_1"));
            Assert.NotNull(win.PolyScopePanel.TreeModel.FindNode("sf_e7_wait_1"));
            Assert.NotNull(win.PolyScopePanel.TreeModel.FindNode("sf_e7_grip_2"));
            Assert.NotNull(win.PolyScopePanel.TreeModel.FindNode("sf_e7_wait_2"));

            // Operator role blocks insert
            tv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Operator, true, in snap9);
            Assert.False(tv.InsertGripperAndWaitIntoProgram());
            Assert.Equal("INSERT_LOCKED", tv.LastErrorCode);
        }
        finally { win.Close(); client.Dispose(); mock.Dispose(); }
    }

    // -------------------------------------------------------------------------
    // 5. M8-05 (G-NEG-06, B22-DEBT-02 [SIM] vs [HW — CiA-402])
    // -------------------------------------------------------------------------
    [AvaloniaFact]
    public async Task M8_05_Vision6dAndBeadQa_HandEye_Rigid16_Iso5817_TwoStepToctou_AndB22Debt02SimHwGate()
    {
        var (win, client, spy, mock, backend) = CreateHarness(HmiUserRole.Expert);
        try
        {
            Assert.True(win.ShellHost.NavigateTo("cobot/vision6d"));
            Assert.True(win.ShellHost.NavigateTo("techpack/cobot-vision6d"));
            var vv = win.OperatorView.VisionView;
            vv.WorkpieceFrameBox.Text = "wp_fixture_7";

            // [SIM] badge -> SimParamsPanel visible & preset allowed
            var simSnap = MakeSnap(mode: CellOperatingMode.ManualT1, role: HmiUserRoleWire.Expert, w8: MakeWave8(percOn: true));
            vv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in simSnap, CobotShellHost.BadgeSim);
            Assert.True(vv.IsSimModeActive);
            Assert.True(vv.SimParamsPanel.IsVisible);
            Assert.True(vv.BeadQaPresetComboBox.IsEnabled);
            Assert.True(vv.SetSimulationBeadQaPreset("underfill_rework"));

            // Perception offline on live Wave8 triggers F068 banner immediately
            var percOffSnap = MakeSnap(w8: MakeWave8(percOn: false));
            vv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in percOffSnap, CobotShellHost.BadgeSim);
            Assert.True(vv.IsPerceptionOfflineVisible);
            Assert.False(vv.Locate6dButton.IsEnabled);
            Assert.False(vv.InspectBeadButton.IsEnabled);
            Assert.False(vv.LocateWorkpiece6d());
            Assert.Equal("PERCEPTION_OFFLINE", vv.LastErrorCode);

            // Restore Perception online -> hand_eye_corrupt locks Vision 6D
            vv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in simSnap, CobotShellHost.BadgeSim);
            backend.HandEyeCorrupt = true;
            Assert.True(vv.RefreshFromDaemon());
            Assert.True(vv.IsHandEyeCorruptVisible);
            Assert.False(vv.LocateWorkpiece6d());
            Assert.Equal("hand_eye_corrupt", vv.LastErrorCode);
            backend.HandEyeCorrupt = false;
            Assert.True(vv.RefreshFromDaemon());

            // LOCATE_WORKPIECE_6D with valid SO(3) -> never auto-selects (requires Reviewed3dCheckBox), pushes envelope to 3D
            spy.ClearRequests();
            Assert.True(vv.LocateWorkpiece6d());
            Assert.Contains(spy.SnapshotRequests(), r => r.Type == "LOCATE_WORKPIECE_6D" && r.Payload!.ContainsKey("specular_outlier_ratio"));
            Assert.True(vv.IsRigidMatrixValid);
            Assert.Contains("SO(3) OK", vv.DisplayedMatrix);
            Assert.NotNull(vv.ActivePoseEnvelope);
            Assert.False(vv.AcceptPoseButton.IsEnabled);
            Assert.False(vv.ReviewWorkpiecePose(true));
            Assert.Equal("REVIEW_3D_REQUIRED", vv.LastErrorCode);

            // SCENE_STALE locks proposal
            vv.Reviewed3dCheckBox.IsChecked = true;
            backend.ForcePoseStaleError = true;
            Assert.False(vv.ReviewWorkpiecePose(true));
            Assert.True(vv.IsProposalSceneStale);
            Assert.False(vv.AcceptPoseButton.IsEnabled);
            backend.ForcePoseStaleError = false;

            // Non-orthonormal matrix rejected fail-closed at BOTH codec layer AND UI defense-in-depth
            Assert.False(Workcell6dSupervisionFormatter.IsValidRigid16([2, 0, 0, 400, 0, 1, 0, 0, 0, 0, 1, 200, 0, 0, 0, 1]));
            var w6Field = typeof(Vision6dAndBeadQaView).GetField("_w6", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic)!;
            var applyF = typeof(Vision6dAndBeadQaView).GetMethod("ApplyF", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic)!;
            var curW6 = Assert.IsType<Workcell6dStateDto>(w6Field.GetValue(vv));
            var badW6 = curW6 with { HasPoseProposal = true, PoseProposalId = "pose_bad_mat", LastCollisionVerdict = "CLEAR", TBaseWorkpiece = [2, 0, 0, 400, 0, 1, 0, 0, 0, 0, 1, 200, 0, 0, 0, 1] };
            applyF.Invoke(vv, [badW6, null, null]);
            Assert.False(vv.IsRigidMatrixValid);
            Assert.Contains("INVALID_RIGID_MATRIX", vv.DisplayedMatrix);
            Assert.Null(vv.ActivePoseEnvelope);
            vv.Reviewed3dCheckBox.IsChecked = true;
            Assert.False(vv.ReviewWorkpiecePose(true));
            Assert.Equal("INVALID_RIGID_MATRIX", vv.LastErrorCode);

            backend.PoseProposalId = "pose_p2";
            backend.PoseMatrix16 = [1, 0, 0, 460, 0, 1, 0, 12, 0, 0, 1, 255, 0, 0, 0, 1];
            Assert.True(vv.RefreshFromDaemon());
            vv.Reviewed3dCheckBox.IsChecked = true;
            Assert.True(vv.ReviewWorkpiecePose(true));

            // ISO 5817 REWORK_CAP_PROPOSAL + 2-Step TOCTOU (<= 1 pass, |trim| <= 0.20)
            Assert.True(vv.InspectPostWeldBead("underfill_rework"));
            var rwSnap = MakeSnap(w8: MakeWave8(hasBead: true, beadPid: "bead_p1", qClass: "REWORK_CAP_PROPOSAL", rwPerm: true, trvTrim: -0.10, wireTrim: 0.12));
            vv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in rwSnap, CobotShellHost.BadgeSim);
            Assert.Equal("REWORK_CAP_PROPOSAL", vv.DisplayedBeadCardClass);
            Assert.True(vv.AcceptReworkButton.IsEnabled);

            // TOCTOU: proposal_id swaps mid-await -> TOCTOU_ABORTED
            var swapPidPrompt = new FailClosedTwoStepSafetyPrompt((_, _) =>
            {
                backend.BeadProposalId = "bead_p_swapped";
                return ValueTask.FromResult((true, true));
            });
            Assert.False(await vv.AcceptBeadReworkAsync(swapPidPrompt));
            Assert.Equal("TOCTOU_ABORTED", vv.LastErrorCode);
            backend.BeadProposalId = "bead_p1";
            _ = client.PollNow();

            // 1-step direct call WITHOUT 2-step UI confirmation panel MUST FAIL CLOSED (no single-click bypass!)
            Assert.False(vv.BeadConfirmPanel.IsVisible);
            Assert.False(await vv.AcceptBeadReworkAsync());
            Assert.Equal("NO_CONFIRMATION_HANDLER", vv.LastErrorCode);

            // Real 2-step UI confirmation: BeginBeadReworkConfirm opens panel unchecked; unchecked still fails closed
            Assert.True(vv.BeginBeadReworkConfirm());
            Assert.True(vv.BeadConfirmPanel.IsVisible);
            Assert.False(vv.BeadConfirmCheckBox.IsChecked == true);
            Assert.False(vv.BeadConfirmButton.IsEnabled);
            Assert.False(await vv.AcceptBeadReworkAsync());
            Assert.Equal("NO_CONFIRMATION_HANDLER", vv.LastErrorCode);

            // Check 2-step confirmation box -> Bad envelope response fails closed
            vv.BeadConfirmCheckBox.IsChecked = true;
            Assert.True(vv.BeadConfirmButton.IsEnabled);
            backend.BadBeadReviewEnvelope = true;
            Assert.False(await vv.AcceptBeadReworkAsync());
            Assert.Equal("INVALID_REVIEW_RESPONSE", vv.LastErrorCode);
            backend.BadBeadReviewEnvelope = false;

            // Happy Accept Rework (1/1) via 2-step UI -> closes panel, syncs RW:1/1 to Operator view, 2nd attempt blocked REWORK_BUDGET_EXHAUSTED
            Assert.True(await vv.AcceptBeadReworkAsync(), $"AcceptBeadReworkAsync failed: {vv.LastErrorCode}");
            Assert.False(vv.BeadConfirmPanel.IsVisible);
            Assert.Contains("RW:1/1", win.OperatorView.DisplayedAudit);
            Assert.False(vv.BeginBeadReworkConfirm());
            Assert.Equal("REWORK_BUDGET_EXHAUSTED", vv.LastErrorCode);
            Assert.False(await vv.AcceptBeadReworkAsync());
            Assert.Equal("REWORK_BUDGET_EXHAUSTED", vv.LastErrorCode);

            // REJECT_DEFECT -> 1-step bypass blocked; 2-step UI confirm unlocks AckBeadDefectAsync & Open Recovery (M8-02)
            Assert.True(vv.InspectPostWeldBead("undercut_reject"));
            var rejSnap = MakeSnap(w8: MakeWave8(beadLatched: true, defect: "ISO5817_UNDERCUT", hasBead: true, beadPid: "bead_p1", qClass: "REJECT_DEFECT"));
            vv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in rejSnap, CobotShellHost.BadgeSim);
            Assert.Equal("REJECT_DEFECT", vv.DisplayedBeadCardClass);
            Assert.True(vv.OpenBeadRecoveryButton.IsVisible);
            Assert.True(vv.AckDefectButton.IsEnabled);
            Assert.False(await vv.AckBeadDefectAsync());
            Assert.Equal("NO_CONFIRMATION_HANDLER", vv.LastErrorCode);
            Assert.True(vv.BeginBeadDefectConfirm());
            Assert.True(vv.BeadConfirmPanel.IsVisible);
            vv.BeadConfirmCheckBox.IsChecked = true;
            Assert.True(await vv.AckBeadDefectAsync(), $"AckBeadDefectAsync failed: {vv.LastErrorCode}");
            Assert.False(vv.BeadConfirmPanel.IsVisible);

            // STRICT B22-DEBT-02: [HW — CiA-402] hides & hard-locks bead_qa_preset and omits ALL sim params on wire!
            vv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in simSnap, CobotShellHost.BadgeHwCia402);
            Assert.False(vv.IsSimModeActive);
            Assert.False(vv.SimParamsPanel.IsVisible);
            Assert.False(vv.BeadQaPresetComboBox.IsEnabled);
            Assert.False(vv.SetSimulationBeadQaPreset("underfill_rework"));
            Assert.Equal("SIM_PRESET_FORBIDDEN_ON_HW", vv.LastErrorCode);
            Assert.False(vv.InspectPostWeldBead("underfill_rework"));
            Assert.Equal("SIM_PRESET_FORBIDDEN_ON_HW", vv.LastErrorCode);

            spy.ClearRequests();
            Assert.True(vv.LocateWorkpiece6d());
            var hwLoc = Assert.Single(spy.SnapshotRequests(), r => r.Type == "LOCATE_WORKPIECE_6D");
            Assert.False(hwLoc.Payload!.ContainsKey("specular_outlier_ratio"));

            spy.ClearRequests();
            Assert.True(vv.InspectPostWeldBead());
            var hwInsp = Assert.Single(spy.SnapshotRequests(), r => r.Type == "INSPECT_POSTWELD_BEAD");
            Assert.False(hwInsp.Payload!.ContainsKey("bead_preset"));
            Assert.False(hwInsp.Payload!.ContainsKey("spatter_outlier_ratio"));
            Assert.False(hwInsp.Payload!.ContainsKey("noise_sigma_mm"));

            // Seam Tracking reset
            Assert.True(vv.ResetSeamTracking());
            Assert.Contains("Env=False", vv.DisplayedSeamTracking);
        }
        finally { win.Close(); client.Dispose(); mock.Dispose(); }
    }

    // -------------------------------------------------------------------------
    // 6. R3 Group 2 — Property Tests (Combinatorics & 9-Field Pin Drift Matrix)
    // -------------------------------------------------------------------------
    [AvaloniaFact]
    public void Property_R3_AllSafetyAndContextPinCombinatorics()
    {
        // A) ContextPin 9-field drift matrix + PayloadVerified + null raw + bad SHA
        var b = new StatefulAutonomyBackend();
        var rawBase = b.MakeTemplateJson("tpl_p", "APPROVED_FROZEN", ShaC, "wp_fixture_7");
        var tpl = BoundedAutonomyCodec.TryReadSkillTemplateState(new JsonObject
        {
            ["bead_reject_latched"] = false, ["bead_reject_reason"] = "NONE", ["total_cycles"] = 0UL, ["autonomous_passes"] = 0UL,
            ["context_pin"] = new JsonObject
            {
                ["robot_model_id"] = "robot_package_e2_valid", ["tcp_id"] = "torch_1", ["tcp_revision"] = 3UL,
                ["workpiece_frame_id"] = "wp_fixture_7", ["workpiece_frame_revision"] = 4UL,
                ["sensor_calibration_id"] = "hand_eye_1", ["sensor_calib_revision"] = 2UL,
                ["workspace_zones_revision"] = 5UL, ["payload_id"] = "torch_payload", ["payload_revision"] = 6UL,
                ["payload_verified"] = true, ["active_perception_model_sha256"] = ShaM
            },
            ["templates"] = new JsonArray(JsonNode.Parse(rawBase.ToJsonString()))
        })!;
        var rec = tpl.Templates[0];
        var pin = tpl.ContextPin;

        Assert.True(OperatorAutonomyScreenView.CheckContextPinMatch(rec, pin, rawBase, out string okRsn));
        Assert.Equal("", okRsn);
        Assert.False(OperatorAutonomyScreenView.CheckContextPinMatch(rec, pin, null, out string nullRsn));
        Assert.Equal("TEMPLATE_CONTEXT_DRIFT:manifest_pins_missing", nullRsn);
        Assert.False(OperatorAutonomyScreenView.CheckContextPinMatch(rec, pin with { PayloadVerified = false }, rawBase, out string pvRsn));
        Assert.Equal("PAYLOAD_UNVERIFIED", pvRsn);
        Assert.False(OperatorAutonomyScreenView.CheckContextPinMatch(rec, pin with { ActivePerceptionModelSha256 = "not_a_sha" }, rawBase, out string mhRsn));
        Assert.Equal("TEMPLATE_CONTEXT_DRIFT:model_hash", mhRsn);

        (string Key, JsonNode BadVal, string ExpectedTag)[] pinMutations =
        [
            ("robot_model_id", JsonValue.Create("other_robot")!, "robot"),
            ("tcp_id", JsonValue.Create("other_tcp")!, "tcp"),
            ("sensor_calibration_id", JsonValue.Create("other_he")!, "sensor"),
            ("payload_id", JsonValue.Create("other_pl")!, "payload"),
            ("tcp_revision", JsonValue.Create(99UL)!, "tcp_rev"),
            ("workpiece_frame_revision", JsonValue.Create(99UL)!, "wp_rev"),
            ("sensor_calib_revision", JsonValue.Create(99UL)!, "sensor_rev"),
            ("workspace_zones_revision", JsonValue.Create(99UL)!, "zones_rev"),
            ("payload_revision", JsonValue.Create(99UL)!, "payload_rev"),
            ("tcp_revision", JsonValue.Create(0UL)!, "tcp_rev")
        ];
        foreach (var (key, badVal, tag) in pinMutations)
        {
            var mutated = JsonNode.Parse(rawBase.ToJsonString())!.AsObject();
            mutated[key] = badVal;
            Assert.False(OperatorAutonomyScreenView.CheckContextPinMatch(rec, pin, mutated, out string drf));
            Assert.Equal($"TEMPLATE_CONTEXT_DRIFT:{tag}", drf);
        }

        // B) Full safety gate matrix across modes × roles × freshness × arc × backend badge
        var (win, client, _, mock, _) = CreateHarness(HmiUserRole.Expert);
        try
        {
            var op = win.OperatorView;
            var modal = op.BeadRecoveryModal;
            var wv = op.WeldView;
            var tv = op.TendingView;
            var vv = op.VisionView;
            modal.Open("ERR", 1, "seam_1");
            modal.VisualInspectionCheckBox.IsChecked = true;
            modal.OperatorResetCheckBox.IsChecked = true;

            foreach (var mode in new[] { CellOperatingMode.ManualT1, CellOperatingMode.Auto, CellOperatingMode.AutExt })
            foreach (var role in new[] { HmiUserRole.Operator, HmiUserRole.Expert })
            foreach (var fresh in new[] { true, false })
            foreach (var arcOn in new[] { false, true })
            foreach (var isSim in new[] { true, false })
            {
                var ev = fresh ? SafeEval() : StaleEval();
                var sn = MakeSnap(mode: mode, role: role == HmiUserRole.Expert ? HmiUserRoleWire.Expert : HmiUserRoleWire.Operator,
                    arcOn: arcOn, fresh: fresh ? ConnectionFreshnessState.ConnectedFresh : ConnectionFreshnessState.StaleTelemetry);
                string bdg = isSim ? CobotShellHost.BadgeSim : CobotShellHost.BadgeHwCia402;

                op.OnLive(ev, mode, role, fresh, in sn);
                vv.ApplyLiveState(ev, mode, role, fresh, in sn, bdg);

                if (!fresh)
                {
                    Assert.False(modal.VisualInspectionCheckBox.IsChecked == true);
                    Assert.False(modal.OperatorResetCheckBox.IsChecked == true);
                }
                else
                {
                    modal.VisualInspectionCheckBox.IsChecked = true;
                    modal.OperatorResetCheckBox.IsChecked = true;
                }

                Assert.True(op.EmergencyStopButton.IsEnabled);
                Assert.True(wv.ArcStopButton.IsEnabled);
                Assert.Equal(fresh && mode == CellOperatingMode.ManualT1 && role >= HmiUserRole.Expert, modal.ResetLatchButton.IsEnabled);
                Assert.Equal(fresh && mode == CellOperatingMode.Auto && role >= HmiUserRole.Expert && !arcOn, wv.ArcStartButton.IsEnabled);
                Assert.Equal(fresh && mode == CellOperatingMode.ManualT1 && role >= HmiUserRole.Expert && !arcOn, wv.DryRunToggleButton.IsEnabled);
                Assert.Equal(fresh && !arcOn, tv.RunPickPlaceButton.IsEnabled);
                Assert.Equal(fresh && isSim, vv.SimParamsPanel.IsVisible);
            }
        }
        finally { win.Close(); client.Dispose(); mock.Dispose(); }
    }

    // -------------------------------------------------------------------------
    // 7. R3 Group 3 — Fuzz Tests (>= 10,500 deterministic adversarial samples)
    // -------------------------------------------------------------------------
    [Fact]
    public void Fuzz_R3_10500Plus_AdversarialInputs_ZeroCrashes_And_StrictInvariants()
    {
        var rng = new Random(20261206);
        int totalIterations = 0;

        // 1) 2,500 ComputeDeviationPct samples
        double[] edgeVals = [double.NaN, double.PositiveInfinity, double.NegativeInfinity, -1e9, -1e-12, 0.0, 1e-12, 0.5, 6.0, 1e9];
        for (int i = 0; i < 2500; i++, totalIterations++)
        {
            double d = i < edgeVals.Length * edgeVals.Length ? edgeVals[i / edgeVals.Length] : (rng.NextDouble() * 200.0 - 100.0);
            double m = i < edgeVals.Length * edgeVals.Length ? edgeVals[i % edgeVals.Length] : (rng.NextDouble() * 50.0 - 10.0);
            double pct = OperatorAutonomyScreenView.ComputeDeviationPct(d, m);
            Assert.True(double.IsFinite(pct) && pct >= 0.0 && pct <= 100.0);
            if (d == 0.0 && m == 0.0) Assert.Equal(0.0, pct);
            if (double.IsNaN(d) || double.IsNaN(m) || m < 0) Assert.Equal(100.0, pct);
        }

            // 2) 2,500 IsValidRecipeArgs & IsValidWeaveArgs (FIGURE8 <= 0 ALWAYS false; Recipe domain invariants verified)
        for (int i = 0; i < 2500; i++, totalIterations++)
        {
            string pat = WeldAssistantView.WeavePatterns[rng.Next(WeldAssistantView.WeavePatterns.Length)];
            double amp = rng.NextDouble() * 40.0 - 5.0, wl = rng.NextDouble() * 600.0 - 10.0, fig8 = rng.NextDouble() * 2.0 - 0.5;
            bool wOk = WeldSupervisionFormatter.IsValidWeaveArgs(pat, amp, wl, [0, 1, 0], fig8);
            if (pat == "FIGURE8" && fig8 <= 0.0) Assert.False(wOk);
            double wf = i % 17 == 0 ? double.NaN : (rng.NextDouble() * 30000 - 500);
            double vol = rng.NextDouble() * 80 - 5, cur = rng.NextDouble() * 700 - 10, trv = rng.NextDouble() * 250 - 5;
            bool rOk = WeldSupervisionFormatter.IsValidRecipeArgs(wf, vol, cur, trv, 50, 0, 60, 0, 0);
            bool expectedRec = double.IsFinite(wf) && wf > 0.0 && double.IsFinite(vol) && vol is >= 5.0 and <= 60.0
                && double.IsFinite(cur) && cur is >= 10.0 and <= 600.0 && double.IsFinite(trv) && trv > 0.0;
            Assert.Equal(expectedRec, rOk);
        }

        // 3) 2,000 IsValidRigid16 (non-orthonormal / NaN / reflection ALWAYS false)
        for (int i = 0; i < 2000; i++, totalIterations++)
        {
            var m = new double[16];
            for (int k = 0; k < 16; k++) m[k] = rng.Next(20) == 0 ? double.NaN : (rng.NextDouble() * 4.0 - 2.0);
            if (i % 5 == 0) { m[0] = -1; m[5] = 1; m[10] = 1; m[15] = 1; m[1] = m[2] = m[4] = m[6] = m[8] = m[9] = m[12] = m[13] = m[14] = 0; } // det=-1 reflection
            bool ok = Workcell6dSupervisionFormatter.IsValidRigid16(m);
            if (i % 5 == 0 || m.Any(x => !double.IsFinite(x))) Assert.False(ok);
        }

        // 4) 2,000 IsTrimWithin20Pct samples
        var baseW8 = MakeWave8();
        for (int i = 0; i < 2000; i++, totalIterations++)
        {
            double t1 = i % 11 == 0 ? double.NaN : (rng.NextDouble() * 0.8 - 0.4);
            double t2 = i % 13 == 0 ? double.PositiveInfinity : (rng.NextDouble() * 0.8 - 0.4);
            var w8 = baseW8 with { BeadTravelTrimRatio = t1, BeadWireTrimRatio = t2 };
            bool ok = Vision6dAndBeadQaView.IsTrimWithin20Pct(w8);
            bool expected = double.IsFinite(t1) && double.IsFinite(t2) && Math.Abs(t1) <= 0.20 + 1e-9 && Math.Abs(t2) <= 0.20 + 1e-9;
            Assert.Equal(expected, ok);
        }

        // 5) 1,800 CobotAxisProjection 3..11 DOF + corrupted tail
        for (int i = 0; i < 1800; i++, totalIterations++)
        {
            int n = rng.Next(3, 12);
            ushort mask = (ushort)(rng.Next(1 << n));
            var q11 = new double[11];
            for (int j = 0; j < n; j++) q11[j] = rng.NextDouble() * 2.0 - 1.0;
            bool corruptTail = n < 11 && (i % 2 == 0);
            if (corruptTail) q11[n] = 0.001 + rng.NextDouble();
            bool ok = CobotAxisProjection.TryProjectAxes(q11, n, mask, out _);
            Assert.Equal(!corruptTail, ok);
        }

        Assert.True(totalIterations >= 10500, $"Expected >= 10,500 fuzz iterations, got {totalIterations}");
    }

    // -------------------------------------------------------------------------
    // 8. R3 Group 4 — Real-TCP ZmtpMockServer Timing (F058 <= 250 ms & Stale Stop <= 50 ms)
    // -------------------------------------------------------------------------
    [AvaloniaFact]
    public async Task Timing_RealTcpZmtp_F058ClearUnder250Ms_And_StaleEmergencyAndArcStopUnder50Ms()
    {
        var mockServer = new ZmtpMockServer(new MockServerOptions { StartConfigured = true, StartHomed = true });
        mockServer.Start();
        using var tcpTransport = new RealTcpStaleTransport();
        using var client = new CobotDaemonClient(tcpTransport, staleTimeoutMs: 220, requestTimeoutMs: 1500);
        OmniCoreMainWindow? win = null;
        try
        {
            Assert.True(client.Connect(mockServer.RepEndpoint, mockServer.PubEndpoint));
            _ = client.PollNow();
            win = new OmniCoreMainWindow(daemonClient: client);
            win.LoadStandardTechPacks(CobotShellHost.DefaultIpcV11Capabilities);
            win.Show();
            FlushUi();

            var op = win.OperatorView;
            var wv = op.WeldView;

            // Warm up live state on real TCP
            var liveSnap = client.PollNow();
            Assert.Equal(ConnectionFreshnessState.ConnectedFresh, liveSnap.Freshness);
            Assert.True(client.IsConnected);
            op.OnLive(SafeEval(), CellOperatingMode.Auto, HmiUserRole.Expert, true, in liveSnap);
            Assert.False(op.IsStaleOverlayVisible);
            Assert.True(op.CompactViewport.RenderedNodeCount > 0);

            // Warm one command so JIT/socket path is hot
            _ = client.SendCommand("GET_STATUS");

            // Drive CobotDaemonClient ITSELF into real StaleTelemetry while TCP link stays open -> G-NEG-03: non-emergency blocked, WELD_ARC_STOP & STOP_JOB BOTH <= 50 ms!
            tcpTransport.ReturnStaleStatus = true;
            var staleSnap = client.PollNow();
            Assert.Equal(ConnectionFreshnessState.StaleTelemetry, staleSnap.Freshness);
            Assert.Equal(SafetyBannerState.StaleTelemetry, client.LastSafetyBanner.State);
            Assert.False(client.IsConnected);
            Assert.False(client.SendCommand("GET_WELD_STATE").Ok); // Non-emergency command blocked while stale
            op.OnLive(client.LastSafetyBanner, CellOperatingMode.Auto, HmiUserRole.Expert, client.IsConnected, in staleSnap);
            Assert.True(op.IsStaleOverlayVisible);
            Assert.True(wv.ArcStopButton.IsEnabled);
            Assert.True(op.EmergencyStopButton.IsEnabled);

            var swArc = Stopwatch.StartNew();
            var arcRes = wv.DispatchArcStop();
            swArc.Stop();
            Assert.True(arcRes.Ok, $"Stale WELD_ARC_STOP failed: {arcRes.ErrorCode}");
            Assert.True(swArc.Elapsed.TotalMilliseconds <= 50.0, $"Stale WELD_ARC_STOP took {swArc.Elapsed.TotalMilliseconds:F2} ms > 50 ms");

            var swStop = Stopwatch.StartNew();
            var stopRes = op.DispatchEmergencyStop();
            swStop.Stop();
            Assert.True(stopRes.Ok, $"Stale STOP_JOB failed: {stopRes.ErrorCode}");
            Assert.True(swStop.Elapsed.TotalMilliseconds <= 50.0, $"Stale Operator STOP_JOB took {swStop.Elapsed.TotalMilliseconds:F2} ms > 50 ms");

            // Restore real live state then drop server suddenly -> F058 <= 250 ms clears 3D + gates + context pin
            tcpTransport.ReturnStaleStatus = false;
            var freshAgain = client.PollNow();
            Assert.Equal(ConnectionFreshnessState.ConnectedFresh, freshAgain.Freshness);
            op.OnLive(SafeEval(), CellOperatingMode.Auto, HmiUserRole.Expert, true, in freshAgain);
            Assert.False(op.IsStaleOverlayVisible);
            var swF058 = Stopwatch.StartNew();
            mockServer.Dispose();
            var dropSnap = client.PollNow();
            op.OnLive(client.LastSafetyBanner, CellOperatingMode.Auto, HmiUserRole.Operator, client.IsConnected, in dropSnap);
            FlushUi();
            swF058.Stop();

            Assert.False(client.IsConnected);
            Assert.True(op.IsStaleOverlayVisible);
            Assert.False(op.IsContextPinMatched);
            Assert.Equal(0, op.CompactViewport.RenderedNodeCount);
            Assert.All(op.GateLabels, l => Assert.Contains("NOT_EVALUATED", l.Text));
            Assert.True(swF058.Elapsed.TotalMilliseconds <= 250.0, $"F058 clear took {swF058.Elapsed.TotalMilliseconds:F2} ms > 250 ms");
            await Task.CompletedTask;
        }
        finally
        {
            win?.Close();
            try { mockServer.Dispose(); } catch { }
        }
    }

    // -------------------------------------------------------------------------
    // 8b. Adversarial Audit Regression Suite (M8-01..M8-05 Fixes)
    // -------------------------------------------------------------------------
    [AvaloniaFact]
    public async Task AdversarialAudit_Fixes_M8_01_To_M8_05_RegressionSuite()
    {
        var (win, client, _, mock, backend) = CreateHarness(HmiUserRole.Expert);
        try
        {
            var op = win.OperatorView;
            var modal = op.BeadRecoveryModal;
            var wv = op.WeldView;
            var tv = op.TendingView;
            var vv = op.VisionView;

            // --- M8-01: Fresh 3D SceneGraph (9-DOF -> 6-DOF & M2-DEBT-02 corrupt tail), no stale PASS lamps, no fabricated 0.0, dYaw label ---
            var autoSnap9 = MakeSnap(activeJoints: 9, armDof: 6, kindMask: 0x040,
                q11: [0.1, 0.2, 0.3, 0.1, 0.1, 0.1, 0.2, 0.1, 0.1, 0, 0], mode: CellOperatingMode.Auto, role: HmiUserRoleWire.Operator);
            op.OnLive(SafeEval(), CellOperatingMode.Auto, HmiUserRole.Operator, true, in autoSnap9);
            Assert.True(op.RefreshState());
            int count9 = op.CompactViewport.RenderedNodeCount;
            Assert.True(count9 > 2);

            // Switch 9-DOF -> 6-DOF must NOT retain stale 9-DOF robot links
            var autoSnap6 = MakeSnap(activeJoints: 6, armDof: 6, kindMask: 0,
                q11: [0.1, 0.2, 0.3, 0.1, 0.1, 0.1, 0, 0, 0, 0, 0], mode: CellOperatingMode.Auto, role: HmiUserRoleWire.Operator);
            op.OnLive(SafeEval(), CellOperatingMode.Auto, HmiUserRole.Operator, true, in autoSnap6);
            int count6 = op.CompactViewport.RenderedNodeCount;
            Assert.True(count6 < count9, $"Expected 6-DOF node count ({count6}) < 9-DOF ({count9})");

            // Corrupt non-zero tail (M2-DEBT-02) must NOT retain stale robot links
            var corruptTailSnap = MakeSnap(activeJoints: 6, armDof: 6, kindMask: 0,
                q11: [0.1, 0.2, 0.3, 0.1, 0.1, 0.1, 0, 0, 0.99, 0, 0], mode: CellOperatingMode.Auto, role: HmiUserRoleWire.Operator);
            op.OnLive(SafeEval(), CellOperatingMode.Auto, HmiUserRole.Operator, true, in corruptTailSnap);
            Assert.True(op.CompactViewport.RenderedNodeCount < count6, "Corrupt tail must drop robot links instead of keeping stale nodes.");
            op.OnLive(SafeEval(), CellOperatingMode.Auto, HmiUserRole.Operator, true, in autoSnap6);

            // Before any cycle run, pose bars must NOT fabricate 0.0 and must use dRoll ° / dPitch ° / dYaw °
            var pTexts = typeof(OperatorAutonomyScreenView).GetField("_pT", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic)!.GetValue(op) as Avalonia.Controls.TextBlock[];
            Assert.NotNull(pTexts);
            Assert.Contains("dRoll °:—", pTexts![3].Text);
            Assert.Contains("dPitch °:—", pTexts[4].Text);
            Assert.Contains("dYaw °:—", pTexts[5].Text);

            // Switch mock to AUTO so PollNow() stays in AUTO across consecutive autonomous cycles
            Assert.True(client.SendCommand("SET_OPERATION_MODE", new JsonObject { ["mode"] = "AUTO" }).Ok);
            _ = client.PollNow();
            op.OnLive(SafeEval(), CellOperatingMode.Auto, HmiUserRole.Operator, true, in autoSnap6);

            // PASS cycle -> then ReturnFailedNoReport clears stale green PASS lamps -> then ReturnOkMismatchedSha rejects INVALID_AUTONOMY_REPORT
            Assert.NotNull(op.RunAutonomousCycle());
            Assert.All(op.GateLabels, l => Assert.Contains("PASS", l.Text));

            backend.ReturnFailedNoReport = true;
            Assert.Null(op.RunAutonomousCycle());
            Assert.Equal("PREFLIGHT_FAILED", op.LastErrorCode);
            Assert.Null(op.LastCycleReport);
            Assert.All(op.GateLabels, l => Assert.Contains("NOT_EVALUATED", l.Text));
            backend.ReturnFailedNoReport = false;

            // MAJOR-4: ReturnOkMismatchedSha with rework_passes_used=1 & autonomous_passes=999 MUST NOT taint _rw / VisionView / _pas!
            var rwPropSnap = MakeSnap(mode: CellOperatingMode.ManualT1, role: HmiUserRoleWire.Expert, w8: MakeWave8(hasBead: true, beadPid: "bead_p1", qClass: "REWORK_CAP_PROPOSAL", rwPerm: true, trvTrim: 0.1, wireTrim: 0.1));
            backend.ReturnOkMismatchedSha = true;
            Assert.Null(op.RunAutonomousCycle());
            Assert.Equal("INVALID_AUTONOMY_REPORT", op.LastErrorCode);
            Assert.Null(op.LastCycleReport);
            Assert.Contains("RW:0/1", op.DisplayedAudit);
            Assert.DoesNotContain("999", op.DisplayedPasses);
            vv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in rwPropSnap, CobotShellHost.BadgeSim);
            Assert.Contains("RW:0/1", vv.DisplayedBeadQa);
            Assert.True(vv.AcceptReworkButton.IsEnabled, "VisionView _rwU must not be poisoned by mismatched autonomy report");
            backend.ReturnOkMismatchedSha = false;

            // MAJOR-3: GET_SKILL_TEMPLATE_STATE error / corrupt JSON clears stale _ts/_sel/ContextPin & locks CanRun fail-closed
            Assert.True(op.IsContextPinMatched);
            Assert.True(op.RunAutonomousCycleButton.IsEnabled);
            backend.FailTemplateStateError = true;
            Assert.False(op.RefreshState());
            Assert.Equal("IO_ERROR", op.LastErrorCode);
            Assert.Null(op.CurrentTemplateState);
            Assert.Null(op.SelectedTemplate);
            Assert.False(op.IsContextPinMatched);
            Assert.False(op.RunAutonomousCycleButton.IsEnabled);
            backend.FailTemplateStateError = false;
            Assert.True(op.RefreshState());
            Assert.True(op.IsContextPinMatched);

            backend.CorruptTemplateStateJson = true;
            Assert.False(op.RefreshState());
            Assert.Equal("INVALID_TEMPLATE_STATE", op.LastErrorCode);
            Assert.Null(op.CurrentTemplateState);
            Assert.False(op.IsContextPinMatched);
            Assert.False(op.RunAutonomousCycleButton.IsEnabled);
            backend.CorruptTemplateStateJson = false;
            Assert.True(op.RefreshState());
            Assert.True(op.IsContextPinMatched);

            // MINOR: _dc.LastSafetyBanner non-SafeReady blocks RunAutonomousCycle even if UI cached SafeEval
            mock.State.Faults.Inject(MockFaultScenario.EstopActive);
            _ = client.PollNow();
            Assert.NotEqual(SafetyBannerState.SafeReady, client.LastSafetyBanner.State);
            op.OnLive(SafeEval(), CellOperatingMode.Auto, HmiUserRole.Operator, true, in autoSnap6); // stale cached SafeEval in view
            Assert.False(op.RunAutonomousCycleButton.IsEnabled);
            Assert.Null(op.RunAutonomousCycle());
            Assert.Equal("SAFETY_MOTION_LOCKED", op.LastErrorCode);
            mock.State.Faults.Clear();
            Assert.True(client.SendCommand("ACKNOWLEDGE_SAFETY_FAULT", new JsonObject { ["operator_confirmed"] = true }).Ok);
            Assert.True(client.SendCommand("SET_OPERATION_MODE", new JsonObject { ["mode"] = "AUTO" }).Ok);
            _ = client.PollNow();
            Assert.Equal(SafetyBannerState.SafeReady, client.LastSafetyBanner.State);
            op.OnLive(SafeEval(), CellOperatingMode.Auto, HmiUserRole.Operator, true, in autoSnap6);
            Assert.True(op.RefreshState());

            // G-NEG-07 & G-NEG-11 explicit checks (BSTEP invalid lease/AUTO/no-deadman + T2 locked)
            Assert.Equal("INVALID_PAYLOAD", client.StepBackwardHoldLease(251, 50.0).ErrorCode);
            Assert.Equal("MODE_FORBIDDEN", client.StepBackwardHoldLease(200, 50.0).ErrorCode);
            Assert.Equal("UNSUPPORTED_MODE", client.SwitchOperationMode(CellOperatingMode.ManualT2).ErrorCode);

            // Switching template clears previous cycle report
            Assert.NotNull(op.RunAutonomousCycle());
            Assert.NotNull(op.LastCycleReport);
            Assert.True(op.SelectTemplate("tpl_draft"));
            Assert.Null(op.LastCycleReport);
            Assert.True(op.SelectTemplate("tpl_frozen"));

            // --- M8-02: closed modal rejected, close+reopen bait-and-switch rejected, F058 clears checkmarks, fail-closed verify ---
            Assert.True(client.SendCommand("SET_OPERATION_MODE", new JsonObject { ["mode"] = "MANUAL_T1" }).Ok);
            _ = client.PollNow();
            Assert.Equal("ENABLE_OR_FOCUS_REQUIRED", client.StepBackwardHoldLease(200, 50.0).ErrorCode); // G-NEG-07 no deadman in T1
            var t1Exp = MakeSnap(mode: CellOperatingMode.ManualT1, role: HmiUserRoleWire.Expert, w8: MakeWave8(beadLatched: true, defect: "UNDERCUT"));
            backend.AutonomyBeadRejectLatched = true;
            op.OnLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in t1Exp);
            Assert.False(modal.IsOpen);
            Assert.False(await modal.ResetLatchAsync());
            Assert.Equal("MODAL_CLOSED", modal.LastErrorCode);

            op.OpenRecoveryModal();
            modal.VisualInspectionCheckBox.IsChecked = true;
            modal.OperatorResetCheckBox.IsChecked = true;
            // F058 / stale clears both checkmarks
            var staleSn = MakeSnap(mode: CellOperatingMode.ManualT1, role: HmiUserRoleWire.Expert, fresh: ConnectionFreshnessState.StaleTelemetry);
            op.OnLive(StaleEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, false, in staleSn);
            Assert.False(modal.VisualInspectionCheckBox.IsChecked == true);
            Assert.False(modal.OperatorResetCheckBox.IsChecked == true);

            // Reconnect + bait-and-switch Close & Open mid-await -> TOCTOU_ABORTED
            op.OnLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in t1Exp);
            modal.VisualInspectionCheckBox.IsChecked = true;
            modal.OperatorResetCheckBox.IsChecked = true;
            var reopenPrompt = new FailClosedTwoStepSafetyPrompt((_, _) =>
            {
                modal.Close();
                modal.Open("OTHER_SEAM", 1, "seam_other");
                modal.VisualInspectionCheckBox.IsChecked = true;
                modal.OperatorResetCheckBox.IsChecked = true;
                return ValueTask.FromResult((true, true));
            });
            Assert.False(await modal.ResetLatchAsync(reopenPrompt));
            Assert.Equal("TOCTOU_ABORTED", modal.LastErrorCode);

            // UNSUPPORTED_COMMAND + Wave8 absent -> LATCH_VERIFY_UNAVAILABLE (fail-closed, modal stays open)
            backend.UnsupportedTemplateState = true;
            backend.OmitWave8 = true;
            Assert.False(await modal.ResetLatchAsync());
            Assert.Equal("LATCH_VERIFY_UNAVAILABLE", modal.LastErrorCode);
            Assert.True(modal.IsOpen);
            backend.OmitWave8 = false;

            // MAJOR-3 (OnRec d == null): Wave8-only recovery while GET_SKILL_TEMPLATE_STATE is unsupported wipes stale _ts!
            backend.Wave8BeadRejectLatched = true;
            backend.AutonomyBeadRejectLatched = false;
            Assert.True(await modal.ResetLatchAsync(), $"Wave8-only unsupported-tpl recovery failed: {modal.LastErrorCode}");
            Assert.Null(op.CurrentTemplateState);
            Assert.False(op.IsContextPinMatched);
            backend.UnsupportedTemplateState = false;
            modal.Close();

            // --- M8-03: wrong catalog reply type (fixed r_slot + Assert.True), BurstWeldState POSTFLOW lock, invalid crater, offline overlap, ArcOn+FAULT contrast ---
            var t1Weld = MakeSnap(mode: CellOperatingMode.ManualT1, role: HmiUserRoleWire.Expert);
            wv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in t1Weld);
            Assert.True(wv.RefreshCatalogs());
            Assert.True(wv.SetNumericField("r_slot", 9));
            wv.RecipeIdBox.Text = "mig_wrong_env";
            backend.WrongCatalogReplyType = true;
            Assert.False(wv.SaveRecipeSlot());
            Assert.Equal("INVALID_CATALOG_RESPONSE", wv.LastErrorCode);
            backend.WrongCatalogReplyType = false;

            // MINOR: ArcOn && FAULT_LATCHED prioritizes FaultRed background (never white-on-yellow)
            var arcFaultSnap = MakeSnap(mode: CellOperatingMode.ManualT1, role: HmiUserRoleWire.Expert, arcOn: true, pwrFault: true, weldState: "FAULT_LATCHED");
            wv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in arcFaultSnap);
            var arcPill = typeof(WeldAssistantView).GetField("_arcP", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic)!.GetValue(wv) as Border;
            Assert.Equal(PolyScopeXTokens.FaultRed, arcPill!.Background);

            // MINOR: PrepareSeamOverlapRestart offline returns DISCONNECTED
            wv.ApplyLiveState(OffEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, false, in staleSn);
            Assert.False(wv.PrepareSeamOverlapRestart());
            Assert.Equal("DISCONNECTED", wv.LastErrorCode);

            // BurstWeldState == POSTFLOW with WeldState == null locks DryRun
            var burstPostflow = MakeSnap(mode: CellOperatingMode.ManualT1, role: HmiUserRoleWire.Expert, includeWeldState: false, weldState: "POSTFLOW");
            wv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in burstPostflow);
            Assert.False(wv.DryRunToggleButton.IsEnabled);
            Assert.False(wv.ToggleDryRun());
            Assert.Equal("BUSY", wv.LastErrorCode);

            // Invalid crater (crater_ms > 0 with crater_wf == 0) disables Save & Activate
            wv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in t1Weld);
            Assert.True(wv.SetNumericField("crater_ms", 150));
            Assert.True(wv.SetNumericField("crater_wf", 0));
            Assert.False(wv.SaveRecipeButton.IsEnabled);
            Assert.False(wv.ActivateRecipeButton.IsEnabled);

            // --- M8-04: offline/stale disables SkillIdBox, DigitalOutButtons, Add/Remove knots ---
            tv.ApplyLiveState(StaleEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, false, in staleSn);
            Assert.False(tv.SkillIdBox.IsEnabled);
            Assert.False(tv.AddKnotButton.IsEnabled);
            Assert.False(tv.RemoveKnotButton.IsEnabled);
            Assert.All(tv.DigitalOutButtons, b => Assert.False(b.IsEnabled));

            // --- M8-05: Cia402Armed immediately disables SIM mode, hand_eye_corrupt precedence, SCENE_STALE clears 3D env, GET_WORKCELL_6D_STATE fail-closed, MAJOR-2 OmitWave8 & payload check, background CloseConfirm ---
            var ciaArmedSnap = MakeSnap(mode: CellOperatingMode.ManualT1, role: HmiUserRoleWire.Expert, w8: MakeWave8(percOn: true, ciaArmed: true, ciaOpEn: true));
            vv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in ciaArmedSnap, CobotShellHost.BadgeSim);
            Assert.False(vv.IsSimModeActive);
            Assert.False(vv.SimParamsPanel.IsVisible);

            // hand_eye_corrupt takes precedence over SCENE_STALE in ReviewWorkpiecePose(true)
            var simReady = MakeSnap(mode: CellOperatingMode.ManualT1, role: HmiUserRoleWire.Expert, w8: MakeWave8(percOn: true));
            vv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in simReady, CobotShellHost.BadgeSim);
            vv.WorkpieceFrameBox.Text = "wp_fixture_7";
            Assert.True(vv.LocateWorkpiece6d());
            Assert.NotNull(vv.ActivePoseEnvelope);

            // MINOR: SCENE_STALE error clears stale 3D ActivePoseEnvelope immediately
            vv.Reviewed3dCheckBox.IsChecked = true;
            backend.ForcePoseStaleError = true;
            Assert.False(vv.ReviewWorkpiecePose(true));
            Assert.True(vv.IsProposalSceneStale);
            Assert.Null(vv.ActivePoseEnvelope);
            backend.ForcePoseStaleError = false;
            Assert.True(vv.LocateWorkpiece6d());
            Assert.NotNull(vv.ActivePoseEnvelope);

            // MINOR: GET_WORKCELL_6D_STATE failure fails closed (clears stale _w6 & 3D envelope)
            backend.FailWorkcell6dState = true;
            _ = vv.RefreshFromDaemon();
            Assert.Null(vv.ActivePoseEnvelope);
            Assert.False(vv.AcceptPoseButton.IsEnabled);
            Assert.False(vv.ReviewWorkpiecePose(true));
            Assert.Equal("NO_POSE_PROPOSAL", vv.LastErrorCode);
            backend.FailWorkcell6dState = false;
            Assert.True(vv.LocateWorkpiece6d());

            backend.HandEyeCorrupt = true;
            Assert.True(vv.RefreshFromDaemon());
            Assert.False(vv.ReviewWorkpiecePose(true));
            Assert.Equal("hand_eye_corrupt", vv.LastErrorCode);
            backend.HandEyeCorrupt = false;
            Assert.True(vv.RefreshFromDaemon());

            // MAJOR-2: BEAD_INSPECTION_REVIEWED mismatched proposal_id / decision rejected + OmitWave8 fail-closed on AckBeadDefectAsync
            Assert.True(vv.InspectPostWeldBead("undercut_reject"));
            var rejSn = MakeSnap(mode: CellOperatingMode.ManualT1, role: HmiUserRoleWire.Expert, w8: MakeWave8(beadLatched: true, defect: "ISO5817_UNDERCUT", beadPid: "bead_p1", qClass: "REJECT_DEFECT"));
            vv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in rejSn, CobotShellHost.BadgeSim);
            Assert.True(vv.BeginBeadDefectConfirm());
            vv.BeadConfirmCheckBox.IsChecked = true;
            backend.MismatchBeadReviewProposalId = true;
            Assert.False(await vv.AckBeadDefectAsync());
            Assert.Equal("INVALID_REVIEW_RESPONSE", vv.LastErrorCode);
            backend.MismatchBeadReviewProposalId = false;

            backend.Wave8BeadRejectLatched = true;
            backend.MismatchBeadReviewDecision = true;
            Assert.False(await vv.AckBeadDefectAsync());
            Assert.Equal("INVALID_REVIEW_RESPONSE", vv.LastErrorCode);
            backend.MismatchBeadReviewDecision = false;

            backend.Wave8BeadRejectLatched = true;
            backend.OmitWave8AfterAck = true;
            Assert.False(await vv.AckBeadDefectAsync());
            Assert.Equal("LATCH_VERIFY_UNAVAILABLE", vv.LastErrorCode);
            Assert.True(vv.BeadConfirmPanel.IsVisible); // stays open fail-closed when s2.Wave8 == null
            backend.OmitWave8AfterAck = false;
            backend.OmitWave8 = false;

            // MINOR: CloseConfirm() from background thread marshals safely to UI thread
            await Task.Run(() => vv.CloseConfirm());
            FlushUi();
            Assert.False(vv.BeadConfirmPanel.IsVisible);

            // Throwing custom prompt fails closed with REVIEW_ERROR (never propagates exception)
            Assert.True(vv.InspectPostWeldBead("underfill_rework"));
            var rwSn = MakeSnap(mode: CellOperatingMode.ManualT1, role: HmiUserRoleWire.Expert, w8: MakeWave8(hasBead: true, beadPid: "bead_p1", qClass: "REWORK_CAP_PROPOSAL", rwPerm: true, trvTrim: 0.1, wireTrim: 0.1));
            vv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in rwSn, CobotShellHost.BadgeSim);
            var throwingPrompt = new FailClosedTwoStepSafetyPrompt((_, _) => throw new InvalidOperationException("prompt_boom"));
            Assert.False(await vv.AcceptBeadReworkAsync(throwingPrompt));
            Assert.Equal("REVIEW_ERROR", vv.LastErrorCode);

            // Disconnect closes confirm panel, disables text inputs, and resets rework counter
            Assert.True(vv.BeginBeadReworkConfirm());
            Assert.True(vv.BeadConfirmPanel.IsVisible);
            vv.SetReworkPassesUsed(1);
            vv.ApplyLiveState(OffEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, false, in staleSn, CobotShellHost.BadgeDisconnected);
            Assert.False(vv.BeadConfirmPanel.IsVisible);
            Assert.False(vv.WorkpieceFrameBox.IsEnabled);
            Assert.False(vv.SeamIdBox.IsEnabled);
            vv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in rwSn, CobotShellHost.BadgeSim);
            Assert.True(vv.AcceptReworkButton.IsEnabled);
        }
        finally { win.Close(); client.Dispose(); mock.Dispose(); }
    }

    // -------------------------------------------------------------------------
    // 8c. Round-2 Independent Review Regression Suite (Async Races, Fail-Closed Bounds, Dual-Latch Retry)
    // -------------------------------------------------------------------------
    [AvaloniaFact]
    public async Task Round2_IndependentReview_RaceAndFailClosedRegressions()
    {
        var (win, client, spy, mock, backend) = CreateHarness(HmiUserRole.Expert);
        try
        {
            var op = win.OperatorView;
            var modal = op.BeadRecoveryModal;
            var wv = op.WeldView;
            var tv = op.TendingView;
            var vv = op.VisionView;

            // --- Bug 1: Stale RefreshStateBg() callback MUST NOT overwrite Passes or erase G6 BeadRejectLatched ---
            Assert.True(client.SwitchOperationMode(CellOperatingMode.Auto).Ok);
            _ = client.PollNow();
            var autoSnap = MakeSnap(mode: CellOperatingMode.Auto, role: HmiUserRoleWire.Operator);
            op.OnLive(SafeEval(), CellOperatingMode.Auto, HmiUserRole.Operator, true, in autoSnap);
            Assert.True(op.RefreshState());
            Assert.Contains("0 / 0", op.DisplayedPasses);

            // Launch RefreshStateBg() whose UI callback stays queued until FlushUi(), then run synchronous RunAutonomousCycle() -> PASS (1/1)
            using var bgEntered = new ManualResetEventSlim(false);
            using var bgRelease = new ManualResetEventSlim(false);
            int bgThreadId = -1;
            backend.Hook = (t, _) =>
            {
                if (t == "GET_SKILL_TEMPLATE_STATE" && !Dispatcher.UIThread.CheckAccess() && Interlocked.CompareExchange(ref bgThreadId, Environment.CurrentManagedThreadId, -1) == -1)
                {
                    bgEntered.Set();
                    bgRelease.Wait(5000);
                }
                return null;
            };
            op.RefreshStateBg();
            Assert.True(bgEntered.Wait(5000), "RefreshStateBg did not enter worker thread");
            // While RefreshStateBg is still on worker thread, keep pre-cycle response ready, then release AFTER RunAutonomousCycle?
            // Better: let bg fetch finish BEFORE RunAutonomousCycle mutates backend, then block post-fetch by NOT flushing UI until after RunAutonomousCycle!
            bgRelease.Set();
            var swWait = Stopwatch.StartNew();
            var plField = typeof(OperatorAutonomyScreenView).GetField("_pl", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic)!;
            var plArr = (int[])plField.GetValue(op)!;
            while (Volatile.Read(ref plArr[0]) != 0 && swWait.ElapsedMilliseconds < 3000) Thread.Sleep(5);
            backend.Hook = null;
            Assert.Equal(0, Volatile.Read(ref plArr[0]));
            // Now stale ApplySt(0/0, BeadRejectLatched=false) is queued on Dispatcher.UIThread!
            // Run synchronous G6-latching cycle BEFORE FlushUi():
            backend.FailG6BeadReject = true;
            var g6Rep = op.RunAutonomousCycle();
            Assert.NotNull(g6Rep);
            Assert.True(op.IsBeadRejectLatched);
            Assert.False(op.RunAutonomousCycleButton.IsEnabled);
            Assert.Contains("0 / 1", op.DisplayedPasses);
            // Now flush the stale RefreshStateBg callback -> MUST BE DISCARDED (must NOT revert 0/1 -> 0/0 or erase G6 latch!)
            FlushUi();
            Assert.True(op.IsBeadRejectLatched, "Stale RefreshStateBg erased active G6 BeadRejectLatched!");
            Assert.False(op.RunAutonomousCycleButton.IsEnabled);
            Assert.Contains("0 / 1", op.DisplayedPasses);
            backend.FailG6BeadReject = false;
            backend.AutonomyBeadRejectLatched = false;
            backend.AutonomyBeadRejectReason = "NONE";
            Assert.True(op.RefreshState());
            Assert.NotNull(op.RunAutonomousCycle()); // clean PASS resets RW to 0/1 before testing Bug 2 poisoning
            Assert.Contains("RW:0/1", op.DisplayedAudit);

            // --- Bug 2: Bad autonomous_passes > total_cycles, spoofed Status:"OK" in ERROR, and primary error preservation ---
            backend.ReturnBadAutonomyCounters = true;
            Assert.Null(op.RunAutonomousCycle());
            Assert.Equal("INVALID_AUTONOMY_REPORT", op.LastErrorCode);
            Assert.Contains("RW:0/1", op.DisplayedAudit);
            backend.ReturnBadAutonomyCounters = false;

            backend.ReturnSpoofedOkInError = true;
            Assert.Null(op.RunAutonomousCycle());
            Assert.Equal("PREFLIGHT_FAILED", op.LastErrorCode);
            Assert.All(op.GateLabels, l => Assert.Contains("NOT_EVALUATED", l.Text));
            Assert.Contains("RW:0/1", op.DisplayedAudit);
            backend.ReturnSpoofedOkInError = false;

            // Primary cycle error preserved even if trailing GET_SKILL_TEMPLATE_STATE fails (while still failing closed on _ts)
            backend.ReturnBadAutonomyEnvelope = true;
            backend.FailTemplateStateError = true;
            Assert.Null(op.RunAutonomousCycle());
            Assert.Equal("INVALID_AUTONOMY_REPORT", op.LastErrorCode);
            Assert.Null(op.CurrentTemplateState);
            Assert.False(op.IsContextPinMatched);
            backend.ReturnBadAutonomyEnvelope = false;
            backend.FailTemplateStateError = false;
            Assert.True(op.RefreshState());

            // --- Bug 3: ReworkPassesUsed sync on Operator DisplayedAudit even when _rep != null + multiline SHA ---
            Assert.NotNull(op.RunAutonomousCycle());
            Assert.Contains("RW:0/1", op.DisplayedAudit);
            var shaField = typeof(OperatorAutonomyScreenView).GetField("_shaT", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic)!;
            string shaTxt = ((TextBlock)shaField.GetValue(op)!).Text ?? "";
            Assert.Contains("\nFlow:", shaTxt);
            Assert.True(client.SwitchOperationMode(CellOperatingMode.ManualT1).Ok);
            _ = client.PollNow();
            var t1Exp = MakeSnap(mode: CellOperatingMode.ManualT1, role: HmiUserRoleWire.Expert, w8: MakeWave8(hasBead: true, beadPid: "bead_p1", qClass: "REWORK_CAP_PROPOSAL", rwPerm: true, trvTrim: 0.1, wireTrim: 0.1));
            vv.WorkpieceFrameBox.Text = "wp_fixture_7";
            vv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in t1Exp, CobotShellHost.BadgeSim);
            Assert.True(vv.InspectPostWeldBead("underfill_rework"));
            vv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in t1Exp, CobotShellHost.BadgeSim);
            Assert.True(vv.BeginBeadReworkConfirm());
            vv.BeadConfirmCheckBox.IsChecked = true;
            Assert.True(await vv.AcceptBeadReworkAsync());
            Assert.Contains("RW:1/1", op.DisplayedAudit);

            // --- Bug 4: FetchTpl 2nd-call error fails closed + partial dual-latch failure & idempotent retry ---
            op.OnLive(OffEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, false, in autoSnap);
            op.OnLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in t1Exp);
            backend.FailSecondTemplateStateCall = true;
            Assert.False(op.RefreshState());
            Assert.Equal("IO_ERROR", op.LastErrorCode);
            Assert.Null(op.CurrentTemplateState);
            backend.FailSecondTemplateStateCall = false;
            Assert.True(op.RefreshState());

            // Partial dual-latch failure (Wave8 succeeds, Autonomy fails) -> modal stays open -> retry sends ONLY ACK_AUTONOMY_BEAD_REJECT!
            backend.Wave8BeadRejectLatched = true;
            backend.AutonomyBeadRejectLatched = true;
            backend.AckKeepLatchedTrue = true;
            var dualSn = client.PollNow();
            op.OnLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in dualSn);
            op.OpenRecoveryModal();
            modal.VisualInspectionCheckBox.IsChecked = true;
            modal.OperatorResetCheckBox.IsChecked = true;
            Assert.False(await modal.ResetLatchAsync());
            Assert.Equal("LATCH_STILL_ACTIVE", modal.LastErrorCode);
            Assert.True(modal.IsOpen);
            Assert.False(backend.Wave8BeadRejectLatched);
            Assert.True(backend.AutonomyBeadRejectLatched);

            backend.AckKeepLatchedTrue = false;
            int revBeforeRetry = backend.ReviewBeadAckDefectCount;
            spy.ClearRequests();
            Assert.True(await modal.ResetLatchAsync(), $"Dual-latch retry failed: {modal.LastErrorCode}");
            Assert.False(modal.IsOpen);
            Assert.False(backend.AutonomyBeadRejectLatched);
            Assert.Equal(revBeforeRetry, backend.ReviewBeadAckDefectCount);
            Assert.Contains(spy.SnapshotRequests(), r => r.Type == "ACK_AUTONOMY_BEAD_REJECT");

            // --- Bug 5: Vision6d RefreshFromDaemonBg stale race + wrong HAND_EYE_STATE envelope type ---
            var simReady = MakeSnap(mode: CellOperatingMode.ManualT1, role: HmiUserRoleWire.Expert, w8: MakeWave8(percOn: true));
            vv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in simReady, CobotShellHost.BadgeSim);
            Assert.True(vv.LocateWorkpiece6d());
            Assert.NotNull(vv.ActivePoseEnvelope);
            var vvPl = (int[])typeof(RobotHmi.Cobot.Apps.M4AppViewBase).GetField("_pl", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic)!.GetValue(vv)!;
            vv.RefreshFromDaemonBg();
            swWait.Restart();
            while (Volatile.Read(ref vvPl[0]) != 0 && swWait.ElapsedMilliseconds < 3000) Thread.Sleep(5);
            // Synchronously reject pose BEFORE stale RefreshFromDaemonBg callback executes on UI thread!
            Assert.True(vv.ReviewWorkpiecePose(false));
            Assert.Null(vv.ActivePoseEnvelope);
            FlushUi();
            Assert.Null(vv.ActivePoseEnvelope);
            Assert.False(vv.AcceptPoseButton.IsEnabled);

            backend.WrongHandEyeEnvelope = true;
            backend.FailWorkcell6dState = true;
            _ = vv.RefreshFromDaemon();
            Assert.Contains("UNCALIBRATED", vv.DisplayedHandEye);
            backend.WrongHandEyeEnvelope = false;
            backend.FailWorkcell6dState = false;

            // --- Bug 6: WeldAssistant RefreshCatalogsBg stale race + offline AckInterrupt DISCONNECTED + LastSafetyBanner fail-closed ---
            var t1Weld = MakeSnap(mode: CellOperatingMode.ManualT1, role: HmiUserRoleWire.Expert);
            wv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in t1Weld);
            Assert.True(wv.RefreshCatalogs());
            Assert.Equal(1UL, wv.Recipes[1].SavedRevision);
            var wvPl = (int[])typeof(RobotHmi.Cobot.Apps.M4AppViewBase).GetField("_pl", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic)!.GetValue(wv)!;
            wv.RefreshCatalogsBg();
            swWait.Restart();
            while (Volatile.Read(ref wvPl[0]) != 0 && swWait.ElapsedMilliseconds < 3000) Thread.Sleep(5);
            // Synchronously bump slot 1 rev 1 -> 2 BEFORE stale RefreshCatalogsBg UI callback runs!
            Assert.True(wv.SelectRecipeSlot(1));
            Assert.True(wv.SaveRecipeSlot());
            Assert.Equal(2UL, wv.Recipes[1].SavedRevision);
            FlushUi();
            Assert.Equal(2UL, wv.Recipes[1].SavedRevision);

            // Offline AcknowledgeWeldInterrupt returns DISCONNECTED
            var staleSn = MakeSnap(fresh: ConnectionFreshnessState.StaleTelemetry);
            wv.ApplyLiveState(OffEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, false, in staleSn);
            Assert.False(wv.AcknowledgeWeldInterrupt());
            Assert.Equal("DISCONNECTED", wv.LastErrorCode);

            // --- Bug 7: MachineTendingE7 ClrObb() on failure + LastSafetyBanner fail-closed across Weld & MachineTending ---
            var t1Clean = MakeSnap(mode: CellOperatingMode.ManualT1, role: HmiUserRoleWire.Expert);
            tv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in t1Clean);
            Assert.True(tv.SyncFixtureObb());
            Assert.NotNull(tv.ActiveFixtureObb);
            backend.TypedSkillReturnArcEnabled = true;
            var failE7 = tv.RunPickPlace();
            Assert.False(failE7.Ok);
            Assert.Equal("SAFETY_INVARIANT_VIOLATION", failE7.ErrorCode);
            Assert.Null(tv.ActiveFixtureObb);
            backend.TypedSkillReturnArcEnabled = false;

            // Live _dc.LastSafetyBanner fault blocks WeldAssistant & MachineTending even when view cached SafeEval
            mock.State.Faults.Inject(MockFaultScenario.EstopActive);
            _ = client.PollNow();
            Assert.NotEqual(SafetyBannerState.SafeReady, client.LastSafetyBanner.State);
            wv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in t1Clean);
            Assert.False(wv.DryRunToggleButton.IsEnabled);
            Assert.False(wv.ToggleDryRun(true));
            Assert.Equal("SAFETY_MOTION_LOCKED", wv.LastErrorCode);
            tv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in t1Clean);
            Assert.False(tv.RunPickPlaceButton.IsEnabled);
            Assert.Equal("SAFETY_MOTION_LOCKED", tv.RunPickPlace().ErrorCode);
            mock.State.Faults.Clear();
            Assert.True(client.SendCommand("ACKNOWLEDGE_SAFETY_FAULT", new JsonObject { ["operator_confirmed"] = true }).Ok);
            _ = client.PollNow();
        }
        finally { win.Close(); client.Dispose(); mock.Dispose(); }
    }

    // -------------------------------------------------------------------------
    // 9. Live 3-Process E2E (CI-U10: G-POS-11 8/8 G1..G8 PASS + G-NEG-04e + G-POS-12 + G-POS-07 + G-NEG-08 + B22-DEBT-02)
    // -------------------------------------------------------------------------
    [AvaloniaFact]
    [Trait("Category", "Live3ProcessE2E")]
    public async Task LiveThreeProcessE2e_CI_U10_AutonomyG1G8Pass_BeadRecovery_MachineTendingE7_Bstep_AndVisionB22Debt02()
    {
        string daemonExe = Environment.GetEnvironmentVariable("ROBOTHMI_DAEMON_EXE") ?? "";
        string percExe = Environment.GetEnvironmentVariable("ROBOTHMI_PERCEPTION_DAEMON_EXE") ?? "";
        string pkgDir = Environment.GetEnvironmentVariable("ROBOTHMI_PACKAGES_DIR") ?? "";
        Assert.True(File.Exists(daemonExe), $"ROBOTHMI_DAEMON_EXE not found: {daemonExe}");
        Assert.True(File.Exists(percExe), $"ROBOTHMI_PERCEPTION_DAEMON_EXE not found: {percExe}");
        Assert.True(Directory.Exists(pkgDir), $"ROBOTHMI_PACKAGES_DIR not found: {pkgDir}");

        // Yield cleanly if frozen CobotThreeProcessLiveE2eTests runs in parallel so global LEAKED_PROCESSES == 0 never collides
        await Task.Delay(500);
        string dName = Path.GetFileNameWithoutExtension(daemonExe), pName = Path.GetFileNameWithoutExtension(percExe);
        var waitSw = Stopwatch.StartNew();
        while (waitSw.ElapsedMilliseconds < 35000 &&
               (Process.GetProcessesByName(dName).Length > 0 || Process.GetProcessesByName(pName).Length > 0))
            await Task.Delay(120);
        await Task.Delay(200);

        string cobotExe = FindBuiltCobotExe();
        string runRoot = Path.Combine(Path.GetTempPath(), $"cobot_u10_3proc_{Environment.ProcessId}_{DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()}");
        string localPkg = Path.Combine(runRoot, "packages"), jobsDir = Path.Combine(runRoot, "jobs"), toolsDir = Path.Combine(runRoot, "tools");
        string dataRoot = Path.Combine(runRoot, "data"), pinDir = Path.Combine(runRoot, "pins"), percDir = Path.Combine(dataRoot, "sessions", "sess_u10_perc");
        string readyFile = Path.Combine(runRoot, "daemon_ready.json"), stopFile = Path.Combine(runRoot, "daemon.stop");
        string percReady = Path.Combine(runRoot, "perc_ready.json"), percStop = Path.Combine(runRoot, "perc.stop");
        foreach (var d in new[] { localPkg, jobsDir, toolsDir, dataRoot, pinDir, percDir }) Directory.CreateDirectory(d);
        foreach (var yf in Directory.GetFiles(pkgDir, "*.yaml")) File.Copy(yf, Path.Combine(localPkg, Path.GetFileName(yf)));

        Process? percProc = null, daemonProc = null;
        OmniCoreMainWindow? win = null;
        try
        {
            var percPsi = new ProcessStartInfo(percExe) { WorkingDirectory = Path.GetDirectoryName(percExe)!, UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true };
            foreach (var a in new[] { "--rep", "tcp://127.0.0.1:0", "--data-dir", percDir, "--ready-file", percReady, "--stop-file", percStop, "--max-runtime-ms", "180000" })
                percPsi.ArgumentList.Add(a);
            percProc = Process.Start(percPsi) ?? throw new InvalidOperationException("Failed to start perception daemon.");
            var percErr = percProc.StandardError.ReadToEndAsync();
            string percEp = WaitReadyJsonField(percReady, percProc, percErr, "rep_endpoint", 8000);

            var ctlPsi = new ProcessStartInfo(daemonExe) { WorkingDirectory = Path.GetDirectoryName(daemonExe)!, UseShellExecute = false, CreateNoWindow = true, RedirectStandardError = true };
            ctlPsi.Environment["ROBOTCONTROLLER_PERCEPTION_REP"] = percEp;
            foreach (var a in new[]
            {
                "--rep", "tcp://127.0.0.1:0", "--pub", "tcp://127.0.0.1:0", "--packages-dir", localPkg,
                "--initial-model", "robot_package_e2_valid", "--d1-decimation-stride", "1",
                "--jobs-dir", jobsDir, "--tools-dir", toolsDir, "--data-root", dataRoot,
                "--session-id", "sess_u10_cobot", "--operator-id", "op_u10", "--ready-file", readyFile,
                "--stop-file", stopFile, "--sim-pin-dir", pinDir, "--jog-watchdog-ms", "500",
                "--cycle-sleep-us", "300", "--pub-heartbeat-cycles", "25", "--max-runtime-ms", "180000"
            })
                ctlPsi.ArgumentList.Add(a);
            daemonProc = Process.Start(ctlPsi) ?? throw new InvalidOperationException("Failed to start controller daemon.");
            var ctlErr = daemonProc.StandardError.ReadToEndAsync();
            string repEp = WaitReadyJsonField(readyFile, daemonProc, ctlErr, "rep_endpoint", 8000);
            string pubEp = WaitReadyJsonField(readyFile, daemonProc, ctlErr, "pub_endpoint", 8000);

            // Real RobotHmi.Cobot.exe --headless-smoke
            var appPsi = new ProcessStartInfo(cobotExe) { UseShellExecute = false, CreateNoWindow = true, RedirectStandardOutput = true, RedirectStandardError = true };
            foreach (var a in new[] { "--headless-smoke", $"--rep={repEp}", $"--pub={pubEp}" }) appPsi.ArgumentList.Add(a);
            using (var appProc = Process.Start(appPsi) ?? throw new InvalidOperationException("Failed to start RobotHmi.Cobot.exe."))
            {
                Assert.True(appProc.WaitForExit(15000));
                string appOut = await appProc.StandardOutput.ReadToEndAsync();
                Assert.True(appProc.ExitCode == 0, $"smoke exit={appProc.ExitCode} out={appOut}");
                Assert.Contains("[COBOT_HEADLESS_SMOKE_PASS]", appOut);
            }

            using var client = new CobotDaemonClient(staleTimeoutMs: 2500, requestTimeoutMs: 6000);
            Assert.True(client.Connect(repEp, pubEp), "Connect failed");
            var rRole = client.SwitchUserRole(HmiUserRole.Expert, "kuka_expert");
            Assert.True(rRole.Ok, $"SwitchUserRole failed: {rRole.ErrorCode} {rRole.Detail}");
            var rMod = client.SendCommand("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = "robot_package_e2_valid" });
            Assert.True(rMod.Ok, $"SELECT_ROBOT_MODEL failed: {rMod.ErrorCode} {rMod.Detail}");
            HomeAndWait(client);

            win = new OmniCoreMainWindow(daemonClient: client);
            win.LoadStandardTechPacks(CobotShellHost.DefaultIpcV11Capabilities);
            win.ShellHost.SetUserRole(HmiUserRole.Expert);
            win.SyncNavAccessGates();
            win.Show();
            FlushUi();

            var op = win.OperatorView;
            var wv = op.WeldView;
            var tv = op.TendingView;
            var vv = op.VisionView;
            void SyncWin() { var s = client.PollNow(); op.OnLive(client.LastSafetyBanner, s.OperatingMode, win.ShellHost.CurrentRole, client.IsConnected, in s); FlushUi(); }

            // 1) Weld Assistant live catalog upsert + recipe activation
            SyncWin();
            Assert.True(wv.RefreshCatalogs(), $"Live RefreshCatalogs failed: {wv.LastErrorCode}");
            wv.RecipeIdBox.Text = "mig_u10";
            Assert.True(wv.SetNumericField("r_slot", 1, "#"), "Set r_slot failed");
            Assert.True(wv.SetNumericField("travel_speed", 75.0, "mm/s"), "Set travel_speed failed");
            Assert.True(wv.SetNumericField("preflow_ms", 2.0, "ms"), "Set preflow failed");
            Assert.True(wv.SetNumericField("postflow_ms", 2.0, "ms"), "Set postflow failed");
            Assert.True(wv.SaveRecipeSlot(), $"Live SaveRecipeSlot failed: {wv.LastErrorCode}");
            Assert.True(wv.ActivateSelectedRecipe(), $"Live ActivateSelectedRecipe failed: {wv.LastErrorCode}");
            Assert.True(wv.DispatchArcStop().Ok, "Live DispatchArcStop failed");

            // 2) Calibrate workpiece frame wp_u10 + verify payload + seed frozen template (simulating offline Studio freeze)
            var sHome = client.PollNow();
            var tcp = sHome.JointPositions!.TcpXyzMm; var rpy = sHome.JointPositions.TcpRpyRad;
            void MustOk(string c, JsonObject? p = null) { var r = client.SendCommand(c, p); Assert.True(r.Ok, $"{c} failed: {r.ErrorCode} {r.Detail}"); }
            MustOk("START_BASE_CALIBRATION", new JsonObject { ["frame_id"] = "wp_u10" });
            MustOk("RECORD_BASE_POINT", new JsonObject { ["point_base_mm"] = new JsonArray(tcp[0], tcp[1], tcp[2]) });
            MustOk("RECORD_BASE_POINT", new JsonObject { ["point_base_mm"] = new JsonArray(tcp[0] + 50, tcp[1], tcp[2]) });
            MustOk("RECORD_BASE_POINT", new JsonObject { ["point_base_mm"] = new JsonArray(tcp[0], tcp[1] + 50, tcp[2]) });
            MustOk("FINISH_BASE_CALIBRATION");
            MustOk("CONFIGURE_TOOL_PAYLOAD", new JsonObject
            {
                ["mass_kg"] = 2.5, ["cog_xyz_mm"] = new JsonArray(0.0, 0.0, 45.0),
                ["principal_inertia_kgm2"] = new JsonArray(0.01, 0.01, 0.01), ["load_verified"] = true
            });

            string sfJson = new JsonObject
            {
                ["schema_version"] = "skill-flow/1.0", ["program_id"] = "sf_u10", ["module_name"] = "U10",
                ["nodes"] = new JsonArray
                {
                    new JsonObject { ["type"] = "lin", ["node_id"] = "n1", ["target_xyz_rpy_mm_rad"] = new JsonArray(tcp[0] + 5, tcp[1], tcp[2], rpy[0], rpy[1], rpy[2]), ["speed_mm_s"] = 90.0 },
                    new JsonObject { ["type"] = "arc_start", ["node_id"] = "n2", ["recipe_id"] = "mig_u10" },
                    new JsonObject { ["type"] = "lin", ["node_id"] = "n3", ["target_xyz_rpy_mm_rad"] = new JsonArray(tcp[0] + 15, tcp[1], tcp[2], rpy[0], rpy[1], rpy[2]), ["speed_mm_s"] = 75.0 },
                    new JsonObject { ["type"] = "arc_end", ["node_id"] = "n4" }
                }
            }.ToJsonString();
            MustOk("REGISTER_SKILL_TEMPLATE", new JsonObject
            {
                ["template_id"] = "bracket_u10", ["skill_flow_json"] = sfJson, ["workpiece_frame_id"] = "wp_u10",
                ["allowed_pose_envelope"] = new JsonObject { ["dx_max_mm"] = 6.0, ["dy_max_mm"] = 6.0, ["dz_max_mm"] = 4.0, ["droll_max_deg"] = 2.0, ["dpitch_max_deg"] = 2.0, ["dyaw_max_deg"] = 3.0 }
            });
            MustOk("VERIFY_SKILL_TEMPLATE_ENVELOPE", new JsonObject { ["template_id"] = "bracket_u10" });
            MustOk("FREEZE_SKILL_TEMPLATE", new JsonObject { ["template_id"] = "bracket_u10", ["preview_3d_confirmed"] = true, ["operator_freeze_confirmed"] = true });

            // G-POS-11: OperatorAutonomyScreenView runs live autonomous cycle -> 8/8 G1..G8 PASS!
            var rAuto = client.SwitchOperationMode(CellOperatingMode.Auto);
            Assert.True(rAuto.Ok, $"Switch Auto failed: {rAuto.ErrorCode} {rAuto.Detail}");
            SyncWin();
            Assert.True(op.RefreshState(), $"Live RefreshState failed: {op.LastErrorCode}");
            Assert.Equal("bracket_u10", op.SelectedTemplate?.TemplateId);
            Assert.True(op.IsContextPinMatched, $"Live ContextPin drift: {op.ContextDriftReason}");
            var liveRep = op.RunAutonomousCycle();
            Assert.NotNull(liveRep);
            Assert.Equal("OK", liveRep!.Status);
            Assert.Equal(8, liveRep.Gates.Count);
            Assert.All(liveRep.Gates, g => Assert.Equal("PASS", g));
            Assert.True(Math.Abs(liveRep.AppliedWireFeedTrim) <= 0.20 + 1e-9);
            Assert.True(Math.Abs(liveRep.AppliedVoltageTrim) <= 0.20 + 1e-9);
            Assert.True(Math.Abs(liveRep.AppliedTravelSpeedTrim) <= 0.20 + 1e-9);
            Assert.True(liveRep.LogbookAuditUs < 1000.0 && liveRep.AuditTsNs > 0);
            Assert.Contains("1 / 1", op.DisplayedPasses);

            // G-NEG-04(e): Trigger real bead reject latch & recover via BeadRejectRecoveryModal (T1 Expert)
            var g6Fail = client.SendCommand("RUN_APPROVED_SKILL_AUTONOMOUS", new JsonObject
            {
                ["template_id"] = "bracket_u10", ["bead_qa_presets"] = new JsonArray("underfill_rework", "underfill_rework")
            });
            Assert.False(g6Fail.Ok);
            SyncWin();
            Assert.True(op.RefreshState(), "Post-G6 RefreshState failed");
            Assert.True(op.IsBeadRejectLatched, "Expected IsBeadRejectLatched");
            var rT1 = client.SwitchOperationMode(CellOperatingMode.ManualT1);
            Assert.True(rT1.Ok, $"Switch T1 failed: {rT1.ErrorCode} {rT1.Detail}");
            SyncWin();
            op.OpenRecoveryModal();
            op.BeadRecoveryModal.VisualInspectionCheckBox.IsChecked = true;
            op.BeadRecoveryModal.OperatorResetCheckBox.IsChecked = true;
            Assert.True(await op.BeadRecoveryModal.ResetLatchAsync(), $"Live M8-02 recovery failed: {op.BeadRecoveryModal.LastErrorCode}");
            Assert.False(op.IsBeadRejectLatched);

            // G-POS-07: Live SkillFlow run -> pause -> #BSTEP
            Assert.True(client.SetSpeedOverride(0.25).Ok);
            Assert.True(client.CompileAndSelectSkillFlow("sf_u10", sfJson, bcoConfirmed: true).Ok);
            Assert.True(client.SetWeldDryRun(true).Ok);
            Assert.True(client.SendCommand("START_JOB", new JsonObject { ["allow_t1_dry_run"] = true }).Ok);
            await Task.Delay(80);
            _ = client.SendCommand("PAUSE_JOB");
            Assert.True(client.SetSpeedOverride(1.0).Ok);
            Assert.True(client.SendCommand("ACK_BACKWARD_WARNING", new JsonObject { ["operator_confirmed"] = true }).Ok);
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            var bstep = client.StepBackwardHoldLease(200, 50.0);
            client.SetTouchDeadmanPosition(DeadmanSwitchPosition.Released);
            Assert.True(bstep.Ok, $"Live G-POS-07 #BSTEP failed: {bstep.ErrorCode} {bstep.Detail}");
            Assert.True(client.SendCommand("STOP_JOB").Ok);
            WaitIdle(client);
            Assert.True(client.SetWeldDryRun(false).Ok);

            // G-POS-12 & G-NEG-08: MachineTendingE7View live pick-place (ArcOn == false) + arc-active block
            SyncWin();
            var q0 = client.PollNow().JointPositions!.Q11!;
            var qPick = (double[])q0.Clone(); qPick[0] += 0.10;
            var qPlace = (double[])q0.Clone(); qPlace[0] -= 0.08;
            Assert.True(tv.SetKnotSi11(0, q0));
            Assert.True(tv.SetKnotSi11(1, qPick));
            Assert.True(tv.SetKnotSi11(2, qPlace));
            Assert.True(tv.SetDigitalOutMask64(0x3UL));
            var tendRes = tv.RunPickPlace();
            Assert.True(tendRes.Ok, $"Live G-POS-12 E7 failed: {tendRes.ErrorCode} {tendRes.Detail}");
            var swTend = Stopwatch.StartNew();
            while (swTend.ElapsedMilliseconds < 12000)
            {
                var st = client.PollNow();
                Assert.True(CobotDaemonClient.IsArcOff(in st), "SAFETY VIOLATION: ArcOn true during live E7!");
                if (st.Status?.RunnerState == "IDLE" && st.Wave8?.SkillLifecycleState is "COMPLETED" or "IDLE") break;
                await Task.Delay(25);
            }
            // G-NEG-08: Live arc active blocks E7 RunPickPlace
            var fakeArcOn = client.PollNow();
            var wsOn = fakeArcOn.WeldState! with { ArcOn = true, WeldState = "ARC_ACTIVE" };
            var snapArcOn = fakeArcOn with { WeldState = wsOn };
            tv.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snapArcOn);
            Assert.Equal("ARC_ACTIVE_FORBIDS_MACHINE_TEND", tv.RunPickPlace().ErrorCode);

            // M8-05 & B22-DEBT-02: Live Vision 6D in [SIM] -> CiA-402 arm flips to [HW — CiA-402] and locks sim presets
            SyncWin();
            vv.WorkpieceFrameBox.Text = "wp_u10";
            Assert.True(vv.IsSimModeActive);
            Assert.True(vv.SimParamsPanel.IsVisible);
            Assert.True(vv.LocateWorkpiece6d(), $"Live LocateWorkpiece6d failed: {vv.LastErrorCode}");
            vv.Reviewed3dCheckBox.IsChecked = true;
            Assert.True(vv.ReviewWorkpiecePose(true), $"Live ReviewWorkpiecePose failed: {vv.LastErrorCode}");
            Assert.True(vv.InspectPostWeldBead(), $"Live InspectPostWeldBead failed: {vv.LastErrorCode}");

            // MAJOR-1 Live C++ Proof: INSPECT_POSTWELD_BEAD("undercut_reject") latches Wave8CellOpsCoordinator -> M8-02 BeadRecoveryModal clears via REVIEW_BEAD_INSPECTION(ack_defect)
            Assert.True(vv.InspectPostWeldBead("undercut_reject"), $"Live undercut_reject inspect failed: {vv.LastErrorCode}");
            SyncWin();
            Assert.True(op.IsBeadRejectLatched, "Expected Wave8 BeadRejectLatched on live C++ daemon");
            op.OpenRecoveryModal();
            op.BeadRecoveryModal.VisualInspectionCheckBox.IsChecked = true;
            op.BeadRecoveryModal.OperatorResetCheckBox.IsChecked = true;
            Assert.True(await op.BeadRecoveryModal.ResetLatchAsync(), $"Live Wave8->M8-02 recovery failed: {op.BeadRecoveryModal.LastErrorCode} {op.BeadRecoveryModal.DisplayedError}");
            SyncWin();
            Assert.False(op.IsBeadRejectLatched, "Wave8 BeadRejectLatched must be false after M8-02 recovery");

            Assert.True(client.SendCommand("STEP_CIA402_DRIVE_STATE", new JsonObject { ["controlword_0x6040"] = 0x0006, ["dc_bus_ready"] = true, ["arm_supervision"] = true, ["sim_hw_fault_pin"] = false }).Ok);
            SyncWin();
            // Decoupled backend honesty (U4B D1-A): live simulated daemon keeps [SIM] & hardware_validated=false,
            // while Vision6dAndBeadQaView defense-in-depth still hard-locks synthetic SIM presets when CiA-402 supervision is armed.
            Assert.Equal(CobotShellHost.BadgeSim, client.BackendDisplayBadge);
            Assert.False(client.HardwareValidated);
            Assert.False(vv.IsSimModeActive);
            Assert.False(vv.SimParamsPanel.IsVisible);
            Assert.False(vv.SetSimulationBeadQaPreset("underfill_rework"));
            Assert.Equal("SIM_PRESET_FORBIDDEN_ON_HW", vv.LastErrorCode);

            Console.WriteLine($"[CI_U10_3PROC_E2E_PASS] gates=8/8_PASS audit_us={liveRep.LogbookAuditUs:F1} tend_arc_off=true b22_debt_02_hw_locked=true");
        }
        finally
        {
            win?.Close();
            StopProcessGracefully(daemonProc, stopFile);
            StopProcessGracefully(percProc, percStop);
        }

        int leaked = Process.GetProcessesByName(Path.GetFileNameWithoutExtension(daemonExe)).Length +
                     Process.GetProcessesByName(Path.GetFileNameWithoutExtension(percExe)).Length;
        Console.WriteLine($"[CI_U10_LEAK_CHECK] LEAKED_PROCESSES={leaked}");
        Assert.Equal(0, leaked);
    }

    private static void HomeAndWait(CobotDaemonClient client)
    {
        Assert.True(client.SendCommand("START_HOMING", new JsonObject { ["speed_scale"] = 0.25 }).Ok);
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < 12000) { var s = client.PollNow(); if (s.Status is { IsHomed: true, RunnerState: "IDLE" }) return; Thread.Sleep(20); }
        Assert.Fail("Homing timed out.");
    }

    private static void WaitIdle(CobotDaemonClient client)
    {
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < 8000)
        {
            var s = client.PollNow();
            if (s.Status?.RunnerState == "IDLE" && (s.BurstStatus?.OrchestratorState is null or "" or "IDLE" or "STOPPED" or "COMPLETED")) return;
            Thread.Sleep(20);
        }
    }

    private static string WaitReadyJsonField(string path, Process proc, Task<string> stderrTask, string field, int timeoutMs)
    {
        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < timeoutMs)
        {
            if (proc.HasExited) Assert.Fail($"Daemon exited early ({proc.ExitCode}): {stderrTask.GetAwaiter().GetResult()}");
            if (File.Exists(path)) { try { using var doc = JsonDocument.Parse(File.ReadAllText(path)); if (doc.RootElement.TryGetProperty(field, out var v) && !string.IsNullOrWhiteSpace(v.GetString())) return v.GetString()!; } catch { } }
            Thread.Sleep(25);
        }
        Assert.Fail($"Timed out waiting for {field} in {path}");
        return "";
    }

    private static void StopProcessGracefully(Process? proc, string stopFile)
    {
        if (proc is null) return;
        try { if (!proc.HasExited) { File.WriteAllText(stopFile, "stop"); if (!proc.WaitForExit(3000)) { proc.Kill(entireProcessTree: true); proc.WaitForExit(2000); } } }
        catch { }
        finally { proc.Dispose(); }
    }

    private static string FindBuiltCobotExe()
    {
        string repoRoot = Path.GetFullPath(Path.Combine(AppContext.BaseDirectory, "..", "..", "..", "..", ".."));
        string[] candidates =
        [
            Path.Combine(repoRoot, "src", "RobotHmi.Cobot.App", "bin", "Release", "net8.0", "win-x64", "RobotHmi.Cobot.exe"),
            Path.Combine(repoRoot, "src", "RobotHmi.Cobot.App", "bin", "Release", "net8.0", "RobotHmi.Cobot.exe")
        ];
        foreach (var c in candidates) if (File.Exists(c)) return c;
        throw new FileNotFoundException("Built RobotHmi.Cobot.exe not found.");
    }
}
