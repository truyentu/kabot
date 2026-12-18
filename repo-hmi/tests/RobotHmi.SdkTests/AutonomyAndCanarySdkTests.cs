using System.Text.Json.Nodes;
using RobotHmi.Protocol;

namespace RobotHmi.SdkTests;

internal static class AutonomyAndCanarySdkTests
{
    private static void Assert(bool c, string msg) { if (!c) throw new InvalidOperationException("B22 SDK TEST FAILED: " + msg); }

    private sealed class MockAutonomyTransport : ISchemaNegotiableIpcTransport
    {
        public bool IsConnected { get; private set; }
        public string SchemaVersion { get; set; } = IpcCodec.SchemaV11;
        public string LastType { get; private set; } = "";
        public bool EmitFloatCounters { get; set; }
        public void Connect(string r, string p, int t) => IsConnected = true;
        public void Disconnect() => IsConnected = false;
        public bool TryPollEvent(out IpcEnvelopeDto? ev, int t) { ev = null; return false; }
        public void Dispose() => Disconnect();

        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? pl, int t)
        {
            LastType = type;
            string sha = new('a', 64);
            if (type == "HELLO")
                return new IpcEnvelopeDto(IpcCodec.SchemaV11, "HELLO_ACK", cid, 1, new JsonObject
                { ["ok"] = true, ["negotiated_version"] = IpcCodec.SchemaV11, ["server_max_version"] = IpcCodec.SchemaV11, ["client_version"] = IpcCodec.SchemaV11, ["supported_schemas"] = new JsonArray(IpcCodec.SchemaV10, IpcCodec.SchemaV11) });
            if (type == "SET_CANARY_SHADOW_MODE")
                return new IpcEnvelopeDto(IpcCodec.SchemaV11, "CANARY_SHADOW_MODE_UPDATED", cid, 2, new JsonObject
                { ["ok"] = true, ["enabled"] = pl?["enabled"]?.GetValue<bool>() ?? true, ["budget_ms"] = pl?["budget_ms"]?.GetValue<uint>() ?? 120u, ["has_canary"] = true });
            if (type is "REGISTER_CANARY_MODEL" or "GET_MODEL_REGISTRY" or "PROMOTE_CANARY_MODEL" or "ROLLBACK_MODEL")
            {
                string rt = type == "REGISTER_CANARY_MODEL" ? "CANARY_MODEL_REGISTERED" : (type == "GET_MODEL_REGISTRY" ? "MODEL_REGISTRY" : (type == "PROMOTE_CANARY_MODEL" ? "MODEL_PROMOTED" : "MODEL_ROLLED_BACK"));
                return new IpcEnvelopeDto(IpcCodec.SchemaV11, rt, cid, 3, new JsonObject
                {
                    ["ok"] = true, ["revision"] = 2UL, ["has_canary"] = type == "REGISTER_CANARY_MODEL", ["has_previous"] = type == "PROMOTE_CANARY_MODEL",
                    ["active"] = new JsonObject { ["model_id"] = "m1", ["model_version"] = "0.1.0", ["manifest_sha256"] = sha },
                    ["canary"] = type == "REGISTER_CANARY_MODEL" ? new JsonObject { ["model_id"] = "m1", ["model_version"] = "0.2.0", ["manifest_sha256"] = new string('b', 64) } : null,
                    ["previous"] = type == "PROMOTE_CANARY_MODEL" ? new JsonObject { ["model_id"] = "m1", ["model_version"] = "0.1.0", ["manifest_sha256"] = sha } : null
                });
            }
            if (type == "ACK_AUTONOMY_BEAD_REJECT")
                return new IpcEnvelopeDto(IpcCodec.SchemaV11, "AUTONOMY_BEAD_REJECT_ACKED", cid, 4, new JsonObject { ["ok"] = true, ["bead_reject_latched"] = false });
            if (type == "RUN_APPROVED_SKILL_AUTONOMOUS")
                return new IpcEnvelopeDto(IpcCodec.SchemaV11, "APPROVED_SKILL_AUTONOMOUS_RESULT", cid, 5, new JsonObject
                {
                    ["ok"] = true, ["autonomous_passes"] = EmitFloatCounters ? JsonValue.Create(1.5) : JsonValue.Create(1UL), ["total_cycles"] = 1UL,
                    ["autonomy_report"] = new JsonObject
                    {
                        ["status"] = "OK", ["template_id"] = "t1", ["template_sha256"] = sha, ["intervention_code"] = "OK", ["detail"] = "done",
                        ["gates"] = new JsonArray("PASS", "PASS", "PASS", "PASS", "PASS", "PASS", "PASS", "PASS"),
                        ["measured_pose_delta"] = new JsonObject { ["dx_mm"] = 1.0, ["dy_mm"] = -0.5, ["dz_mm"] = 0.2, ["droll_deg"] = 0.1, ["dpitch_deg"] = 0.0, ["dyaw_deg"] = 0.3 },
                        ["applied_wire_feed_trim"] = 0.2, ["applied_voltage_trim"] = 0.0, ["applied_travel_speed_trim"] = 0.0,
                        ["trim_clamped"] = true, ["motion_started"] = true, ["arc_cut_safe"] = false, ["bead_reject_latched"] = false,
                        ["perception_attempts"] = 1UL, ["rework_passes_used"] = 0UL, ["shield_violation_code"] = 0UL, ["audit_ts_ns"] = 1000UL, ["logbook_audit_us"] = 25.0
                    }
                });
            return new IpcEnvelopeDto(IpcCodec.SchemaV11, "ERROR", cid, 9, new JsonObject { ["ok"] = false, ["error_code"] = "UNSUPPORTED_COMMAND" });
        }
    }

    public static void RunAll()
    {
        // Fail-closed codec validation
        Assert(BoundedAutonomyCodec.TryReadCanaryShadowMode(new JsonObject { ["enabled"] = true, ["budget_ms"] = 500UL, ["has_canary"] = false }) is null, "reject >450ms shadow budget");
        Assert(BoundedAutonomyCodec.TryReadCanaryShadowMode(new JsonObject { ["enabled"] = true, ["budget_ms"] = 150UL, ["has_canary"] = true }) is { Enabled: true, BudgetMs: 150, HasCanary: true }, "valid shadow dto");
        Assert(BoundedAutonomyCodec.TryReadAutonomyCycleReport(new JsonObject { ["gates"] = new JsonArray("PASS") }) is null, "reject <8 gates");
        Assert(BoundedAutonomyCodec.FormatAutonomySummary(null) == "AUTONOMY: UNKNOWN", "F058 disconnected summary");

        using var tr = new MockAutonomyTransport();
        using var cli = new ZmtpIpcV11Client(tr);
        cli.Connect("mock://rep", "mock://pub");

        // Fail-closed client guards (must NOT even send without confirmation / valid bounds)
        string sha = new('b', 64), vsha = new('c', 64);
        Assert(cli.RegisterCanaryModel(false, "m1", "0.2.0", sha, vsha, true, 0.1, 0.02) is null, "operator_confirmed required");
        Assert(cli.RegisterCanaryModel(true, "m1", "0.2.0", sha, vsha, true, 0.1, 0.02) is { HasCanary: true, CanaryModelVersion: "0.2.0" }, "register canary");
        Assert(cli.SetCanaryShadowMode(true, 999) is null && cli.SetCanaryShadowMode(true, 180) is { Enabled: true, BudgetMs: 180 }, "shadow bounds");
        Assert(cli.FreezeSkillTemplate("t1", true, false) is null && cli.FreezeSkillTemplate("t1", false, true) is null, "2-step freeze guard");
        Assert(!cli.AckAutonomyBeadReject(true, false) && !cli.AckAutonomyBeadReject(false, true) && cli.AckAutonomyBeadReject(true, true), "2-step bead reject ack");
        Assert(cli.PromoteCanaryModel(false) is null && cli.PromoteCanaryModel(true) is { HasPrevious: true }, "promote guard");
        Assert(cli.RollbackModel(false) is null && cli.RollbackModel(true) is not null, "rollback guard");
        var res = cli.RunApprovedSkillAutonomous("t1", [1.0, -0.5, 0.2]);
        Assert(res is { Ok: true, AutonomousPasses: 1UL, Report: { TrimClamped: true, Gates.Count: 8 } }, "autonomous cycle result");
        string summary = BoundedAutonomyCodec.FormatAutonomySummary(res.Report);
        Assert(!summary.Contains(" rad", StringComparison.OrdinalIgnoreCase) && !summary.Contains("(rad", StringComparison.OrdinalIgnoreCase), "F059 zero rad display");

        // Regression H1a..H1g: fail-closed client & codec hardening
        var badLen = cli.RunApprovedSkillAutonomous("t1", [1.0, 2.0]);
        Assert(!badLen.Ok && badLen.ErrorCode == "INVALID_PAYLOAD" && badLen.Detail == "invalid_synthetic_offset_xyz", "reject bad syntheticOffsetXyzMm length");
        var badNan = cli.RunApprovedSkillAutonomous("t1", [double.NaN, 0.0, 0.0]);
        Assert(!badNan.Ok && badNan.ErrorCode == "INVALID_PAYLOAD", "reject NaN syntheticOffsetXyzMm without throw");
        var badRpy = cli.RunApprovedSkillAutonomous("t1", null, [0.0, double.PositiveInfinity, 0.0]);
        Assert(!badRpy.Ok && badRpy.ErrorCode == "INVALID_PAYLOAD", "reject Inf syntheticOffsetRpyDeg without throw");
        var badPreset = cli.RunApprovedSkillAutonomous("t1", beadQaPreset: "invalid_preset");
        Assert(!badPreset.Ok && badPreset.ErrorCode == "INVALID_PAYLOAD", "reject invalid beadQaPreset");
        Assert(cli.RegisterSkillTemplate("t1", "{}", "wp", new SkillPoseEnvelopeDto(double.NaN, 1, 1, 1, 1, 1)) is null, "reject NaN envelope without throw");
        Assert(cli.RegisterSkillTemplate("t1", "{}", "wp", approvedModelHashes: ["not_a_sha256"]) is null, "reject invalid model hash");
        Assert(BoundedAutonomyCodec.TryReadSkillTemplateRecord(new JsonObject
        {
            ["schema"] = "skill-template/1.0", ["template_id"] = "t1", ["status"] = "APPROVED_FROZEN",
            ["saved_revision"] = 1, ["approved_ts_ms"] = 100, ["template_sha256"] = "short_hash",
            ["skill_flow_canonical_sha256"] = sha, ["workpiece_frame_id"] = "wp",
            ["approved_perception_model_hashes"] = new JsonArray(sha),
            ["allowed_pose_envelope"] = new JsonObject { ["dx_max_mm"] = 1.0f, ["dy_max_mm"] = 1.0m, ["dz_max_mm"] = (short)1, ["droll_max_deg"] = (byte)1, ["dpitch_max_deg"] = 1, ["dyaw_max_deg"] = 1 }
        }) is null, "reject non-SHA256 template_sha256 on APPROVED_FROZEN");
        Assert(BoundedAutonomyCodec.TryReadAutonomyCycleReport(new JsonObject
        {
            ["status"] = "UNKNOWN_STATUS", ["template_id"] = "t1", ["template_sha256"] = sha, ["intervention_code"] = "OK", ["detail"] = "d",
            ["gates"] = new JsonArray("PASS", "PASS", "PASS", "PASS", "PASS", "PASS", "PASS", "PASS"),
            ["measured_pose_delta"] = new JsonObject { ["dx_mm"] = 0, ["dy_mm"] = 0, ["dz_mm"] = 0, ["droll_deg"] = 0, ["dpitch_deg"] = 0, ["dyaw_deg"] = 0 },
            ["applied_wire_feed_trim"] = 0, ["applied_voltage_trim"] = 0, ["applied_travel_speed_trim"] = 0,
            ["trim_clamped"] = false, ["motion_started"] = false, ["arc_cut_safe"] = false, ["bead_reject_latched"] = false,
            ["perception_attempts"] = 0, ["rework_passes_used"] = 0, ["shield_violation_code"] = 0, ["audit_ts_ns"] = 1, ["logbook_audit_us"] = 1.0
        }) is null, "reject unknown status");
        Assert(BoundedAutonomyCodec.TryReadAutonomyCycleReport(new JsonObject
        {
            ["status"] = "OK", ["template_id"] = "t1", ["template_sha256"] = sha, ["intervention_code"] = "OK", ["detail"] = "d",
            ["gates"] = new JsonArray("PASS", "PASS", "PASS", "PASS", "PASS", "PASS", "PASS", "PASS"),
            ["measured_pose_delta"] = new JsonObject { ["dx_mm"] = 0, ["dy_mm"] = 0, ["dz_mm"] = 0, ["droll_deg"] = 0, ["dpitch_deg"] = 0, ["dyaw_deg"] = 0 },
            ["applied_wire_feed_trim"] = 0, ["applied_voltage_trim"] = 0, ["applied_travel_speed_trim"] = 0,
            ["trim_clamped"] = false, ["motion_started"] = false, ["arc_cut_safe"] = false, ["bead_reject_latched"] = false,
            ["perception_attempts"] = 0, ["rework_passes_used"] = 0, ["shield_violation_code"] = 0, ["audit_ts_ns"] = 1, ["logbook_audit_us"] = -1.0
        }) is null, "reject negative logbook_audit_us");
        var prevCulture = System.Globalization.CultureInfo.CurrentCulture;
        try
        {
            System.Globalization.CultureInfo.CurrentCulture = new System.Globalization.CultureInfo("de-DE");
            string invSum = BoundedAutonomyCodec.FormatAutonomySummary(res.Report);
            Assert(invSum.Contains("(1.0,-0.5,0.2) mm", StringComparison.Ordinal), $"expected InvariantCulture decimal dot, got: {invSum}");
        }
        finally { System.Globalization.CultureInfo.CurrentCulture = prevCulture; }

        // Regression Fix2 (MAJOR-11, MINOR-9, MINOR-18): recursive NaN/Inf guards, timeoutMs<=0, codec boundaries & counter typing
        Assert(cli.RegisterCanaryModel(true, "m1", "0.2.0", sha, vsha, true, 0.1, 0.02,
            new JsonObject { ["nested"] = new JsonArray(1.0, double.NaN) }) is null, "reject nested NaN in paramsObj without throw");
        Assert(cli.RegisterSkillTemplate("t1", "{}", "wp", autonomyLimits: new JsonObject { ["min_confidence"] = double.PositiveInfinity }) is null,
            "reject Inf in autonomyLimits without throw");
        var badTrimNan = cli.RunApprovedSkillAutonomous("t1", trimRequest: new JsonObject { ["seam_offset_xyz_mm"] = new JsonArray(0.0, float.NegativeInfinity, 0.0) });
        Assert(!badTrimNan.Ok && badTrimNan.ErrorCode == "INVALID_PAYLOAD" && badTrimNan.Detail == "non_finite_trim_request",
            "reject nested Inf in trimRequest without throw");
        Assert(!cli.VerifySkillTemplateEnvelope("t1", 0).Ok && cli.VerifySkillTemplateEnvelope("t1", -5).ErrorCode == "INVALID_PAYLOAD",
            "reject timeoutMs <= 0 on VerifySkillTemplateEnvelope");
        Assert(cli.FreezeSkillTemplate("t1", true, true, 0) is null && cli.FreezeSkillTemplate("t1", true, true, -1) is null,
            "reject timeoutMs <= 0 on FreezeSkillTemplate");
        var badTmo = cli.RunApprovedSkillAutonomous("t1", timeoutMs: 0);
        Assert(!badTmo.Ok && badTmo.ErrorCode == "INVALID_PAYLOAD", "reject timeoutMs <= 0 on RunApprovedSkillAutonomous");
        Assert(!cli.RunApprovedSkillAutonomous("t1", beadQaPresets: []).Ok, "reject empty beadQaPresets");
        Assert(!cli.RunApprovedSkillAutonomous("t1", beadQaPresets: ["iso5817_pass", "iso5817_pass", "iso5817_pass"]).Ok, "reject >2 beadQaPresets");
        Assert(!cli.RunApprovedSkillAutonomous("t1", beadQaPreset: "iso5817_pass", beadQaPresets: ["iso5817_pass"]).Ok, "reject conflicting preset & presets");
        Assert(cli.RunApprovedSkillAutonomous("t1", beadQaPresets: ["underfill_rework", "iso5817_pass"]).Ok, "accept valid 2-pass beadQaPresets");

        // Reject non-integer autonomous_passes on OK response
        tr.EmitFloatCounters = true;
        var badCnt = cli.RunApprovedSkillAutonomous("t1");
        tr.EmitFloatCounters = false;
        Assert(!badCnt.Ok && badCnt.ErrorCode == "INVALID_RESPONSE", "reject non-integer autonomous_passes");

        // Tightened codec boundaries
        Assert(BoundedAutonomyCodec.TryReadContextPin(new JsonObject
        {
            ["robot_model_id"] = "r1", ["tcp_id"] = "t1", ["tcp_revision"] = 0UL, ["workpiece_frame_id"] = "wp",
            ["workpiece_frame_revision"] = 1UL, ["sensor_calibration_id"] = "s1", ["sensor_calib_revision"] = 1UL,
            ["workspace_zones_revision"] = 1UL, ["payload_id"] = "p1", ["payload_revision"] = 1UL,
            ["payload_verified"] = true, ["active_perception_model_sha256"] = sha
        }) is null, "reject zero revision in ContextPin");
        Assert(BoundedAutonomyCodec.TryReadContextPin(new JsonObject
        {
            ["robot_model_id"] = "r1", ["tcp_id"] = "t1", ["tcp_revision"] = 1UL, ["workpiece_frame_id"] = "wp",
            ["workpiece_frame_revision"] = 1UL, ["sensor_calibration_id"] = "s1", ["sensor_calib_revision"] = 1UL,
            ["workspace_zones_revision"] = 1UL, ["payload_id"] = "p1", ["payload_revision"] = 1UL,
            ["payload_verified"] = true, ["active_perception_model_sha256"] = "not_sha256"
        }) is null, "reject invalid SHA-256 in ContextPin");
        Assert(BoundedAutonomyCodec.TryReadSkillTemplateRecord(new JsonObject
        {
            ["schema"] = "skill-template/1.0", ["template_id"] = "t1", ["status"] = "APPROVED_FROZEN",
            ["saved_revision"] = 1UL, ["approved_ts_ms"] = -1L, ["template_sha256"] = sha,
            ["skill_flow_canonical_sha256"] = sha, ["workpiece_frame_id"] = "wp",
            ["approved_perception_model_hashes"] = new JsonArray(sha),
            ["allowed_pose_envelope"] = new JsonObject { ["dx_max_mm"] = 1, ["dy_max_mm"] = 1, ["dz_max_mm"] = 1, ["droll_max_deg"] = 1, ["dpitch_max_deg"] = 1, ["dyaw_max_deg"] = 1 }
        }) is null, "reject negative approved_ts_ms");
        Assert(BoundedAutonomyCodec.TryReadEnvelopeVerify(new JsonObject
        {
            ["nominal_checked"] = true, ["all_clear"] = false, ["corners_checked"] = 10UL,
            ["failed_corner_index"] = 64, ["diagnostic_code"] = "E", ["detail"] = "d"
        }) is null, "reject failed_corner_index > 63");
        JsonObject MkValidRep() => new()
        {
            ["status"] = "OK", ["template_id"] = "t1", ["template_sha256"] = sha, ["intervention_code"] = "OK", ["detail"] = "d",
            ["gates"] = new JsonArray("PASS", "PASS", "PASS", "PASS", "PASS", "PASS", "PASS", "PASS"),
            ["measured_pose_delta"] = new JsonObject { ["dx_mm"] = 0, ["dy_mm"] = 0, ["dz_mm"] = 0, ["droll_deg"] = 0, ["dpitch_deg"] = 0, ["dyaw_deg"] = 0 },
            ["applied_wire_feed_trim"] = 0, ["applied_voltage_trim"] = 0, ["applied_travel_speed_trim"] = 0,
            ["trim_clamped"] = false, ["motion_started"] = true, ["arc_cut_safe"] = false, ["bead_reject_latched"] = false,
            ["perception_attempts"] = 1, ["rework_passes_used"] = 0, ["shield_violation_code"] = 0, ["audit_ts_ns"] = 1, ["logbook_audit_us"] = 1.0
        };
        var rNoSha = MkValidRep(); rNoSha["template_sha256"] = "";
        Assert(BoundedAutonomyCodec.TryReadAutonomyCycleReport(rNoSha) is null, "reject empty template_sha256 on OK report");
        var rRw2 = MkValidRep(); rRw2["rework_passes_used"] = 2;
        Assert(BoundedAutonomyCodec.TryReadAutonomyCycleReport(rRw2) is null, "reject rework_passes_used > 1");
        var rTrimHi = MkValidRep(); rTrimHi["applied_wire_feed_trim"] = 0.25;
        Assert(BoundedAutonomyCodec.TryReadAutonomyCycleReport(rTrimHi) is null, "reject |applied_wire_feed_trim| > 0.20");

        // Regression Fix3: parsed JsonElement overflow (1e400), arbitrary boxed JsonValue<T>, & strict codec cross-field invariants
        {
            var parsedOverflow = JsonNode.Parse("{\"nested\":[1.0, 1e400]}")!.AsObject();
            Assert(cli.RegisterCanaryModel(true, "m1", "0.2.0", sha, vsha, true, 0.1, 0.02, parsedOverflow) is null,
                "reject parsed JSON containing 1e400 overflow number without throw");
            var boxedNan = new JsonObject { ["arr"] = JsonValue.Create(new[] { double.NaN }) };
            Assert(cli.RegisterCanaryModel(true, "m1", "0.2.0", sha, vsha, true, 0.1, 0.02, boxedNan) is null,
                "reject arbitrary boxed JsonValue<double[]> containing NaN without throw");
        }
        Assert(BoundedAutonomyCodec.TryReadEnvelopeVerify(new JsonObject
        {
            ["nominal_checked"] = false, ["all_clear"] = true, ["corners_checked"] = 0UL,
            ["failed_corner_index"] = 5, ["diagnostic_code"] = "OK", ["detail"] = ""
        }) is null, "reject inconsistent all_clear=true when corners_checked != 64 or nominal_checked == false");
        var rGateFailOnOk = MkValidRep(); rGateFailOnOk["gates"] = new JsonArray("PASS", "FAIL", "PASS", "PASS", "PASS", "PASS", "PASS", "PASS");
        Assert(BoundedAutonomyCodec.TryReadAutonomyCycleReport(rGateFailOnOk) is null, "reject status=OK when any gate != PASS");
        var rLatchOnOk = MkValidRep(); rLatchOnOk["bead_reject_latched"] = true;
        Assert(BoundedAutonomyCodec.TryReadAutonomyCycleReport(rLatchOnOk) is null, "reject status=OK when bead_reject_latched=true");
        var rZeroTsOnOk = MkValidRep(); rZeroTsOnOk["audit_ts_ns"] = 0UL;
        Assert(BoundedAutonomyCodec.TryReadAutonomyCycleReport(rZeroTsOnOk) is null, "reject status=OK when audit_ts_ns==0");
        Assert(BoundedAutonomyCodec.TryReadSkillTemplateRecord(new JsonObject
        {
            ["schema"] = "skill-template/1.0", ["template_id"] = "t1", ["status"] = "DRAFT_PROPOSAL",
            ["saved_revision"] = 1UL, ["approved_ts_ms"] = 0L, ["template_sha256"] = "",
            ["skill_flow_canonical_sha256"] = sha, ["workpiece_frame_id"] = "wp",
            ["approved_perception_model_hashes"] = new JsonArray(),
            ["allowed_pose_envelope"] = new JsonObject { ["dx_max_mm"] = 1, ["dy_max_mm"] = 1, ["dz_max_mm"] = 1, ["droll_max_deg"] = 1, ["dpitch_max_deg"] = 1, ["dyaw_max_deg"] = 1 }
        }) is null, "reject empty approved_perception_model_hashes");
        Assert(BoundedAutonomyCodec.TryReadSkillTemplateRecord(new JsonObject
        {
            ["schema"] = "skill-template/1.0", ["template_id"] = "t1", ["status"] = "DRAFT_PROPOSAL",
            ["saved_revision"] = 1UL, ["approved_ts_ms"] = 100L, ["template_sha256"] = "",
            ["skill_flow_canonical_sha256"] = sha, ["workpiece_frame_id"] = "wp",
            ["approved_perception_model_hashes"] = new JsonArray(sha),
            ["allowed_pose_envelope"] = new JsonObject { ["dx_max_mm"] = 1, ["dy_max_mm"] = 1, ["dz_max_mm"] = 1, ["droll_max_deg"] = 1, ["dpitch_max_deg"] = 1, ["dyaw_max_deg"] = 1 }
        }) is null, "reject non-zero approved_ts_ms on DRAFT_PROPOSAL");
    }
}
