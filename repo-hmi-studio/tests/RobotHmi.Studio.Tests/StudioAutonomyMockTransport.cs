using System.Security.Cryptography;
using System.Text;
using System.Text.Json.Nodes;
using RobotHmi.MockServer;
using RobotHmi.Protocol;

namespace RobotHmi.Studio.Tests;

/// <summary>
/// Test-only transport wrapping RobotHmi.MockServer.InMemoryMockTransport and extending it with
/// B22 SkillTemplate / Bounded Autonomy & Flywheel Canary wire responses for isolated Gate 1 testing.
/// </summary>
public sealed class StudioAutonomyMockTransport : ISchemaNegotiableIpcTransport
{
    private readonly InMemoryMockTransport _inner;
    private readonly Dictionary<string, (string SfJson, string Status, ulong Rev, string Sha, string Wpf, SkillPoseEnvelopeDto Env)> _templates = new(StringComparer.Ordinal);
    private string _activeVer = "0.1.0", _activeSha = new('a', 64), _canaryVer = "", _canarySha = "", _prevVer = "", _prevSha = "";
    private bool _hasCanary, _hasPrev, _shadowEnabled = true;
    private uint _shadowBudgetMs = 120;
    private ulong _regRev = 1, _tcpRev = 1;
    private long _ts = 2000;

    public InMemoryMockTransport Inner => _inner;
    public bool FailNextVerify { get; set; }
    public bool IsConnected => _inner.IsConnected;
    public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }

    public StudioAutonomyMockTransport(MockServerOptions? options = null) => _inner = new InMemoryMockTransport(options);

    public void BumpTcpRevision() => _tcpRev++;
    public void BumpRegistryRevision() => _regRev++;
    public void Connect(string rep, string pub, int timeoutMs = 2000) => _inner.Connect(rep, pub, timeoutMs);
    public void Disconnect() => _inner.Disconnect();
    public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);
    public void Dispose() => _inner.Dispose();

    public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? payload = null, int timeoutMs = 1500)
    {
        var p = payload ?? new JsonObject();
        IpcEnvelopeDto Ok(string rt, JsonObject b) { b["ok"] = true; return new(SchemaVersion, rt, cid, ++_ts, b); }
        IpcEnvelopeDto Err(string ec, string d) => new(SchemaVersion, "ERROR", cid, ++_ts, new JsonObject { ["ok"] = false, ["error_code"] = ec, ["detail"] = d });

        if (type == "REGISTER_SKILL_TEMPLATE")
        {
            string tid = p["template_id"]?.GetValue<string>() ?? "", sf = p["skill_flow_json"]?.GetValue<string>() ?? "", wpf = p["workpiece_frame_id"]?.GetValue<string>() ?? "";
            var env = BoundedAutonomyCodec.TryReadEnvelope(p["allowed_pose_envelope"] as JsonObject) ?? new SkillPoseEnvelopeDto(10, 10, 5, 2, 2, 3);
            ulong rev = _templates.TryGetValue(tid, out var ex) ? ex.Rev + 1 : 1;
            _templates[tid] = (sf, "DRAFT_PROPOSAL", rev, "", wpf, env);
            return Ok("SKILL_TEMPLATE_REGISTERED", new JsonObject { ["template"] = TemplateJson(tid, _templates[tid]), ["context_pin"] = PinJson(wpf) });
        }
        if (type == "GET_SKILL_TEMPLATE_STATE")
        {
            string wpf = p["workpiece_frame_id"]?.GetValue<string>() ?? "workpiece";
            var arr = new JsonArray();
            foreach (var kv in _templates) arr.Add(TemplateJson(kv.Key, kv.Value));
            return Ok("SKILL_TEMPLATE_STATE", new JsonObject { ["templates"] = arr, ["bead_reject_latched"] = false, ["bead_reject_reason"] = "", ["total_cycles"] = 0UL, ["autonomous_passes"] = 0UL, ["context_pin"] = PinJson(wpf) });
        }
        if (type == "VERIFY_SKILL_TEMPLATE_ENVELOPE")
        {
            string tid = p["template_id"]?.GetValue<string>() ?? "";
            if (!_templates.ContainsKey(tid)) return Err("NOT_READY", "skill_template_not_found");
            if (FailNextVerify)
            {
                return Err("PREFLIGHT_FAILED", "CORNER_IK_FAIL");
            }
            return Ok("SKILL_TEMPLATE_ENVELOPE_VERIFIED", new JsonObject
            {
                ["template_id"] = tid,
                ["verification"] = new JsonObject { ["nominal_checked"] = true, ["all_clear"] = true, ["corners_checked"] = 64UL, ["failed_corner_index"] = -1, ["diagnostic_code"] = "OK", ["detail"] = "all_64_clear" }
            });
        }
        if (type == "FREEZE_SKILL_TEMPLATE")
        {
            string tid = p["template_id"]?.GetValue<string>() ?? "";
            if (!_templates.TryGetValue(tid, out var rec)) return Err("NOT_READY", "skill_template_not_found");
            if (!(p["preview_3d_confirmed"]?.GetValue<bool>() ?? false) || !(p["operator_freeze_confirmed"]?.GetValue<bool>() ?? false))
                return Err("INVALID_PAYLOAD", "two_step_freeze_flags_required");
            string sha = Sha256($"{tid}:{rec.SfJson}:{_tcpRev}:{_activeSha}");
            var frz = (rec.SfJson, "APPROVED_FROZEN", rec.Rev + 1, sha, rec.Wpf, rec.Env);
            _templates[tid] = frz;
            return Ok("SKILL_TEMPLATE_FROZEN", new JsonObject { ["template"] = TemplateJson(tid, frz), ["corners_checked"] = 64UL, ["all_clear"] = true });
        }
        if (type == "GET_DATAPLANE_STATE")
        {
            return Ok("DATAPLANE_STATE", new JsonObject
            {
                ["configured"] = true, ["session_open"] = true, ["session_id"] = "sess_mock_studio",
                ["d1_records_written"] = 1200UL, ["dropped_d1_records"] = 0UL, ["d1_records_decimated"] = 0UL, ["last_d1_ts_ns"] = 1_000_000_000UL,
                ["operator_events"] = 4UL, ["ui_events"] = 6UL, ["safety_events"] = 0UL, ["interventions"] = 0UL,
                ["disk_probe_valid"] = true, ["disk_usage_pct"] = 42.5, ["disk_warning_active"] = false,
                ["d1_shedding_active"] = false, ["disk_alert"] = "OK", ["safety_logging_protected"] = true,
                ["perception_configured"] = true, ["perception_online"] = true, ["registry_synced"] = true,
                ["registry_revision"] = _regRev, ["active_model_id"] = "ransac_fillet_v1",
                ["active_model_version"] = _activeVer, ["active_model_sha256"] = _activeSha,
                ["has_canary_model"] = _hasCanary, ["canary_model_version"] = _canaryVer, ["has_previous_model"] = _hasPrev,
                ["canary_shadow_enabled"] = _shadowEnabled, ["canary_shadow_budget_ms"] = _shadowBudgetMs,
                ["canary_shadow_completed"] = 5UL, ["canary_shadow_faults"] = 0UL
            });
        }
        if (type == "GET_MODEL_REGISTRY") return Ok("MODEL_REGISTRY", RegistryJson());
        if (type == "REGISTER_CANARY_MODEL")
        {
            if (!(p["operator_confirmed"]?.GetValue<bool>() ?? false)) return Err("INVALID_PAYLOAD", "operator_confirmation_required");
            _canaryVer = p["model_version"]?.GetValue<string>() ?? "0.2.0";
            _canarySha = p["manifest_sha256"]?.GetValue<string>() ?? new string('b', 64);
            _hasCanary = true; _regRev++;
            return Ok("CANARY_MODEL_REGISTERED", RegistryJson());
        }
        if (type == "SET_CANARY_SHADOW_MODE")
        {
            _shadowEnabled = p["enabled"]?.GetValue<bool>() ?? true;
            _shadowBudgetMs = p["budget_ms"] is JsonValue bv
                ? (bv.TryGetValue(out uint u32) ? u32 : (bv.TryGetValue(out ulong u64) ? (uint)u64 : (bv.TryGetValue(out int i32) ? (uint)i32 : 120u)))
                : 120u;
            return Ok("CANARY_SHADOW_MODE_UPDATED", new JsonObject { ["enabled"] = _shadowEnabled, ["shadow_canary_enabled"] = _shadowEnabled, ["budget_ms"] = _shadowBudgetMs, ["has_canary"] = _hasCanary });
        }
        if (type == "PROMOTE_CANARY_MODEL")
        {
            if (!(p["operator_confirmed"]?.GetValue<bool>() ?? false) || !_hasCanary) return Err("PREFLIGHT_FAILED", "no_canary_or_unconfirmed");
            _prevVer = _activeVer; _prevSha = _activeSha; _activeVer = _canaryVer; _activeSha = _canarySha;
            _hasPrev = true; _hasCanary = false; _regRev++;
            return Ok("MODEL_PROMOTED", RegistryJson());
        }
        if (type == "ROLLBACK_MODEL")
        {
            if (!(p["operator_confirmed"]?.GetValue<bool>() ?? false) || !_hasPrev) return Err("PREFLIGHT_FAILED", "no_previous_or_unconfirmed");
            _activeVer = _prevVer; _activeSha = _prevSha; _hasPrev = false; _regRev++;
            return Ok("MODEL_ROLLED_BACK", RegistryJson());
        }
        return _inner.SendRequest(type, cid, payload, timeoutMs);
    }

    private JsonObject PinJson(string wpf) => new()
    {
        ["robot_model_id"] = "robot_package_e2_valid", ["tcp_id"] = "welding_torch", ["tcp_revision"] = _tcpRev,
        ["workpiece_frame_id"] = wpf, ["workpiece_frame_revision"] = 1UL, ["sensor_calibration_id"] = "handeye_01",
        ["sensor_calib_revision"] = 1UL, ["workspace_zones_revision"] = 1UL, ["payload_id"] = "torch_pl",
        ["payload_revision"] = 1UL, ["payload_verified"] = true, ["active_perception_model_sha256"] = _activeSha
    };

    private JsonObject TemplateJson(string tid, (string SfJson, string Status, ulong Rev, string Sha, string Wpf, SkillPoseEnvelopeDto Env) r) => new()
    {
        ["schema"] = "skill-template/1.0", ["template_id"] = tid, ["status"] = r.Status, ["saved_revision"] = r.Rev,
        ["approved_ts_ms"] = r.Status == "APPROVED_FROZEN" ? 1700000000000L : 0L,
        ["template_sha256"] = r.Sha, ["skill_flow_canonical_sha256"] = Sha256(r.SfJson), ["workpiece_frame_id"] = r.Wpf,
        ["approved_perception_model_hashes"] = new JsonArray(_activeSha),
        ["allowed_pose_envelope"] = new JsonObject
        {
            ["dx_max_mm"] = r.Env.DxMaxMm, ["dy_max_mm"] = r.Env.DyMaxMm, ["dz_max_mm"] = r.Env.DzMaxMm,
            ["droll_max_deg"] = r.Env.DrollMaxDeg, ["dpitch_max_deg"] = r.Env.DpitchMaxDeg, ["dyaw_max_deg"] = r.Env.DyawMaxDeg
        }
    };

    private JsonObject RegistryJson()
    {
        var o = new JsonObject
        {
            ["revision"] = _regRev,
            ["active"] = new JsonObject { ["model_id"] = "ransac_fillet_v1", ["model_version"] = _activeVer, ["manifest_sha256"] = _activeSha },
            ["has_canary"] = _hasCanary, ["has_previous"] = _hasPrev
        };
        if (_hasCanary) o["canary"] = new JsonObject { ["model_id"] = "ransac_fillet_v1", ["model_version"] = _canaryVer, ["manifest_sha256"] = _canarySha };
        if (_hasPrev) o["previous"] = new JsonObject { ["model_id"] = "ransac_fillet_v1", ["model_version"] = _prevVer, ["manifest_sha256"] = _prevSha };
        return o;
    }

    private static string Sha256(string s) => Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes(s))).ToLowerInvariant();
}
