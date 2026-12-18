using System.Diagnostics;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using RobotHmi.Protocol;

namespace RobotHmi.MockServer;

public sealed partial class DeterministicMockCellState
{
    private static readonly HashSet<string> s_studioSafeReadOnly = new(StringComparer.Ordinal)
    {
        "PING", "HELLO", "GET_CONTROLLER_CAPABILITIES", "GET_CONTROL_AUTHORITY_STATE", "GET_STATUS",
        "GET_JOINT_POSITIONS", "GET_ROBOT_CATALOG", "GET_ACTIVE_ROBOT", "GET_TOOL_LIST", "GET_STAGED_WELD_JOB"
    };
    private static readonly HashSet<string> s_hmiSafeReadOnly = new(StringComparer.Ordinal)
    {
        "GET_IO_STATE", "GET_WELD_STATE", "GET_EXTERNAL_AXES", "GET_CALIBRATION_STATE", "GET_HAND_EYE_STATE", "GET_SCAN_STATE",
        "GET_SEAM_TRACKING_STATE", "GET_WORKCELL_6D_STATE", "GET_MULTISEAM_CAD_ZONE_STATE", "GET_WAVE7_CELL_SPLINE_STATE",
        "GET_WAVE8_CELL_OPS_STATE", "GET_WORKSPACE_ZONES", "GET_DATAPLANE_STATE", "GET_RT_QUALIFICATION_SNAPSHOT",
        "GET_BACKWARD_TRACE_STATE", "GET_CALLER_STACK", "GET_INTERRUPT_TABLE", "GET_DIGITAL_IO_BANK", "GET_SKILL_TEMPLATE_STATE",
        "GET_VLA_STREAM_STATE", "GET_MODEL_REGISTRY", "QUERY_LOGBOOK", "PROGRAM_CATALOG_LIST", "PROGRAM_SOURCE_GET",
        "WELD_RECIPE_CATALOG_LIST", "WELD_RECIPE_CATALOG_GET", "WELD_WEAVE_CATALOG_LIST", "WELD_WEAVE_CATALOG_GET"
    };
    private static readonly byte[] s_mockAdminPasscodeUtf8 = Encoding.UTF8.GetBytes("kuka_admin");

    private ControlAuthorityPolicyMode _authPolicyMode = ControlAuthorityPolicyMode.CompatLeaseActivated;
    private uint _authDefaultTtlMs = ControlAuthorityConstants.DefaultLeaseTtlMs, _leaseTtlMs;
    private Func<long>? _authClockMs;
    private bool _leaseActive;
    private string _leaseToken = "", _leaseClientId = "", _lastAuthReason = "none";
    private ControlAuthorityClientKind _leaseClientKind = ControlAuthorityClientKind.UnspecifiedLegacy;
    private long _leaseExpiresMs;
    private ulong _leaseEpoch, _expiryCount, _takeoverCount;

    public void SetAuthorityClockForTest(Func<long>? nowMs) { lock (_sync) _authClockMs = nowMs; }
    public bool CheckMastershipExpiry(out IpcEnvelopeDto? pubEvent)
    {
        lock (_sync)
        {
            pubEvent = null; var evts = new List<IpcEnvelopeDto>(1);
            if (!CheckMastershipExpiryLocked(Faults.FreezeTelemetry ? _tsMs : (++_tsMs), evts)) return false;
            pubEvent = evts.Count > 0 ? evts[0] : null; return true;
        }
    }

    private void InitControlAuthority(MockServerOptions o)
    {
        _authPolicyMode = o.RequireMastership ? ControlAuthorityPolicyMode.StrictMastershipRequired : ControlAuthorityPolicyMode.CompatLeaseActivated;
        _authDefaultTtlMs = ControlAuthorityCodec.IsValidLeaseTtlMs(o.DefaultMastershipTtlMs) ? o.DefaultMastershipTtlMs : ControlAuthorityConstants.DefaultLeaseTtlMs;
    }
    private long AuthNowMs() => _authClockMs is not null ? _authClockMs() : (long)(((Int128)Math.Max(0L, Stopwatch.GetTimestamp()) * 1000) / Stopwatch.Frequency);
    private static long SaturatingAddMs(long baseMs, uint ttlMs) => baseMs > long.MaxValue - ttlMs ? long.MaxValue : baseMs + ttlMs;
    private void ClearLeaseFieldsLocked() { _leaseActive = false; _leaseToken = ""; _leaseClientId = ""; _leaseClientKind = ControlAuthorityClientKind.UnspecifiedLegacy; _leaseTtlMs = 0u; _leaseExpiresMs = 0L; }

    private void CutMotionAndResetRoleLocked()
    {
        _driveRun = _bstepLeaseActive = _arcCmd = _arcOn = _postflow = _pausedInSeam = _weldIntAck = _overlapReady = _burstOwnsWeld = false;
        _powerLockedOff = true;
        if (_runnerState != "FAULT_LATCHED") _runnerState = "IDLE";
        if (_jobState is "RUNNING" or "PAUSING" or "PAUSED" or "STOPPING") _jobState = "STOPPED";
        if (_orchState != "FAULTED") _orchState = "IDLE";
        _role = HmiUserRoleWire.Operator;
    }

    private IpcEnvelopeDto BuildAuthorityPubEventLocked(string prefix, long ts)
    { var pl = BuildStatusPayload(); pl["ok"] = true; return new(IpcCodec.SchemaV10, "STATUS", $"{prefix}{++_pubSeq}", ts, pl); }

    private bool CheckMastershipExpiryLocked(long ts, List<IpcEnvelopeDto> evts)
    {
        if (!_leaseActive || AuthNowMs() < _leaseExpiresMs) return false;
        CutMotionAndResetRoleLocked(); ClearLeaseFieldsLocked(); _leaseEpoch++; _expiryCount++; _lastAuthReason = "expired";
        evts.Add(BuildAuthorityPubEventLocked("evt-auth-exp-", ts)); return true;
    }

    private string? CheckCellIdleForStudioStagingLocked()
        => (IsMotionBlocked() || _orchState == "FAULTED") ? "FAULT_LATCHED"
         : (_runnerState != "IDLE" || _jobState is "RUNNING" or "PAUSING" or "PAUSED" or "STOPPING" ||
            _orchState is "RUNNING_BURST" or "WAITING_IO" or "PAUSED" or "ISR_BRAKING" or "ISR_ACTIVE" ||
            _bstepLeaseActive || _pausedInSeam || _postflow || _arcCmd || _arcOn) ? "BUSY" : null;

    private static bool TryStrictUlong(JsonNode? n, out ulong v)
    {
        v = 0; if (n is not JsonValue jv) return false;
        return jv.TryGetValue(out JsonElement je) ? (je.ValueKind == JsonValueKind.Number && je.TryGetUInt64(out v))
            : (jv.TryGetValue(out v) || (jv.TryGetValue(out uint uv) && (v = uv) == uv) || (jv.TryGetValue(out long lv) && lv >= 0 && (v = (ulong)lv) == (ulong)lv) || (jv.TryGetValue(out int iv) && iv >= 0 && (v = (ulong)iv) == (ulong)iv));
    }
    private static bool TryOptPayloadStr(JsonObject p, string k, out string v)
    { v = ""; if (!p.ContainsKey(k) || p[k] is null) return true; return p[k] is JsonValue jv && jv.TryGetValue<string>(out var s) && (v = s) is not null; }
    private static bool TryParseOptionalTtlMs(JsonObject p, uint defTtl, out uint ttlMs)
    { ttlMs = defTtl; return !p.ContainsKey("lease_ttl_ms") || (TryStrictUlong(p["lease_ttl_ms"], out ulong v) && v <= uint.MaxValue && ControlAuthorityCodec.IsValidLeaseTtlMs((uint)v) && (ttlMs = (uint)v) > 0u); }

    private static bool ConstantTimeEqualsToken(string a, string b)
    {
        if (a.Length != 32 || b.Length != 32) return false;
        Span<byte> ba = stackalloc byte[32], bb = stackalloc byte[32];
        Encoding.ASCII.GetBytes(a, ba); Encoding.ASCII.GetBytes(b, bb);
        bool eq = CryptographicOperations.FixedTimeEquals(ba, bb);
        CryptographicOperations.ZeroMemory(ba); CryptographicOperations.ZeroMemory(bb);
        return eq;
    }

    private static bool ResolveRequestIdentity(IpcEnvelopeDto req, out string cid, out ControlAuthorityClientKind kind, out string tok, out string detail)
    {
        cid = tok = detail = ""; kind = ControlAuthorityClientKind.UnspecifiedLegacy;
        if (!TryOptPayloadStr(req.Payload, "client_id", out var plId) || (plId.Length > 0 && !ControlAuthorityCodec.IsSafeClientId(plId))) { detail = "invalid_client_id"; return false; }
        if (!TryOptPayloadStr(req.Payload, "client_kind", out var plKind)) { detail = "invalid_client_kind"; return false; }
        if (!TryOptPayloadStr(req.Payload, "mastership_token", out var plTok) || (plTok.Length > 0 && !ControlAuthorityCodec.IsPrintableAsciiToken(plTok, 128))) { detail = "invalid_mastership_token"; return false; }
        if (req.ClientId.Length > 0 && plId.Length > 0 && req.ClientId != plId) { detail = "conflicting_client_id"; return false; }
        if (req.ClientKind.Length > 0 && plKind.Length > 0 && req.ClientKind != plKind) { detail = "conflicting_client_kind"; return false; }
        if (req.MastershipToken.Length > 0 && plTok.Length > 0 && req.MastershipToken != plTok) { detail = "conflicting_mastership_token"; return false; }
        cid = req.ClientId.Length > 0 ? req.ClientId : plId; tok = req.MastershipToken.Length > 0 ? req.MastershipToken : plTok;
        if (!ControlAuthorityCodec.TryParseClientKind(req.ClientKind.Length > 0 ? req.ClientKind : plKind, out kind, allowEmpty: true)) { detail = "unknown_client_kind"; return false; }
        if (req.CorrelationId.StartsWith("studio-", StringComparison.OrdinalIgnoreCase))
        {
            if (ControlAuthorityCodec.IsLeaseHolderClientKind(kind)) { detail = "studio_correlation_kind_mismatch"; return false; }
            if (kind == ControlAuthorityClientKind.UnspecifiedLegacy) kind = ControlAuthorityClientKind.StudioReadOnly;
        }
        return true;
    }

    private string? VerifyActiveMasterLocked(string tok, string cid, string noLeaseDetail)
        => !_leaseActive ? noLeaseDetail : !ConstantTimeEqualsToken(tok, _leaseToken) ? (tok.Length == 0 ? "mastership_required" : "invalid_mastership_token")
         : (cid.Length > 0 && cid != _leaseClientId) ? "mastership_client_id_mismatch" : null;

    private bool TryHandleControlAuthority(IpcEnvelopeDto req, long ts, List<IpcEnvelopeDto> evts,
        Func<string, JsonObject, IpcEnvelopeDto> Ok, Func<string, string, IpcEnvelopeDto> Err, out IpcEnvelopeDto reply)
    {
        reply = null!;
        if (req.IdentityMetadataInvalid) { reply = Err("INVALID_ENVELOPE", "invalid_client_identity_metadata"); return true; }
        if (!ResolveRequestIdentity(req, out string cid, out var kind, out string tok, out string idErr)) { reply = Err("CONTROL_AUTHORITY_DENIED", idErr); return true; }
        if (req.Type == "GET_CONTROL_AUTHORITY_STATE") { reply = Ok("CONTROL_AUTHORITY_STATE", BuildControlAuthorityStatePayload()); return true; }

        bool isStudio = kind == ControlAuthorityClientKind.StudioReadOnly, isDiag = kind == ControlAuthorityClientKind.DiagnosticReadOnly;
        if (req.Type == "ACQUIRE_CONTROL_MASTERSHIP")
        {
            if (isStudio || isDiag) { reply = Err("CONTROL_AUTHORITY_DENIED", "studio_cannot_acquire_mastership"); return true; }
            if (cid.Length == 0) { reply = Err("INVALID_PAYLOAD", "missing_client_id"); return true; }
            if (!TryParseOptionalTtlMs(req.Payload, _authDefaultTtlMs, out uint ttlMs)) { reply = Err("INVALID_PAYLOAD", "invalid_lease_ttl_ms"); return true; }
            bool force = false;
            if (req.Payload.ContainsKey("force") && (req.Payload["force"] is not JsonValue fv || !fv.TryGetValue(out force))) { reply = Err("INVALID_PAYLOAD", "invalid_force_flag"); return true; }
            if (force)
            {
                if (req.Payload["admin_passcode"] is not JsonValue pv || !pv.TryGetValue<string>(out var pw) || string.IsNullOrEmpty(pw) || Encoding.UTF8.GetByteCount(pw) > ControlAuthorityConstants.MaxPasscodeBytes || pw.Contains('\0'))
                { reply = Err("CONTROL_AUTHORITY_DENIED", "admin_passcode_required_for_force_takeover"); return true; }
                byte[] pwBytes = Encoding.UTF8.GetBytes(pw);
                bool pwOk = pwBytes.Length == s_mockAdminPasscodeUtf8.Length && CryptographicOperations.FixedTimeEquals(pwBytes, s_mockAdminPasscodeUtf8);
                Array.Clear(pwBytes);
                if (!pwOk) { reply = Err("CONTROL_AUTHORITY_DENIED", "invalid_admin_passcode"); return true; }
            }
            else if (_leaseActive) { reply = Err("CONTROL_AUTHORITY_DENIED", "mastership_already_held"); return true; }

            Span<byte> raw = stackalloc byte[16]; RandomNumberGenerator.Fill(raw);
            string newTok = Convert.ToHexString(raw).ToLowerInvariant(); raw.Clear();
            bool wasActive = _leaseActive; string prevCid = wasActive ? _leaseClientId : "";
            CutMotionAndResetRoleLocked();
            _leaseActive = true; _leaseToken = newTok; _leaseClientId = cid;
            _leaseClientKind = kind == ControlAuthorityClientKind.UnspecifiedLegacy ? ControlAuthorityClientKind.HmiPendant : kind;
            _leaseTtlMs = ttlMs; _leaseExpiresMs = SaturatingAddMs(AuthNowMs(), ttlMs);
            _leaseEpoch++; if (wasActive) _takeoverCount++; _lastAuthReason = wasActive ? "force_takeover" : "acquired";
            evts.Add(BuildAuthorityPubEventLocked(wasActive ? "evt-auth-takeover-" : "evt-auth-acq-", ts));
            reply = Ok("CONTROL_MASTERSHIP_ACQUIRED", new JsonObject { ["lease_token"] = newTok, ["lease_epoch"] = _leaseEpoch, ["client_id"] = _leaseClientId, ["client_kind"] = ControlAuthorityCodec.ToWireString(_leaseClientKind), ["lease_ttl_ms"] = _leaseTtlMs, ["remaining_ttl_ms"] = (ulong)_leaseTtlMs, ["force_takeover"] = wasActive, ["previous_client_id"] = prevCid });
            return true;
        }
        if (req.Type == "RENEW_CONTROL_MASTERSHIP")
        {
            if (isStudio || isDiag) { reply = Err("CONTROL_AUTHORITY_DENIED", "studio_cannot_renew_mastership"); return true; }
            if (VerifyActiveMasterLocked(tok, cid, "no_active_mastership_lease") is { } err) { reply = Err("CONTROL_AUTHORITY_DENIED", err); return true; }
            if (!TryParseOptionalTtlMs(req.Payload, _leaseTtlMs, out uint ttlMs)) { reply = Err("INVALID_PAYLOAD", "invalid_lease_ttl_ms"); return true; }
            _leaseTtlMs = ttlMs; _leaseExpiresMs = SaturatingAddMs(AuthNowMs(), ttlMs); _lastAuthReason = "renewed";
            reply = Ok("CONTROL_MASTERSHIP_RENEWED", new JsonObject { ["lease_epoch"] = _leaseEpoch, ["client_id"] = _leaseClientId, ["client_kind"] = ControlAuthorityCodec.ToWireString(_leaseClientKind), ["lease_ttl_ms"] = _leaseTtlMs, ["remaining_ttl_ms"] = (ulong)_leaseTtlMs });
            return true;
        }
        if (req.Type == "RELEASE_CONTROL_MASTERSHIP")
        {
            if (isStudio || isDiag) { reply = Err("CONTROL_AUTHORITY_DENIED", "studio_cannot_release_mastership"); return true; }
            if (VerifyActiveMasterLocked(tok, cid, "no_active_mastership_lease") is { } err) { reply = Err("CONTROL_AUTHORITY_DENIED", err); return true; }
            string prevCid = _leaseClientId; CutMotionAndResetRoleLocked(); ClearLeaseFieldsLocked(); _leaseEpoch++; _lastAuthReason = "released";
            evts.Add(BuildAuthorityPubEventLocked("evt-auth-rel-", ts));
            reply = Ok("CONTROL_MASTERSHIP_RELEASED", new JsonObject { ["released"] = true, ["lease_epoch"] = _leaseEpoch, ["previous_client_id"] = prevCid, ["motion_cut"] = true, ["role_reset_to"] = "OPERATOR" });
            return true;
        }

        bool strict = _authPolicyMode == ControlAuthorityPolicyMode.StrictMastershipRequired, isStudioSafe = s_studioSafeReadOnly.Contains(req.Type);
        if (isDiag) { if (isStudioSafe) return false; reply = Err("CONTROL_AUTHORITY_DENIED", "diagnostic_readonly_denied"); return true; }
        if (isStudio)
        {
            if (isStudioSafe) return false;
            if (req.Type is "IMPORT_WELD_JOB" or "SET_WELD_RECIPE")
            { if (CheckCellIdleForStudioStagingLocked() is { } stErr) { reply = Err(stErr, "studio_staging_requires_cell_idle"); return true; } return false; }
            if (req.Type == "SELECT_ROBOT_MODEL")
            {
                if (_leaseActive || strict) { reply = Err("CONTROL_AUTHORITY_DENIED", "studio_select_model_blocked_under_mastership"); return true; }
                if (CheckCellIdleForStudioStagingLocked() is { } stErr) { reply = Err(stErr, "studio_staging_requires_cell_idle"); return true; }
                return false;
            }
            reply = Err("CONTROL_AUTHORITY_DENIED", "studio_command_not_allowed"); return true;
        }
        if (isStudioSafe || s_hmiSafeReadOnly.Contains(req.Type) || (!_leaseActive && !strict)) return false;
        if (VerifyActiveMasterLocked(tok, cid, "mastership_required") is { } mutErr) { reply = Err("CONTROL_AUTHORITY_DENIED", mutErr); return true; }
        return false;
    }

    private IpcEnvelopeDto HandleJogKeepaliveLocked(JsonObject p, Func<string, JsonObject, IpcEnvelopeDto> Ok, Func<string, string, IpcEnvelopeDto> Err)
    {
        bool held = true;
        if (p.ContainsKey("deadman_held") && (p["deadman_held"] is not JsonValue jv || !jv.TryGetValue(out held))) return Err("INVALID_PAYLOAD", "invalid_deadman_held");
        if (_opMode is not ("MANUAL_T1" or "MANUAL_T2")) return Err("MODE_FORBIDDEN", "not_manual_mode");
        if (_runnerState == "FAULT_LATCHED") return Err("FAULT_LATCHED", "FAULT_LATCHED");
        if (!held) { _runnerState = "IDLE"; _driveRun = false; }
        return Ok("JOG_KEEPALIVE_ACK", new JsonObject { ["deadman_held"] = held });
    }

    private JsonObject BuildControlAuthorityCapabilitiesJson(out ulong remainingTtlMs)
    {
        long nowMs = AuthNowMs(); bool strict = _authPolicyMode == ControlAuthorityPolicyMode.StrictMastershipRequired, live = _leaseActive && nowMs < _leaseExpiresMs, enforced = strict || live;
        remainingTtlMs = live ? (ulong)(_leaseExpiresMs - nowMs) : 0UL;
        return new JsonObject
        {
            ["role_model"] = enforced ? ControllerCapabilityConstants.RoleModelLeaseScoped : ControllerCapabilityConstants.RoleModelDaemonGlobal,
            ["current_user_role"] = IpcCodec.ToWireString(_role), ["exclusive_mastership_enforced"] = enforced, ["studio_allowlist_server_enforced"] = true,
            ["hardware_safety_owned"] = true, ["operation_mode"] = _opMode, ["mastership_lease_supported"] = true, ["mastership_strict_mode"] = strict,
            ["mastership_active"] = live, ["mastership_client_id"] = live ? _leaseClientId : "",
            ["mastership_client_kind"] = live ? ControlAuthorityCodec.ToWireString(_leaseClientKind) : "",
            ["mastership_lease_ttl_ms"] = live ? _leaseTtlMs : 0u, ["mastership_epoch"] = _leaseEpoch
        };
    }

    private JsonObject BuildControlAuthorityStatePayload()
    {
        var j = BuildControlAuthorityCapabilitiesJson(out ulong rem);
        j["policy_mode"] = ControlAuthorityCodec.ToWireString(_authPolicyMode); j["mastership_remaining_ttl_ms"] = rem;
        j["expiry_count"] = _expiryCount; j["takeover_count"] = _takeoverCount; j["last_transition_reason"] = _lastAuthReason;
        return j;
    }
}
