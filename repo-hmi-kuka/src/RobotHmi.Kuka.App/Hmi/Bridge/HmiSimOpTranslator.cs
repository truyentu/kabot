using System.Globalization;
using System.IO;
using System.Net.Sockets;
using System.Text.Json;
using System.Text.Json.Nodes;
using RobotController.UI.Hmi.Foundation;
using RobotHmi.Abstractions;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotController.UI.Hmi.Bridge;

/// <summary>
/// Translates SmartHMI HMI_SIM sub-operations (SYNC + Group A in B24-U2A; Groups B1-B4 &amp; C in B24-U2B)
/// onto RobotHmi.Protocol.ZmtpIpcV11Client with fail-closed safety guards.
/// </summary>
public sealed partial class HmiSimOpTranslator
{
    private readonly GenericDaemonIpcAdapter _adapter;
    private readonly KukaFramesAndCalibBridge _framesBridge;
    private readonly KukaWorkspaceAndStationBridge _wsStationBridge;
    internal ulong StopFence = 0, JogFence = 0, LoadedRevision = 1;
    internal long OverrideRevision = 1;
    internal string HoldToken = "", RunToken = "", StartHoldToken = "", LoadedToken = "", LoadedProgramId = "", LoadedSha256 = "";
    internal string ActiveBaseId = "world";
    internal RigidTransform3d ActiveBaseTransform = RigidTransform3d.Identity;
    internal bool ActiveBaseTransformResolved = true;

    public HmiSimOpTranslator(GenericDaemonIpcAdapter adapter)
    {
        _adapter = adapter;
        _framesBridge = new KukaFramesAndCalibBridge(adapter, this);
        _wsStationBridge = new KukaWorkspaceAndStationBridge(adapter, this);
    }

    internal void ClearHoldToken() => HoldToken = "";
    internal void ClearMotionTokens() { HoldToken = ""; RunToken = ""; StartHoldToken = ""; }

    internal void ResetSessionState()
    {
        StopFence = 0; JogFence = 0; LoadedRevision = 1; OverrideRevision = 1;
        HoldToken = ""; RunToken = ""; StartHoldToken = ""; LoadedToken = ""; LoadedProgramId = ""; LoadedSha256 = "";
        ActiveBaseId = "world";
        ActiveBaseTransform = RigidTransform3d.Identity; ActiveBaseTransformResolved = true;
        _framesBridge.ResetSessionState();
        _wsStationBridge.ResetSessionState();
    }

    public (JsonObject? Payload, bool PolledFresh) ExecuteIo(object payload)
    {
        JsonElement el;
        try { el = JsonSerializer.SerializeToElement(payload); }
        catch { return (Error("MALFORMED_PAYLOAD"), false); }
        if (el.ValueKind != JsonValueKind.Object || !el.TryGetProperty("op", out var opEl) || opEl.ValueKind != JsonValueKind.String)
            return (Error("MISSING_OP"), false);
        string op = opEl.GetString()!.Trim().ToUpperInvariant();
        if (string.IsNullOrEmpty(op)) return (Error("MISSING_OP"), false);
        if (IsForbiddenSafetyOp(op)) return (Error("FORBIDDEN_SAFETY_OVERRIDE"), false);
        try
        {
            if (op == "SYNC") { var s = HandleSyncIo(); return (s, s is not null); }
            if (TryHandleGroupA(op, el) is { } a) return (a, false);
            JsonObject? ext = null;
            TryHandleExtendedGroupsLocked(op, el, ref ext);
            if (op == "CAL_READ" && ext?["success"]?.GetValue<bool>() == true) _framesBridge.OnCalibrationReadback(ext["data"] as JsonObject);
            if (op == "ZONE_READ" && ext?["success"]?.GetValue<bool>() == true) _wsStationBridge.InvalidateZonesCache();
            return (ext ?? Error($"UNSUPPORTED_HMI_SIM_OP:{op}"), false);
        }
        catch (Exception ex) when (ex is IOException or SocketException or TimeoutException or EndOfStreamException or ObjectDisposedException) { throw; }
        catch (Exception ex) { return (Error(ex.Message), false); }
    }

    private static bool IsForbiddenSafetyOp(string op) =>
        op.Contains("BYPASS", StringComparison.Ordinal) ||
        op.Contains("OVERRIDE_SAFETY", StringComparison.Ordinal) ||
        op.Contains("FORCE_ESTOP", StringComparison.Ordinal) ||
        op.Contains("CLEAR_SHIELD", StringComparison.Ordinal) ||
        op == "WELD_INJECT_RUNTIME_FAULT";

    private JsonObject? HandleSyncIo()
    {
        var snap = _adapter.PollAndEvaluateIo();
        if (snap.Freshness != ConnectionFreshnessState.ConnectedFresh || snap.Status is null || snap.JointPositions is not { } jp) return null;
        var rawQ = jp.Q11 ?? jp.QRad;
        if (rawQ is null || !KukaBackendAndAxisProjection.TryConvertSiJointsToDisplay(rawQ, jp.ActiveJoints, jp.JointKindMask11, out var jointsDisplay))
            return null;
        if (jp.TcpXyzMm is not { Length: 3 } || jp.TcpRpyRad is not { Length: 3 } ||
            !jp.TcpXyzMm.All(double.IsFinite) || !jp.TcpRpyRad.All(double.IsFinite) ||
            !double.IsFinite(snap.Status.SpeedOverride))
            return null;
        double[] tcpInWorld = [jp.TcpXyzMm[0], jp.TcpXyzMm[1], jp.TcpXyzMm[2], HmiUnits.RadToDeg(jp.TcpRpyRad[0]), HmiUnits.RadToDeg(jp.TcpRpyRad[1]), HmiUnits.RadToDeg(jp.TcpRpyRad[2])];
        bool baseValid = TryComputeTcpInActiveBase(jp.TcpXyzMm, jp.TcpRpyRad, tcpInWorld, out var tcpInBase);
        var burst = snap.BurstStatus;
        string role = (burst?.UserRole ?? HmiUserRoleWire.Operator) switch
        { HmiUserRoleWire.Expert => "Expert", HmiUserRoleWire.SafetyAdmin => "SafetyAdmin", _ => "Operator" };
        string execState = MapExecutionState(snap.Status.RunnerState, burst?.OrchestratorState);
        bool loadedUsable = !string.IsNullOrEmpty(LoadedToken) && !string.IsNullOrEmpty(LoadedProgramId) && !string.IsNullOrEmpty(LoadedSha256);
        var meta = _adapter.NextMetadata(snap.TimestampMs);
        int ovPct = Math.Clamp((int)Math.Round(snap.Status.SpeedOverride * 100.0), 1, 100);
        var (driverName, backendKind, backendId) = _adapter.GetSyncBackendSnapshot();
        if (string.IsNullOrEmpty(backendKind)) return null;
        var sync = new JsonObject
        {
            ["success"] = true, ["hmi_api"] = 1, ["driver_name"] = driverName, ["backend_kind"] = backendKind,
            ["hmi_meta"] = MetaToJson(meta), ["role"] = role, ["sim_mode"] = KukaBackendAndAxisProjection.ToKukaModeString(snap.OperatingMode),
            ["execution_state"] = execState, ["run_mode"] = "#" + (burst?.StepMode ?? "GO"), ["run_token"] = RunToken, ["hold_token"] = HoldToken, ["jog_error"] = "",
            ["phase"] = MapPointerPhase(burst?.BstepArrowState, execState),
            ["active_base_transform_valid"] = baseValid,
            ["overrides"] = new JsonObject { ["program"] = ovPct, ["jog"] = ovPct, ["manual"] = ovPct, ["revision"] = OverrideRevision },
            ["model_id"] = _adapter.ActiveModelId, ["sample_frame"] = "TCP_IN_BASE", ["loaded_usable"] = loadedUsable,
            ["loaded"] = loadedUsable ? new JsonObject
            {
                ["loaded_token"] = LoadedToken, ["program_id"] = LoadedProgramId, ["source_sha256"] = LoadedSha256,
                ["saved_revision"] = (long)Math.Max(1UL, LoadedRevision), ["context_revision"] = (ulong)Math.Max(1L, meta.ContextRevision)
            } : null,
            ["jog_moving"] = _adapter.IsJogOrBstepActive, ["worker_active"] = execState is "RUNNING" or "STEPPING",
            ["pose_valid"] = snap.Status.Configured, ["virtual_enable"] = _adapter.VirtualEnable,
            ["start_held"] = !string.IsNullOrEmpty(StartHoldToken),
            ["stop_fence"] = StopFence, ["jog_fence"] = JogFence, ["current_line"] = (ulong)(burst?.ActiveSpan.LineNo ?? 0U),
            ["joints"] = ToJsonArray(jointsDisplay), ["joint_kind_mask11"] = (int)jp.JointKindMask11, ["active_joints"] = jointsDisplay.Length,
            ["tcp_in_base"] = ToJsonArray(tcpInBase), ["tcp_in_world"] = ToJsonArray(tcpInWorld),
            ["bstep_arrow_state"] = burst?.BstepArrowState ?? "HIDDEN"
        };
        if (backendId is not null)
        {
            sync["driver_family"] = backendId.DriverFamily;
            sync["execution_model"] = backendId.ExecutionModel;
            sync["hardware_validated"] = backendId.HardwareValidated;
        }
        _framesBridge.PopulateSyncPayloadIo(sync, jp, tcpInWorld);
        _wsStationBridge.PopulateSyncPayloadIo(sync, jp);
        return sync;
    }

    private JsonObject? TryHandleGroupA(string op, JsonElement el)
    {
        var cli = _adapter.Client;
        if (op is "SET_MODE" or "CONTEXT")
        {
            bool hasMode = el.TryGetProperty("sim_mode", out _) || el.TryGetProperty("mode", out _);
            bool hasRole = el.TryGetProperty("role", out _);
            if (!hasMode && !hasRole) return Error("MISSING_MODE_OR_ROLE");
            CellOperatingMode mode = default;
            if (hasMode && ((!TryStr(el, "sim_mode", out var modeStr) && !TryStr(el, "mode", out modeStr)) ||
                !KukaBackendAndAxisProjection.TryParseKukaMode(modeStr, out mode)))
                return Error("INVALID_OPERATING_MODE");
            HmiUserRoleWire wireRole = default;
            string pass = "";
            if (hasRole)
            {
                if (!TryStr(el, "role", out var roleStr)) return Error("INVALID_ROLE");
                wireRole = roleStr.Trim().ToUpperInvariant() switch
                {
                    "OPERATOR" => HmiUserRoleWire.Operator,
                    "EXPERT" => HmiUserRoleWire.Expert,
                    "SAFETYADMIN" or "ADMIN" => HmiUserRoleWire.SafetyAdmin,
                    _ => (HmiUserRoleWire)(-1)
                };
                if (!Enum.IsDefined(wireRole)) return Error("INVALID_ROLE");
                if (el.TryGetProperty("passcode", out _) && !TryStr(el, "passcode", out pass))
                    return Error("INVALID_PASSCODE");
                if (wireRole != HmiUserRoleWire.Operator && string.IsNullOrEmpty(pass))
                    return Error("PASSCODE_REQUIRED");
            }
            if (hasMode)
            {
                if (!cli.SetOperatingMode(mode)) return Error("MODE_CHANGE_REJECTED");
                _adapter.BumpContextRevision();
                _adapter.PollAndEvaluateIo();
            }
            if (hasRole)
            {
                if (cli.SwitchUserRole(wireRole, pass) is null) return Error("ROLE_SWITCH_REJECTED");
                _adapter.BumpContextRevision();
            }
            return Ok();
        }
        if (op is "OVERRIDE" or "SET_OVERRIDE")
        {
            double frac;
            if (el.TryGetProperty("override_fraction", out _))
            {
                if (!TryDouble(el, "override_fraction", out frac) || frac is < 0.0 or > 1.0)
                    return Error("OVERRIDE_OUT_OF_RANGE");
            }
            else if (el.TryGetProperty("override_pct", out _) || el.TryGetProperty("value", out _))
            {
                // Explicit percent unit [0..100] (F059: 1% is ALWAYS 0.01, never 100%).
                double pct = TryDouble(el, "override_pct", out var p1) ? p1 : (TryDouble(el, "value", out var p2) ? p2 : double.NaN);
                if (!double.IsFinite(pct) || pct is < 0.0 or > 100.0) return Error("OVERRIDE_OUT_OF_RANGE");
                frac = pct / 100.0;
            }
            else return Error("INVALID_OVERRIDE");

            var env = cli.SendRaw("SET_SPEED_OVERRIDE", new JsonObject { ["override_pct"] = frac });
            if (!env.IsOk) return Error(env.ErrorCode);
            OverrideRevision++;
            return Ok(new JsonObject { ["override_pct"] = frac, ["override_percent"] = frac * 100.0, ["revision"] = OverrideRevision });
        }
        if (op == "MODEL")
        {
            if (!TryStr(el, "model_id", out var mid) || !IsSafeId(mid))
                return Error("INVALID_MODEL_ID");
            var env = cli.SendRaw("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = mid });
            if (!env.IsOk) return Error(env.ErrorCode);
            _adapter.ActiveModelId = mid;
            ActiveBaseId = "world"; ActiveBaseTransform = RigidTransform3d.Identity; ActiveBaseTransformResolved = true;
            _framesBridge.InvalidateCacheForModelChange();
            _wsStationBridge.InvalidateCacheForModelChange();
            if (!_adapter.RefreshControllerCapabilitiesIo() && !_adapter.IsConnected)
                return null;
            _adapter.BumpContextRevision();
            return Ok(new JsonObject { ["model_id"] = mid });
        }
        if (op == "ENABLE")
        {
            if (!TryBool(el, "enabled", out var en)) return Error("INVALID_ENABLE_FLAG");
            if (en) _adapter.PollAndEvaluateIo();
            if (en && (!_adapter.ControlAuthority.CanDispatchMutators))
                return Error(ControlAuthorityConstants.ErrorControlAuthorityDenied);
            if (en && (_adapter.LastSafetyBanner.MotionLocked || _adapter.LastSnapshot.OperatingMode != CellOperatingMode.ManualT1 || !_adapter.WindowHasFocus))
                return Error("ENABLE_PRECONDITION_FAILED");
            _adapter.VirtualEnable = en;
            _adapter.SetDeadmanHeld(en);
            return Ok(new JsonObject { ["virtual_enable"] = _adapter.VirtualEnable });
        }
        if (op == "JOG_BEGIN")
        {
            if (_adapter.Client.IsConnected) _adapter.PollAndEvaluateIo();
            if (!_adapter.IsConnected || _adapter.LastSafetyBanner.MotionLocked) return Error("SAFETY_MOTION_LOCKED");
            if (!_adapter.ControlAuthority.CanDispatchMutators) return Error(ControlAuthorityConstants.ErrorControlAuthorityDenied);
            if (_adapter.LastSnapshot.OperatingMode != CellOperatingMode.ManualT1) return Error("MODE_FORBIDDEN_REQUIRES_T1");
            if (!_adapter.WindowHasFocus || !_adapter.VirtualEnable) return Error("ENABLE_OR_FOCUS_REQUIRED");
            int activeJoints = _adapter.LastSnapshot.JointPositions?.ActiveJoints ?? 0;
            if (!TryInt(el, "axis", out var axis) || !TryInt(el, "direction", out var dir) ||
                !TryDouble(el, "speed", out var speed) ||
                axis < 0 || axis >= activeJoints || dir is not (-1 or 1) || speed is <= 0.0 or > 5.0)
                return Error("INVALID_JOG_PARAMS");
            bool prismatic = (((_adapter.LastSnapshot.JointPositions?.JointKindMask11 ?? 0) >> axis) & 1) != 0;
            // Daemon JOG_JOINT carries meters for prismatic axes and radians for revolute axes in field "delta_rad".
            double deltaSi = prismatic ? HmiUnits.MmToMeters(dir * speed) : HmiUnits.DegToRad(dir * speed);
            var env = cli.SendRaw("JOG_JOINT", new JsonObject { ["joint_idx"] = axis, ["delta_rad"] = deltaSi, ["speed_scale"] = 0.2 }, _adapter.PollTimeoutMs);
            if (!env.IsOk) return Error(env.ErrorCode);
            HoldToken = "hold-" + (++JogFence).ToString(CultureInfo.InvariantCulture); _adapter.SetJogOrBstepActive(true);
            return Ok(new JsonObject { ["hold_token"] = HoldToken, ["jog_fence"] = JogFence });
        }
        if (op == "JOG_CARTESIAN") return HandleJogCartesianIo(el, cli);
        if (op == "JOG_RTCP_COORDINATED") return HandleJogRtcpCoordinatedIo(el, cli);
        if (op == "JOG_RENEW")
        {
            if (!_adapter.ControlAuthority.CanDispatchMutators) return Error(ControlAuthorityConstants.ErrorControlAuthorityDenied);
            if (!_adapter.IsConnected || _adapter.LastSafetyBanner.MotionLocked || !_adapter.IsJogOrBstepActive || !_adapter.WindowHasFocus || !_adapter.VirtualEnable)
                return Error("JOG_RENEW_BLOCKED");
            if (el.TryGetProperty("hold_token", out _) && (!TryStr(el, "hold_token", out var ht) || ht != HoldToken))
                return Error("HOLD_TOKEN_MISMATCH");
            var env = cli.SendRaw("JOG_KEEPALIVE");
            return env.IsOk ? Ok(new JsonObject { ["hold_token"] = HoldToken }) : Error(env.ErrorCode);
        }
        if (op == "JOG_STOP")
        {
            bool sent = cli.SendJogStop();
            if (sent) { _adapter.SetJogOrBstepActive(false); HoldToken = ""; }
            return sent ? Ok() : Error("JOG_STOP_FAILED");
        }
        if (_framesBridge.TryHandleOpIo(op, el) is { } framesRes) return framesRes;
        if (_wsStationBridge.TryHandleOpIo(op, el) is { } wsRes) return wsRes;
        return null;
    }

    partial void TryHandleExtendedGroupsLocked(string op, JsonElement el, ref JsonObject? result);

    internal static bool IsIdentityBaseId(string? id) =>
        string.IsNullOrWhiteSpace(id) ||
        string.Equals(id, "world", StringComparison.OrdinalIgnoreCase) ||
        string.Equals(id, "base", StringComparison.OrdinalIgnoreCase);

    internal bool TryResolveDaemonBaseTransformIo(string baseId, out RigidTransform3d transform)
    {
        transform = RigidTransform3d.Identity;
        if (IsIdentityBaseId(baseId)) return true;
        var env = _adapter.Client.SendRaw("GET_CALIBRATION_STATE", null, _adapter.PollTimeoutMs);
        if (!env.IsOk || env.Payload["frames"] is not JsonArray frames) return false;
        foreach (var node in frames)
        {
            if (node is not JsonObject obj) continue;
            if (!TryJsonString(obj["frame_id"], out var fid) || !string.Equals(fid, baseId, StringComparison.Ordinal)) continue;
            if (obj["parent_id"] is { } pNode)
            {
                if (!TryJsonString(pNode, out var parentId)) return false;
                if (!string.IsNullOrEmpty(parentId) && !IsIdentityBaseId(parentId)) return false;
            }
            if (obj["transform_parent_to_frame"] is JsonArray arr && TryParseRowMajor16(arr, out transform))
                return true;
            return false;
        }
        return false;
    }

    internal static bool TryJsonString(JsonNode? node, out string value)
    {
        value = "";
        if (node is not JsonValue v) return false;
        if (v.TryGetValue(out string? s) && s is not null) { value = s; return true; }
        if (v.TryGetValue(out JsonElement je) && je.ValueKind == JsonValueKind.String) { value = je.GetString() ?? ""; return true; }
        return false;
    }

    public static bool TryParseRowMajor16(JsonArray arr, out RigidTransform3d transform)
    {
        transform = RigidTransform3d.Identity;
        if (arr.Count != 16) return false;
        var m = new double[16];
        for (int i = 0; i < 16; i++)
        {
            if (!TryJsonNumber(arr[i], out double d)) return false;
            m[i] = d;
        }
        if (Math.Abs(m[12]) > 1e-6 || Math.Abs(m[13]) > 1e-6 || Math.Abs(m[14]) > 1e-6 || Math.Abs(m[15] - 1.0) > 1e-6)
            return false;
        var r = new Mat3d(m[0], m[1], m[2], m[4], m[5], m[6], m[8], m[9], m[10]);
        var p = new Vec3d(m[3], m[7], m[11]);
        if (!r.IsOrthonormal(1e-4) || !p.IsFinite || p.Length > 1e6) return false;
        transform = new RigidTransform3d(r, p);
        return true;
    }

    internal static bool TryJsonNumber(JsonNode? node, out double val)
    {
        val = 0.0;
        if (node is not JsonValue v) return false;
        if (v.TryGetValue(out val)) return double.IsFinite(val);
        if (v.TryGetValue(out long l)) { val = l; return true; }
        if (v.TryGetValue(out ulong ul)) { val = ul; return true; }
        if (v.TryGetValue(out int i)) { val = i; return true; }
        if (v.TryGetValue(out float f)) { val = f; return double.IsFinite(val); }
        if (v.TryGetValue(out decimal dm)) { val = (double)dm; return double.IsFinite(val); }
        if (v.TryGetValue(out JsonElement je) && je.ValueKind == JsonValueKind.Number && je.TryGetDouble(out val))
            return double.IsFinite(val);
        return false;
    }

    private bool TryComputeTcpInActiveBase(double[] tcpXyzMm, double[] tcpRpyRad, double[] tcpInWorld, out double[] tcpInBase)
    {
        tcpInBase = tcpInWorld;
        if (IsIdentityBaseId(ActiveBaseId)) return true;
        if (!ActiveBaseTransformResolved) return false;
        var tWorldTcp = RigidTransform3d.FromXyzRpy(new Vec3d(tcpXyzMm[0], tcpXyzMm[1], tcpXyzMm[2]), new Vec3d(tcpRpyRad[0], tcpRpyRad[1], tcpRpyRad[2]));
        var tBaseTcp = ActiveBaseTransform.Inverse().Multiply(tWorldTcp);
        var rpy = tBaseTcp.R.ToRpy();
        if (!tBaseTcp.IsFinite || !rpy.IsFinite) return false;
        tcpInBase = [tBaseTcp.P.X, tBaseTcp.P.Y, tBaseTcp.P.Z, HmiUnits.RadToDeg(rpy.X), HmiUnits.RadToDeg(rpy.Y), HmiUnits.RadToDeg(rpy.Z)];
        return true;
    }

    private JsonObject? CheckManualJogPreconditionsIo()
    {
        if (_adapter.Client.IsConnected) _adapter.PollAndEvaluateIo();
        if (!_adapter.IsConnected || _adapter.LastSafetyBanner.MotionLocked) return Error("SAFETY_MOTION_LOCKED");
        if (!_adapter.ControlAuthority.CanDispatchMutators) return Error(ControlAuthorityConstants.ErrorControlAuthorityDenied);
        if (_adapter.LastSnapshot.OperatingMode != CellOperatingMode.ManualT1) return Error("MODE_FORBIDDEN_REQUIRES_T1");
        if (!_adapter.WindowHasFocus || !_adapter.VirtualEnable) return Error("ENABLE_OR_FOCUS_REQUIRED");
        return null;
    }

    private JsonObject HandleJogCartesianIo(JsonElement el, ZmtpIpcV11Client cli)
    {
        if (CheckManualJogPreconditionsIo() is { } preErr) return preErr;
        if (_adapter.LastSnapshot.JointPositions is not { } jp || jp.TcpRpyRad is not { Length: 3 } || !jp.TcpRpyRad.All(double.IsFinite))
            return Error("INVALID_TCP_ORIENTATION");

        string frame = "WORLD";
        foreach (var fk in new[] { "frame", "coord", "coord_frame" })
        {
            if (!el.TryGetProperty(fk, out _)) continue;
            if (!TryStr(el, fk, out var rawFrame)) return Error("INVALID_CARTESIAN_FRAME");
            frame = rawFrame.Trim().ToUpperInvariant();
            break;
        }
        if (frame is not ("WORLD" or "BASE" or "TOOL")) return Error("INVALID_CARTESIAN_FRAME");

        foreach (var oriKey in new[] { "da_deg", "db_deg", "dc_deg", "rx_deg", "ry_deg", "rz_deg" })
        {
            if (!el.TryGetProperty(oriKey, out _)) continue;
            if (!TryDouble(el, oriKey, out var oriVal) || Math.Abs(oriVal) > 0.0)
                return Error("CARTESIAN_ORIENTATION_JOG_UNSUPPORTED");
        }

        Vec3d vLocal;
        bool hasAxis = el.TryGetProperty("axis", out _);
        bool hasVec = el.TryGetProperty("dx_mm", out _) || el.TryGetProperty("dy_mm", out _) || el.TryGetProperty("dz_mm", out _);
        if (hasAxis && hasVec) return Error("INVALID_JOG_PARAMS");
        if (hasAxis)
        {
            if (!TryInt(el, "axis", out var axis)) return Error("INVALID_CARTESIAN_AXIS");
            if (axis is 3 or 4 or 5) return Error("CARTESIAN_ORIENTATION_JOG_UNSUPPORTED");
            if (axis is < 0 or > 2 || !TryInt(el, "direction", out var dir) || dir is not (-1 or 1))
                return Error("INVALID_JOG_PARAMS");
            bool hasStep = el.TryGetProperty("step_mm", out _);
            bool hasDist = el.TryGetProperty("distance_mm", out _);
            if (hasStep && hasDist) return Error("INVALID_JOG_PARAMS");
            double stepMm = 25.0;
            if (hasStep && !TryDouble(el, "step_mm", out stepMm)) return Error("INVALID_JOG_PARAMS");
            if (hasDist && !TryDouble(el, "distance_mm", out stepMm)) return Error("INVALID_JOG_PARAMS");
            if (!double.IsFinite(stepMm) || stepMm is <= 0.0 or > 200.0) return Error("INVALID_JOG_PARAMS");
            vLocal = axis switch { 0 => new Vec3d(dir * stepMm, 0.0, 0.0), 1 => new Vec3d(0.0, dir * stepMm, 0.0), _ => new Vec3d(0.0, 0.0, dir * stepMm) };
        }
        else if (hasVec)
        {
            double dx = 0.0, dy = 0.0, dz = 0.0;
            if ((el.TryGetProperty("dx_mm", out _) && !TryDouble(el, "dx_mm", out dx)) ||
                (el.TryGetProperty("dy_mm", out _) && !TryDouble(el, "dy_mm", out dy)) ||
                (el.TryGetProperty("dz_mm", out _) && !TryDouble(el, "dz_mm", out dz)))
                return Error("INVALID_JOG_PARAMS");
            vLocal = new Vec3d(dx, dy, dz);
            if (!vLocal.IsFinite || vLocal.Length is <= 1e-6 or > 200.0) return Error("INVALID_JOG_PARAMS");
        }
        else return Error("INVALID_JOG_PARAMS");

        double speedScale = 0.20;
        if (el.TryGetProperty("speed_scale", out _) && (!TryDouble(el, "speed_scale", out speedScale) || speedScale is <= 0.0 or > 0.25))
            return Error("INVALID_JOG_PARAMS");

        Mat3d rWorldFrame;
        if (frame == "WORLD") rWorldFrame = Mat3d.Identity;
        else if (frame == "BASE")
        {
            if (IsIdentityBaseId(ActiveBaseId)) rWorldFrame = Mat3d.Identity;
            else
            {
                if (!TryResolveDaemonBaseTransformIo(ActiveBaseId, out var tWorldBase))
                {
                    ActiveBaseTransformResolved = false;
                    return Error("ACTIVE_BASE_TRANSFORM_UNAVAILABLE");
                }
                ActiveBaseTransform = tWorldBase; ActiveBaseTransformResolved = true;
                rWorldFrame = tWorldBase.R;
            }
        }
        else
        {
            rWorldFrame = Mat3d.FromRpy(new Vec3d(jp.TcpRpyRad[0], jp.TcpRpyRad[1], jp.TcpRpyRad[2]));
            if (!rWorldFrame.IsOrthonormal(1e-4)) return Error("INVALID_TCP_ORIENTATION");
        }

        Vec3d vWorld = rWorldFrame.Multiply(vLocal);
        if (!vWorld.IsFinite || vWorld.Length is <= 1e-6 or > 200.001) return Error("INVALID_JOG_PARAMS");

        var env = cli.SendRaw("JOG_CARTESIAN", new JsonObject { ["dx_mm"] = vWorld.X, ["dy_mm"] = vWorld.Y, ["dz_mm"] = vWorld.Z, ["speed_scale"] = speedScale }, _adapter.PollTimeoutMs);
        if (!env.IsOk) return Error(string.IsNullOrEmpty(env.ErrorCode) ? "JOG_CARTESIAN_REJECTED" : env.ErrorCode);
        HoldToken = "hold-" + (++JogFence).ToString(CultureInfo.InvariantCulture);
        _adapter.SetJogOrBstepActive(true);
        return Ok(new JsonObject
        {
            ["hold_token"] = HoldToken, ["jog_fence"] = JogFence, ["frame"] = frame,
            ["dx_mm"] = vWorld.X, ["dy_mm"] = vWorld.Y, ["dz_mm"] = vWorld.Z, ["speed_scale"] = speedScale
        });
    }

    private JsonObject HandleJogRtcpCoordinatedIo(JsonElement el, ZmtpIpcV11Client cli)
    {
        if (CheckManualJogPreconditionsIo() is { } preErr) return preErr;
        string mode = "LOCKED_TCP_POSITIONER";
        if (el.TryGetProperty("mode", out _))
        {
            if (!TryStr(el, "mode", out var mRaw)) return Error("INVALID_RTCP_JOG_MODE");
            mode = mRaw.Trim().ToUpperInvariant();
        }
        if (mode is not ("LOCKED_TCP_POSITIONER" or "WORKPIECE_TWIST")) return Error("INVALID_RTCP_JOG_MODE");

        if (!TryParseOptionalAngleRad(el, "delta_e1_rad", "delta_e1_deg", out double de1) ||
            !TryParseOptionalAngleRad(el, "delta_e2_rad", "delta_e2_deg", out double de2) ||
            Math.Abs(de1) > Math.PI || Math.Abs(de2) > Math.PI)
            return Error("INVALID_RTCP_JOG_ARGS");

        double durationS = 0.35, speedScale = 0.20;
        if (el.TryGetProperty("duration_s", out _) && (!TryDouble(el, "duration_s", out durationS) || durationS is < 0.05 or > 2.0))
            return Error("INVALID_RTCP_JOG_ARGS");
        if (el.TryGetProperty("speed_scale", out _) && (!TryDouble(el, "speed_scale", out speedScale) || speedScale is <= 0.0 or > 0.25))
            return Error("INVALID_RTCP_JOG_ARGS");

        var pl = new JsonObject
        {
            ["mode"] = mode, ["delta_e1_rad"] = de1, ["delta_e2_rad"] = de2,
            ["duration_s"] = durationS, ["speed_scale"] = speedScale
        };
        bool hasTwist = el.TryGetProperty("twist_wp_mm_rad_s", out var twEl);
        if (mode == "LOCKED_TCP_POSITIONER")
        {
            if (hasTwist || (Math.Abs(de1) <= 1e-6 && Math.Abs(de2) <= 1e-6))
                return Error("INVALID_RTCP_JOG_ARGS");
        }
        else
        {
            if (!hasTwist || !TryDoubleArray(twEl, 6, out var tw) ||
                Math.Sqrt(tw[0] * tw[0] + tw[1] * tw[1] + tw[2] * tw[2]) > 250.0 ||
                Math.Sqrt(tw[3] * tw[3] + tw[4] * tw[4] + tw[5] * tw[5]) > 3.15 ||
                tw.All(v => Math.Abs(v) <= 1e-9))
                return Error("INVALID_RTCP_JOG_ARGS");
            pl["twist_wp_mm_rad_s"] = ToJsonArray(tw);
        }

        if (el.TryGetProperty("seam_normal_wp", out var snEl))
        {
            if (!TryDoubleArray(snEl, 3, out var sn) || Math.Abs(new Vec3d(sn[0], sn[1], sn[2]).Length - 1.0) > 1e-2)
                return Error("INVALID_RTCP_JOG_ARGS");
            pl["seam_normal_wp"] = ToJsonArray(sn);
        }

        var env = cli.SendRaw("JOG_RTCP_COORDINATED", pl, _adapter.PollTimeoutMs);
        if (!env.IsOk) return Error(string.IsNullOrEmpty(env.ErrorCode) ? "JOG_RTCP_COORDINATED_REJECTED" : env.ErrorCode);
        HoldToken = "hold-" + (++JogFence).ToString(CultureInfo.InvariantCulture);
        _adapter.SetJogOrBstepActive(true);
        var resp = new JsonObject { ["mode"] = mode, ["hold_token"] = HoldToken, ["jog_fence"] = JogFence };
        foreach (var f in new[] { "total_steps", "max_base_tcp_speed_mm_s", "max_wp_tcp_speed_mm_s", "max_locked_tcp_pos_err_mm" })
            if (env.Payload[f] is { } node) resp[f] = node.DeepClone();
        return Ok(resp);
    }

    internal static bool TryParseOptionalAngleRad(JsonElement el, string radKey, string degKey, out double rad)
    {
        rad = 0.0;
        bool hasR = el.TryGetProperty(radKey, out _), hasD = el.TryGetProperty(degKey, out _);
        if (hasR && hasD) return false;
        if (hasR) return TryDouble(el, radKey, out rad);
        if (hasD) { if (!TryDouble(el, degKey, out double deg)) return false; rad = HmiUnits.DegToRad(deg); return double.IsFinite(rad); }
        return true;
    }

    internal static bool TryDoubleArray(JsonElement arr, int expectedLen, out double[] values)
    {
        values = [];
        if (arr.ValueKind != JsonValueKind.Array || arr.GetArrayLength() != expectedLen) return false;
        var res = new double[expectedLen];
        int i = 0;
        foreach (var item in arr.EnumerateArray())
        {
            if (item.ValueKind != JsonValueKind.Number || !item.TryGetDouble(out double d) || !double.IsFinite(d)) return false;
            res[i++] = d;
        }
        values = res;
        return true;
    }

    internal JsonObject Ok(JsonObject? extra = null)
    { var obj = extra ?? new JsonObject(); obj["success"] = true; obj["hmi_meta"] = MetaToJson(_adapter.NextMetadata(_adapter.LastSnapshot.TimestampMs)); return obj; }
    internal JsonObject Error(string code) => new() { ["success"] = false, ["error"] = code, ["hmi_meta"] = MetaToJson(_adapter.NextMetadata(_adapter.LastSnapshot.TimestampMs)) };

    private static JsonObject MetaToJson(RobotController.Common.Messages.HmiMetadata m) => new()
    {
        ["schema"] = m.Schema, ["source_session"] = m.SourceSession, ["source_seq"] = m.SourceSequence,
        ["context_revision"] = m.ContextRevision, ["capability_revision"] = m.CapabilityRevision,
        ["quality"] = m.Quality, ["sample_monotonic_ms"] = m.SampleMonotonicMs, ["protocol_major"] = m.ProtocolMajor, ["protocol_minor"] = m.ProtocolMinor
    };

    private static string MapExecutionState(string runnerState, string? orchState) => (orchState, runnerState) switch
    { ("RUNNING_BURST", _) => "RUNNING", ("PAUSED", _) => "PAUSED", ("FAULTED", _) or (_, "FAULT_LATCHED") => "ERROR", (_, "EXECUTING") => "RUNNING", _ => "IDLE" };

    private static string MapPointerPhase(string? bstepArrow, string execState) => bstepArrow switch
    {
        "ACTIVE_RETRACING" => "BWD_APPROACHING", "READY_AT_LINE" => "BWD_REACHED",
        "AUX_APPROACHING" => "BWD_AUX_APPROACHING", "AUX_REACHED" => "BWD_AUX_REACHED",
        _ => execState == "RUNNING" ? "APPROACHING" : "IDLE"
    };

    internal static JsonArray ToJsonArray(IEnumerable<double> vals) { var a = new JsonArray(); foreach (var v in vals) a.Add(v); return a; }
    internal static bool TryStr(JsonElement e, string k, out string v) { v = ""; if (e.TryGetProperty(k, out var p) && p.ValueKind == JsonValueKind.String) { v = p.GetString() ?? ""; return true; } return false; }
    internal static bool TryBool(JsonElement e, string k, out bool v) { v = false; if (e.TryGetProperty(k, out var p) && p.ValueKind is JsonValueKind.True or JsonValueKind.False) { v = p.GetBoolean(); return true; } return false; }
    internal static bool TryInt(JsonElement e, string k, out int v) { v = 0; return e.TryGetProperty(k, out var p) && p.TryGetInt32(out v); }
    internal static bool TryU64(JsonElement e, string k, out ulong v) { v = 0; return e.TryGetProperty(k, out var p) && p.TryGetUInt64(out v); }
    internal static bool TryDouble(JsonElement e, string k, out double v) { v = 0; return e.TryGetProperty(k, out var p) && p.TryGetDouble(out v) && double.IsFinite(v); }
}
