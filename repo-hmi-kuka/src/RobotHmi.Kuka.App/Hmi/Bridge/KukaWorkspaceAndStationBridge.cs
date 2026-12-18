using System.Globalization;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using RobotHmi.Abstractions;
using RobotHmi.Protocol;

namespace RobotController.UI.Hmi.Bridge;

/// <summary>
/// Translates SmartHMI Workspace (E05A-WORKSPACE-R01) and Station/Positioner (UI06-STATION-R09)
/// HMI_SIM sub-operations onto live daemon IPC. Unsupported sub-ops fail closed with zero fake persistence.
/// Locking rule: _stateSync is a strict leaf lock (never invoke _owner.*, _adapter.*, or SendRaw inside).
/// </summary>
internal sealed class KukaWorkspaceAndStationBridge
{
    private const double RadToDeg = 180.0 / Math.PI, DegToRad = Math.PI / 180.0, T1MaxSpeedScale = 0.25;
    private const int MaxZones = 8;

    private static readonly string[] CalibPhases = ["POSITIONER_BASE", "WORKPIECE_FRAME", "VERIFICATION"];
    private static readonly HashSet<string> UnsupportedOps = new(StringComparer.Ordinal)
    {
        "WORKSPACE_SAVE_SIGNALS", "RETEACH_POLICY_SAVE",
        "STATION_SAVE", "STATION_APPLY", "STATION_ROOT_SAVE", "STATION_OFFSET_SAVE",
        "EXT_CAL_BEGIN", "EXT_CAL_CAPTURE", "EXT_CAL_RETAKE", "EXT_CAL_SOLVE",
        "EXT_CAL_SAVE", "EXT_CAL_CANCEL", "EXT_CAL_NUMERIC_SAVE", "EXT_CAL_PIN_SAVE", "EXT_CAL_SIM_SAMPLE"
    };

    private sealed record AxisCap(string Name, int Slot, string Type, string Unit);
    private sealed record CartZone(int Id, string Mode, bool CheckFlangeWrist, double[] OriginXyzMm, double[] OriginRpyRad, double[] MinXyzMm, double[] MaxXyzMm);
    private sealed record AxisZone(int Id, string Mode, int AxisMask, double[] MinRad, double[] MaxRad);
    private sealed record ExtAxisInfo(int Index, string Name, string Type, double QRad, double QdRadS, double QDeg, double QMm, double QMinRad, double QMaxRad);
    private sealed record ExtState(
        bool Configured, int ExtAxisCount, ExtAxisInfo[] Axes, string CalibPhase, string CalibState,
        bool CalibCorrupt, int PointsRecorded, int PointsRequired, bool BaseCalibrated, bool WorkpieceCalibrated,
        bool Verified, double MaxVerifyDeviationMm, ulong CalibRevision, string RtcpJobState, string RtcpJobId);

    private readonly GenericDaemonIpcAdapter _adapter;
    private readonly HmiSimOpTranslator _owner;
    private readonly object _stateSync = new();

    private long _stateEpoch;
    private bool _zonesLoaded, _zonesCorrupt, _extLoaded;
    private ulong _zonesDaemonRev;
    private string _zonesError = "", _extError = "";
    private CartZone[] _cartZones = [];
    private AxisZone[] _axisZones = [];
    private ExtState _extState = EmptyExt();
    private double[]? _cachedRootPoseXyzAbc;
    private readonly Dictionary<(bool IsAxis, int Id), string> _zoneNames = new();
    private readonly Dictionary<int, int[]> _axisSubmittedSlots = new();

    public KukaWorkspaceAndStationBridge(GenericDaemonIpcAdapter adapter, HmiSimOpTranslator owner) { _adapter = adapter; _owner = owner; }

    public void ResetSessionState()
    {
        lock (_stateSync)
        {
            _stateEpoch++;
            _zonesLoaded = false; _zonesCorrupt = false; _zonesDaemonRev = 0; _zonesError = "";
            _cartZones = []; _axisZones = [];
            _extLoaded = false; _extError = ""; _extState = EmptyExt(); _cachedRootPoseXyzAbc = null;
            _zoneNames.Clear(); _axisSubmittedSlots.Clear();
        }
    }

    public void InvalidateCacheForModelChange() => ResetSessionState();
    public void InvalidateZonesCache() { lock (_stateSync) { _zonesLoaded = false; } }

    public void PopulateSyncPayloadIo(JsonObject sync, JointPositionsDto jp)
    {
        bool needZones, needExt; long epoch;
        lock (_stateSync) { needZones = !_zonesLoaded; needExt = !_extLoaded; epoch = _stateEpoch; }
        if (needExt) RefreshExternalAxesIo(epoch, allowUnsupported: true, out _);
        if (needZones) RefreshZonesIo(epoch, allowUnsupported: true, out _);
        JsonObject wsJson, stJson;
        lock (_stateSync)
        {
            wsJson = BuildWorkspaceLocked(BuildAxisCapsLocked(), out _, out _);
            stJson = BuildStationLocked(jp);
        }
        sync["workspace"] = wsJson;
        sync["station"] = stJson;
    }

    public JsonObject? TryHandleOpIo(string op, JsonElement el)
    {
        if (UnsupportedOps.Contains(op)) return Refusal($"UNSUPPORTED_DAEMON_IPC:{op}");
        return op switch
        {
            "WORKSPACE_SAVE_GEOMETRY" => HandleWorkspaceSaveGeometryIo(el),
            "EXT_ROOT_4PIN" => HandleExtRoot4PinIo(el),
            "POSITIONER_CALIB_START" => HandlePositionerCalibStartIo(el),
            "POSITIONER_CALIB_RECORD" => HandlePositionerCalibRecordIo(el),
            "POSITIONER_CALIB_FINISH" => HandlePositionerCalibFinishIo(),
            "POSITIONER_ANGLE_SET" => HandlePositionerAngleSetIo(el),
            _ => null
        };
    }

    private JsonObject HandleWorkspaceSaveGeometryIo(JsonElement el)
    {
        if (CheckPreconditionsIo(requireMotionEnable: false) is { } preErr) return Refusal(preErr);
        bool needZones, needExt; long epoch;
        lock (_stateSync) { needZones = !_zonesLoaded; needExt = !_extLoaded; epoch = _stateEpoch; }
        if (needExt && !RefreshExternalAxesIo(epoch, allowUnsupported: false, out var extErr)) return Refusal(extErr);
        if (needZones && !RefreshZonesIo(epoch, allowUnsupported: false, out var zErr)) return Refusal(zErr);

        string curCatRev = "", curGeoRev = "", curWsErr = ""; bool curCorrupt = false, preEpochChanged; ulong preRev = 0; AxisCap[] caps = [];
        lock (_stateSync)
        {
            preEpochChanged = _stateEpoch != epoch;
            if (!preEpochChanged)
            {
                caps = BuildAxisCapsLocked();
                _ = BuildWorkspaceLocked(caps, out curCatRev, out curGeoRev);
                curCorrupt = _zonesCorrupt; curWsErr = _zonesError; preRev = _zonesDaemonRev;
            }
        }
        if (preEpochChanged) return Refusal("Workspace session/context/catalog/domain revision changed; explicit readback required");
        if (curCorrupt || !string.IsNullOrEmpty(curWsErr))
            return Refusal(string.IsNullOrEmpty(curWsErr) ? "CORRUPT_WORKSPACE_ZONE_REGISTRY" : curWsErr);

        if (!HmiSimOpTranslator.TryStr(el, "expected_revision", out var expRev) || !IsHex64(expRev)) return Refusal("INVALID_EXPECTED_REVISION");
        if (!HmiSimOpTranslator.TryStr(el, "catalog_revision", out var catRev) || !IsHex64(catRev)) return Refusal("INVALID_CATALOG_REVISION");
        if (!string.Equals(catRev, curCatRev, StringComparison.OrdinalIgnoreCase) ||
            !string.Equals(expRev, curGeoRev, StringComparison.OrdinalIgnoreCase))
            return Refusal("Workspace session/context/catalog/domain revision changed; explicit readback required");
        if (!el.TryGetProperty("geometry", out var geoEl) || geoEl.ValueKind != JsonValueKind.Object) return Refusal("INVALID_WORKSPACE_GEOMETRY");
        if (!TryBuildDaemonZonesPayload(geoEl, caps, out var daemonPayload, out var pendingNames, out var pendingSlots, out var parseErr))
            return Refusal(parseErr);

        var env = _adapter.Client.SendRaw("CONFIGURE_WORKSPACE_ZONES", daemonPayload, _adapter.PollTimeoutMs);
        if (!env.IsOk)
        {
            bool readOk = RefreshZonesIo(epoch, allowUnsupported: true, out _);
            bool uncertain;
            lock (_stateSync) { uncertain = _stateEpoch != epoch || _zonesDaemonRev != preRev || _zonesCorrupt; }
            string errCode = string.IsNullOrEmpty(env.ErrorCode) ? "CONFIGURE_WORKSPACE_ZONES_REJECTED" : env.ErrorCode;
            // Only definitive pre-commit rejections with verified unchanged revision may emit accepted=false; LOG_ERROR/IO_ERROR/ambiguous must report UNKNOWN.
            bool definitivePreCommit = !string.IsNullOrEmpty(env.ErrorCode) && IsDefinitivePreCommitReject(env.ErrorCode) && readOk && !uncertain;
            return definitivePreCommit ? Refusal(errCode) : _owner.Error(errCode);
        }
        // Daemon commit already succeeded: post-write readback failure, corrupt state, or epoch change reports UNKNOWN (no accepted=false).
        if (!RefreshZonesIo(epoch, allowUnsupported: false, out var readErr))
            return _owner.Error($"WORKSPACE_COMMITTED_READBACK_FAILED:{readErr}");

        string newGeoRev = ""; JsonObject freshWs = new(); bool epochChanged, readCorrupt;
        lock (_stateSync)
        {
            epochChanged = _stateEpoch != epoch;
            readCorrupt = _zonesCorrupt || !string.IsNullOrEmpty(_zonesError);
            if (!epochChanged && !readCorrupt)
            {
                _zoneNames.Clear(); foreach (var kv in pendingNames) _zoneNames[kv.Key] = kv.Value;
                _axisSubmittedSlots.Clear(); foreach (var kv in pendingSlots) _axisSubmittedSlots[kv.Key] = kv.Value;
                freshWs = BuildWorkspaceLocked(BuildAxisCapsLocked(), out _, out newGeoRev);
            }
        }
        if (epochChanged) return _owner.Error("WORKSPACE_COMMITTED_CONTEXT_CHANGED");
        if (readCorrupt) return _owner.Error("WORKSPACE_COMMITTED_READBACK_CORRUPT");
        return _owner.Ok(new JsonObject
        {
            ["accepted"] = true, ["adapter"] = "CONFIG_SIM", ["domain"] = "geometry",
            ["revision"] = newGeoRev, ["workspace"] = freshWs
        });
    }

    private static bool TryBuildDaemonZonesPayload(
        JsonElement geoEl, AxisCap[] caps, out JsonObject payload,
        out Dictionary<(bool IsAxis, int Id), string> names, out Dictionary<int, int[]> axisSlots, out string error)
    {
        payload = new(); names = new(); axisSlots = new(); error = "INVALID_WORKSPACE_GEOMETRY";
        if (!geoEl.TryGetProperty("cartesian", out var cartEl) || cartEl.ValueKind != JsonValueKind.Array ||
            !geoEl.TryGetProperty("axis_specific", out var axisEl) || axisEl.ValueKind != JsonValueKind.Array) return false;
        if (cartEl.GetArrayLength() > MaxZones || axisEl.GetArrayLength() > MaxZones) { error = "WORKSPACE_ZONE_LIMIT_EXCEEDED"; return false; }

        var czArr = new JsonArray(); var cartIds = new HashSet<int>();
        foreach (var item in cartEl.EnumerateArray())
        {
            if (item.ValueKind != JsonValueKind.Object) return false;
            if (!HmiSimOpTranslator.TryInt(item, "id", out int id) || id is < 1 or > MaxZones || !cartIds.Add(id)) { error = "INVALID_CARTESIAN_ZONE_ID"; return false; }
            if (!HmiSimOpTranslator.TryStr(item, "name", out var name) || string.IsNullOrWhiteSpace(name) || name.Length > 128) { error = "INVALID_WORKSPACE_ZONE_NAME"; return false; }
            if (!HmiSimOpTranslator.TryStr(item, "mode", out var modeStr)) { error = "INVALID_WORKSPACE_MODE"; return false; }
            if (!TryMapUiModeToDaemon(modeStr, out var dMode, out var mErr)) { error = mErr; return false; }
            if (!HmiSimOpTranslator.TryStr(item, "frame", out var frame) || frame != "WORLD") { error = "INVALID_WORKSPACE_FRAME"; return false; }
            if (!item.TryGetProperty("pose", out var poseEl) || !HmiSimOpTranslator.TryDoubleArray(poseEl, 6, out var pose)) { error = "INVALID_CARTESIAN_ZONE_POSE"; return false; }
            if (!TryParseBounds(item, out var minXyz, out var maxXyz)) { error = "INVALID_CARTESIAN_ZONE_BOUNDS"; return false; }
            bool cfw = true;
            if (item.TryGetProperty("check_flange_and_wrist", out _) && !HmiSimOpTranslator.TryBool(item, "check_flange_and_wrist", out cfw)) return false;
            if (item.TryGetProperty("units", out var uEl) && (uEl.ValueKind != JsonValueKind.Object ||
                !HmiSimOpTranslator.TryStr(uEl, "xyz", out var ux) || ux != "mm" || !HmiSimOpTranslator.TryStr(uEl, "abc", out var ua) || ua != "deg"))
            { error = "INVALID_WORKSPACE_UNITS"; return false; }
            // SmartHMI pose is [X,Y,Z,A,B,C] (mm, deg; A=rz, B=ry, C=rx) -> daemon origin_rpy_rad = [C,B,A] rad.
            czArr.Add(new JsonObject
            {
                ["id"] = id, ["mode"] = dMode, ["check_flange_and_wrist"] = cfw,
                ["origin_xyz_mm"] = HmiSimOpTranslator.ToJsonArray([pose[0], pose[1], pose[2]]),
                ["origin_rpy_rad"] = HmiSimOpTranslator.ToJsonArray([pose[5] * DegToRad, pose[4] * DegToRad, pose[3] * DegToRad]),
                ["min_xyz_mm"] = HmiSimOpTranslator.ToJsonArray(minXyz), ["max_xyz_mm"] = HmiSimOpTranslator.ToJsonArray(maxXyz)
            });
            names[(false, id)] = name;
        }

        var capBySlot = caps.ToDictionary(c => c.Slot);
        var azArr = new JsonArray(); var axisIds = new HashSet<int>();
        foreach (var item in axisEl.EnumerateArray())
        {
            if (item.ValueKind != JsonValueKind.Object) return false;
            if (!HmiSimOpTranslator.TryInt(item, "id", out int id) || id is < 1 or > MaxZones || !axisIds.Add(id)) { error = "INVALID_AXIS_ZONE_ID"; return false; }
            if (!HmiSimOpTranslator.TryStr(item, "name", out var name) || string.IsNullOrWhiteSpace(name) || name.Length > 128) { error = "INVALID_WORKSPACE_ZONE_NAME"; return false; }
            if (!HmiSimOpTranslator.TryStr(item, "mode", out var modeStr)) { error = "INVALID_WORKSPACE_MODE"; return false; }
            if (!TryMapUiModeToDaemon(modeStr, out var dMode, out var mErr)) { error = mErr; return false; }
            if (!item.TryGetProperty("axes", out var axesArrEl) || axesArrEl.ValueKind != JsonValueKind.Array || axesArrEl.GetArrayLength() == 0)
            { error = "INVALID_AXIS_ZONE_AXES"; return false; }

            int mask = 0; var minRad = new double[11]; var maxRad = new double[11];
            var seen = new HashSet<int>(); var ordered = new List<int>();
            foreach (var aEl in axesArrEl.EnumerateArray())
            {
                if (aEl.ValueKind != JsonValueKind.Object || !HmiSimOpTranslator.TryInt(aEl, "slot", out int slot) ||
                    !seen.Add(slot) || !capBySlot.TryGetValue(slot, out var cap) ||
                    !HmiSimOpTranslator.TryStr(aEl, "name", out var aName) || aName != cap.Name ||
                    !HmiSimOpTranslator.TryStr(aEl, "type", out var aType) || aType != cap.Type ||
                    !HmiSimOpTranslator.TryStr(aEl, "unit", out var aUnit) || aUnit != cap.Unit ||
                    !HmiSimOpTranslator.TryDouble(aEl, "min", out double aMin) || !HmiSimOpTranslator.TryDouble(aEl, "max", out double aMax) ||
                    !HmiSimOpTranslator.TryBool(aEl, "excluded", out bool excl))
                { error = "INVALID_AXIS_ZONE_AXES"; return false; }
                bool zeroSent = aMin == 0.0 && aMax == 0.0;
                if (excl != zeroSent || (!excl && aMin >= aMax)) { error = "INVALID_AXIS_ZONE_BOUNDS"; return false; }
                ordered.Add(slot);
                if (!excl)
                {
                    mask |= (1 << slot);
                    double factor = cap.Type == "linear" ? 0.001 : DegToRad;
                    minRad[slot] = aMin * factor; maxRad[slot] = aMax * factor;
                }
            }
            if (dMode != "DISABLED" && mask == 0) { error = "INVALID_AXIS_ZONE_EMPTY_MASK"; return false; }
            azArr.Add(new JsonObject
            {
                ["id"] = id, ["mode"] = dMode, ["axis_mask"] = mask,
                ["min_rad"] = HmiSimOpTranslator.ToJsonArray(minRad), ["max_rad"] = HmiSimOpTranslator.ToJsonArray(maxRad)
            });
            names[(true, id)] = name; axisSlots[id] = [.. ordered];
        }
        payload = new JsonObject { ["cartesian_zones"] = czArr, ["axis_zones"] = azArr };
        error = ""; return true;
    }

    private JsonObject HandleExtRoot4PinIo(JsonElement el)
    {
        if (CheckPreconditionsIo(requireMotionEnable: false) is { } preErr) return _owner.Error(preErr);
        bool hasJ8 = el.TryGetProperty("joint8_samples_rad", out var j8El);
        bool hasTcp = el.TryGetProperty("tcp_samples_base_mm", out var tcpEl), hasExt = el.TryGetProperty("ext_samples_rad", out var extEl);
        if (hasJ8 == (hasTcp || hasExt)) return _owner.Error("INVALID_EXT_ROOT_4PIN_SAMPLES");

        var pl = new JsonObject();
        if (hasJ8)
        {
            if (!TryParseSampleMatrix(j8El, 4, 32, 8, out var j8Arr)) return _owner.Error("INVALID_JOINT8_SAMPLES_RAD");
            pl["joint8_samples_rad"] = j8Arr;
        }
        else
        {
            if (!hasTcp || !hasExt || !TryParseSampleMatrix(tcpEl, 4, 32, 3, out var tArr) ||
                !TryParseSampleMatrix(extEl, tArr.Count, tArr.Count, 2, out var eArr))
                return _owner.Error("INVALID_EXT_ROOT_4PIN_SAMPLES");
            pl["tcp_samples_base_mm"] = tArr; pl["ext_samples_rad"] = eArr;
        }
        foreach (var (k, maxV) in new[] { ("max_rms_mm", 50.0), ("max_error_mm", 100.0), ("min_pairwise_distance_mm", 2000.0) })
        {
            if (!el.TryGetProperty(k, out _)) continue;
            if (!HmiSimOpTranslator.TryDouble(el, k, out double v) || v <= 0.0 || v > maxV) return _owner.Error("INVALID_EXT_ROOT_4PIN_POLICY");
            pl[k] = v;
        }
        return SendPositionerAndRefreshIo("CALIBRATE_EXTERNAL_ROOT_4PIN", pl, "EXT_ROOT_4PIN_REJECTED",
            ["base_xyz_mm", "base_rpy_rad", "pin_faceplate_mm", "T_base_posroot", "rms_error_mm", "max_error_mm", "condition_number", "sample_count", "calib_revision"],
            captureRootPose: true);
    }

    private JsonObject HandlePositionerCalibStartIo(JsonElement el)
    {
        if (CheckPreconditionsIo(requireMotionEnable: false) is { } preErr) return _owner.Error(preErr);
        if (!HmiSimOpTranslator.TryStr(el, "phase", out var rawPhase)) return _owner.Error("INVALID_POSITIONER_CALIB_PHASE");
        string phase = rawPhase.Trim().ToUpperInvariant();
        if (!CalibPhases.Contains(phase, StringComparer.Ordinal)) return _owner.Error("INVALID_POSITIONER_CALIB_PHASE");
        var pl = new JsonObject { ["phase"] = phase };
        if (el.TryGetProperty("verify_tolerance_mm", out _))
        {
            if (!HmiSimOpTranslator.TryDouble(el, "verify_tolerance_mm", out double tol) || tol is <= 0.0 or > 50.0) return _owner.Error("INVALID_POSITIONER_CALIB_ARGS");
            pl["verify_tolerance_mm"] = tol;
        }
        if (el.TryGetProperty("verify_points", out _))
        {
            if (!HmiSimOpTranslator.TryInt(el, "verify_points", out int vPts) || vPts is < 2 or > 32) return _owner.Error("INVALID_POSITIONER_CALIB_ARGS");
            pl["verify_points"] = vPts;
        }
        return SendPositionerAndRefreshIo("START_POSITIONER_CALIB", pl, "START_POSITIONER_CALIB_REJECTED", ["phase", "points_required", "verify_tolerance_mm"]);
    }

    private JsonObject HandlePositionerCalibRecordIo(JsonElement el)
    {
        if (CheckPreconditionsIo(requireMotionEnable: false) is { } preErr) return _owner.Error(preErr);
        var pl = new JsonObject();
        if (el.TryGetProperty("tcp_base_mm", out var tcpEl))
        {
            if (!HmiSimOpTranslator.TryDoubleArray(tcpEl, 3, out var tcp) || Math.Sqrt(tcp[0] * tcp[0] + tcp[1] * tcp[1] + tcp[2] * tcp[2]) > 1e5)
                return _owner.Error("INVALID_TCP_BASE_MM");
            pl["tcp_base_mm"] = HmiSimOpTranslator.ToJsonArray(tcp);
        }
        if (el.TryGetProperty("e1_rad", out _) || el.TryGetProperty("e1_deg", out _))
        {
            if (!HmiSimOpTranslator.TryParseOptionalAngleRad(el, "e1_rad", "e1_deg", out double e1)) return _owner.Error("INVALID_EXT_ANGLES");
            pl["e1_rad"] = e1;
        }
        if (el.TryGetProperty("e2_rad", out _) || el.TryGetProperty("e2_deg", out _))
        {
            if (!HmiSimOpTranslator.TryParseOptionalAngleRad(el, "e2_rad", "e2_deg", out double e2)) return _owner.Error("INVALID_EXT_ANGLES");
            pl["e2_rad"] = e2;
        }
        return SendPositionerAndRefreshIo("RECORD_POSITIONER_POINT", pl, "RECORD_POSITIONER_POINT_REJECTED", ["phase", "points_recorded", "points_required", "tcp_base_mm", "e1_rad", "e2_rad"]);
    }

    private JsonObject HandlePositionerCalibFinishIo() =>
        CheckPreconditionsIo(requireMotionEnable: false) is { } preErr ? _owner.Error(preErr)
        : SendPositionerAndRefreshIo("FINISH_POSITIONER_CALIB", null, "FINISH_POSITIONER_CALIB_REJECTED",
            ["phase", "base_calibrated", "workpiece_calibrated", "verified", "max_verify_deviation_mm", "avg_verify_deviation_mm", "calib_revision"]);

    private JsonObject HandlePositionerAngleSetIo(JsonElement el)
    {
        if (CheckPreconditionsIo(requireMotionEnable: true) is { } preErr) return _owner.Error(preErr);
        bool hasE1 = el.TryGetProperty("e1_rad", out _) || el.TryGetProperty("e1_deg", out _);
        bool hasE2 = el.TryGetProperty("e2_rad", out _) || el.TryGetProperty("e2_deg", out _);
        if (!hasE1 || !hasE2 || !HmiSimOpTranslator.TryParseOptionalAngleRad(el, "e1_rad", "e1_deg", out double e1) ||
            !HmiSimOpTranslator.TryParseOptionalAngleRad(el, "e2_rad", "e2_deg", out double e2))
            return _owner.Error("INVALID_POSITIONER_ANGLE_ARGS");
        double speedScale = 0.20;
        if (el.TryGetProperty("speed_scale", out _))
        {
            if (!HmiSimOpTranslator.TryDouble(el, "speed_scale", out speedScale) || speedScale <= 0.0) return _owner.Error("INVALID_POSITIONER_ANGLE_ARGS");
            if (speedScale > T1MaxSpeedScale) return _owner.Error("T1_SPEED_SCALE_EXCEEDED");
        }

        long epoch; lock (_stateSync) { epoch = _stateEpoch; }
        var env = _adapter.Client.SendRaw("SET_POSITIONER_ANGLE", new JsonObject { ["e1_rad"] = e1, ["e2_rad"] = e2, ["speed_scale"] = speedScale }, _adapter.PollTimeoutMs);
        if (!env.IsOk) { _ = RefreshExternalAxesIo(epoch, allowUnsupported: true, out _); return _owner.Error(string.IsNullOrEmpty(env.ErrorCode) ? "SET_POSITIONER_ANGLE_REJECTED" : env.ErrorCode); }
        bool refOk = RefreshExternalAxesIo(epoch, allowUnsupported: false, out var readErr);
        var jpSnap = _adapter.LastSnapshot.JointPositions;
        JsonObject station = new(); bool epochChanged;
        lock (_stateSync) { epochChanged = _stateEpoch != epoch; if (!epochChanged) station = BuildStationLocked(jpSnap); }
        if (epochChanged) return _owner.Error("POSITIONER_COMMITTED_CONTEXT_CHANGED");
        if (!refOk) return _owner.Error($"POSITIONER_COMMITTED_READBACK_FAILED:{readErr}");
        return _owner.Ok(new JsonObject
        {
            ["e1_rad"] = e1, ["e2_rad"] = e2, ["speed_scale"] = speedScale,
            ["moving"] = TryJsonBool(env.Payload["moving"], out bool mv) && mv, ["station"] = station
        });
    }

    private JsonObject SendPositionerAndRefreshIo(string daemonCmd, JsonObject? payload, string rejectCode, string[] copyKeys, bool captureRootPose = false)
    {
        long epoch; lock (_stateSync) { epoch = _stateEpoch; }
        var env = _adapter.Client.SendRaw(daemonCmd, payload, _adapter.PollTimeoutMs);
        if (!env.IsOk) { _ = RefreshExternalAxesIo(epoch, allowUnsupported: true, out _); return _owner.Error(string.IsNullOrEmpty(env.ErrorCode) ? rejectCode : env.ErrorCode); }
        double[]? rootPose = null;
        if (captureRootPose && TryExtractDoubleArray(env.Payload["base_xyz_mm"], 3, out var bx) && TryExtractDoubleArray(env.Payload["base_rpy_rad"], 3, out var br))
            rootPose = [Clean(bx[0]), Clean(bx[1]), Clean(bx[2]), Clean(br[2] * RadToDeg), Clean(br[1] * RadToDeg), Clean(br[0] * RadToDeg)];
        bool clearCachedRoot = daemonCmd == "FINISH_POSITIONER_CALIB" && HmiSimOpTranslator.TryJsonString(env.Payload["phase"], out var finPh) && finPh == "POSITIONER_BASE";
        if (!RefreshExternalAxesIo(epoch, allowUnsupported: false, out var readErr)) return _owner.Error(readErr);
        var jpSnap = _adapter.LastSnapshot.JointPositions;
        JsonObject station = new(); bool epochChanged;
        lock (_stateSync)
        {
            epochChanged = _stateEpoch != epoch;
            if (!epochChanged)
            {
                if (clearCachedRoot) _cachedRootPoseXyzAbc = null;
                else if (rootPose is not null) _cachedRootPoseXyzAbc = rootPose;
                station = BuildStationLocked(jpSnap);
            }
        }
        if (epochChanged) return _owner.Error("POSITIONER_COMMITTED_CONTEXT_CHANGED");
        var resp = new JsonObject { ["station"] = station };
        foreach (var k in copyKeys) if (env.Payload[k] is { } node) resp[k] = node.DeepClone();
        return _owner.Ok(resp);
    }

    private string? CheckPreconditionsIo(bool requireMotionEnable)
    {
        if (_adapter.Client.IsConnected) _adapter.PollAndEvaluateIo();
        if (!_adapter.IsConnected || _adapter.LastSafetyBanner.MotionLocked) return "SAFETY_MOTION_LOCKED";
        var snap = _adapter.LastSnapshot;
        if (snap.OperatingMode != CellOperatingMode.ManualT1) return "MODE_FORBIDDEN_REQUIRES_T1";
        if (requireMotionEnable && (!_adapter.WindowHasFocus || !_adapter.VirtualEnable || !_adapter.DeadmanHeld)) return "ENABLE_OR_FOCUS_REQUIRED";
        if (snap.Status is not { Configured: true, IsHomed: true }) return "HOMING_OR_CONFIG_REQUIRED";
        if (!string.Equals(snap.Status.RunnerState, "IDLE", StringComparison.Ordinal))
            return requireMotionEnable ? "MOTION_ACTIVE_FORBIDS_POSITIONER_MOVE" : "MOTION_ACTIVE_FORBIDS_CONFIG";
        bool jobActive = snap.Status.JobState is "RUNNING" or "PAUSING" or "PAUSED" or "STOPPING"
            || snap.BurstStatus?.OrchestratorState is "RUNNING_BURST" or "PAUSED" or "WAITING_IO" or "ISR_BRAKING" or "ISR_ACTIVE";
        if (jobActive || !GenericDaemonIpcAdapter.IsArcOff(in snap) || _adapter.IsJogOrBstepActive)
            return requireMotionEnable ? "ACTIVE_JOB_OR_ARC_FORBIDS_POSITIONER_MOVE" : "ACTIVE_JOB_OR_ARC_FORBIDS_CONFIG";
        return null;
    }

    private bool RefreshZonesIo(long epoch, bool allowUnsupported, out string errOut)
    {
        errOut = "";
        var env = _adapter.Client.SendRaw("GET_WORKSPACE_ZONES", null, _adapter.PollTimeoutMs);
        if (!env.IsOk)
        {
            if (allowUnsupported && string.Equals(env.ErrorCode, "UNSUPPORTED_COMMAND", StringComparison.OrdinalIgnoreCase))
            {
                lock (_stateSync) { if (_stateEpoch != epoch) return false; _zonesLoaded = true; _zonesCorrupt = false; _zonesDaemonRev = 0; _zonesError = ""; _cartZones = []; _axisZones = []; }
                return true;
            }
            errOut = string.IsNullOrEmpty(env.ErrorCode) ? "WORKSPACE_ZONES_UNAVAILABLE" : env.ErrorCode;
            lock (_stateSync) { if (_stateEpoch == epoch) { _zonesLoaded = false; _zonesError = $"WORKSPACE_ZONES_UNAVAILABLE:{errOut}"; } }
            return false;
        }
        if (!TryParseDaemonZones(env.Payload, out ulong rev, out bool corrupt, out var carts, out var axes, out var parseErr))
        {
            errOut = parseErr;
            lock (_stateSync) { if (_stateEpoch == epoch) { _zonesLoaded = true; _zonesCorrupt = true; _zonesError = parseErr; _cartZones = []; _axisZones = []; } }
            return false;
        }
        lock (_stateSync)
        {
            if (_stateEpoch != epoch) { errOut = "STATE_EPOCH_CHANGED"; return false; }
            _zonesLoaded = true; _zonesDaemonRev = rev; _zonesCorrupt = corrupt;
            _zonesError = corrupt ? "CORRUPT_WORKSPACE_ZONE_REGISTRY" : "";
            _cartZones = carts; _axisZones = axes;
        }
        return true;
    }

    private bool RefreshExternalAxesIo(long epoch, bool allowUnsupported, out string errOut)
    {
        errOut = "";
        var env = _adapter.Client.SendRaw("GET_EXTERNAL_AXES", null, _adapter.PollTimeoutMs);
        if (!env.IsOk)
        {
            if (allowUnsupported && string.Equals(env.ErrorCode, "UNSUPPORTED_COMMAND", StringComparison.OrdinalIgnoreCase))
            {
                lock (_stateSync) { if (_stateEpoch != epoch) return false; _extLoaded = true; _extError = ""; _extState = EmptyExt(); }
                return true;
            }
            errOut = string.IsNullOrEmpty(env.ErrorCode) ? "EXTERNAL_AXES_UNAVAILABLE" : env.ErrorCode;
            lock (_stateSync) { if (_stateEpoch == epoch) { _extLoaded = false; _extError = $"EXTERNAL_AXES_UNAVAILABLE:{errOut}"; } }
            return false;
        }
        if (!TryParseDaemonExternalAxes(env.Payload, out var parsed, out var parseErr))
        {
            errOut = parseErr;
            lock (_stateSync) { if (_stateEpoch == epoch) { _extLoaded = true; _extError = parseErr; _extState = EmptyExt(); } }
            return false;
        }
        lock (_stateSync)
        {
            if (_stateEpoch != epoch) { errOut = "STATE_EPOCH_CHANGED"; return false; }
            _extLoaded = true; _extState = parsed;
            _extError = parsed.CalibCorrupt ? "CORRUPT_POSITIONER_CALIB_REGISTRY" : "";
            if (!parsed.BaseCalibrated) _cachedRootPoseXyzAbc = null;
        }
        return true;
    }

    private AxisCap[] BuildAxisCapsLocked()
    {
        var list = new List<AxisCap>(8);
        for (int i = 0; i < 6; i++) list.Add(new($"A{i + 1}", i, "rotary", "deg"));
        var seen = new HashSet<int>();
        foreach (var ax in _extState.Axes)
        {
            if (ax.Index is not (6 or 7) || !seen.Add(ax.Index)) continue;
            bool lin = string.Equals(ax.Type, "prismatic", StringComparison.OrdinalIgnoreCase);
            list.Add(new($"E{ax.Index - 5}", ax.Index, lin ? "linear" : "rotary", lin ? "mm" : "deg"));
        }
        return [.. list.OrderBy(a => a.Slot)];
    }

    private JsonObject BuildWorkspaceLocked(AxisCap[] caps, out string catRev, out string geoRev)
    {
        bool hasExt = caps.Any(a => a.Slot >= 6);
        var capAxesJson = new JsonArray(); var capKeySb = new StringBuilder();
        foreach (var a in caps)
        {
            capAxesJson.Add(new JsonObject { ["name"] = a.Name, ["slot"] = a.Slot, ["type"] = a.Type, ["unit"] = a.Unit });
            capKeySb.Append(a.Slot).Append(':').Append(a.Name).Append(':').Append(a.Type).Append(';');
        }

        string wsErr = _zonesError; bool unknown = _zonesCorrupt || !string.IsNullOrEmpty(wsErr);
        var cartArr = new JsonArray(); var axisArr = new JsonArray();
        if (!unknown && (_cartZones.Length > MaxZones || _axisZones.Length > MaxZones))
        { unknown = true; wsErr = "DAEMON_WORKSPACE_ZONE_COUNT_EXCEEDS_HMI_LIMIT"; }

        if (!unknown)
        {
            var cIds = new HashSet<int>();
            foreach (var c in _cartZones.OrderBy(z => z.Id))
            {
                double x0 = Clean(c.MinXyzMm[0]), x1 = Clean(c.MaxXyzMm[0]), y0 = Clean(c.MinXyzMm[1]), y1 = Clean(c.MaxXyzMm[1]), z0 = Clean(c.MinXyzMm[2]), z1 = Clean(c.MaxXyzMm[2]);
                if (c.Id is < 1 or > MaxZones || !cIds.Add(c.Id) || x0 >= x1 || y0 >= y1 || z0 >= z1)
                { unknown = true; wsErr = "DAEMON_CARTESIAN_ZONE_OUT_OF_HMI_CONTRACT"; break; }
                string name = _zoneNames.TryGetValue((false, c.Id), out var zn) ? zn : $"Cartesian {c.Id}";
                cartArr.Add(new JsonObject
                {
                    ["id"] = c.Id, ["name"] = name, ["mode"] = MapDaemonModeToUi(c.Mode), ["frame"] = "WORLD",
                    ["pose"] = HmiSimOpTranslator.ToJsonArray([Clean(c.OriginXyzMm[0]), Clean(c.OriginXyzMm[1]), Clean(c.OriginXyzMm[2]), Clean(c.OriginRpyRad[2] * RadToDeg), Clean(c.OriginRpyRad[1] * RadToDeg), Clean(c.OriginRpyRad[0] * RadToDeg)]),
                    ["units"] = new JsonObject { ["xyz"] = "mm", ["abc"] = "deg" },
                    ["bounds"] = new JsonObject
                    {
                        ["x"] = new JsonObject { ["min"] = x0, ["max"] = x1 },
                        ["y"] = new JsonObject { ["min"] = y0, ["max"] = y1 },
                        ["z"] = new JsonObject { ["min"] = z0, ["max"] = z1 }
                    }
                });
            }
        }
        if (!unknown)
        {
            var capBySlot = caps.ToDictionary(c => c.Slot);
            int allowedMask = caps.Aggregate(0, (acc, c) => acc | (1 << c.Slot));
            var aIds = new HashSet<int>();
            foreach (var a in _axisZones.OrderBy(z => z.Id))
            {
                if (a.Id is < 1 or > MaxZones || !aIds.Add(a.Id) || (a.AxisMask & ~allowedMask) != 0)
                { unknown = true; wsErr = "DAEMON_AXIS_ZONE_OUT_OF_HMI_CONTRACT"; break; }
                var slots = _axisSubmittedSlots.TryGetValue(a.Id, out var sub) ? sub.Where(capBySlot.ContainsKey).ToList() : caps.Select(c => c.Slot).ToList();
                foreach (var c in caps) if (((a.AxisMask >> c.Slot) & 1) != 0 && !slots.Contains(c.Slot)) slots.Add(c.Slot);
                if (slots.Count == 0) slots.AddRange(caps.Select(c => c.Slot));
                var axJson = new JsonArray(); bool bad = false;
                foreach (int slot in slots)
                {
                    var cap = capBySlot[slot]; bool active = ((a.AxisMask >> slot) & 1) != 0;
                    double minV = 0.0, maxV = 0.0;
                    if (active)
                    {
                        double sc = cap.Type == "linear" ? 1000.0 : RadToDeg;
                        minV = Clean(a.MinRad[slot] * sc); maxV = Clean(a.MaxRad[slot] * sc);
                        if (minV >= maxV) { bad = true; break; }
                    }
                    axJson.Add(new JsonObject { ["name"] = cap.Name, ["slot"] = cap.Slot, ["type"] = cap.Type, ["unit"] = cap.Unit, ["min"] = minV, ["max"] = maxV, ["excluded"] = !active });
                }
                if (bad) { unknown = true; wsErr = "DAEMON_AXIS_ZONE_BOUNDS_INVALID"; break; }
                axisArr.Add(new JsonObject { ["id"] = a.Id, ["name"] = _zoneNames.TryGetValue((true, a.Id), out var zn) ? zn : $"Axis {a.Id}", ["mode"] = MapDaemonModeToUi(a.Mode), ["axes"] = axJson });
            }
        }

        if (unknown) { cartArr = new(); axisArr = new(); }
        var geoObj = new JsonObject { ["cartesian"] = cartArr, ["axis_specific"] = axisArr };
        var retObj = new JsonObject { ["enabled"] = false, ["xyz_radius_mm"] = 10.0, ["abc_limit_deg"] = 5.0, ["external_axes"] = new JsonArray() };
        catRev = Sha256Hex("ws-cat-v1:" + capKeySb);
        geoRev = Sha256Hex($"ws-geo-v1:{_zonesDaemonRev}:{geoObj.ToJsonString()}");
        return new JsonObject
        {
            ["schema"] = 1, ["adapter"] = "CONFIG_SIM", ["quality"] = unknown ? "UNKNOWN" : "VALID",
            ["error"] = unknown ? (string.IsNullOrEmpty(wsErr) ? "WORKSPACE_UNKNOWN" : wsErr) : "",
            ["catalog_revision"] = catRev, ["geometry_revision"] = geoRev,
            ["signals_revision"] = Sha256Hex("ws-sig-v1:empty"), ["reteach_revision"] = Sha256Hex("ws-ret-v1:" + retObj.ToJsonString()),
            ["capabilities"] = new JsonObject
            {
                ["max_records_each"] = MaxZones, ["units"] = new JsonObject { ["xyz"] = "mm", ["abc"] = "deg" },
                ["frames"] = new JsonArray("WORLD"), ["runtime_monitoring"] = false, ["safety_rated"] = false,
                ["reteach_external_supported"] = hasExt, ["axes"] = capAxesJson,
                ["modes"] = new JsonArray("OFF", "INSIDE", "OUTSIDE", "INSIDE_STOP", "OUTSIDE_STOP"), ["signals"] = new JsonArray()
            },
            ["geometry"] = geoObj, ["signals"] = new JsonObject { ["bindings"] = new JsonArray() }, ["reteach"] = retObj
        };
    }

    private JsonObject BuildStationLocked(JointPositionsDto? jp)
    {
        var unitsArr = new JsonArray(); var includedArr = new JsonArray(); var framesObj = new JsonObject();
        var mapped = _extState.Axes.Where(a => a.Index is 6 or 7).OrderBy(a => a.Index).ToArray();
        string primaryUnitId = "", stationError = _extError;

        if (mapped.Length > 0)
        {
            bool is2R = mapped.Length == 2 && mapped.All(a => !string.Equals(a.Type, "prismatic", StringComparison.OrdinalIgnoreCase));
            bool isRail = mapped.Length == 1 && string.Equals(mapped[0].Type, "prismatic", StringComparison.OrdinalIgnoreCase);
            string candId = is2R ? "positioner_d500" : (isRail ? "track_custom_1" : "ext_rotary_1");
            var uAxes = new JsonArray(); bool limOk = true;
            foreach (var a in mapped)
            {
                bool lin = string.Equals(a.Type, "prismatic", StringComparison.OrdinalIgnoreCase);
                double sc = lin ? 1000.0 : RadToDeg, minD = Clean(a.QMinRad * sc), maxD = Clean(a.QMaxRad * sc);
                if (!double.IsFinite(minD) || !double.IsFinite(maxD) || minD >= maxD) { limOk = false; break; }
                uAxes.Add(new JsonObject { ["slot"] = a.Index, ["name"] = $"E{a.Index - 5}", ["type"] = lin ? "linear" : "rotary", ["unit"] = lin ? "mm" : "deg", ["min"] = minD, ["max"] = maxD });
            }
            if (!limOk) { if (string.IsNullOrEmpty(stationError)) stationError = "INVALID_DAEMON_EXTERNAL_AXIS_LIMITS"; }
            else
            {
                primaryUnitId = candId;
                unitsArr.Add(new JsonObject
                {
                    ["id"] = primaryUnitId, ["name"] = is2R ? "Positioner 2R (E1/E2)" : (isRail ? "Linear Track (E1)" : "External Axis (E1)"),
                    ["type"] = is2R ? "2R_POSITIONER" : (isRail ? "LINEAR_UNIT" : "ROTARY_UNIT"),
                    ["registry_active"] = _extState.Configured, ["config_supported"] = true, ["axes"] = uAxes
                });
                includedArr.Add(primaryUnitId);
                string rootKey = _cachedRootPoseXyzAbc is not null ? string.Join(',', _cachedRootPoseXyzAbc.Select(v => v.ToString("R", CultureInfo.InvariantCulture))) : "none";
                string rootRev = Sha256Hex($"station-root-v1:{primaryUnitId}:{_extState.CalibRevision}:{_extState.BaseCalibrated}:{rootKey}");
                framesObj[primaryUnitId] = new JsonObject
                {
                    ["root_revision"] = rootRev,
                    ["root"] = _extState.BaseCalibrated && _cachedRootPoseXyzAbc is not null ? HmiSimOpTranslator.ToJsonArray(_cachedRootPoseXyzAbc) : null,
                    ["offset"] = null, ["offset_valid"] = _extState.BaseCalibrated && _extState.WorkpieceCalibrated
                };
            }
        }

        string policy = (_extState.BaseCalibrated && _extState.WorkpieceCalibrated && !string.IsNullOrEmpty(primaryUnitId)) ? "WORKPIECE_COUPLED" : "INDEPENDENT";
        bool executionReady = _extLoaded && string.IsNullOrEmpty(stationError) && !_extState.CalibCorrupt && (string.Equals(_extState.CalibState, "IDLE", StringComparison.OrdinalIgnoreCase) || string.Equals(_extState.CalibState, "COMPLETED", StringComparison.OrdinalIgnoreCase));
        var savedObj = new JsonObject { ["station_id"] = "CELL_SIM_01", ["included"] = includedArr.DeepClone(), ["policy"] = policy, ["unit_id"] = primaryUnitId, ["frames"] = framesObj };
        var appliedObj = new JsonObject { ["included"] = includedArr, ["policy"] = policy, ["unit_id"] = primaryUnitId };
        var extAxesArr = new JsonArray();
        var liveQ11 = jp?.Q11; int liveCount = jp?.ActiveJoints ?? 0;
        foreach (var a in _extState.Axes)
        {
            bool lin = string.Equals(a.Type, "prismatic", StringComparison.OrdinalIgnoreCase);
            bool hasLive = liveQ11 is { Length: >= 11 } && a.Index >= 0 && a.Index < liveCount && double.IsFinite(liveQ11[a.Index]);
            double qRad = hasLive ? liveQ11![a.Index] : a.QRad;
            extAxesArr.Add(new JsonObject
            {
                ["index"] = a.Index, ["name"] = a.Name, ["type"] = a.Type, ["q_rad"] = qRad, ["qd_rad_s"] = a.QdRadS,
                ["q_deg"] = hasLive ? (lin ? 0.0 : qRad * RadToDeg) : a.QDeg, ["q_mm"] = hasLive ? (lin ? qRad * 1000.0 : 0.0) : a.QMm,
                ["q_min_rad"] = a.QMinRad, ["q_max_rad"] = a.QMaxRad
            });
        }
        string savedRev = Sha256Hex($"station-saved-v1:{_extState.CalibRevision}:{savedObj.ToJsonString()}");
        return new JsonObject
        {
            ["adapter"] = "CONFIG_SIM", ["execution_ready"] = executionReady,
            ["error"] = stationError, ["catalog_revision"] = Sha256Hex("station-cat-v1:" + unitsArr.ToJsonString()),
            ["saved_revision"] = savedRev, ["applied_revision"] = savedRev, ["last_selected_binding"] = null,
            ["units"] = unitsArr, ["saved"] = savedObj, ["applied"] = appliedObj,
            ["external_axes"] = new JsonObject
            {
                ["configured"] = _extState.Configured, ["ext_axis_count"] = _extState.ExtAxisCount,
                ["calib_phase"] = _extState.CalibPhase, ["calib_state"] = _extState.CalibState, ["calib_corrupt"] = _extState.CalibCorrupt,
                ["points_recorded"] = _extState.PointsRecorded, ["points_required"] = _extState.PointsRequired,
                ["base_calibrated"] = _extState.BaseCalibrated, ["workpiece_calibrated"] = _extState.WorkpieceCalibrated,
                ["verified"] = _extState.Verified, ["max_verify_deviation_mm"] = _extState.MaxVerifyDeviationMm,
                ["calib_revision"] = _extState.CalibRevision, ["rtcp_job_state"] = _extState.RtcpJobState,
                ["rtcp_job_id"] = _extState.RtcpJobId, ["axes"] = extAxesArr
            }
        };
    }

    private JsonObject Refusal(string error) { var o = _owner.Error(error); o["accepted"] = false; return o; }
    private static bool IsDefinitivePreCommitReject(string code) => code.ToUpperInvariant() is
        "INVALID_PAYLOAD" or "NOT_READY" or "BUSY" or "MODE_FORBIDDEN" or "PREFLIGHT_FAILED" or "FAULT_LATCHED" or "UNSUPPORTED_COMMAND" or "FORBIDDEN_SAFETY_OVERRIDE";

    private static bool TryMapUiModeToDaemon(string m, out string d, out string err)
    {
        err = "";
        d = m switch { "OFF" => "DISABLED", "INSIDE_STOP" => "INSIDE_STOP", "OUTSIDE_STOP" => "OUTSIDE_STOP", _ => "" };
        if (d.Length > 0) return true;
        err = m is "INSIDE" or "OUTSIDE" ? "UNSUPPORTED_WORKSPACE_MODE_SIGNAL_ONLY" : "INVALID_WORKSPACE_MODE";
        return false;
    }

    private static bool IsKnownDaemonZoneMode(string m) => m is "DISABLED" or "INSIDE_STOP" or "OUTSIDE_STOP" or "INSIDE_PERMITTED";
    private static string MapDaemonModeToUi(string m) => m switch { "DISABLED" => "OFF", "INSIDE_STOP" => "INSIDE_STOP", "OUTSIDE_STOP" or "INSIDE_PERMITTED" => "OUTSIDE_STOP", _ => "OFF" };

    private static bool TryParseBounds(JsonElement item, out double[] minXyz, out double[] maxXyz)
    {
        minXyz = new double[3]; maxXyz = new double[3];
        if (!item.TryGetProperty("bounds", out var bEl) || bEl.ValueKind != JsonValueKind.Object) return false;
        string[] ks = ["x", "y", "z"];
        for (int i = 0; i < 3; i++)
        {
            if (!bEl.TryGetProperty(ks[i], out var a) || a.ValueKind != JsonValueKind.Object ||
                !HmiSimOpTranslator.TryDouble(a, "min", out double mn) || !HmiSimOpTranslator.TryDouble(a, "max", out double mx) || mn >= mx)
                return false;
            minXyz[i] = mn; maxXyz[i] = mx;
        }
        return true;
    }

    private static bool TryParseSampleMatrix(JsonElement el, int minR, int maxR, int cols, out JsonArray arr)
    {
        arr = new();
        if (el.ValueKind != JsonValueKind.Array || el.GetArrayLength() < minR || el.GetArrayLength() > maxR) return false;
        foreach (var row in el.EnumerateArray()) { if (!HmiSimOpTranslator.TryDoubleArray(row, cols, out var v)) return false; arr.Add(HmiSimOpTranslator.ToJsonArray(v)); }
        return true;
    }

    private static bool TryParseDaemonZones(JsonObject p, out ulong rev, out bool corrupt, out CartZone[] carts, out AxisZone[] axes, out string err)
    {
        rev = 0; corrupt = false; carts = []; axes = []; err = "MALFORMED_DAEMON_WORKSPACE_ZONES";
        if (!TryJsonU64(p["revision"], out rev) || !TryJsonBool(p["corrupt"], out corrupt) ||
            p["cartesian_zones"] is not JsonArray cArr || p["axis_zones"] is not JsonArray aArr) return false;
        var cList = new List<CartZone>(cArr.Count);
        foreach (var n in cArr)
        {
            if (n is not JsonObject o || !TryJsonInt(o["id"], out int id) || !HmiSimOpTranslator.TryJsonString(o["mode"], out var mode) || !IsKnownDaemonZoneMode(mode) ||
                !TryExtractDoubleArray(o["origin_xyz_mm"], 3, out var oxyz) || !TryExtractDoubleArray(o["origin_rpy_rad"], 3, out var orpy) ||
                !TryExtractDoubleArray(o["min_xyz_mm"], 3, out var mn) || !TryExtractDoubleArray(o["max_xyz_mm"], 3, out var mx)) return false;
            cList.Add(new(id, mode, !TryJsonBool(o["check_flange_and_wrist"], out bool b) || b, oxyz, orpy, mn, mx));
        }
        var aList = new List<AxisZone>(aArr.Count);
        foreach (var n in aArr)
        {
            if (n is not JsonObject o || !TryJsonInt(o["id"], out int id) || !HmiSimOpTranslator.TryJsonString(o["mode"], out var mode) || !IsKnownDaemonZoneMode(mode) ||
                !TryJsonInt(o["axis_mask"], out int mask) || mask is < 0 or > 0x7FF ||
                !TryExtractDoubleArray(o["min_rad"], 11, out var mn) || !TryExtractDoubleArray(o["max_rad"], 11, out var mx)) return false;
            aList.Add(new(id, mode, mask, mn, mx));
        }
        carts = [.. cList]; axes = [.. aList]; err = ""; return true;
    }

    private static bool TryParseDaemonExternalAxes(JsonObject p, out ExtState state, out string err)
    {
        state = EmptyExt(); err = "MALFORMED_DAEMON_EXTERNAL_AXES";
        if (!TryJsonBool(p["configured"], out bool cfg) || !TryJsonInt(p["ext_axis_count"], out int count) || count < 0 ||
            !TryJsonBool(p["calib_corrupt"], out bool corrupt) || p["axes"] is not JsonArray axArr || axArr.Count != count) return false;
        var list = new List<ExtAxisInfo>(axArr.Count); var seenIdx = new HashSet<int>();
        foreach (var n in axArr)
        {
            if (n is not JsonObject o || !TryJsonInt(o["index"], out int idx) || idx is < 0 or > 10 || !seenIdx.Add(idx) ||
                !HmiSimOpTranslator.TryJsonString(o["name"], out var name) || !HmiSimOpTranslator.TryJsonString(o["type"], out var type) ||
                !(string.Equals(type, "rotary", StringComparison.OrdinalIgnoreCase) || string.Equals(type, "prismatic", StringComparison.OrdinalIgnoreCase)) ||
                !HmiSimOpTranslator.TryJsonNumber(o["q_rad"], out double qRad) || !HmiSimOpTranslator.TryJsonNumber(o["qd_rad_s"], out double qd) ||
                !HmiSimOpTranslator.TryJsonNumber(o["q_deg"], out double qDeg) || !HmiSimOpTranslator.TryJsonNumber(o["q_mm"], out double qMm) ||
                !HmiSimOpTranslator.TryJsonNumber(o["q_min_rad"], out double qMin) || !HmiSimOpTranslator.TryJsonNumber(o["q_max_rad"], out double qMax)) return false;
            list.Add(new(idx, name, type, qRad, qd, qDeg, qMm, qMin, qMax));
        }
        state = new(cfg, count, [.. list],
            HmiSimOpTranslator.TryJsonString(p["calib_phase"], out var ph) ? ph : "IDLE",
            HmiSimOpTranslator.TryJsonString(p["calib_state"], out var st) ? st : "", corrupt,
            TryJsonInt(p["points_recorded"], out int pr) ? pr : 0, TryJsonInt(p["points_required"], out int pq) ? pq : 0,
            TryJsonBool(p["base_calibrated"], out bool bc) && bc, TryJsonBool(p["workpiece_calibrated"], out bool wc) && wc,
            TryJsonBool(p["verified"], out bool vf) && vf, HmiSimOpTranslator.TryJsonNumber(p["max_verify_deviation_mm"], out double mv) ? mv : 0.0,
            TryJsonU64(p["calib_revision"], out ulong cr) ? cr : 0UL,
            HmiSimOpTranslator.TryJsonString(p["rtcp_job_state"], out var rjs) ? rjs : "EMPTY",
            HmiSimOpTranslator.TryJsonString(p["rtcp_job_id"], out var rji) ? rji : "");
        err = ""; return true;
    }

    private static ExtState EmptyExt() => new(false, 0, [], "IDLE", "IDLE", false, 0, 0, false, false, false, 0.0, 0UL, "EMPTY", "");

    private static bool TryExtractDoubleArray(JsonNode? node, int len, out double[] vals) { vals = []; if (node is not JsonArray arr || arr.Count != len) return false; var res = new double[len]; for (int i = 0; i < len; i++) { if (!HmiSimOpTranslator.TryJsonNumber(arr[i], out double d)) return false; res[i] = d; } vals = res; return true; }

    private static bool TryJsonBool(JsonNode? n, out bool v)
    { v = false; return n is JsonValue jv && (jv.TryGetValue(out v) || (jv.TryGetValue(out JsonElement je) && je.ValueKind is JsonValueKind.True or JsonValueKind.False && (v = je.GetBoolean()) == v)); }

    private static bool TryJsonInt(JsonNode? n, out int v) { v = 0; if (n is not JsonValue jv) return false; if (jv.TryGetValue(out v)) return true; if (jv.TryGetValue(out long l) && l is >= int.MinValue and <= int.MaxValue) { v = (int)l; return true; } return jv.TryGetValue(out JsonElement je) && je.TryGetInt32(out v); }
    private static bool TryJsonU64(JsonNode? n, out ulong v) { v = 0; if (n is not JsonValue jv) return false; if (jv.TryGetValue(out v)) return true; if (jv.TryGetValue(out long l) && l >= 0) { v = (ulong)l; return true; } if (jv.TryGetValue(out int i) && i >= 0) { v = (ulong)i; return true; } return jv.TryGetValue(out JsonElement je) && je.TryGetUInt64(out v); }

    private static bool IsHex64(string? v) => v?.Length == 64 && v.All(Uri.IsHexDigit);
    private static double Clean(double v) { double r = Math.Round(v, 9, MidpointRounding.ToEven); return r == 0.0 ? 0.0 : r; }
    private static string Sha256Hex(string s) => Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes(s))).ToLowerInvariant();
}
