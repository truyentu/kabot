using System.Globalization;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using RobotController.UI.Hmi.Foundation;
using RobotHmi.Abstractions;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotController.UI.Hmi.Bridge;

/// <summary>
/// Bridges SmartHMI UI05 Tool/Base catalog and calibration workflows onto real
/// robotcontroller_daemon IPC with content-addressed 64-hex CAS revisions, lazy catalog
/// caching (0 extra RPCs at 20 Hz SYNC), short-lived state locking, and fail-closed guards.
/// </summary>
public sealed class KukaFramesAndCalibBridge
{
    private const double MinToolDistMm = 10.0, MinBaseDistMm = 20.0, MinAngleDeg = 15.0, MaxErrMm = 2.0;
    private static readonly HashSet<string> DosNames = new(["CON", "PRN", "AUX", "NUL", "COM1", "COM2", "COM3", "COM4", "COM5", "COM6", "COM7", "COM8", "COM9", "LPT1", "LPT2", "LPT3", "LPT4", "LPT5", "LPT6", "LPT7", "LPT8", "LPT9"], StringComparer.OrdinalIgnoreCase);

    internal sealed record ToolRecord(
        string Id, string Name, string FrameId, string Revision, string Provenance, double[] XyzMm, double[] RpyRad,
        double[] PoseXyzAbc, bool XyzKnown, bool AbcKnown, ulong ToolRevision = 0UL, string ToolContentSha256 = "", string OrientationSourceSha256 = "");
    internal sealed record BaseRecord(string Id, string Name, string ParentId, string Revision, string Provenance, RigidTransform3d Transform, double[] PoseXyzAbc, bool XyzKnown, bool AbcKnown);
    private sealed record CapturedPoint(string Id, string Source, string Frame, double[] PoseXyzAbc, double[]? QRad, double[]? PointBaseMm, double[]? CadPointMm);

    private sealed class CalibSession
    {
        public required string Token, Kind, Method, TargetId, PreSessionRevision;
        public ToolRecord? PreSessionTool; public BaseRecord? PreSessionBase;
        public double[]? PreservedTcpXyzMm, SolvedXyzMm, SolvedRpyRad, PreservedRpyRad;
        public double MaxRmsMm = MaxErrMm;
        public List<CapturedPoint> Samples = [];
        public bool SolvedPendingSave, SolvedGood;
        public string? ResultToken, ProposalId, ProposalContentSha256, CalibrationKind, MountFrame, BaseToolSha256;
        public JsonObject? ResultJson, ProposalPayload;
        public void ClearSolve()
        {
            SolvedPendingSave = SolvedGood = false; ResultJson = null; ResultToken = null;
            SolvedXyzMm = SolvedRpyRad = PreservedRpyRad = null;
            ProposalId = ProposalContentSha256 = CalibrationKind = MountFrame = BaseToolSha256 = null; ProposalPayload = null;
        }
    }

    private readonly object _stateSync = new();
    private readonly GenericDaemonIpcAdapter _adapter;
    private readonly HmiSimOpTranslator _owner;
    private readonly List<ToolRecord> _tools = [];
    private readonly List<BaseRecord> _bases = [];
    private readonly HashSet<string> _xyzOnlyToolIds = new(StringComparer.Ordinal);
    private readonly Dictionary<string, string> _toolDisplayNames = new(StringComparer.Ordinal);
    private readonly Dictionary<string, string> _baseDisplayNames = new(StringComparer.Ordinal);
    private readonly Dictionary<(string Kind, string Id), JsonObject> _calibReports = [];
    private readonly string _policyRevisionHex;
    private long _stateEpoch;
    private bool _toolsLoaded, _basesLoaded, _hasDualCasCatalogTokens;
    private ulong _toolCatalogRevision;
    private string _toolCatalogContentSha256 = "", _bindingKeySha256 = "";
    private string _lastObservedTcpId = "", _activeToolRev = "", _activeToolName = "", _activeBaseRev = "", _activeBaseName = "World";
    private CalibSession? _session;

    public KukaFramesAndCalibBridge(GenericDaemonIpcAdapter adapter, HmiSimOpTranslator owner)
    {
        _adapter = adapter; _owner = owner;
        _policyRevisionHex = Sha256Hex(string.Create(CultureInfo.InvariantCulture, $"daemon-calib-policy|v1|{MinToolDistMm:R}|{MinBaseDistMm:R}|{MinAngleDeg:R}|{MaxErrMm:R}"));
    }

    internal void ResetSessionState() => ClearState(full: true);
    internal void InvalidateCacheForModelChange() => ClearState(full: false);
    private void ClearState(bool full)
    {
        lock (_stateSync)
        {
            _stateEpoch++; _toolsLoaded = _basesLoaded = _hasDualCasCatalogTokens = false; _session = null;
            _toolCatalogRevision = 0UL; _toolCatalogContentSha256 = _bindingKeySha256 = "";
            _activeToolRev = _activeToolName = _activeBaseRev = ""; _activeBaseName = "World";
            if (!full) return;
            _tools.Clear(); _bases.Clear(); _xyzOnlyToolIds.Clear(); _toolDisplayNames.Clear(); _baseDisplayNames.Clear(); _calibReports.Clear(); _lastObservedTcpId = "";
        }
    }

    internal void OnCalibrationReadback(JsonObject? payload)
    {
        if (payload is null) return;
        long epoch; lock (_stateSync) epoch = _stateEpoch;
        CommitBasesPayload(payload, epoch);
    }

    public static string ComputeFrameRevisionHex(string kind, string id, string parentOrFrameId, string name, double[] p, bool xyzKnown, bool abcKnown) =>
        Sha256Hex(string.Create(CultureInfo.InvariantCulture, $"{kind}|{id}|{parentOrFrameId}|{name}|{p[0]:R}|{p[1]:R}|{p[2]:R}|{p[3]:R}|{p[4]:R}|{p[5]:R}|{(xyzKnown ? 1 : 0)}|{(abcKnown ? 1 : 0)}"));

    internal void PopulateSyncPayloadIo(JsonObject sync, JointPositionsDto jp, double[] tcpInWorld)
    {
        string activeTcpId = string.IsNullOrWhiteSpace(jp.TcpId) ? "tool_default" : jp.TcpId;
        bool needTools, needBases, tcpChanged;
        lock (_stateSync) { tcpChanged = !string.Equals(activeTcpId, _lastObservedTcpId, StringComparison.Ordinal); needTools = !_toolsLoaded || tcpChanged; needBases = !_basesLoaded; }
        if (needTools) TryRefreshToolsIo(activeTcpId);
        if (needBases) TryRefreshBasesIo();

        lock (_stateSync)
        {
            var effTools = GetEffectiveToolsLocked(activeTcpId); var effBases = GetEffectiveBasesLocked();
            string activeBaseId = HmiSimOpTranslator.IsIdentityBaseId(_owner.ActiveBaseId) ? "world" : _owner.ActiveBaseId;
            var curTool = effTools.FirstOrDefault(t => string.Equals(t.Id, activeTcpId, StringComparison.Ordinal)) ?? effTools[0];
            var curBase = effBases.FirstOrDefault(b => string.Equals(b.Id, activeBaseId, StringComparison.Ordinal)) ?? effBases[0];

            if (_toolsLoaded && (string.IsNullOrEmpty(_activeToolRev) || tcpChanged)) { _activeToolRev = curTool.Revision; _activeToolName = curTool.Name; _lastObservedTcpId = activeTcpId; }
            if (_basesLoaded && string.IsNullOrEmpty(_activeBaseRev)) { _activeBaseRev = curBase.Revision; _activeBaseName = curBase.Name; }

            string emitToolRev = string.IsNullOrEmpty(_activeToolRev) ? curTool.Revision : _activeToolRev;
            string emitBaseRev = string.IsNullOrEmpty(_activeBaseRev) ? curBase.Revision : _activeBaseRev;
            sync["active_tool_id"] = activeTcpId; sync["active_tool_name"] = string.IsNullOrEmpty(_activeToolName) ? curTool.Name : _activeToolName;
            sync["active_tool_revision"] = emitToolRev; sync["active_tool_stale"] = _toolsLoaded && !string.Equals(emitToolRev, curTool.Revision, StringComparison.Ordinal);
            sync["active_base_id"] = activeBaseId; sync["active_base_name"] = string.IsNullOrEmpty(_activeBaseName) ? curBase.Name : _activeBaseName;
            sync["active_base_revision"] = emitBaseRev; sync["active_base_stale"] = _basesLoaded && !string.Equals(emitBaseRev, curBase.Revision, StringComparison.Ordinal);

            var tArr = new JsonArray(); foreach (var t in effTools) tArr.Add(ToFrameJsonLocked("tool", t.Id, t.Name, t.Revision, t.Provenance, t.PoseXyzAbc, t.XyzKnown, t.AbcKnown));
            var bArr = new JsonArray(); foreach (var b in effBases) bArr.Add(ToFrameJsonLocked("base", b.Id, b.Name, b.Revision, b.Provenance, b.PoseXyzAbc, b.XyzKnown, b.AbcKnown));
            sync["tools"] = tArr; sync["bases"] = bArr; sync["calibration_policy"] = BuildCalibrationPolicyJson();
            if (_session is { } sess) sync["calibration"] = BuildCalibrationSessionJson(sess, jp, tcpInWorld);
        }
    }

    internal JsonObject? TryHandleOpIo(string op, JsonElement el) => op switch
    {
        "FRAMES" or "FRAME_USE" => HandleFrameUseIo(el),
        "FRAME_SAVE" => HandleFrameSaveIo(el),
        "CAL_BEGIN" => HandleCalBeginIo(el),
        "CAL_CAPTURE" => HandleCalCaptureIo(el),
        "CAL_RETAKE" => HandleCalRetakeIo(el),
        "CAL_SOLVE" => HandleCalSolveIo(el),
        "CAL_SAVE" => HandleCalSaveIo(el),
        "CAL_CANCEL" => HandleCalCancelIo(el),
        "CAL_POLICY_SAVE" or "CAL_SIM_SAMPLE" => FailClosedError($"UNSUPPORTED_DAEMON_IPC:{op}"),
        _ => null
    };

    private JsonObject HandleFrameUseIo(JsonElement el)
    {
        if (CheckFrameMutationPreconditionsIo(requireT1AndHomed: false) is { } preErr) return preErr;
        if (!TryOptStrictStr(el, "tool_id", out var tid) || !TryOptStrictStr(el, "base_id", out var bid) ||
            !TryOptStrictStr(el, "kind", out var knd) || !TryOptStrictStr(el, "id", out var kid) || !TryOptStrictStr(el, "expected_revision", out var expectedRev))
            return _owner.Error("INVALID_FRAME_USE_ARGS");
        string? kind = null;
        if (knd is not null || kid is not null)
        {
            if (knd is null || kid is null) return _owner.Error("INVALID_FRAME_KIND");
            kind = knd.ToLowerInvariant();
            if (kind == "tool") tid = kid; else if (kind == "base") bid = kid; else return _owner.Error("INVALID_FRAME_KIND");
        }
        if (tid is null && bid is null) return _owner.Error("MISSING_FRAME_ID");
        if (tid is not null && !IsSafeFrameId(tid)) return _owner.Error("INVALID_TOOL_ID");
        if (bid is not null && !HmiSimOpTranslator.IsIdentityBaseId(bid) && !IsSafeFrameId(bid)) return _owner.Error("INVALID_BASE_ID");

        string activeTcp = _adapter.LastSnapshot.JointPositions?.TcpId ?? "";
        if (tid is not null && !TryRefreshToolsIo(activeTcp)) return _owner.Error("TOOL_CATALOG_UNAVAILABLE");
        if (bid is not null && !TryRefreshBasesIo()) return _owner.Error("CALIB_STATE_UNAVAILABLE");

        string? normBid = bid is null ? null : (HmiSimOpTranslator.IsIdentityBaseId(bid) ? "world" : bid);
        ToolRecord? targetTool = null; BaseRecord? targetBase = null; RigidTransform3d resolvedBaseTf = RigidTransform3d.Identity;
        string? lockErr = null;
        lock (_stateSync)
        {
            if (tid is not null)
            {
                targetTool = FindToolLocked(tid);
                if (expectedRev is not null && (targetTool is null || !string.Equals(targetTool.Revision, expectedRev, StringComparison.Ordinal))) lockErr = "REVISION_CONFLICT";
                else if (targetTool is { AbcKnown: false } || _xyzOnlyToolIds.Contains(tid)) lockErr = "TOOL_ABC_UNKNOWN";
            }
            if (lockErr is null && normBid is not null)
            {
                targetBase = normBid == "world" ? (FindBaseLocked("world") ?? BuildWorldBaseRecord()) : FindBaseLocked(normBid);
                if (normBid != "world" && (targetBase is null || !HmiSimOpTranslator.IsIdentityBaseId(targetBase.ParentId))) lockErr = "ACTIVE_BASE_TRANSFORM_UNAVAILABLE";
                else
                {
                    resolvedBaseTf = normBid == "world" ? RigidTransform3d.Identity : targetBase!.Transform;
                    if (expectedRev is not null && !string.Equals(targetBase!.Revision, expectedRev, StringComparison.Ordinal)) lockErr = "REVISION_CONFLICT";
                }
            }
        }
        if (lockErr is not null) return _owner.Error(lockErr);

        if (tid is not null)
        {
            var env = _adapter.Client.SendRaw("SELECT_ACTIVE_TOOL", new JsonObject { ["tcp_id"] = tid }, _adapter.PollTimeoutMs);
            if (!env.IsOk) return _owner.Error(ExtractDaemonError(env, "TOOL_SELECT_REJECTED"));
            if (!TryRefreshToolsIo(tid)) return _owner.Error("TOOL_CATALOG_UNAVAILABLE");
        }

        string retToolId, retToolRev, retBaseRev, primaryRev;
        lock (_stateSync)
        {
            if (tid is not null)
            {
                targetTool = FindToolLocked(tid) ?? targetTool;
                _activeToolRev = targetTool?.Revision ?? ComputeFrameRevisionHex("tool", tid, "base", tid, [0, 0, 0, 0, 0, 0], true, true);
                _activeToolName = targetTool?.Name ?? tid; _lastObservedTcpId = tid;
            }
            if (normBid is not null)
            {
                _owner.ActiveBaseId = normBid; _owner.ActiveBaseTransform = resolvedBaseTf; _owner.ActiveBaseTransformResolved = true;
                _activeBaseRev = targetBase?.Revision ?? ComputeFrameRevisionHex("base", normBid, "base", normBid, TransformToPoseXyzAbc(resolvedBaseTf), true, true);
                _activeBaseName = targetBase?.Name ?? (normBid == "world" ? "World" : normBid);
            }
            retToolId = tid ?? (string.IsNullOrEmpty(_lastObservedTcpId) ? activeTcp : _lastObservedTcpId);
            retToolRev = _activeToolRev; retBaseRev = _activeBaseRev;
            primaryRev = (kind == "base" || (kind is null && tid is null)) ? _activeBaseRev : _activeToolRev;
        }
        _adapter.BumpContextRevision();
        return _owner.Ok(new JsonObject { ["active_tool_id"] = retToolId, ["active_base_id"] = _owner.ActiveBaseId, ["revision"] = primaryRev, ["active_tool_revision"] = retToolRev, ["active_base_revision"] = retBaseRev });
    }

    private JsonObject HandleFrameSaveIo(JsonElement el)
    {
        if (!TryOptStrictStr(el, "kind", out var kRaw) || kRaw is null) return _owner.Error("INVALID_FRAME_KIND");
        string kind = kRaw.ToLowerInvariant();
        if (kind == "base") return FailClosedError("BASE_NUMERIC_SAVE_UNSUPPORTED_BY_DAEMON");
        if (kind != "tool") return _owner.Error("INVALID_FRAME_KIND");
        if (CheckFrameMutationPreconditionsIo(requireT1AndHomed: false) is { } preErr) return preErr;
        if (!TryOptStrictStr(el, "id", out var id) || id is null || !IsSafeFrameId(id)) return _owner.Error("INVALID_TOOL_ID");
        if (string.Equals(id, "tool_default", StringComparison.OrdinalIgnoreCase)) return _owner.Error("READONLY_DEFAULT_TOOL");
        if (!TryOptStrictStr(el, "name", out var name, trim: false) || name is null || name.Length > 256) return _owner.Error("INVALID_FRAME_NAME");
        if (!TryOptStrictStr(el, "expected_revision", out var expectedRev)) return _owner.Error("INVALID_EXPECTED_REVISION");
        if (!TryOptStrictBool(el, "name_only", out var nameOnly)) return _owner.Error("INVALID_NAME_ONLY");
        if (!el.TryGetProperty("pose", out var poseEl) || !HmiSimOpTranslator.TryDoubleArray(poseEl, 6, out var pose)) return _owner.Error("INVALID_FRAME_POSE");
        if (Norm3(pose) > 1e5 || Math.Abs(pose[3]) > 360.0 || Math.Abs(pose[4]) > 360.0 || Math.Abs(pose[5]) > 360.0) return _owner.Error("FRAME_POSE_OUT_OF_RANGE");

        string activeTcp = _adapter.LastSnapshot.JointPositions?.TcpId ?? "";
        if (!TryRefreshToolsIo(activeTcp)) return _owner.Error("TOOL_CATALOG_UNAVAILABLE");
        ToolRecord? existing; lock (_stateSync) existing = FindToolLocked(id);
        if (nameOnly && existing is null) return _owner.Error("TOOL_NOT_FOUND");
        if (expectedRev is not null && (existing is null || !string.Equals(existing.Revision, expectedRev, StringComparison.Ordinal))) return _owner.Error("REVISION_CONFLICT");

        double[] xyz = nameOnly ? existing!.XyzMm : [pose[0], pose[1], pose[2]];
        double[] rpy = nameOnly ? existing!.RpyRad : [HmiUnits.DegToRad(pose[5]), HmiUnits.DegToRad(pose[4]), HmiUnits.DegToRad(pose[3])];
        bool orientKnown = nameOnly ? (existing?.AbcKnown ?? true) : true;
        string orientSrc = nameOnly && orientKnown ? (existing?.OrientationSourceSha256 ?? "") : "";
        if (!TryUpsertToolIo(id, existing?.FrameId ?? "base", name, xyz, rpy, orientKnown, orientSrc, existing?.ToolContentSha256, "TOOL_SAVE_REJECTED", out var err))
            return FailClosedError(err);

        lock (_stateSync) { if (!nameOnly) _xyzOnlyToolIds.Remove(id); _toolDisplayNames.Remove(id); _calibReports.Remove(("tool", id)); }
        if (!TryRefreshToolsIo(activeTcp)) return _owner.Error("TOOL_SAVE_READBACK_UNAVAILABLE");
        ToolRecord? saved; lock (_stateSync) saved = FindToolLocked(id);
        return saved is null ? _owner.Error("TOOL_SAVE_READBACK_MISSING")
            : _owner.Ok(new JsonObject { ["accepted"] = true, ["kind"] = "tool", ["id"] = saved.Id, ["name"] = saved.Name, ["revision"] = saved.Revision });
    }

    private JsonObject HandleCalBeginIo(JsonElement el)
    {
        if (CheckFrameMutationPreconditionsIo(requireT1AndHomed: true) is { } preErr) return preErr;
        if (!TryOptStrictStr(el, "kind", out var kRaw) || kRaw is null) return _owner.Error("INVALID_CALIB_KIND");
        string kind = kRaw.ToLowerInvariant();
        if (kind is not ("tool" or "base")) return _owner.Error("INVALID_CALIB_KIND");
        if (!TryOptStrictStr(el, "id", out var id) || id is null || !IsSafeFrameId(id)) return _owner.Error("INVALID_CALIB_TARGET_ID");
        if (kind == "tool" && string.Equals(id, "tool_default", StringComparison.OrdinalIgnoreCase)) return _owner.Error("READONLY_DEFAULT_TOOL");
        if (kind == "base" && (HmiSimOpTranslator.IsIdentityBaseId(id) || string.Equals(id, "robroot", StringComparison.OrdinalIgnoreCase))) return _owner.Error("READONLY_IDENTITY_BASE");
        if (!TryOptStrictStr(el, "method", out var mOpt) || !TryOptStrictStr(el, "expected_revision", out var expectedRev)) return _owner.Error("INVALID_CALIB_BEGIN_ARGS");

        string methodRaw = mOpt?.ToUpperInvariant() ?? (kind == "tool" ? "XYZ_4PT" : "BASE_3PT");
        string method = methodRaw switch { "XYZ_4PT" or "XYZ_4POINT" => "XYZ_4PT", "ABC_2POINT" or "ABC_2PT" => "ABC_2POINT", "BASE_3PT" or "BASE_3POINT" => "BASE_3PT", "BASE_INDIRECT" or "BASE_INDIRECT_4PT" => "BASE_INDIRECT", _ => "" };
        if (string.IsNullOrEmpty(method)) return FailClosedError($"UNSUPPORTED_CALIB_METHOD_BY_DAEMON:{methodRaw}");
        if ((kind == "tool" && method is not ("XYZ_4PT" or "ABC_2POINT")) || (kind == "base" && method is not ("BASE_3PT" or "BASE_INDIRECT"))) return _owner.Error("CALIB_KIND_METHOD_MISMATCH");

        double maxRms = MaxErrMm;
        if (method == "XYZ_4PT" && el.TryGetProperty("max_rms_mm", out _) && (!HmiSimOpTranslator.TryDouble(el, "max_rms_mm", out maxRms) || maxRms is <= 0.0 or > 20.0)) return _owner.Error("INVALID_MAX_RMS_MM");
        double[]? explicitPx = null;
        if (method == "ABC_2POINT" && el.TryGetProperty("preserved_tcp_xyz_mm", out var pxEl) && (!HmiSimOpTranslator.TryDoubleArray(pxEl, 3, out explicitPx) || Norm3(explicitPx) > 5000.0)) return _owner.Error("INVALID_PRESERVED_TCP_XYZ");

        string activeTcp = _adapter.LastSnapshot.JointPositions?.TcpId ?? "";
        if (!TryRefreshToolsIo(activeTcp) || !TryRefreshBasesIo()) return _owner.Error("CALIB_CATALOG_UNAVAILABLE");

        string? beginLockErr = null;
        lock (_stateSync)
        {
            ToolRecord? effTool = kind == "tool" ? GetEffectiveToolsLocked(activeTcp).FirstOrDefault(t => string.Equals(t.Id, id, StringComparison.Ordinal)) : null;
            BaseRecord? effBase = kind == "base" ? GetEffectiveBasesLocked().FirstOrDefault(b => string.Equals(b.Id, id, StringComparison.Ordinal)) : null;
            string effRev = kind == "tool" ? (effTool?.Revision ?? "") : (effBase?.Revision ?? "");
            if (expectedRev is not null && !string.Equals(effRev, expectedRev, StringComparison.Ordinal)) beginLockErr = "REVISION_CONFLICT";
            else if (method == "ABC_2POINT" && explicitPx is null && effTool is not { XyzKnown: true }) beginLockErr = "TOOL_XYZ_REQUIRED_FOR_ABC";
            else _session = null; // 06-E R3-D2: Solve writes 0 bytes to disk; replacing an unapproved draft never overwrites daemon state!
        }
        if (beginLockErr is not null) return _owner.Error(beginLockErr);

        ToolRecord? preTool; BaseRecord? preBase; string preRev; long beginEpoch;
        lock (_stateSync) { beginEpoch = _stateEpoch; preTool = kind == "tool" ? FindToolLocked(id) : null; preBase = kind == "base" ? FindBaseLocked(id) : null; preRev = kind == "tool" ? (preTool?.Revision ?? "") : (preBase?.Revision ?? ""); }
        double[]? preservedXyz = explicitPx;
        if (method == "ABC_2POINT" && preservedXyz is null)
        {
            if (preTool is { XyzKnown: true }) preservedXyz = [.. preTool.XyzMm]; else return _owner.Error("TOOL_XYZ_REQUIRED_FOR_ABC");
        }

        string token = "cal-" + Guid.NewGuid().ToString("N")[..12];
        bool epochValid;
        lock (_stateSync)
        {
            epochValid = _stateEpoch == beginEpoch;
            if (epochValid) _session = new CalibSession { Token = token, Kind = kind, Method = method, TargetId = id, PreSessionRevision = preRev, PreSessionTool = preTool, PreSessionBase = preBase, PreservedTcpXyzMm = preservedXyz, MaxRmsMm = maxRms };
        }
        return epochValid ? _owner.Ok(new JsonObject { ["token"] = token, ["kind"] = kind, ["method"] = method, ["id"] = id }) : _owner.Error("CALIB_SESSION_RESET");
    }

    private JsonObject HandleCalCaptureIo(JsonElement el)
    {
        if (CheckFrameMutationPreconditionsIo(requireT1AndHomed: true) is { } preErr) return preErr;
        if (ValidateSessionToken(el, out var sess) is { } tokErr) return tokErr;
        if (sess.SolvedPendingSave) return _owner.Error("CALIB_ALREADY_SOLVED_RETAKE_OR_SAVE");
        if (sess.Samples.Count >= (sess.Method is "ABC_2POINT" or "BASE_3PT" ? 3 : 64)) return _owner.Error("CALIB_MAX_POINTS_REACHED");
        if (el.TryGetProperty("index", out _) && (!HmiSimOpTranslator.TryInt(el, "index", out var idx) || idx != sess.Samples.Count)) return _owner.Error("CALIB_INDEX_MISMATCH");
        if (!TryOptStrictStr(el, "sample_id", out var reqSid)) return _owner.Error("INVALID_SAMPLE_ID");

        var jp = _adapter.LastSnapshot.JointPositions;
        if (jp is null || jp.TcpXyzMm is not { Length: 3 } || jp.TcpRpyRad is not { Length: 3 } || !jp.TcpXyzMm.All(double.IsFinite) || !jp.TcpRpyRad.All(double.IsFinite))
            return _owner.Error("JOINT_POSITIONS_UNAVAILABLE");
        double[] liveTcpW = [jp.TcpXyzMm[0], jp.TcpXyzMm[1], jp.TcpXyzMm[2], CleanDeg(jp.TcpRpyRad[0]), CleanDeg(jp.TcpRpyRad[1]), CleanDeg(jp.TcpRpyRad[2])];
        bool hasLiveQ6 = TryExtractQ6(jp, out var liveQ6);
        string curSampleId = hasLiveQ6 ? ComputeCurrentSampleId(sess, liveQ6, liveTcpW) : "";

        bool hasQ = el.TryGetProperty("q_rad", out var qEl), hasPt = el.TryGetProperty("point_base_mm", out var ptEl) || el.TryGetProperty("tcp_point_base_mm", out ptEl);
        if (reqSid is not null && !hasQ && !hasPt && (!hasLiveQ6 || !string.Equals(reqSid, curSampleId, StringComparison.Ordinal))) return _owner.Error("SAMPLE_ID_MISMATCH");

        double[]? qRad = null, ptBase = null, cadPt = null;
        if (hasQ && !HmiSimOpTranslator.TryDoubleArray(qEl, 6, out qRad)) return _owner.Error("INVALID_Q_RAD");
        if (hasPt && (!HmiSimOpTranslator.TryDoubleArray(ptEl, 3, out ptBase) || Norm3(ptBase) > 1e5)) return _owner.Error("INVALID_POINT_BASE_MM");

        if (sess.Method == "XYZ_4PT")
        {
            if (qRad is null && !hasLiveQ6) return _owner.Error("JOINT_POSITIONS_UNAVAILABLE");
            qRad ??= liveQ6;
        }
        else if (sess.Method == "BASE_3PT")
        {
            ptBase ??= [jp.TcpXyzMm[0], jp.TcpXyzMm[1], jp.TcpXyzMm[2]];
        }
        else if (sess.Method == "ABC_2POINT")
        {
            if (qRad is null && !hasLiveQ6) return _owner.Error("JOINT_POSITIONS_UNAVAILABLE");
            qRad ??= liveQ6;
        }
        else
        {
            if (hasQ && hasPt) return _owner.Error("CALIB_MIXED_SAMPLE_SOURCES");
            if (!(el.TryGetProperty("cad_point", out var cEl) || el.TryGetProperty("cad_point_wp_mm", out cEl)) || !HmiSimOpTranslator.TryDoubleArray(cEl, 3, out cadPt) || Norm3(cadPt) > 1e5) return _owner.Error("INVALID_CAD_POINT");
            if (ptBase is null && qRad is null) ptBase = [jp.TcpXyzMm[0], jp.TcpXyzMm[1], jp.TcpXyzMm[2]];
            if (sess.Samples.Count > 0 && (sess.Samples[0].QRad is not null) != (qRad is not null)) return _owner.Error("CALIB_MIXED_SAMPLE_SOURCES");
        }

        string recId = (!hasQ && !hasPt && hasLiveQ6) ? curSampleId : Sha256Hex($"{sess.Token}|{sess.Samples.Count}|{DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()}")[..16];
        double[] pose = ptBase is not null ? [ptBase[0], ptBase[1], ptBase[2], liveTcpW[5], liveTcpW[4], liveTcpW[3]] : [liveTcpW[0], liveTcpW[1], liveTcpW[2], liveTcpW[5], liveTcpW[4], liveTcpW[3]];
        bool active; int count = 0;
        lock (_stateSync)
        {
            active = ReferenceEquals(_session, sess);
            if (active)
            {
                sess.Samples.Add(new CapturedPoint(recId, "LIVE_DAEMON", sess.Kind == "tool" ? "FLANGE_IN_WORLD" : "TCP_IN_WORLD", pose, qRad, ptBase, cadPt));
                sess.ResultJson = null; sess.ResultToken = null; sess.SolvedGood = false; count = sess.Samples.Count;
            }
        }
        return active ? _owner.Ok(new JsonObject { ["token"] = sess.Token, ["count"] = count, ["sample_id"] = recId }) : _owner.Error("CALIB_SESSION_RESET");
    }

    private JsonObject HandleCalRetakeIo(JsonElement el)
    {
        if (CheckFrameMutationPreconditionsIo(requireT1AndHomed: true) is { } preErr) return preErr;
        if (ValidateSessionToken(el, out var sess) is { } tokErr) return tokErr;
        if (!HmiSimOpTranslator.TryInt(el, "index", out var index) || index < 0 || index >= sess.Samples.Count) return _owner.Error("INVALID_RETAKE_INDEX");
        // 06-E R3-D2: Solve is pure 0-disk-write, so Retake simply truncates local draft samples without touching daemon registries.
        var kept = sess.Samples.Take(index).ToList();
        bool active; int count = 0;
        lock (_stateSync)
        {
            active = ReferenceEquals(_session, sess);
            if (active) { sess.Samples = kept; sess.ClearSolve(); count = sess.Samples.Count; }
        }
        return active ? _owner.Ok(new JsonObject { ["token"] = sess.Token, ["count"] = count }) : _owner.Error("CALIB_SESSION_RESET");
    }

    private JsonObject HandleCalSolveIo(JsonElement el)
    {
        if (CheckFrameMutationPreconditionsIo(requireT1AndHomed: true) is { } preErr) return preErr;
        if (ValidateSessionToken(el, out var sess) is { } tokErr) return tokErr;
        if (sess.SolvedPendingSave && sess.SolvedGood && sess.ResultJson is not null)
            return _owner.Ok(new JsonObject { ["token"] = sess.Token, ["result"] = sess.ResultJson.DeepClone() });
        if (sess.Samples.Count < (sess.Method is "XYZ_4PT" or "BASE_INDIRECT" ? 4 : 3)) return _owner.Error("INSUFFICIENT_CALIBRATION_POINTS");
        if (sess.Method == "BASE_INDIRECT" && !(sess.Samples.All(p => p.QRad is { Length: 6 }) || sess.Samples.All(p => p.PointBaseMm is { Length: 3 }))) return _owner.Error("CALIB_MIXED_SAMPLE_SOURCES");

        bool isExt = sess.Method is "ABC_2POINT" or "BASE_INDIRECT";
        string resultToken = "res-" + Guid.NewGuid().ToString("N")[..12];
        IpcEnvelopeDto env = sess.Method switch
        {
            "XYZ_4PT" => SendTcpXyzProposalIo(sess),
            "BASE_3PT" => SendBase3PtProposalIo(sess),
            "ABC_2POINT" => SendAbc2PointProposalIo(sess),
            _ => SendBase4PtProposalIo(sess)
        };

        if (!env.IsOk)
        {
            string code = ExtractDaemonError(env, "CALIB_SOLVE_FAILED");
            if (IsHardPreconditionError(env.ErrorCode, code)) return _owner.Error(code);
            var bad = new JsonObject { ["result_token"] = resultToken, ["quality"] = isExt ? "BAD_POLICY" : "BAD_SIM", ["source"] = "LIVE_DAEMON", ["abc_mode"] = sess.Method, ["pose"] = new JsonArray(null, null, null, null, null, null), ["error"] = code };
            bool activeBad; lock (_stateSync) { activeBad = ReferenceEquals(_session, sess); if (activeBad) { sess.ResultToken = resultToken; sess.ResultJson = bad; sess.SolvedGood = false; } }
            return activeBad ? _owner.Ok(new JsonObject { ["token"] = sess.Token, ["result"] = bad.DeepClone() }) : _owner.Error("CALIB_SESSION_RESET");
        }

        // Fail-closed: proposal-only RPC MUST explicitly report persisted == false and valid proposal fields.
        if (env.Payload["persisted"] is not JsonValue pv || !pv.TryGetValue<bool>(out var persisted) || persisted ||
            !HmiSimOpTranslator.TryJsonString(env.Payload["proposal_id"], out var propId) || string.IsNullOrWhiteSpace(propId) ||
            !HmiSimOpTranslator.TryJsonString(env.Payload["proposal_content_sha256"], out var propSha) || !IsHex64(propSha) ||
            !HmiSimOpTranslator.TryJsonString(env.Payload["calibration_kind"], out var calKind) || string.IsNullOrWhiteSpace(calKind) ||
            env.Payload["proposal_payload"] is not JsonObject propPayload)
        {
            return _owner.Error("MALFORMED_CALIB_PROPOSAL_RESPONSE");
        }
        string mountFrame = HmiSimOpTranslator.TryJsonString(env.Payload["mount_frame"], out var mf) && !string.IsNullOrWhiteSpace(mf) ? mf : "flange";
        string? baseToolSha = HmiSimOpTranslator.TryJsonString(env.Payload["base_tool_sha256"], out var bts) && IsHex64(bts) ? bts : null;
        double[]? preservedRpy = env.Payload["preserved_tcp_rpy_rad"] is JsonArray prArr && TryReadDoubles(prArr, 3, out var prRpy) ? prRpy : null;

        var good = BuildGoodSolveResult(sess, env.Payload, resultToken, out var solvedXyz, out var solvedRpy);
        if (good is null) { lock (_stateSync) { if (ReferenceEquals(_session, sess)) { sess.SolvedPendingSave = false; sess.SolvedGood = false; } } return _owner.Error("MALFORMED_CALIB_SOLVE_RESPONSE"); }
        good["proposal_id"] = propId;
        good["proposal_content_sha256"] = propSha;
        good["persisted"] = false;
        bool activeGood;
        lock (_stateSync)
        {
            activeGood = ReferenceEquals(_session, sess);
            if (activeGood)
            {
                sess.SolvedPendingSave = sess.SolvedGood = true; sess.ResultToken = resultToken; sess.ResultJson = good;
                sess.SolvedXyzMm = solvedXyz; sess.SolvedRpyRad = solvedRpy; sess.PreservedRpyRad = preservedRpy;
                sess.ProposalId = propId; sess.ProposalContentSha256 = propSha; sess.CalibrationKind = calKind;
                sess.MountFrame = mountFrame; sess.BaseToolSha256 = baseToolSha; sess.ProposalPayload = (JsonObject)propPayload.DeepClone();
            }
        }
        return activeGood ? _owner.Ok(new JsonObject { ["token"] = sess.Token, ["result"] = good.DeepClone() }) : _owner.Error("CALIB_SESSION_RESET");
    }

    private IpcEnvelopeDto SendTcpXyzProposalIo(CalibSession s)
    {
        var qArr = new JsonArray(); foreach (var pt in s.Samples) qArr.Add(HmiSimOpTranslator.ToJsonArray(pt.QRad!));
        return _adapter.Client.SendRaw("SOLVE_TCP_XYZ_PROPOSAL", new JsonObject { ["tcp_id"] = s.TargetId, ["joint_samples_rad"] = qArr, ["max_rms_mm"] = s.MaxRmsMm }, _adapter.PollTimeoutMs);
    }

    private IpcEnvelopeDto SendBase3PtProposalIo(CalibSession s)
    {
        var pts = new JsonArray(); foreach (var pt in s.Samples) pts.Add(HmiSimOpTranslator.ToJsonArray(pt.PointBaseMm!));
        return _adapter.Client.SendRaw("SOLVE_BASE_3PT_PROPOSAL", new JsonObject { ["frame_id"] = s.TargetId, ["points_base_mm"] = pts }, _adapter.PollTimeoutMs);
    }

    private IpcEnvelopeDto SendAbc2PointProposalIo(CalibSession s)
    {
        var pl = new JsonObject { ["tcp_id"] = s.TargetId, ["q_ref_rad"] = HmiSimOpTranslator.ToJsonArray(s.Samples[0].QRad!), ["q_negx_rad"] = HmiSimOpTranslator.ToJsonArray(s.Samples[1].QRad!), ["q_negy_rad"] = HmiSimOpTranslator.ToJsonArray(s.Samples[2].QRad!), ["min_baseline_mm"] = MinToolDistMm, ["min_xy_angle_deg"] = MinAngleDeg };
        if (s.PreservedTcpXyzMm is { Length: 3 } px) pl["preserved_tcp_xyz_mm"] = HmiSimOpTranslator.ToJsonArray(px);
        return _adapter.Client.SendRaw("SOLVE_TCP_ABC_PROPOSAL", pl, _adapter.PollTimeoutMs);
    }

    private IpcEnvelopeDto SendBase4PtProposalIo(CalibSession s)
    {
        var cadArr = new JsonArray(); foreach (var pt in s.Samples) cadArr.Add(HmiSimOpTranslator.ToJsonArray(pt.CadPointMm!));
        var pl = new JsonObject { ["frame_id"] = s.TargetId, ["cad_points_wp_mm"] = cadArr, ["max_error_mm"] = MaxErrMm, ["min_pairwise_distance_mm"] = MinBaseDistMm };
        bool useQ = s.Samples.All(p => p.QRad is { Length: 6 });
        var seq = new JsonArray(); foreach (var pt in s.Samples) seq.Add(HmiSimOpTranslator.ToJsonArray(useQ ? pt.QRad! : pt.PointBaseMm!));
        pl[useQ ? "joint_samples_rad" : "tcp_points_base_mm"] = seq;
        return _adapter.Client.SendRaw("SOLVE_BASE_4PT_PROPOSAL", pl, _adapter.PollTimeoutMs);
    }

    private JsonObject HandleCalSaveIo(JsonElement el)
    {
        if (CheckFrameMutationPreconditionsIo(requireT1AndHomed: true) is { } preErr) return preErr;
        if (ValidateSessionToken(el, out var sess) is { } tokErr) return tokErr;
        if (!sess.SolvedPendingSave || !sess.SolvedGood || sess.ResultToken is null || sess.ResultJson is null ||
            sess.ProposalId is null || sess.ProposalContentSha256 is null || sess.CalibrationKind is null || sess.ProposalPayload is null)
            return _owner.Error("CALIB_NOT_SOLVED_GOOD");
        if (!TryOptStrictStr(el, "result_token", out var rt) || !string.Equals(rt, sess.ResultToken, StringComparison.Ordinal)) return _owner.Error("CALIB_RESULT_TOKEN_MISMATCH");
        if (!TryOptStrictStr(el, "name", out var name, trim: false) || name is null || name.Length > 256) return _owner.Error("INVALID_FRAME_NAME");

        var auth = _adapter.ControlAuthority;
        ulong leaseEpoch = _adapter.Client.ActiveMastershipLease?.LeaseEpoch ?? auth.LeaseEpoch;
        if (auth.Supported && auth.IdentityAwareTransport && leaseEpoch == 0UL) return FailClosedError("CONTROL_AUTHORITY_DENIED:mastership_required");
        string leaseId = "lease-epoch-" + (leaseEpoch > 0UL ? leaseEpoch : 1UL).ToString(CultureInfo.InvariantCulture);

        var snapEnv = _adapter.Client.SendRaw("GET_ACTIVE_CELL_SNAPSHOT", new JsonObject(), _adapter.PollTimeoutMs);
        if (!snapEnv.IsOk ||
            !HmiSimOpTranslator.TryJsonString(snapEnv.Payload["binding_key_sha256"], out var bindKey) || !IsHex64(bindKey) ||
            !TryReadUInt64(snapEnv.Payload["calibration_revision"], out var expCalRev) ||
            !HmiSimOpTranslator.TryJsonString(snapEnv.Payload["calibration_digest"], out var expCalDig) || !IsHex64(expCalDig) ||
            !TryReadUInt64(snapEnv.Payload["tool_catalog_revision"], out var expTcRev) ||
            !HmiSimOpTranslator.TryJsonString(snapEnv.Payload["tool_catalog_sha256"], out var expTcSha) || !IsHex64(expTcSha) ||
            !HmiSimOpTranslator.TryJsonString(snapEnv.Payload["cell_digest"], out var expCellDig) || !IsHex64(expCellDig) ||
            !TryReadUInt64(snapEnv.Payload["setup_revision"], out var expSetupRev) ||
            !TryReadUInt64(snapEnv.Payload["maintenance_revision"], out var expMaintRev))
        {
            return FailClosedError(snapEnv.IsOk ? "MALFORMED_ACTIVE_CELL_SNAPSHOT" : ExtractDaemonError(snapEnv, "ACTIVE_CELL_SNAPSHOT_UNAVAILABLE"));
        }

        string cmdId = "kuka-pub-" + Guid.NewGuid().ToString("N")[..16];
        var pubPayload = new JsonObject
        {
            ["schema"] = "robotcontroller.calibration_publish/1",
            ["command_id"] = cmdId,
            ["proposal_id"] = sess.ProposalId,
            ["proposal_content_sha256"] = sess.ProposalContentSha256,
            ["binding_key_sha256"] = bindKey,
            ["calibration_kind"] = sess.CalibrationKind,
            ["mount_frame"] = sess.MountFrame ?? "flange",
            ["expected_revision"] = expCalRev,
            ["expected_content_sha256"] = expCalDig,
            ["expected_tool_catalog_revision"] = expTcRev,
            ["expected_tool_catalog_sha256"] = expTcSha,
            ["expected_cell_digest"] = expCellDig,
            ["expected_setup_revision"] = expSetupRev,
            ["expected_maintenance_revision"] = expMaintRev,
            ["mastership_lease_id"] = leaseId,
            ["proposal_payload"] = sess.ProposalPayload.DeepClone(),
            ["hardware_validated"] = false,
            ["live_arc_execution_authorized"] = false,
            ["physical_metrology_qualified"] = false
        };
        var pubEnv = _adapter.Client.SendRaw("PUBLISH_CALIBRATION_SET", pubPayload, _adapter.PollTimeoutMs);
        if (!pubEnv.IsOk) return FailClosedError(ExtractDaemonError(pubEnv, "PUBLISH_CALIBRATION_SET_REJECTED"));

        string savedKind = sess.Kind, savedId = sess.TargetId;
        bool activeSave;
        lock (_stateSync)
        {
            activeSave = ReferenceEquals(_session, sess);
            if (activeSave)
            {
                if (savedKind == "tool")
                {
                    if (sess.Method == "XYZ_4PT" && sess.PreSessionTool is not { AbcKnown: true }) _xyzOnlyToolIds.Add(savedId);
                    else if (sess.Method != "XYZ_4PT") _xyzOnlyToolIds.Remove(savedId);
                    _toolDisplayNames[savedId] = name;
                }
                else _baseDisplayNames[savedId] = name;
                _calibReports[(savedKind, savedId)] = (JsonObject)sess.ResultJson.DeepClone();
                _session = null;
            }
        }
        if (!activeSave) return _owner.Error("CALIB_SESSION_RESET");
        if (savedKind == "tool")
        {
            if (!TryRefreshToolsIo(_adapter.LastSnapshot.JointPositions?.TcpId ?? "")) return _owner.Error("CALIB_SAVE_READBACK_UNAVAILABLE");
            ToolRecord? r; lock (_stateSync) r = FindToolLocked(savedId);
            return r is not null ? _owner.Ok(new JsonObject { ["accepted"] = true, ["kind"] = "tool", ["id"] = r.Id, ["name"] = r.Name, ["revision"] = r.Revision }) : _owner.Error("CALIB_SAVE_READBACK_MISSING");
        }
        if (!TryRefreshBasesIo()) return _owner.Error("CALIB_SAVE_READBACK_UNAVAILABLE");
        BaseRecord? b; lock (_stateSync) b = FindBaseLocked(savedId);
        return b is not null ? _owner.Ok(new JsonObject { ["accepted"] = true, ["kind"] = "base", ["id"] = b.Id, ["name"] = b.Name, ["revision"] = b.Revision }) : _owner.Error("CALIB_SAVE_READBACK_MISSING");
    }

    private JsonObject HandleCalCancelIo(JsonElement el)
    {
        if (!TryOptStrictStr(el, "token", out var tok)) return _owner.Error("CALIB_TOKEN_MISMATCH");
        CalibSession? sess; bool tokMismatch = false;
        lock (_stateSync)
        {
            sess = _session;
            if (sess is not null && tok is not null && !string.Equals(tok, sess.Token, StringComparison.Ordinal)) tokMismatch = true;
            else if (sess is not null) _session = null;
        }
        if (sess is null) return _owner.Ok(new JsonObject { ["cancelled"] = true, ["rolled_back"] = false, ["persisted"] = false });
        if (tokMismatch) return _owner.Error("CALIB_TOKEN_MISMATCH");
        // 06-E R3-D2: Solve performs 0 disk writes; Cancel discards local draft only and NEVER mutates daemon registries.
        return _owner.Ok(new JsonObject { ["cancelled"] = true, ["rolled_back"] = false, ["persisted"] = false });
    }

    private bool TryUpsertToolIo(
        string id, string frameId, string desc, double[] xyz, double[] rpy, bool orientKnown, string orientSourceSha,
        string? expectedToolSha, string fallbackErr, out string err)
    {
        err = "";
        ulong expRev; string expSha, bkey; bool useDualCas;
        lock (_stateSync) { useDualCas = _hasDualCasCatalogTokens; expRev = _toolCatalogRevision; expSha = _toolCatalogContentSha256; bkey = _bindingKeySha256; }
        var pl = new JsonObject
        {
            ["tcp_id"] = id, ["frame_id"] = frameId, ["description"] = desc,
            ["tcp_xyz_mm"] = HmiSimOpTranslator.ToJsonArray(xyz), ["tcp_rpy_rad"] = HmiSimOpTranslator.ToJsonArray(rpy),
            ["orientation_known"] = orientKnown
        };
        if (orientKnown && IsHex64(orientSourceSha)) pl["orientation_source_sha256"] = orientSourceSha;
        if (useDualCas)
        {
            pl["command_id"] = "kuka-tool-" + Guid.NewGuid().ToString("N")[..16];
            pl["expected_revision"] = expRev;
            pl["expected_content_sha256"] = expSha;
            if (IsHex64(bkey)) pl["binding_key_sha256"] = bkey;
            if (IsHex64(expectedToolSha)) pl["expected_tool_sha256"] = expectedToolSha!;
        }
        var env = _adapter.Client.SendRaw("UPSERT_TOOL", pl, _adapter.PollTimeoutMs);
        if (env.IsOk) return true;
        string rawErr = ExtractDaemonError(env, fallbackErr);
        err = rawErr.Contains("REVISION_CONFLICT", StringComparison.Ordinal) || rawErr.Contains("TOOL_SHA_CONFLICT", StringComparison.Ordinal)
            ? "REVISION_CONFLICT" : rawErr;
        return false;
    }

    private JsonObject? CheckFrameMutationPreconditionsIo(bool requireT1AndHomed)
    {
        if (_adapter.Client.IsConnected) _adapter.PollAndEvaluateIo();
        if (!_adapter.IsConnected || _adapter.LastSafetyBanner.MotionLocked) return _owner.Error("SAFETY_MOTION_LOCKED");
        var snap = _adapter.LastSnapshot;
        if (snap.Status is not { Configured: true }) return _owner.Error("ROBOT_NOT_CONFIGURED");
        if (requireT1AndHomed && snap.OperatingMode != CellOperatingMode.ManualT1) return _owner.Error("MODE_FORBIDDEN_REQUIRES_T1");
        if (requireT1AndHomed && !snap.Status.IsHomed) return _owner.Error("ROBOT_NOT_READY_OR_UNHOMED");
        if (_adapter.IsJogOrBstepActive || !string.Equals(snap.Status.RunnerState, "IDLE", StringComparison.Ordinal)) return _owner.Error("MOTION_ACTIVE_CALIB_BLOCKED");
        if (snap.Status.JobState is "RUNNING" or "PAUSING" or "PAUSED" or "STOPPING" || snap.BurstStatus?.OrchestratorState is "RUNNING_BURST" or "PAUSED") return _owner.Error("JOB_ACTIVE_BLOCKED");
        if (!GenericDaemonIpcAdapter.IsArcOff(in snap)) return _owner.Error("ARC_ACTIVE_BLOCKED");
        return null;
    }

    private JsonObject? ValidateSessionToken(JsonElement el, out CalibSession sess)
    {
        CalibSession? cur; lock (_stateSync) cur = _session;
        sess = cur!;
        if (cur is null) return _owner.Error("CALIB_SESSION_NOT_ACTIVE");
        return TryOptStrictStr(el, "token", out var tok) && string.Equals(tok, cur.Token, StringComparison.Ordinal) ? null : _owner.Error("CALIB_TOKEN_MISMATCH");
    }

    private bool TryRefreshToolsIo(string activeTcpFallback)
    {
        long epoch; lock (_stateSync) epoch = _stateEpoch;
        var env = _adapter.Client.SendRaw("GET_TOOL_LIST", null, _adapter.PollTimeoutMs);
        if (!env.IsOk) return false;
        lock (_stateSync)
        {
            if (_stateEpoch != epoch) return false;
            if (TryReadUInt64(env.Payload["revision"], out var catRev) &&
                HmiSimOpTranslator.TryJsonString(env.Payload["content_sha256"], out var catSha) && IsHex64(catSha))
            {
                _toolCatalogRevision = catRev; _toolCatalogContentSha256 = catSha; _hasDualCasCatalogTokens = true;
                _bindingKeySha256 = HmiSimOpTranslator.TryJsonString(env.Payload["binding_key_sha256"], out var bk) && IsHex64(bk) ? bk : "";
            }
            else { _hasDualCasCatalogTokens = false; _toolCatalogRevision = 0UL; _toolCatalogContentSha256 = _bindingKeySha256 = ""; }
            var parsed = new List<ToolRecord>();
            if (env.Payload["tools"] is JsonArray arr)
                foreach (var node in arr)
                {
                    if (node is not JsonObject o || !HmiSimOpTranslator.TryJsonString(o["tcp_id"], out var tid) || string.IsNullOrWhiteSpace(tid)) continue;
                    if (o["tcp_xyz_mm"] is not JsonArray xa || !TryReadDoubles(xa, 3, out var xyz) || o["tcp_rpy_rad"] is not JsonArray ra || !TryReadDoubles(ra, 3, out var rpy)) continue;
                    string rawDesc = HmiSimOpTranslator.TryJsonString(o["description"], out var d) && !string.IsNullOrWhiteSpace(d) ? d : tid;
                    string desc = _toolDisplayNames.TryGetValue(tid, out var customName) ? customName : rawDesc;
                    string fid = HmiSimOpTranslator.TryJsonString(o["frame_id"], out var f) && !string.IsNullOrWhiteSpace(f) ? f : "base";
                    ulong tRev = TryReadUInt64(o["tool_revision"], out var trv) ? trv : 0UL;
                    string tSha = HmiSimOpTranslator.TryJsonString(o["tool_content_sha256"], out var ts) && IsHex64(ts) ? ts : "";
                    string oSrc = HmiSimOpTranslator.TryJsonString(o["orientation_source_sha256"], out var os) && IsHex64(os) ? os : "";
                    bool daemonOk = false;
                    bool hasOk = o["orientation_known"] is JsonValue okVal && okVal.TryGetValue<bool>(out daemonOk);
                    bool abc = hasOk ? daemonOk : !_xyzOnlyToolIds.Contains(tid);
                    if (hasOk) { if (!abc) _xyzOnlyToolIds.Add(tid); else _xyzOnlyToolIds.Remove(tid); }
                    double[] pose = [Clean(xyz[0]), Clean(xyz[1]), Clean(xyz[2]), CleanDeg(rpy[2]), CleanDeg(rpy[1]), CleanDeg(rpy[0])];
                    parsed.Add(new ToolRecord(tid, desc, fid, ComputeFrameRevisionHex("tool", tid, fid, desc, pose, true, abc), "DAEMON_CATALOG", xyz, rpy, pose, true, abc, tRev, tSha, oSrc));
                }
            _tools.Clear(); _tools.AddRange(parsed); EnsureFallbackToolLocked(activeTcpFallback); _toolsLoaded = true; return true;
        }
    }

    private bool TryRefreshBasesIo()
    {
        long epoch; lock (_stateSync) epoch = _stateEpoch;
        var env = _adapter.Client.SendRaw("GET_CALIBRATION_STATE", null, _adapter.PollTimeoutMs);
        return env.IsOk && CommitBasesPayload(env.Payload, epoch);
    }

    private bool CommitBasesPayload(JsonObject payload, long epoch)
    {
        lock (_stateSync)
        {
            if (_stateEpoch != epoch) return false;
            var parsed = new List<BaseRecord> { BuildWorldBaseRecord() };
            if (payload["frames"] is JsonArray frames)
                foreach (var node in frames)
                {
                    if (node is not JsonObject o || !HmiSimOpTranslator.TryJsonString(o["frame_id"], out var fid) || string.IsNullOrWhiteSpace(fid) || HmiSimOpTranslator.IsIdentityBaseId(fid)) continue;
                    string pid = "base";
                    if (o["parent_id"] is { } pNode) { if (!HmiSimOpTranslator.TryJsonString(pNode, out var ps) || string.IsNullOrWhiteSpace(ps)) continue; pid = ps; }
                    if (o["transform_parent_to_frame"] is not JsonArray tfa || !HmiSimOpTranslator.TryParseRowMajor16(tfa, out var tf)) continue;
                    double[] pose = TransformToPoseXyzAbc(tf); string name = _baseDisplayNames.TryGetValue(fid, out var dn) ? dn : fid;
                    parsed.Add(new BaseRecord(fid, name, pid, ComputeFrameRevisionHex("base", fid, pid, name, pose, true, true), "DAEMON_CALIBRATED", tf, pose, true, true));
                }
            _bases.Clear(); _bases.AddRange(parsed); _basesLoaded = true; return true;
        }
    }

    private ToolRecord? FindToolLocked(string id) => _tools.FirstOrDefault(t => string.Equals(t.Id, id, StringComparison.Ordinal));
    private BaseRecord? FindBaseLocked(string id) => _bases.FirstOrDefault(b => string.Equals(b.Id, id, StringComparison.Ordinal));
    private void EnsureFallbackToolLocked(string activeTcpId)
    {
        string id = string.IsNullOrWhiteSpace(activeTcpId) ? "tool_default" : activeTcpId;
        if (FindToolLocked(id) is not null) return;
        double[] z3 = [0, 0, 0], z6 = [0, 0, 0, 0, 0, 0];
        _tools.Insert(0, new ToolRecord(id, id, "base", ComputeFrameRevisionHex("tool", id, "base", id, z6, true, true), "DAEMON_ACTIVE", z3, z3, z6, true, true));
    }
    private static BaseRecord BuildWorldBaseRecord() { double[] z6 = [0, 0, 0, 0, 0, 0]; return new("world", "World", "world", ComputeFrameRevisionHex("base", "world", "world", "World", z6, true, true), "SYSTEM_IDENTITY", RigidTransform3d.Identity, z6, true, true); }
    private List<ToolRecord> GetEffectiveToolsLocked(string activeTcpId)
    {
        var list = new List<ToolRecord>(_tools);
        if (_session is { SolvedPendingSave: true, Kind: "tool" } s) { list.RemoveAll(t => string.Equals(t.Id, s.TargetId, StringComparison.Ordinal)); if (s.PreSessionTool is { } prev) list.Add(prev); }
        if (list.Count == 0) { EnsureFallbackToolLocked(activeTcpId); list.AddRange(_tools); }
        return list;
    }
    private List<BaseRecord> GetEffectiveBasesLocked()
    {
        var list = new List<BaseRecord>(_bases);
        if (_session is { SolvedPendingSave: true, Kind: "base" } s) { list.RemoveAll(b => string.Equals(b.Id, s.TargetId, StringComparison.Ordinal)); if (s.PreSessionBase is { } prev) list.Add(prev); }
        return list.Count > 0 ? list : [BuildWorldBaseRecord()];
    }

    private JsonObject ToFrameJsonLocked(string kind, string id, string name, string rev, string prov, double[] pose, bool xyzK, bool abcK)
    {
        var corePose = new JsonObject { ["x"] = pose[0], ["y"] = pose[1], ["z"] = pose[2], ["rx"] = pose[5], ["ry"] = pose[4], ["rz"] = pose[3] };
        var o = new JsonObject { ["id"] = id, ["name"] = name, ["revision"] = rev, ["provenance"] = prov, ["xyz_known"] = xyzK, ["abc_known"] = abcK };
        if (kind == "tool") o["data"] = new JsonObject { ["tcp"] = corePose }; else o["frame"] = corePose;
        if (_calibReports.TryGetValue((kind, id), out var rep)) o["calibration_report"] = rep.DeepClone();
        return o;
    }

    private static JsonObject BuildCalibrationSessionJson(CalibSession s, JointPositionsDto jp, double[] tcpW)
    {
        var samplesArr = new JsonArray();
        foreach (var pt in s.Samples) samplesArr.Add(new JsonObject { ["id"] = pt.Id, ["source"] = pt.Source, ["frame"] = pt.Frame, ["pose"] = HmiSimOpTranslator.ToJsonArray(pt.PoseXyzAbc) });
        // Daemon solves XYZ_4PT/ABC_2POINT authoritatively from flange FK on q_rad; UI sample preview shows live TCP pose.
        JsonObject? curSample = TryExtractQ6(jp, out var q6) ? new JsonObject { ["id"] = ComputeCurrentSampleId(s, q6, tcpW), ["source"] = "LIVE_DAEMON", ["frame"] = s.Kind == "tool" ? "FLANGE_IN_WORLD" : "TCP_IN_WORLD", ["pose"] = HmiSimOpTranslator.ToJsonArray([tcpW[0], tcpW[1], tcpW[2], tcpW[5], tcpW[4], tcpW[3]]) } : null;
        return new JsonObject { ["token"] = s.Token, ["valid"] = true, ["kind"] = s.Kind, ["method"] = s.Method, ["id"] = s.TargetId, ["expected_revision"] = s.PreSessionRevision, ["current_sample"] = curSample, ["samples"] = samplesArr, ["result"] = s.ResultJson?.DeepClone() };
    }

    private JsonObject BuildCalibrationPolicyJson() => new()
    {
        ["adapter"] = "CONFIG_SIM", ["initialized"] = true, ["error"] = "", ["version"] = 1L, ["revision"] = _policyRevisionHex,
        ["tolerances"] = new JsonObject { ["min_tool_distance_mm"] = MinToolDistMm, ["min_base_distance_mm"] = MinBaseDistMm, ["min_angle_deg"] = MinAngleDeg, ["max_error_mm"] = MaxErrMm },
        ["defaults"] = new JsonObject { ["min_tool_distance_mm"] = 8.0, ["min_base_distance_mm"] = 50.0, ["min_angle_deg"] = 2.5, ["max_error_mm"] = 5.0 },
        ["ranges"] = new JsonObject { ["distance_min_mm"] = 0.0, ["distance_max_mm"] = 200.0, ["angle_min_deg"] = 0.0, ["angle_max_deg"] = 360.0 },
        ["capabilities"] = new JsonObject { ["config_sim_only"] = true, ["physical_metrology_certified"] = false, ["fixed_tool_supported"] = false, ["rail_robroot_supported"] = false, ["measured_root_supported"] = false, ["external_tool_supported"] = false, ["nonzero_e_capture_supported"] = false, ["legacy_six_point_aliased"] = false, ["legacy_four_point_aliased"] = false, ["legacy_direct_persist"] = false }
    };

    private static JsonObject? BuildGoodSolveResult(CalibSession s, JsonObject pl, string resultToken, out double[]? solvedXyz, out double[]? solvedRpy)
    {
        solvedXyz = null; solvedRpy = null;
        if (s.Method == "XYZ_4PT")
        {
            if (pl["tcp_xyz_mm"] is not JsonArray xa || !TryReadDoubles(xa, 3, out var xyz)) return null;
            solvedXyz = xyz;
            var res = new JsonObject { ["result_token"] = resultToken, ["quality"] = "GOOD_SIM", ["source"] = "LIVE_DAEMON", ["abc_mode"] = "NONE", ["pose"] = new JsonArray(Clean(xyz[0]), Clean(xyz[1]), Clean(xyz[2]), null, null, null), ["det_r"] = 1.0, ["error"] = "" };
            CopyNum(pl, "rms_residual_mm", res, "rms_mm"); CopyNum(pl, "max_residual_mm", res, "max_error_mm"); CopyNum(pl, "condition_number", res, "condition_number"); return res;
        }
        if (s.Method == "ABC_2POINT")
        {
            if (pl["preserved_tcp_xyz_mm"] is not JsonArray xa || !TryReadDoubles(xa, 3, out var xyz) || pl["tcp_rpy_rad"] is not JsonArray ra || !TryReadDoubles(ra, 3, out var rpy)) return null;
            solvedXyz = xyz; solvedRpy = rpy;
            double[] pose = [Clean(xyz[0]), Clean(xyz[1]), Clean(xyz[2]), CleanDeg(rpy[2]), CleanDeg(rpy[1]), CleanDeg(rpy[0])];
            var res = new JsonObject { ["result_token"] = resultToken, ["quality"] = "GOOD_POLICY", ["source"] = "LIVE_DAEMON", ["abc_mode"] = "2POINT", ["pose"] = HmiSimOpTranslator.ToJsonArray(pose), ["det_r"] = 1.0, ["error"] = "" };
            if (HmiSimOpTranslator.TryJsonNumber(pl["baseline_x_mm"], out var bx) && HmiSimOpTranslator.TryJsonNumber(pl["baseline_y_mm"], out var by)) res["min_distance_mm"] = Math.Min(bx, by);
            CopyNum(pl, "xy_angle_deg", res, "angle_deg"); return res;
        }
        if (pl["transform_parent_to_frame"] is not JsonArray tfa || !HmiSimOpTranslator.TryParseRowMajor16(tfa, out var tf)) return null;
        double[] bPose = TransformToPoseXyzAbc(tf);
        if (s.Method == "BASE_3PT")
        {
            double minBase = 0.0, sinAng = 0.0;
            if (s.Samples.Count >= 3 && s.Samples[0].PointBaseMm is { } p0 && s.Samples[1].PointBaseMm is { } p1 && s.Samples[2].PointBaseMm is { } p2)
            {
                var vx = new Vec3d(p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]); var vy = new Vec3d(p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]);
                minBase = Math.Min(vx.Length, vy.Length); if (vx.Length * vy.Length is > 1e-9 and double d) sinAng = Math.Clamp(Vec3d.Cross(vx, vy).Length / d, 0.0, 1.0);
            }
            return new JsonObject { ["result_token"] = resultToken, ["quality"] = "GOOD_SIM", ["source"] = "LIVE_DAEMON", ["abc_mode"] = "BASE_3PT", ["pose"] = HmiSimOpTranslator.ToJsonArray(bPose), ["min_baseline_mm"] = minBase, ["sin_angle"] = sinAng, ["det_r"] = 1.0, ["error"] = "" };
        }
        var ind = new JsonObject { ["result_token"] = resultToken, ["quality"] = "GOOD_POLICY", ["source"] = "LIVE_DAEMON", ["abc_mode"] = "BASE_INDIRECT", ["pose"] = HmiSimOpTranslator.ToJsonArray(bPose), ["det_r"] = 1.0, ["error"] = "" };
        CopyNum(pl, "rms_error_mm", ind, "rms_mm"); CopyNum(pl, "max_error_mm", ind, "max_error_mm"); CopyNum(pl, "condition_number", ind, "condition_number");
        if (s.Samples.All(pt => pt.CadPointMm is { Length: 3 } && pt.PointBaseMm is { Length: 3 }))
        {
            var perPt = new JsonArray(); double minPair = double.PositiveInfinity;
            for (int i = 0; i < s.Samples.Count; i++)
            {
                var c = s.Samples[i].CadPointMm!; var p = s.Samples[i].PointBaseMm!;
                perPt.Add((tf.TransformPoint(new Vec3d(c[0], c[1], c[2])) - new Vec3d(p[0], p[1], p[2])).Length);
                for (int j = i + 1; j < s.Samples.Count; j++) { var cj = s.Samples[j].CadPointMm!; var pj = s.Samples[j].PointBaseMm!; minPair = Math.Min(minPair, Math.Min(new Vec3d(c[0] - cj[0], c[1] - cj[1], c[2] - cj[2]).Length, new Vec3d(p[0] - pj[0], p[1] - pj[1], p[2] - pj[2]).Length)); }
            }
            ind["per_point_errors_mm"] = perPt; if (double.IsFinite(minPair)) ind["min_distance_mm"] = minPair;
        }
        return ind;
    }

    private JsonObject FailClosedError(string code) { var e = _owner.Error(code); e["accepted"] = false; return e; }
    private static bool TryOptStrictStr(JsonElement el, string k, out string? v, bool trim = true) { v = null; if (!el.TryGetProperty(k, out var p) || p.ValueKind == JsonValueKind.Null) return true; if (p.ValueKind != JsonValueKind.String) return false; string raw = p.GetString() ?? ""; if (string.IsNullOrWhiteSpace(raw)) return false; v = trim ? raw.Trim() : raw; return true; }
    private static bool TryOptStrictBool(JsonElement el, string k, out bool v) { v = false; if (!el.TryGetProperty(k, out var p) || p.ValueKind == JsonValueKind.Null) return true; if (p.ValueKind is not (JsonValueKind.True or JsonValueKind.False)) return false; v = p.GetBoolean(); return true; }
    private static bool TryExtractQ6(JointPositionsDto jp, out double[] q6) { q6 = []; var src = jp.QRad ?? jp.Q11; if (src is null || src.Length < 6 || jp.ActiveJoints < 6 || jp.ArmDof < 6) return false; var r = new double[6]; for (int i = 0; i < 6; i++) { if (!double.IsFinite(src[i])) return false; r[i] = src[i]; } q6 = r; return true; }
    private static double Norm3(double[] v) => Math.Sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    private static double CleanDeg(double rad) => Clean(HmiUnits.RadToDeg(rad));
    private static double Clean(double v) { double r = Math.Round(v, 9); return Math.Abs(r) < 1e-12 ? 0.0 : r; }
    private static double[] TransformToPoseXyzAbc(RigidTransform3d tf) { var r = tf.R.ToRpy(); return [Clean(tf.P.X), Clean(tf.P.Y), Clean(tf.P.Z), CleanDeg(r.Z), CleanDeg(r.Y), CleanDeg(r.X)]; }
    private static string ComputeCurrentSampleId(CalibSession s, double[] q6, double[] tcpW) => Sha256Hex(string.Create(CultureInfo.InvariantCulture, $"{s.Token}|{s.Kind}|{q6[0]:F6}|{q6[1]:F6}|{q6[2]:F6}|{q6[3]:F6}|{q6[4]:F6}|{q6[5]:F6}|{tcpW[0]:F4}|{tcpW[1]:F4}|{tcpW[2]:F4}"))[..16];
    private static string ExtractDaemonError(IpcEnvelopeDto env, string fb) { string ec = string.IsNullOrWhiteSpace(env.ErrorCode) ? fb : env.ErrorCode; return HmiSimOpTranslator.TryJsonString(env.Payload["detail"], out var det) && !string.IsNullOrWhiteSpace(det) ? $"{ec}:{det}" : ec; }
    private static bool IsHardPreconditionError(string ec, string full) => ec is "NOT_READY" or "MODE_FORBIDDEN" or "FAULT_LATCHED" or "BUSY" or "IO_ERROR" or "LOG_ERROR" or "INVALID_PAYLOAD" || full.Contains("cannot_overwrite_certified_active_tcp", StringComparison.OrdinalIgnoreCase);
    private static void CopyNum(JsonObject src, string sk, JsonObject dst, string dk) { if (HmiSimOpTranslator.TryJsonNumber(src[sk], out var v)) dst[dk] = v; }
    private static bool TryReadDoubles(JsonArray a, int len, out double[] v) { v = []; if (a.Count != len) return false; var r = new double[len]; for (int i = 0; i < len; i++) if (!HmiSimOpTranslator.TryJsonNumber(a[i], out r[i])) return false; v = r; return true; }
    private static bool TryReadUInt64(JsonNode? n, out ulong v) { v = 0UL; if (n is not JsonValue jv) return false; if (jv.TryGetValue<ulong>(out v)) return true; if (jv.TryGetValue<long>(out var l) && l >= 0) { v = (ulong)l; return true; } return false; }
    private static bool IsHex64(string? s) { if (s is not { Length: 64 }) return false; foreach (char c in s) if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false; return true; }
    private static bool IsSafeFrameId(string? id) { if (string.IsNullOrWhiteSpace(id) || id.Length > 64 || DosNames.Contains(id)) return false; foreach (char c in id) if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c is '_' or '-')) return false; return true; }
    private static string Sha256Hex(string text) => Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes(text))).ToLowerInvariant();
}
