using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;

namespace RobotHmi.Protocol;

public sealed record StagedWeldFrameDto(
    string FrameId,
    string Parent,
    double[] TransformParentToFrame16);

public sealed record StagedWeldSeamDto(
    string SeamId,
    string ReviewStatus,
    string FrameId,
    IReadOnlyList<double[]> PointsWpMm,
    IReadOnlyList<double[]> PointsBaseMm);

public sealed record StagedWeldUpstreamValidationDto(
    bool GeometryChecked,
    bool IkChecked,
    bool CollisionChecked);

public sealed record StagedWeldJobDto(
    bool HasStagedJob,
    string SourceKind,
    string JobId,
    string ContentHash,
    string ProjectId,
    string ScanAssetId,
    ulong ScanRevision,
    string Producer,
    string ProducerVersion,
    string WorkpieceFrameId,
    string RobotPackageId,
    string TcpId,
    int TotalSegments,
    int WeldSegments,
    int AcceptedSeamCount,
    int TorchPathCount,
    string WeaveOwnership,
    bool TrajectoryContainsWeave,
    StagedWeldUpstreamValidationDto UpstreamValidation,
    bool ControllerPreflightVerified,
    string JobState,
    string RunnerState,
    string WeldState,
    bool RecipeConfigured,
    string ActiveRecipeId,
    StagedWeldFrameDto? WorkpieceFrame,
    IReadOnlyList<StagedWeldSeamDto> Seams,
    bool GeometryTruncated);

public sealed record StagedWeldJobImportAckDto(
    string JobId,
    int TotalSegments,
    int WeldSegments,
    string ContentHash,
    ulong ScanRevision,
    bool UpstreamIkChecked,
    string WeaveOwnership,
    bool TrajectoryContainsWeave);

/// <summary>Fail-closed ipc/1.1 codec for GET_STAGED_WELD_JOB and IMPORT_WELD_JOB (ADR-013 / SDK v0.1.4).</summary>
public static class StagedWeldJobCodec
{
    public const int MaxStagedSeams = 64;
    public const int MaxPointsPerSeam = 256;
    public const int MaxTotalStagedPoints = 512;
    public const double MaxCoordMm = 1e6;
    private const int MaxImportPayloadBytes = IpcCodec.MaxMessageBytes - 1024;
    private const int MaxJsonDepth = 64;

    public static JsonObject? BuildImportWeldJobPayload(string? weldJobV01Json)
    {
        if (string.IsNullOrWhiteSpace(weldJobV01Json)) return null;
        string trimmed = weldJobV01Json.Length > 0 && weldJobV01Json[0] == '\uFEFF' ? weldJobV01Json[1..] : weldJobV01Json;
        if (trimmed.IndexOf('\0') >= 0 || Encoding.UTF8.GetByteCount(trimmed) > MaxImportPayloadBytes) return null;
        try
        {
            using (var doc = JsonDocument.Parse(trimmed, new JsonDocumentOptions { AllowTrailingCommas = false, CommentHandling = JsonCommentHandling.Disallow, MaxDepth = MaxJsonDepth }))
            {
                if (doc.RootElement.ValueKind != JsonValueKind.Object || HasDuplicateKeys(doc.RootElement, 0)) return null;
            }
            var node = JsonNode.Parse(trimmed, documentOptions: new JsonDocumentOptions { AllowTrailingCommas = false, CommentHandling = JsonCommentHandling.Disallow, MaxDepth = MaxJsonDepth });
            if (node is not JsonObject obj) return null;
            if (!TryReqStr(obj, "schema_version", out string schema) || schema != "weld-job/0.1") return null;
            var wrapped = new JsonObject { ["weld_job"] = obj };
            // Enforce byte budget AFTER System.Text.Json serialization (accounts for \uXXXX escaping bloat before SendRaw).
            if (Encoding.UTF8.GetByteCount(wrapped.ToJsonString()) > MaxImportPayloadBytes) return null;
            return wrapped;
        }
        catch { return null; }
    }

    public static StagedWeldJobImportAckDto? TryReadWeldJobImported(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p)) return null;
        if (!TryReqStr(p, "job_id", out string jobId) || string.IsNullOrWhiteSpace(jobId)) return null;
        if (!TryReqNonNegInt(p, "total_segments", out int totalSegs)) return null;
        if (!TryReqNonNegInt(p, "weld_segments", out int weldSegs) || weldSegs > totalSegs) return null;
        if (!TryReqStr(p, "content_hash", out string hash)) return null;
        if (!TryOptUlong(p, "scan_revision", 0UL, out ulong scanRev)) return null;
        if (!TryOptBool(p, "upstream_ik_checked", false, out bool upIk)) return null;
        if (!TryOptStr(p, "weave_ownership", "unspecified", out string weaveOwn) || !IsValidWeaveOwnership(weaveOwn)) return null;
        if (!TryOptBool(p, "trajectory_contains_weave", false, out bool trajWeave)) return null;
        return new(jobId, totalSegs, weldSegs, hash, scanRev, upIk, weaveOwn, trajWeave);
    }

    public static StagedWeldJobDto? TryReadStagedWeldJob(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p)) return null;
        if (!TryReqBool(p, "has_staged_job", out bool hasStaged)) return null;
        if (!TryReqStr(p, "source_kind", out string srcKind) || srcKind is not ("NONE" or "WELD_JOB_V01" or "CONTINUOUS_WELD_JOB")) return null;
        if (!TryReqStr(p, "job_id", out string jobId)) return null;
        if (!TryReqStr(p, "content_hash", out string hash)) return null;
        if (!TryOptStr(p, "project_id", "", out string projectId)) return null;
        if (!TryOptStr(p, "scan_asset_id", "", out string scanAssetId)) return null;
        if (!TryOptUlong(p, "scan_revision", 0UL, out ulong scanRev)) return null;
        if (!TryOptStr(p, "producer", "", out string producer)) return null;
        if (!TryOptStr(p, "producer_version", "", out string producerVer)) return null;
        if (!TryOptStr(p, "workpiece_frame_id", "", out string wpFrameId)) return null;
        if (!TryOptStr(p, "robot_package_id", "", out string robotPkgId)) return null;
        if (!TryOptStr(p, "tcp_id", "", out string tcpId)) return null;
        if (!TryReqNonNegInt(p, "total_segments", out int totalSegs)) return null;
        if (!TryReqNonNegInt(p, "weld_segments", out int weldSegs) || weldSegs > totalSegs) return null;
        if (!TryOptNonNegInt(p, "accepted_seam_count", 0, out int accSeams)) return null;
        if (!TryOptNonNegInt(p, "torch_path_count", 0, out int torchCount)) return null;
        if (!TryOptStr(p, "weave_ownership", "unspecified", out string weaveOwn) || !IsValidWeaveOwnership(weaveOwn)) return null;
        if (!TryOptBool(p, "trajectory_contains_weave", false, out bool trajWeave)) return null;
        if (!TryReqBool(p, "controller_preflight_verified", out bool preflightOk)) return null;
        if (!TryReqStr(p, "job_state", out string jobState) || string.IsNullOrWhiteSpace(jobState)) return null;
        if (!TryReqStr(p, "runner_state", out string runnerState) || string.IsNullOrWhiteSpace(runnerState)) return null;
        if (!TryReqStr(p, "weld_state", out string weldState) || !IsValidWeldState(weldState)) return null;
        if (!TryReqBool(p, "recipe_configured", out bool recCfg)) return null;
        if (!TryOptStr(p, "active_recipe_id", "", out string recId)) return null;
        if (!TryOptBool(p, "geometry_truncated", false, out bool truncated)) return null;

        bool gChk = false, ikChk = false, colChk = false;
        if (p.TryGetPropertyValue("upstream_validation", out var uvNode))
        {
            if (uvNode is not JsonObject uvo) return null;
            if (!TryReqBool(uvo, "geometry_checked", out gChk) ||
                !TryReqBool(uvo, "ik_checked", out ikChk) ||
                !TryReqBool(uvo, "collision_checked", out colChk)) return null;
        }

        StagedWeldFrameDto? wpFrame = null;
        if (p.TryGetPropertyValue("workpiece_frame", out var wfNode) && wfNode is not null)
        {
            if (wfNode is not JsonObject wfo) return null;
            if (!TryReqStr(wfo, "frame_id", out string fid) || !ScanSupervisionFormatter.IsSafeNonBaseId(fid, allowBase: false)) return null;
            if (!TryReqStr(wfo, "parent", out string parent) || parent != "base") return null;
            if (!TryReadFiniteDoubleArray(wfo["transform_parent_to_frame"], 16, out double[] tf16) ||
                !Workcell6dSupervisionFormatter.IsValidRigid16(tf16)) return null;
            wpFrame = new(fid, parent, tf16);
        }

        if (!p.TryGetPropertyValue("seams", out var seamsNode) || seamsNode is not JsonArray sa || sa.Count > MaxStagedSeams) return null;
        var seams = new List<StagedWeldSeamDto>(sa.Count);
        int totalPts = 0;
        foreach (var item in sa)
        {
            if (item is not JsonObject so) return null;
            if (!TryReqStr(so, "seam_id", out string sid) || string.IsNullOrWhiteSpace(sid)) return null;
            if (!TryOptStr(so, "review_status", "", out string rev)) return null;
            if (!TryOptStr(so, "frame_id", "", out string sfid)) return null;
            if (!TryReadPointList(so, "points_wp_mm", out var ptsWp) ||
                !TryReadPointList(so, "points_base_mm", out var ptsBase)) return null;
            int seamPts = Math.Max(ptsWp.Count, ptsBase.Count);
            if ((totalPts += seamPts) > MaxTotalStagedPoints) return null;
            seams.Add(new(sid, rev, sfid, ptsWp, ptsBase));
        }

        // Cross-field consistency invariants (fail-closed on contradictory controller payloads)
        if (!hasStaged)
        {
            if (srcKind != "NONE" || jobId.Length != 0 || preflightOk || totalSegs != 0 || weldSegs != 0 || wpFrame is not null || seams.Count != 0)
                return null;
        }
        else
        {
            if (srcKind == "NONE" || string.IsNullOrWhiteSpace(jobId)) return null;
        }

        return new(
            hasStaged, srcKind, jobId, hash, projectId, scanAssetId, scanRev, producer, producerVer,
            wpFrameId, robotPkgId, tcpId, totalSegs, weldSegs, accSeams, torchCount, weaveOwn, trajWeave,
            new(gChk, ikChk, colChk), preflightOk, jobState, runnerState, weldState, recCfg, recId,
            wpFrame, seams, truncated);
    }

    private static bool IsValidWeaveOwnership(string s) => s is "unspecified" or "none" or "upstream_preexpanded" or "controller_parametric";
    private static bool IsValidWeldState(string s) => s is "IDLE" or "PREFLOW" or "IGNITING" or "ARC_ACTIVE" or "CRATER_FILL" or "POSTFLOW" or "FAULT_LATCHED";
    private static bool IsPayloadOk(JsonObject p) => !p.ContainsKey("ok") || (TryReqBool(p, "ok", out bool ok) && ok);

    private static bool HasDuplicateKeys(JsonElement el, int depth)
    {
        if (depth > MaxJsonDepth) return true;
        if (el.ValueKind == JsonValueKind.Object)
        {
            var seen = new HashSet<string>(StringComparer.Ordinal);
            foreach (var prop in el.EnumerateObject())
            {
                if (!seen.Add(prop.Name) || HasDuplicateKeys(prop.Value, depth + 1)) return true;
            }
        }
        else if (el.ValueKind == JsonValueKind.Array)
        {
            foreach (var item in el.EnumerateArray()) if (HasDuplicateKeys(item, depth + 1)) return true;
        }
        return false;
    }

    private static bool TryReadPointList(JsonObject so, string key, out IReadOnlyList<double[]> pts)
    {
        pts = [];
        if (!so.TryGetPropertyValue(key, out var node)) return true;
        if (node is not JsonArray arr || arr.Count > MaxPointsPerSeam) return false;
        var list = new List<double[]>(arr.Count);
        foreach (var pt in arr)
        {
            if (!TryReadFiniteDoubleArray(pt, 3, out double[] xyz)) return false;
            if (Math.Abs(xyz[0]) > MaxCoordMm || Math.Abs(xyz[1]) > MaxCoordMm || Math.Abs(xyz[2]) > MaxCoordMm) return false;
            list.Add(xyz);
        }
        pts = list;
        return true;
    }

    private static bool TryReadFiniteDoubleArray(JsonNode? node, int expectedLen, out double[] arr)
    {
        arr = [];
        if (node is not JsonArray ja || ja.Count != expectedLen) return false;
        var res = new double[expectedLen];
        for (int i = 0; i < expectedLen; i++)
        {
            if (!TryFiniteDouble(ja[i], out double d)) return false;
            res[i] = d;
        }
        arr = res;
        return true;
    }

    private static bool TryFiniteDouble(JsonNode? n, out double v)
    {
        v = 0;
        if (n is not JsonValue jv) return false;
        bool ok = jv.TryGetValue(out JsonElement je)
            ? (je.ValueKind == JsonValueKind.Number && je.TryGetDouble(out v))
            : (jv.TryGetValue(out v) || (jv.TryGetValue(out float fv) && double.IsFinite(v = fv)) ||
               (jv.TryGetValue(out decimal dm) && double.IsFinite(v = (double)dm)) ||
               (TryLong(n, out long lv) && double.IsFinite(v = lv)) ||
               (IpcCodec.TryUlong(n, out ulong ul) && double.IsFinite(v = ul)));
        return ok && double.IsFinite(v);
    }

    private static bool TryLong(JsonNode? n, out long v)
    {
        v = 0;
        if (n is not JsonValue jv) return false;
        return jv.TryGetValue(out JsonElement je)
            ? (je.ValueKind == JsonValueKind.Number && je.TryGetInt64(out v))
            : (jv.TryGetValue(out v) || (jv.TryGetValue(out int iv) && (v = iv) == iv) || (jv.TryGetValue(out uint uv) && (v = uv) == uv) ||
               (jv.TryGetValue(out short sv) && (v = sv) == sv) || (jv.TryGetValue(out ushort us) && (v = us) == us) ||
               (jv.TryGetValue(out sbyte sb) && (v = sb) == sb) || (jv.TryGetValue(out byte bv) && (v = bv) == bv) ||
               (jv.TryGetValue(out ulong ul) && ul <= long.MaxValue && (v = (long)ul) >= 0));
    }

    private static bool TryReqStr(JsonObject o, string k, out string s)
    { s = ""; return o.TryGetPropertyValue(k, out var n) && n is JsonValue v && v.TryGetValue<string>(out var sv) && sv is not null && (s = sv) is not null; }
    private static bool TryOptStr(JsonObject o, string k, string def, out string s)
    { s = def; if (!o.ContainsKey(k)) return true; return TryReqStr(o, k, out s); }
    private static bool TryReqBool(JsonObject o, string k, out bool b)
    { b = false; return o.TryGetPropertyValue(k, out var n) && n is JsonValue v && v.TryGetValue(out b); }
    private static bool TryOptBool(JsonObject o, string k, bool def, out bool b)
    { b = def; if (!o.ContainsKey(k)) return true; return TryReqBool(o, k, out b); }
    private static bool TryReqNonNegInt(JsonObject o, string k, out int i)
    { i = 0; return o.TryGetPropertyValue(k, out var n) && TryLong(n, out long lv) && lv is >= 0 and <= int.MaxValue && (i = (int)lv) >= 0; }
    private static bool TryOptNonNegInt(JsonObject o, string k, int def, out int i)
    { i = def; if (!o.ContainsKey(k)) return true; return TryReqNonNegInt(o, k, out i); }
    private static bool TryOptUlong(JsonObject o, string k, ulong def, out ulong u)
    { u = def; if (!o.ContainsKey(k)) return true; return IpcCodec.TryUlong(o[k], out u); }
}
