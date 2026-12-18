using System.Text.Json.Nodes;
using RobotHmi.Protocol;

namespace RobotHmi.MockServer;

public sealed partial class DeterministicMockCellState
{
    private bool _hasStagedWeldJob;
    private string _stagedJobId = "", _stagedHash = "", _stagedProjectId = "", _stagedScanAssetId = "";
    private string _stagedProducer = "", _stagedProducerVer = "", _stagedWpFrameId = "", _stagedRobotPkg = "", _stagedTcpId = "";
    private string _stagedWeaveOwn = "unspecified";
    private ulong _stagedScanRev;
    private int _stagedWeldSegs, _stagedAcceptedSeams, _stagedTorchCount;
    private bool _stagedTrajWeave, _stagedUpGeom, _stagedUpIk, _stagedUpCol;
    private double[]? _stagedTf16;
    private readonly List<(string SeamId, string Review, string FrameId, List<double[]> PtsWp, List<double[]> PtsBase)> _stagedSeams = [];

    private void ClearStagedWeldJob(bool resetJobState)
    {
        _hasStagedWeldJob = false;
        _stagedJobId = _stagedHash = _stagedProjectId = _stagedScanAssetId = _stagedProducer = _stagedProducerVer = _stagedWpFrameId = _stagedRobotPkg = _stagedTcpId = "";
        _stagedWeaveOwn = "unspecified";
        _stagedScanRev = 0; _stagedWeldSegs = _stagedAcceptedSeams = _stagedTorchCount = 0;
        _stagedTrajWeave = _stagedUpGeom = _stagedUpIk = _stagedUpCol = false;
        _stagedTf16 = null;
        _stagedSeams.Clear();
        if (resetJobState) { _jobState = "EMPTY"; _jobId = ""; _totSeg = 0; _curSeg = 0; }
    }

    private IpcEnvelopeDto HandleImportWeldJob(JsonObject p, Func<string, JsonObject, IpcEnvelopeDto> Ok, Func<string, string, IpcEnvelopeDto> Err)
    {
        if (!_configured) return Err("NOT_READY", "unconfigured");
        if (IsMotionBlocked()) return Err("FAULT_LATCHED", "FAULT_LATCHED");
        if (_runnerState != "IDLE" || _jobState is "RUNNING" or "PAUSING" or "PAUSED" or "STOPPING")
            return Err("BUSY", "motion_or_job_active");
        ClearStagedWeldJob(resetJobState: true);

        if (p["weld_job"] is not JsonObject wj) return Err("INVALID_PAYLOAD", "missing_weld_job");
        if (Str(wj, "schema_version", "") != "weld-job/0.1") return Err("PREFLIGHT_FAILED", "unsupported_schema_version");
        string jid = Str(wj, "job_id", "");
        if (string.IsNullOrWhiteSpace(jid)) return Err("INVALID_PAYLOAD", "missing_job_id");

        if (wj["workpiece_frame"] is not JsonObject wfo) return Err("INVALID_PAYLOAD", "missing_workpiece_frame");
        string wpFid = Str(wfo, "frame_id", ""), wpParent = Str(wfo, "parent", "");
        if (!ScanSupervisionFormatter.IsSafeNonBaseId(wpFid, allowBase: false) || wpParent != "base")
            return Err("PREFLIGHT_FAILED", "unsupported_workpiece_frame");
        if (!TryReadMockTf16(wfo["transform_parent_to_frame"], out double[] tf) || !Workcell6dSupervisionFormatter.IsValidRigid16(tf))
            return Err("INVALID_PAYLOAD", "invalid_transform");

        if (wj["seams"] is not JsonArray sa || sa.Count == 0 || sa.Count > StagedWeldJobCodec.MaxStagedSeams)
            return Err("INVALID_PAYLOAD", "seams_invalid_count");
        var parsedSeams = new List<(string, string, string, List<double[]>, List<double[]>)>(sa.Count);
        int totalPts = 0;
        foreach (var sn in sa)
        {
            if (sn is not JsonObject so) return Err("INVALID_PAYLOAD", "malformed_seam");
            string sid = Str(so, "seam_id", ""), rev = Str(so, "review_status", "");
            if (string.IsNullOrWhiteSpace(sid) || rev != "accepted") return Err("PREFLIGHT_FAILED", "seam_not_accepted");
            if (so["geometry"] is not JsonObject go || go["points"] is not JsonArray pts || pts.Count < 2 || pts.Count > StagedWeldJobCodec.MaxPointsPerSeam)
                return Err("INVALID_PAYLOAD", "invalid_seam_geometry");
            if ((totalPts += pts.Count) > StagedWeldJobCodec.MaxTotalStagedPoints) return Err("INVALID_PAYLOAD", "too_many_seam_points");
            string gfid = go.ContainsKey("frame_id") ? Str(go, "frame_id", "") : wpFid;
            if (gfid != wpFid && gfid != "base") return Err("PREFLIGHT_FAILED", "unsupported_seam_frame");
            bool isBase = gfid == "base";
            var wpList = new List<double[]>(pts.Count); var baseList = new List<double[]>(pts.Count);
            foreach (var pt in pts)
            {
                if (pt is not JsonArray pa || pa.Count != 3 || !NumNode(pa[0], out double x) || !NumNode(pa[1], out double y) || !NumNode(pa[2], out double z) ||
                    Math.Abs(x) > StagedWeldJobCodec.MaxCoordMm || Math.Abs(y) > StagedWeldJobCodec.MaxCoordMm || Math.Abs(z) > StagedWeldJobCodec.MaxCoordMm)
                    return Err("INVALID_PAYLOAD", "invalid_seam_point");
                if (isBase)
                {
                    baseList.Add([x, y, z]);
                    // Exact SE(3) inverse: p_wp = R^T * (p_base - t)
                    double dx = x - tf[3], dy = y - tf[7], dz = z - tf[11];
                    wpList.Add([tf[0] * dx + tf[4] * dy + tf[8] * dz, tf[1] * dx + tf[5] * dy + tf[9] * dz, tf[2] * dx + tf[6] * dy + tf[10] * dz]);
                }
                else
                {
                    wpList.Add([x, y, z]);
                    baseList.Add([tf[0] * x + tf[1] * y + tf[2] * z + tf[3], tf[4] * x + tf[5] * y + tf[6] * z + tf[7], tf[8] * x + tf[9] * y + tf[10] * z + tf[11]]);
                }
            }
            parsedSeams.Add((sid, rev, gfid, wpList, baseList));
        }

        if (wj["torch_path"] is not JsonObject tpo || tpo["samples"] is not JsonArray tsa || tsa.Count < 2)
            return Err("INVALID_PAYLOAD", "invalid_torch_path");
        int torchCount = tsa.Count;
        // JobManager creates approach seg 0 + (N - 1) waypoint transitions = N total segments.
        int totalSegs = torchCount;
        int weldSegs = 0;
        for (int i = 0; i < tsa.Count - 1; i++)
        {
            bool aApp = tsa[i] is JsonObject s0 && Bool(s0, "approach", false);
            bool aRet = tsa[i] is JsonObject s0r && Bool(s0r, "retract", false);
            bool bApp = tsa[i + 1] is JsonObject s1 && Bool(s1, "approach", false);
            bool bRet = tsa[i + 1] is JsonObject s1r && Bool(s1r, "retract", false);
            if (!aApp && !aRet && !bApp && !bRet) weldSegs++;
        }

        string weaveOwn = wj.ContainsKey("weave_ownership") ? Str(wj, "weave_ownership", "") : "unspecified";
        if (weaveOwn is not ("unspecified" or "none" or "upstream_preexpanded" or "controller_parametric"))
            return Err("INVALID_PAYLOAD", "invalid_weave_ownership");
        var prov = wj["source_provenance"] as JsonObject;
        var val = wj["validation"] as JsonObject;
        var reqs = wj["robot_requirements"] as JsonObject;

        _hasStagedWeldJob = true;
        _stagedJobId = _jobId = jid; _jobState = "PREFLIGHT_OK"; _totSeg = totalSegs; _curSeg = 0;
        _stagedHash = prov is not null ? Str(prov, "content_hash", "") : "";
        _stagedProjectId = prov is not null ? Str(prov, "project_id", "") : "";
        _stagedScanAssetId = prov is not null ? Str(prov, "scan_asset_id", "") : "";
        _stagedScanRev = prov is not null ? U64(prov, "scan_revision", 0) : 0;
        _stagedProducer = prov is not null ? Str(prov, "producer", "") : "";
        _stagedProducerVer = prov is not null ? Str(prov, "producer_version", "") : "";
        _stagedWpFrameId = wpFid;
        _stagedRobotPkg = reqs is not null ? Str(reqs, "robot_package_id", _modelId) : _modelId;
        _stagedTcpId = reqs is not null ? Str(reqs, "tcp_id", _tcpId) : _tcpId;
        _stagedWeldSegs = weldSegs;
        _stagedAcceptedSeams = parsedSeams.Count;
        _stagedTorchCount = torchCount;
        _stagedWeaveOwn = weaveOwn;
        _stagedTrajWeave = Bool(wj, "trajectory_contains_weave", false);
        _stagedUpGeom = val is not null && Bool(val, "geometry_checked", false);
        _stagedUpIk = val is not null && Bool(val, "ik_checked", false);
        _stagedUpCol = val is not null && Bool(val, "collision_checked", false);
        _stagedTf16 = tf;
        _stagedSeams.AddRange(parsedSeams);

        return Ok("WELD_JOB_IMPORTED", new JsonObject
        {
            ["job_id"] = _stagedJobId, ["total_segments"] = _totSeg, ["weld_segments"] = _stagedWeldSegs,
            ["content_hash"] = _stagedHash, ["scan_revision"] = _stagedScanRev, ["upstream_ik_checked"] = _stagedUpIk,
            ["weave_ownership"] = _stagedWeaveOwn, ["trajectory_contains_weave"] = _stagedTrajWeave
        });
    }

    private JsonObject BuildStagedWeldJobPayload()
    {
        bool staged = _configured && _hasStagedWeldJob && _jobState != "EMPTY" && _jobId == _stagedJobId;
        bool preflightOk = staged && !IsMotionBlocked() && _runnerState != "FAULT_LATCHED" && _jobState is "PREFLIGHT_OK" or "RUNNING" or "PAUSING" or "PAUSED" or "COMPLETED";
        JsonNode? wfNode = null;
        var seamsArr = new JsonArray();
        if (staged && _stagedTf16 is not null)
        {
            var tfArr = new JsonArray(); foreach (double v in _stagedTf16) tfArr.Add(v);
            wfNode = new JsonObject { ["frame_id"] = _stagedWpFrameId, ["parent"] = "base", ["transform_parent_to_frame"] = tfArr };
            foreach (var sm in _stagedSeams)
            {
                var wpA = new JsonArray(); foreach (var pt in sm.PtsWp) wpA.Add(Arr3(pt[0], pt[1], pt[2]));
                var bsA = new JsonArray(); foreach (var pt in sm.PtsBase) bsA.Add(Arr3(pt[0], pt[1], pt[2]));
                seamsArr.Add(new JsonObject { ["seam_id"] = sm.SeamId, ["review_status"] = sm.Review, ["frame_id"] = sm.FrameId, ["points_wp_mm"] = wpA, ["points_base_mm"] = bsA });
            }
        }
        return new JsonObject
        {
            ["has_staged_job"] = staged, ["source_kind"] = staged ? "WELD_JOB_V01" : "NONE",
            ["job_id"] = staged ? _stagedJobId : "", ["content_hash"] = staged ? _stagedHash : "",
            ["project_id"] = staged ? _stagedProjectId : "", ["scan_asset_id"] = staged ? _stagedScanAssetId : "",
            ["scan_revision"] = staged ? _stagedScanRev : 0UL, ["producer"] = staged ? _stagedProducer : "",
            ["producer_version"] = staged ? _stagedProducerVer : "", ["workpiece_frame_id"] = staged ? _stagedWpFrameId : "",
            ["robot_package_id"] = staged ? _stagedRobotPkg : "", ["tcp_id"] = staged ? _stagedTcpId : "",
            ["total_segments"] = staged ? _totSeg : 0, ["weld_segments"] = staged ? _stagedWeldSegs : 0,
            ["accepted_seam_count"] = staged ? _stagedAcceptedSeams : 0, ["torch_path_count"] = staged ? _stagedTorchCount : 0,
            ["weave_ownership"] = staged ? _stagedWeaveOwn : "unspecified", ["trajectory_contains_weave"] = staged && _stagedTrajWeave,
            ["upstream_validation"] = new JsonObject { ["geometry_checked"] = staged && _stagedUpGeom, ["ik_checked"] = staged && _stagedUpIk, ["collision_checked"] = staged && _stagedUpCol },
            ["controller_preflight_verified"] = preflightOk, ["job_state"] = _jobState, ["runner_state"] = _runnerState,
            ["weld_state"] = _arcCmd ? "ARC_ACTIVE" : (_postflow ? "POSTFLOW" : "IDLE"),
            ["recipe_configured"] = !string.IsNullOrWhiteSpace(_activeRecipeId), ["active_recipe_id"] = _activeRecipeId,
            ["workpiece_frame"] = wfNode, ["seams"] = seamsArr, ["geometry_truncated"] = false
        };
    }

    private static bool TryReadMockTf16(JsonNode? n, out double[] tf)
    {
        tf = new double[16];
        if (n is not JsonArray a) return false;
        if (a.Count == 16)
        {
            for (int i = 0; i < 16; i++) if (!NumNode(a[i], out tf[i])) return false;
            return true;
        }
        if (a.Count == 4)
        {
            for (int r = 0; r < 4; r++)
            {
                if (a[r] is not JsonArray row || row.Count != 4) return false;
                for (int c = 0; c < 4; c++) if (!NumNode(row[c], out tf[r * 4 + c])) return false;
            }
            return true;
        }
        return false;
    }
}
