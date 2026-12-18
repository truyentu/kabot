using System.Text.Json.Nodes;
using RobotHmi.Scene3D.Avalonia;
using RobotHmi.Scene3D.Core;
using RobotHmi.Studio.Bridge;

namespace RobotHmi.Studio.Olp;

public sealed record CadSeamCandidateDto(
    string SeamId, string JointKind, double LengthMm, double OpennessDeg, bool IsAccessible,
    double Confidence, IReadOnlyList<Vec3d> PointsWpMm, Vec3d SurfaceNormalWp);

public sealed record CadExtractionResultDto(
    bool Ok, string ProposalId, string AssemblyId, string WorkpieceFrameId,
    int TotalCandidates, int AccessibleCount, int OccludedCount,
    IReadOnlyList<CadSeamCandidateDto> Seams, string ErrorDetail);

/// <summary>
/// Studio CAD-to-Seam OLP workflow: loads .stl strictly via RobotPackageAndMeshLoader (sandboxed, <= 65,536 triangles),
/// pushes workpiece mesh & extracted seam trails to AvaloniaScene3DViewportControl, and drives
/// EXTRACT_CAD_WELD_SEAMS -> REVIEW_CAD_SEAM_PROPOSALS -> PLAN_MULTISEAM_WELD_JOB -> OPTIMIZE_RTCP_WELD_JOB.
/// </summary>
public sealed class CadToSeamOlpWorkflow
{
    private readonly Scene3DFrameBuilder _sceneBuilder;
    private readonly AvaloniaScene3DViewportControl? _viewport;
    private readonly object _sceneSyncLock;
    private readonly HashSet<string> _ownedSeamIds = new(StringComparer.Ordinal);
    private string? _activeWpNodeId, _wpMeshKey;
    private TriangleMesh3D? _loadedMesh;
    private RigidTransform3d _wpLocalPose = RigidTransform3d.Identity;
    private Vec3d _wpHalfExtents = Vec3d.Zero; private WorkpieceAttachmentFrame _wpAttachment = WorkpieceAttachmentFrame.WorldBase;
    private WeldStudioDisplayMeshDto? _loadedDisplayMesh;
    private IReadOnlyList<CadSeamCandidateDto> _extractedSeams = [];

    public TriangleMesh3D? LoadedCadMesh { get { lock (_sceneSyncLock) return _loadedMesh; } }
    public RigidTransform3d WorkpiecePoseBase { get { lock (_sceneSyncLock) return CurrentWpPoseLocked(); } }
    public RigidTransform3d WorkpieceLocalPose { get { lock (_sceneSyncLock) return _wpLocalPose; } }
    public WorkpieceAttachmentFrame WorkpieceAttachmentMode { get { lock (_sceneSyncLock) return _wpAttachment; } }
    public WeldStudioDisplayMeshDto? LoadedDisplayMesh { get { lock (_sceneSyncLock) return _loadedDisplayMesh; } }
    public IReadOnlyList<CadSeamCandidateDto> ExtractedSeams { get { lock (_sceneSyncLock) return _extractedSeams; } }

    public CadToSeamOlpWorkflow(Scene3DFrameBuilder? sceneBuilder = null, AvaloniaScene3DViewportControl? viewport = null, object? sceneSyncLock = null)
    { _sceneBuilder = sceneBuilder ?? new Scene3DFrameBuilder(); _viewport = viewport; _sceneSyncLock = sceneSyncLock ?? new object(); }

    public TriangleMesh3D LoadWorkpieceStl(string sandboxRootDir, string relativeStlPath, string meshKey = "cad_workpiece") =>
        LoadWorkpieceStl(sandboxRootDir, relativeStlPath, RigidTransform3d.Identity, meshKey);

    public TriangleMesh3D LoadWorkpieceStl(string sandboxRootDir, string relativeStlPath, RigidTransform3d tLocalWorkpiece, string meshKey = "cad_workpiece", string nodeId = "cad:workpiece", WorkpieceAttachmentFrame attachmentFrame = WorkpieceAttachmentFrame.WorldBase)
    {
        if (!tLocalWorkpiece.IsFinite || !tLocalWorkpiece.R.IsOrthonormal(1e-4) || !Enum.IsDefined(attachmentFrame)) throw new InvalidDataException("Workpiece pose must be finite orthonormal SE(3).");
        if (string.IsNullOrWhiteSpace(meshKey) || string.IsNullOrWhiteSpace(nodeId) || !nodeId.StartsWith("cad:", StringComparison.Ordinal)) throw new ArgumentException("meshKey required and nodeId must start with 'cad:'.");
        var mesh = RobotPackageAndMeshLoader.LoadStl(sandboxRootDir, relativeStlPath, meshKey);
        ApplyWorkpiece(mesh, tLocalWorkpiece, meshKey, nodeId, null, attachmentFrame);
        return mesh;
    }

    public WeldStudioDisplayMeshDto LoadWeldStudioDisplayMesh(string sandboxRootDir, string relativeManifestPath, RigidTransform3d? tWorldRobotBase = null)
    { var dto = WeldStudioDisplayMeshLoader.Load(sandboxRootDir, relativeManifestPath, tWorldRobotBase); ApplyWorkpiece(dto.Mesh, dto.TBaseWorkpiece, dto.MeshKey, dto.NodeId, dto, WorkpieceAttachmentFrame.WorldBase); return dto; }

    public bool SetWorkpieceAttachment(WorkpieceAttachmentFrame frame, FkResult3D? currentFk = null, RobotKinematicsModel3D? activeModel = null, RigidTransform3d? explicitLocalPose = null, bool syncViewport = true)
    {
        if (!Enum.IsDefined(frame)) return false;
        bool hasPos = activeModel is not null && (activeModel.Positioner?.Configured == true || activeModel.ExtDof > activeModel.ExtTrackCount);
        bool validFk = currentFk is { } fk && fk.WorldWorkpiece.IsFinite && fk.WorldWorkpiece.R.IsOrthonormal(1e-4) && fk.WorldWorkpiece.P.Length <= 1e6;
        lock (_sceneSyncLock)
        {
            if (_loadedMesh is null || _activeWpNodeId is null || _wpMeshKey is null || (frame == WorkpieceAttachmentFrame.PositionerFaceplate && !hasPos)) return false;
            RigidTransform3d nextLocal;
            if (explicitLocalPose is { } ov) { if (!ov.IsFinite || !ov.R.IsOrthonormal(1e-4) || ov.P.Length > 1e6) return false; nextLocal = ov; }
            else if (frame == _wpAttachment) return true;
            else if (!validFk) return false;
            else nextLocal = frame == WorkpieceAttachmentFrame.PositionerFaceplate ? currentFk!.WorldWorkpiece.Inverse().Multiply(_wpLocalPose) : currentFk!.WorldWorkpiece.Multiply(_wpLocalPose);
            try { _sceneBuilder.SetAttachedWorkpiece(_activeWpNodeId, _wpMeshKey, nextLocal, _wpHalfExtents, frame, _wpMeshKey); } catch (InvalidDataException) { return false; }
            _wpAttachment = frame; _wpLocalPose = nextLocal;
            if (syncViewport) { var snap = _sceneBuilder.BuildDiffSnapshot(DigitalTwinSilSyncService.NextSceneRevision(_sceneBuilder), DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()); _viewport?.SyncSceneGraph(in snap); }
            return true;
        }
    }
    public void ClearWorkpiece() { lock (_sceneSyncLock) { if (_activeWpNodeId is null) return; _sceneBuilder.ClearAttachedWorkpiece(_activeWpNodeId); _activeWpNodeId = _wpMeshKey = null; _loadedMesh = null; _loadedDisplayMesh = null; _wpLocalPose = RigidTransform3d.Identity; _wpHalfExtents = Vec3d.Zero; _wpAttachment = WorkpieceAttachmentFrame.WorldBase; var snap = _sceneBuilder.BuildDiffSnapshot(DigitalTwinSilSyncService.NextSceneRevision(_sceneBuilder), DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()); _viewport?.SyncSceneGraph(in snap); } }
    private RigidTransform3d CurrentWpPoseLocked() => _wpAttachment == WorkpieceAttachmentFrame.PositionerFaceplate ? DigitalTwinSilSyncService.GetSharedWorkpieceFrame(_sceneBuilder).Multiply(_wpLocalPose) : _wpLocalPose;
    private void ApplyWorkpiece(TriangleMesh3D mesh, RigidTransform3d tBaseWp, string meshKey, string nodeId, WeldStudioDisplayMeshDto? disp, WorkpieceAttachmentFrame attachmentFrame)
    {
        var maxAbs = new Vec3d(Math.Max(Math.Abs(mesh.BoundsMinMm.X), Math.Abs(mesh.BoundsMaxMm.X)), Math.Max(Math.Abs(mesh.BoundsMinMm.Y), Math.Abs(mesh.BoundsMaxMm.Y)), Math.Max(Math.Abs(mesh.BoundsMinMm.Z), Math.Abs(mesh.BoundsMaxMm.Z)));
        lock (_sceneSyncLock)
        {
            _sceneBuilder.SetAttachedWorkpiece(nodeId, meshKey, tBaseWp, maxAbs, attachmentFrame, meshKey);
            if (_activeWpNodeId is not null && !string.Equals(_activeWpNodeId, nodeId, StringComparison.Ordinal)) _sceneBuilder.ClearAttachedWorkpiece(_activeWpNodeId);
            _loadedMesh = mesh; _activeWpNodeId = nodeId; _wpMeshKey = meshKey; _wpLocalPose = tBaseWp; _wpHalfExtents = maxAbs; _wpAttachment = attachmentFrame; _loadedDisplayMesh = disp; _viewport?.RegisterCadMesh(meshKey, mesh);
            var snap = _sceneBuilder.BuildDiffSnapshot(DigitalTwinSilSyncService.NextSceneRevision(_sceneBuilder), DateTimeOffset.UtcNow.ToUnixTimeMilliseconds());
            _viewport?.SyncSceneGraph(in snap);
        }
    }

    public CadExtractionResultDto ExtractAndDisplaySeams(
        StudioDaemonSession session, string workpieceFrameId, string cadPreset = "gusset_box",
        double cadScale = 0.30, double minSeamLengthMm = 8.0, double minOpennessDeg = 35.0)
    {
        ArgumentNullException.ThrowIfNull(session);
        var res = session.ExtractCadWeldSeams(workpieceFrameId, cadPreset, cadScale, minSeamLengthMm, minOpennessDeg, onlyAccessible: false);
        if (!res.Ok || res.Envelope is null)
            return new(false, "", "", workpieceFrameId, 0, 0, 0, [], $"{res.ErrorCode}:{res.Detail}");

        var pl = res.Envelope.Payload;
        if (!TryStr(pl, "proposal_id", out string pid) ||
            !TryOptStr(pl, "assembly_id", out string asm) ||
            !TryOptInt(pl, "total_candidates", out int tot) ||
            !TryOptInt(pl, "accessible_count", out int acc) ||
            !TryOptInt(pl, "occluded_count", out int occ) ||
            !TryParseSeamCandidates(pl["seams"] as JsonArray, out var seams))
            return new(false, "", "", workpieceFrameId, 0, 0, 0, [], "MALFORMED_CAD_SEAM_RESPONSE");

        lock (_sceneSyncLock)
        {
            _extractedSeams = seams;
            foreach (var oldSid in _ownedSeamIds) { _sceneBuilder.AddWeldSeamTrail(new WeldSeamTrail3D(oldSid, workpieceFrameId, [], false, null)); _sceneBuilder.RemoveNode($"seam:{oldSid}"); }
            _ownedSeamIds.Clear();
            var wpPose = CurrentWpPoseLocked();
            bool applyPose = !string.Equals(workpieceFrameId, "base", StringComparison.Ordinal) && !wpPose.ApproxEquals(RigidTransform3d.Identity, 1e-9, 1e-9);
            foreach (var s in seams)
            {
                var pts = applyPose ? s.PointsWpMm.Select(p => wpPose.TransformPoint(p)).ToList() : s.PointsWpMm;
                _sceneBuilder.AddWeldSeamTrail(new WeldSeamTrail3D(s.SeamId, applyPose ? "base" : workpieceFrameId, pts, false, s.SeamId));
                _ownedSeamIds.Add(s.SeamId);
            }
            var snap = _sceneBuilder.BuildDiffSnapshot(DigitalTwinSilSyncService.NextSceneRevision(_sceneBuilder), DateTimeOffset.UtcNow.ToUnixTimeMilliseconds());
            _viewport?.SyncSceneGraph(in snap);
        }
        return new(true, pid, asm, workpieceFrameId, tot, acc, occ, seams, "");
    }

    public StudioCommandResult AcceptAccessibleSeamsAndPlanMultiSeam(
        StudioDaemonSession session, string proposalId, string jobId,
        IReadOnlyList<string> selectedSeamIds, double travelSpeedMmS = 65.0)
    {
        ArgumentNullException.ThrowIfNull(session);
        var rev = session.ReviewCadSeamProposals(proposalId, "accept", selectedSeamIds);
        if (!rev.Ok) return rev;
        return session.PlanMultiSeamWeldJob(jobId, "OPTIMAL_TSP", 55.0, 22.0, 180, travelSpeedMmS);
    }

    public StudioCommandResult OptimizeSingleSeamRtcp(StudioDaemonSession session, string jobId, CadSeamCandidateDto seam, double travelSpeedMmS = 45.0)
    {
        ArgumentNullException.ThrowIfNull(session);
        ArgumentNullException.ThrowIfNull(seam);
        var pts = seam.PointsWpMm.Select(p => new[] { p.X, p.Y, p.Z }).ToList();
        var nrm = new[] { seam.SurfaceNormalWp.X, seam.SurfaceNormalWp.Y, seam.SurfaceNormalWp.Z };
        return session.OptimizeRtcpWeldJob(jobId, pts, nrm, travelSpeedMmS);
    }

    private static bool TryParseSeamCandidates(JsonArray? arr, out List<CadSeamCandidateDto> list)
    {
        list = [];
        if (arr is null) return false;
        foreach (var item in arr)
        {
            if (item is not JsonObject o) return false;
            if (!TryStr(o, "seam_id", out string sid)) return false;
            if (!TryOptStr(o, "joint_kind", out string jk, "FILLET") ||
                !TryOptFin(o, "length_mm", out double len) || !TryOptFin(o, "spatial_openness_deg", out double open) ||
                !TryOptBool(o, "is_accessible", out bool isAcc) || !TryOptFin(o, "confidence", out double conf))
                return false;
            var pts = new List<Vec3d>();
            if (o["points_wp_mm"] is not JsonArray pa) return false;
            foreach (var pn in pa)
            {
                if (!TryVec3(pn, out var pt)) return false;
                pts.Add(pt);
            }
            Vec3d nrm = new(0, 0, 1);
            if (o.ContainsKey("surface_normal_wp") && !TryVec3(o["surface_normal_wp"], out nrm)) return false;
            if (string.IsNullOrEmpty(sid) || pts.Count < 2) return false;
            list.Add(new CadSeamCandidateDto(sid, jk, len, open, isAcc, conf, pts, nrm));
        }
        return true;
    }

    private static bool TryStr(JsonObject o, string k, out string v) { v = ""; return o[k] is JsonValue jv && jv.TryGetValue(out string? s) && !string.IsNullOrEmpty(s) && (v = s) is not null; }
    private static bool TryOptStr(JsonObject o, string k, out string v, string def = "") { v = def; return !o.ContainsKey(k) || (o[k] is JsonValue jv && jv.TryGetValue(out string? s) && s is not null && (v = s) is not null); }
    private static bool TryOptBool(JsonObject o, string k, out bool v) { v = false; return !o.ContainsKey(k) || (o[k] is JsonValue jv && jv.TryGetValue(out v)); }
    private static bool TryOptInt(JsonObject o, string k, out int v)
    {
        v = 0;
        if (!o.ContainsKey(k)) return true;
        if (o[k] is not JsonValue jv) return false;
        if (jv.TryGetValue(out int i)) { v = i; return true; }
        if (jv.TryGetValue(out long l) && l is >= int.MinValue and <= int.MaxValue) { v = (int)l; return true; }
        return false;
    }
    private static bool TryOptFin(JsonObject o, string k, out double v)
    {
        v = 0.0;
        if (!o.ContainsKey(k)) return true;
        return o[k] is JsonValue jv && TryNum(jv, out v) && double.IsFinite(v);
    }
    private static bool TryVec3(JsonNode? n, out Vec3d v)
    {
        v = Vec3d.Zero;
        if (n is not JsonArray a || a.Count != 3) return false;
        if (a[0] is not JsonValue j0 || !TryNum(j0, out double x) || !double.IsFinite(x) ||
            a[1] is not JsonValue j1 || !TryNum(j1, out double y) || !double.IsFinite(y) ||
            a[2] is not JsonValue j2 || !TryNum(j2, out double z) || !double.IsFinite(z)) return false;
        v = new Vec3d(x, y, z);
        return true;
    }
    private static bool TryNum(JsonValue jv, out double v)
    {
        if (jv.TryGetValue(out double d)) { v = d; return true; }
        if (jv.TryGetValue(out float f)) { v = f; return true; }
        if (jv.TryGetValue(out int i)) { v = i; return true; }
        if (jv.TryGetValue(out long l)) { v = l; return true; }
        if (jv.TryGetValue(out uint ui)) { v = ui; return true; }
        if (jv.TryGetValue(out ulong u)) { v = u; return true; }
        if (jv.TryGetValue(out decimal m)) { v = (double)m; return true; }
        v = double.NaN; return false;
    }
}
