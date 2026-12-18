using System.Text.Json.Nodes;

namespace RobotHmi.Scene3D.Core;

public static class SceneObbParser
{
    private static readonly HashSet<string> AllowedZoneModes = ["DISABLED", "INSIDE_STOP", "OUTSIDE_STOP", "INSIDE_PERMITTED"];
    private static readonly HashSet<string> AllowedObstacleKinds = ["table", "fixture", "workpiece", "keepout"];

    public static SceneObb3D BuildWorkspaceZoneObb(int id, string mode, Vec3d originXyzMm, Vec3d originRpyRad, Vec3d minXyzMm, Vec3d maxXyzMm, bool isViolation = false)
    {
        if (!AllowedZoneModes.Contains(mode)) throw new InvalidDataException($"Invalid WorkspaceZone mode='{mode}'.");
        bool dis = mode == "DISABLED";
        if (id < (dis ? 0 : 1) || id > 255) throw new InvalidDataException($"Invalid WorkspaceZone id={id} for mode='{mode}'.");
        if (!originXyzMm.IsFinite || !originRpyRad.IsFinite || !minXyzMm.IsFinite || !maxXyzMm.IsFinite ||
            (!dis && (minXyzMm.X >= maxXyzMm.X || minXyzMm.Y >= maxXyzMm.Y || minXyzMm.Z >= maxXyzMm.Z)) ||
            (dis && (minXyzMm.X > maxXyzMm.X || minXyzMm.Y > maxXyzMm.Y || minXyzMm.Z > maxXyzMm.Z)))
            throw new InvalidDataException($"Invalid WorkspaceZone {id} geometry.");
        var rot = Mat3d.FromRpy(originRpyRad);
        var half = new Vec3d(maxXyzMm.X * 0.5 - minXyzMm.X * 0.5, maxXyzMm.Y * 0.5 - minXyzMm.Y * 0.5, maxXyzMm.Z * 0.5 - minXyzMm.Z * 0.5);
        if (!half.IsFinite || (!dis && (half.X <= 0.0 || half.Y <= 0.0 || half.Z <= 0.0)) || half.X > 1e6 || half.Y > 1e6 || half.Z > 1e6)
            throw new InvalidDataException($"Invalid WorkspaceZone {id} half extents.");
        var localMid = new Vec3d(minXyzMm.X * 0.5 + maxXyzMm.X * 0.5, minXyzMm.Y * 0.5 + maxXyzMm.Y * 0.5, minXyzMm.Z * 0.5 + maxXyzMm.Z * 0.5);
        var center = originXyzMm + rot.Multiply(localMid);
        if (!center.IsFinite || center.Length > 1e6) throw new InvalidDataException($"Invalid WorkspaceZone {id} center.");
        return new SceneObb3D($"zone_{id}", "WorkspaceZone", mode, center, half, rot, !dis && isViolation);
    }

    public static IReadOnlyList<SceneObb3D> ParseWorkspaceZoneObbsFromJson(string json, int violatedZoneId = 0)
    {
        var node = JsonNode.Parse(json) ?? throw new InvalidDataException("Empty WorkspaceZone JSON.");
        JsonArray arr;
        if (node is JsonArray a) arr = a;
        else if (node is JsonObject root)
        {
            if (root.ContainsKey("schema_version") && GetStr(root, "schema_version") != "workspace-zones/0.1") throw new InvalidDataException("Unsupported workspace-zones schema_version.");
            if (root.ContainsKey("units") && (root["units"] is not JsonObject u || GetStr(u, "length") != "mm" || GetStr(u, "angle") != "rad")) throw new InvalidDataException("workspace-zones units must be mm/rad.");
            arr = (root["cartesian_zones"] ?? root["zones"]) as JsonArray ?? throw new InvalidDataException("Expected cartesian_zones or zones array.");
        }
        else throw new InvalidDataException("WorkspaceZone JSON must be object or array.");
        if (arr.Count > 32) throw new InvalidDataException("WorkspaceZone count exceeds 32 cap.");
        var seen = new HashSet<int>(); var list = new List<SceneObb3D>(arr.Count);
        foreach (var item in arr)
        {
            if (item is not JsonObject o) throw new InvalidDataException("WorkspaceZone entry must be an object.");
            int id = GetInt(o, "id"); string mode = GetStr(o, "mode");
            if ((mode != "DISABLED" || id > 0) && !seen.Add(id)) throw new InvalidDataException($"Duplicate WorkspaceZone id={id}.");
            list.Add(BuildWorkspaceZoneObb(id, mode, GetVec3(o, "origin_xyz_mm"), GetVec3(o, "origin_rpy_rad"), GetVec3(o, "min_xyz_mm"), GetVec3(o, "max_xyz_mm"), violatedZoneId == id));
        }
        return list;
    }

    public static IReadOnlyList<SceneObb3D> ParseWorldSnapshotObbsFromJson(string json, out ulong sceneRevision)
    {
        var root = JsonNode.Parse(json) as JsonObject ?? throw new InvalidDataException("world-snapshot root must be JSON object.");
        if (GetStr(root, "schema_version") != "world-snapshot/0.1") throw new InvalidDataException("Unsupported world-snapshot schema_version.");
        if (GetUlong(root, "ts_ns") == 0) throw new InvalidDataException("world-snapshot ts_ns must be > 0.");
        sceneRevision = GetUlong(root, "scene_revision");
        if (sceneRevision == 0) throw new InvalidDataException("world-snapshot scene_revision must be > 0.");
        if (root["units"] is not JsonObject u || GetStr(u, "length") != "mm" || GetStr(u, "angle") != "rad") throw new InvalidDataException("world-snapshot units must be mm/rad.");

        var rawFrames = new Dictionary<string, (string Parent, RigidTransform3d Tf)>(StringComparer.Ordinal);
        if (root.ContainsKey("frames"))
        {
            if (root["frames"] is not JsonArray farr || farr.Count > 32) throw new InvalidDataException("world-snapshot frames invalid or exceeds 32 cap.");
            foreach (var fn in farr)
            {
                if (fn is not JsonObject fo) throw new InvalidDataException("Invalid frame entry.");
                string fid = GetStr(fo, "frame_id");
                string pid = fo.ContainsKey("parent_id") ? GetStr(fo, "parent_id") : GetStr(fo, "parent_frame_id");
                var tfNode = fo["transform_parent_to_frame"] ?? fo["T_parent_frame"];
                if (fid == "base" || !rawFrames.TryAdd(fid, (pid, ParseRigid4x4(tfNode)))) throw new InvalidDataException($"Invalid/duplicate frame '{fid}'.");
            }
        }
        var resolved = new Dictionary<string, RigidTransform3d>(StringComparer.Ordinal) { ["base"] = RigidTransform3d.Identity };
        foreach (var fid in rawFrames.Keys) ResolveFrameToBase(fid, rawFrames, resolved, []);

        var obbs = new List<SceneObb3D>(); var seenObs = new HashSet<string>(StringComparer.Ordinal);
        if (root.ContainsKey("obstacles"))
        {
            if (root["obstacles"] is not JsonArray oarr || oarr.Count > 64) throw new InvalidDataException("world-snapshot obstacles invalid or exceeds 64 cap.");
            foreach (var on in oarr)
            {
                if (on is not JsonObject oo) throw new InvalidDataException("Invalid obstacle entry.");
                string oid = GetStr(oo, "obstacle_id"), fid = GetStr(oo, "frame_id"), kind = GetStr(oo, "kind");
                if (!seenObs.Add(oid) || !AllowedObstacleKinds.Contains(kind)) throw new InvalidDataException($"Invalid/duplicate obstacle '{oid}' kind '{kind}'.");
                if (!resolved.TryGetValue(fid, out var tBaseFrame)) throw new InvalidDataException($"Obstacle '{oid}' references unknown frame '{fid}'.");
                Vec3d center = GetVec3(oo, "center_mm"), half = GetVec3(oo, "half_extents_mm");
                if (center.Length > 1e6 || half.X is <= 0 or > 20000 || half.Y is <= 0 or > 20000 || half.Z is <= 0 or > 20000)
                    throw new InvalidDataException($"Obstacle '{oid}' bounds invalid.");
                var q = GetDoubles(oo["quat_wxyz"], 4);
                var wCenter = tBaseFrame.TransformPoint(center);
                if (!wCenter.IsFinite || wCenter.Length > 1e6) throw new InvalidDataException($"Obstacle '{oid}' world center invalid.");
                obbs.Add(new SceneObb3D(oid, "WorldObstacle", kind, wCenter, half, tBaseFrame.R.Multiply(Mat3d.FromQuaternionWxyz(q[0], q[1], q[2], q[3])), false));
            }
        }
        return obbs;
    }

    private static RigidTransform3d ResolveFrameToBase(string fid, Dictionary<string, (string Parent, RigidTransform3d Tf)> raw, Dictionary<string, RigidTransform3d> resolved, HashSet<string> visiting)
    {
        if (resolved.TryGetValue(fid, out var existing)) return existing;
        if (!visiting.Add(fid)) throw new InvalidDataException($"Cycle in world-snapshot frames at '{fid}'.");
        if (!raw.TryGetValue(fid, out var entry)) throw new InvalidDataException($"Unknown parent frame '{fid}'.");
        var full = ResolveFrameToBase(entry.Parent, raw, resolved, visiting).Multiply(entry.Tf);
        visiting.Remove(fid); resolved[fid] = full; return full;
    }

    private static RigidTransform3d ParseRigid4x4(JsonNode? node)
    {
        double[] m;
        if (node is JsonArray a4 && a4.Count == 4 && a4[0] is JsonArray)
        {
            m = new double[16];
            for (int r = 0; r < 4; r++) { var row = GetDoubles(a4[r], 4); Array.Copy(row, 0, m, r * 4, 4); }
        }
        else m = GetDoubles(node, 16);
        if (Math.Abs(m[12]) > 1e-6 || Math.Abs(m[13]) > 1e-6 || Math.Abs(m[14]) > 1e-6 || Math.Abs(m[15] - 1.0) > 1e-6) throw new InvalidDataException("Frame 4x4 bottom row must be [0,0,0,1].");
        var r3 = new Mat3d(m[0], m[1], m[2], m[4], m[5], m[6], m[8], m[9], m[10]);
        if (!r3.IsOrthonormal(1e-4)) throw new InvalidDataException("Frame 4x4 rotation is not rigid SO(3).");
        return new RigidTransform3d(r3, new Vec3d(m[3], m[7], m[11]));
    }

    private static string GetStr(JsonObject o, string k) => o[k] is JsonValue jv && jv.TryGetValue<string>(out var s) && !string.IsNullOrWhiteSpace(s) ? s : throw new InvalidDataException($"Missing string '{k}'.");
    private static int GetInt(JsonObject o, string k) => o[k] is JsonValue jv && jv.TryGetValue<int>(out int v) ? v : throw new InvalidDataException($"Missing int '{k}'.");
    private static ulong GetUlong(JsonObject o, string k) => o[k] is JsonValue jv && jv.TryGetValue<ulong>(out ulong v) ? v : throw new InvalidDataException($"Missing ulong '{k}'.");
    private static Vec3d GetVec3(JsonObject o, string k) { var d = GetDoubles(o[k], 3); return new(d[0], d[1], d[2]); }
    private static double[] GetDoubles(JsonNode? n, int count)
    {
        if (n is not JsonArray a || a.Count != count) throw new InvalidDataException($"Expected array of {count} numbers.");
        var r = new double[count];
        for (int i = 0; i < count; i++) r[i] = a[i] is JsonValue jv && jv.TryGetValue<double>(out double v) && double.IsFinite(v) ? v : throw new InvalidDataException("Non-finite array value.");
        return r;
    }
}

public sealed class Scene3DFrameBuilder
{
    private sealed record AttachedWorkpieceSpec(string NodeId, string MeshKey, RigidTransform3d LocalPose, Vec3d HalfExtentsMm, WorkpieceAttachmentFrame AttachmentFrame, string Tag);
    private readonly Dictionary<string, SceneNodeSnapshot> _current = new(StringComparer.Ordinal), _previous = new(StringComparer.Ordinal);
    private readonly Dictionary<string, SceneObb3D> _obbs = new(StringComparer.Ordinal);
    private readonly Dictionary<string, WeldSeamTrail3D> _seams = new(StringComparer.Ordinal);
    private readonly Dictionary<string, AllowedPoseEnvelopeDto> _envelopes = new(StringComparer.Ordinal);
    private readonly Dictionary<string, AttachedWorkpieceSpec> _attachedWorkpieces = new(StringComparer.Ordinal);
    private RigidTransform3d _lastWorkpieceFramePose = RigidTransform3d.Identity;
    private string? _highlightedTag;
    private ulong _frameSeq;

    public void ClearOverlays()
    {
        _obbs.Clear(); _seams.Clear(); _envelopes.Clear();
        foreach (var k in _current.Keys.Where(k => k.StartsWith("obb:", StringComparison.Ordinal) || k.StartsWith("seam:", StringComparison.Ordinal) || k.StartsWith("env:", StringComparison.Ordinal)).ToList())
            _current.Remove(k);
    }
    public void SetHighlightedTag(string? tag) => _highlightedTag = string.IsNullOrWhiteSpace(tag) ? null : tag;

    public void SetRobotState(RobotKinematicsModel3D model, FkResult3D fk)
    {
        ArgumentNullException.ThrowIfNull(model); ArgumentNullException.ThrowIfNull(fk);
        if (model.Joints is null || model.Positioner is null || fk.JointFrames is null)
            throw new InvalidDataException("Model joints/positioner and FK joint frames must not be null.");
        if (!IsValidRigidTransform(fk.WorldWorkpiece) || !IsValidRigidTransform(fk.WorldFlange) || !IsValidRigidTransform(fk.WorldTcp))
            throw new InvalidDataException("Invalid FK rigid transform.");
        var meshByJoint = new Dictionary<string, string?>(model.Joints.Count, StringComparer.Ordinal);
        foreach (var j in model.Joints)
        {
            if (j is null || string.IsNullOrWhiteSpace(j.Name) || !meshByJoint.TryAdd(j.Name, j.VisualMeshPath))
                throw new InvalidDataException("Model contains null, empty, or duplicate joint specification.");
        }
        var stagedRobot = new List<SceneNodeSnapshot>(fk.JointFrames.Count + 4);
        int trackFound = 0; var lastTrack = RigidTransform3d.Identity;
        foreach (var jf in fk.JointFrames)
        {
            if (jf is null || string.IsNullOrWhiteSpace(jf.JointName) || !IsValidRigidTransform(jf.WorldPose))
                throw new InvalidDataException("FK joint frame is null, unnamed, or has invalid transform.");
            if (jf.Role == ExternalAxisRole.Track) { lastTrack = jf.WorldPose; trackFound++; }
            var kind = jf.Role == ExternalAxisRole.Positioner ? SceneNodeKind.PositionerLink : SceneNodeKind.RobotLink;
            stagedRobot.Add(new SceneNodeSnapshot($"robot:joint:{jf.JointName}", kind, jf.WorldPose, new Vec3d(40, 40, 40), meshByJoint.GetValueOrDefault(jf.JointName), jf.JointName));
        }
        if (!string.IsNullOrWhiteSpace(model.BaseMeshPath))
        {
            if (model.ExtTrackCount < 0 || (model.ExtTrackCount > 0 && trackFound != model.ExtTrackCount))
                throw new InvalidDataException($"Track frame mismatch for robot:base ({trackFound} != {model.ExtTrackCount}).");
            stagedRobot.Add(new SceneNodeSnapshot("robot:base", SceneNodeKind.RobotLink, model.ExtTrackCount == 0 ? RigidTransform3d.Identity : lastTrack, new Vec3d(120, 120, 120), model.BaseMeshPath, "base_link"));
        }
        stagedRobot.Add(new SceneNodeSnapshot("robot:flange", SceneNodeKind.Flange, fk.WorldFlange, new Vec3d(30, 30, 30), null, "flange"));
        stagedRobot.Add(new SceneNodeSnapshot("robot:tcp", SceneNodeKind.Tcp, fk.WorldTcp, new Vec3d(15, 15, 15), null, "tcp"));
        if (model.Positioner.Configured || model.ExtDof > model.ExtTrackCount)
            stagedRobot.Add(new SceneNodeSnapshot("robot:workpiece", SceneNodeKind.WorkpieceFrame, fk.WorldWorkpiece, new Vec3d(100, 100, 20), null, "workpiece"));
        List<SceneNodeSnapshot>? attachedUpdates = null;
        foreach (var spec in _attachedWorkpieces.Values)
        {
            if (spec.AttachmentFrame != WorkpieceAttachmentFrame.PositionerFaceplate) continue;
            attachedUpdates ??= [];
            attachedUpdates.Add(new SceneNodeSnapshot(spec.NodeId, SceneNodeKind.CustomMesh, ComputeAttachedWorldPose(fk.WorldWorkpiece, spec), spec.HalfExtentsMm, spec.MeshKey, spec.Tag));
        }
        foreach (var k in _current.Keys.Where(k => k.StartsWith("robot:", StringComparison.Ordinal)).ToList()) _current.Remove(k);
        foreach (var n in stagedRobot) _current[n.NodeId] = n;
        _lastWorkpieceFramePose = fk.WorldWorkpiece;
        if (attachedUpdates is not null) foreach (var n in attachedUpdates) _current[n.NodeId] = n;
    }

    public void SetAttachedWorkpiece(string nodeId, string meshKey, RigidTransform3d localPose, Vec3d halfExtentsMm,
        WorkpieceAttachmentFrame attachmentFrame = WorkpieceAttachmentFrame.WorldBase, string? tag = null)
    {
        if (string.IsNullOrWhiteSpace(nodeId) || nodeId.StartsWith("robot:", StringComparison.Ordinal) || nodeId.StartsWith("obb:", StringComparison.Ordinal) ||
            nodeId.StartsWith("seam:", StringComparison.Ordinal) || nodeId.StartsWith("env:", StringComparison.Ordinal))
            throw new InvalidDataException($"Invalid or reserved workpiece nodeId '{nodeId}'.");
        if (string.IsNullOrWhiteSpace(meshKey) || !Enum.IsDefined(attachmentFrame))
            throw new InvalidDataException($"Invalid meshKey or attachment frame for '{nodeId}'.");
        if (!IsValidRigidTransform(localPose))
            throw new InvalidDataException($"Invalid rigid transform for workpiece '{nodeId}'.");
        if (!halfExtentsMm.IsFinite || halfExtentsMm.X < 0.0 || halfExtentsMm.Y < 0.0 || halfExtentsMm.Z < 0.0 ||
            halfExtentsMm.X > 1e6 || halfExtentsMm.Y > 1e6 || halfExtentsMm.Z > 1e6)
            throw new InvalidDataException($"Invalid half extents for workpiece '{nodeId}'.");
        var spec = new AttachedWorkpieceSpec(nodeId, meshKey, localPose, halfExtentsMm, attachmentFrame, string.IsNullOrWhiteSpace(tag) ? nodeId : tag);
        var worldPose = ComputeAttachedWorldPose(_lastWorkpieceFramePose, spec);
        _attachedWorkpieces[nodeId] = spec;
        _current[nodeId] = new SceneNodeSnapshot(nodeId, SceneNodeKind.CustomMesh, worldPose, halfExtentsMm, meshKey, spec.Tag);
    }

    public void ClearAttachedWorkpiece(string nodeId = "cad:workpiece")
    {
        if (!string.IsNullOrWhiteSpace(nodeId) && _attachedWorkpieces.Remove(nodeId)) _current.Remove(nodeId);
    }

    private static bool IsValidRigidTransform(RigidTransform3d tf) => tf.IsFinite && tf.R.IsOrthonormal(1e-4) && tf.P.Length <= 1e6;

    private static RigidTransform3d ComputeAttachedWorldPose(RigidTransform3d wpFramePose, AttachedWorkpieceSpec spec)
    {
        var world = spec.AttachmentFrame == WorkpieceAttachmentFrame.PositionerFaceplate ? wpFramePose.Multiply(spec.LocalPose) : spec.LocalPose;
        if (!IsValidRigidTransform(world)) throw new InvalidDataException($"Attached workpiece '{spec.NodeId}' produced invalid world transform.");
        return world;
    }

    public void AddObb(SceneObb3D obb)
    {
        ArgumentNullException.ThrowIfNull(obb);
        string key = $"{obb.Category}:{obb.Id}"; _obbs[key] = obb;
        UpsertNode(new SceneNodeSnapshot($"obb:{key}", obb.Category == "WorkspaceZone" ? SceneNodeKind.WorkspaceZone : SceneNodeKind.Obstacle,
            new RigidTransform3d(obb.RotationBase, obb.CenterBaseMm), obb.HalfExtentsMm, obb.IsViolation ? "VIOLATION" : obb.ModeOrKind, obb.Id));
    }
    public void AddObbs(IEnumerable<SceneObb3D> obbs) { foreach (var o in obbs) AddObb(o); }

    public void AddWeldSeamTrail(WeldSeamTrail3D trail)
    {
        ArgumentNullException.ThrowIfNull(trail); _seams[trail.SeamId] = trail;
        Vec3d center = Vec3d.Zero, half = Vec3d.Zero; ulong h = (ulong)trail.PointsBaseMm.Count * 1099511628211UL ^ (trail.ArcActive ? 1UL : 0UL);
        if (trail.PointsBaseMm.Count > 0)
        {
            double x0 = double.PositiveInfinity, y0 = x0, z0 = x0, x1 = double.NegativeInfinity, y1 = x1, z1 = x1;
            foreach (var p in trail.PointsBaseMm)
            {
                if (!p.IsFinite) throw new InvalidDataException($"Non-finite point in seam '{trail.SeamId}'.");
                if (p.X < x0) x0 = p.X; if (p.Y < y0) y0 = p.Y; if (p.Z < z0) z0 = p.Z;
                if (p.X > x1) x1 = p.X; if (p.Y > y1) y1 = p.Y; if (p.Z > z1) z1 = p.Z;
                h = (h ^ (ulong)BitConverter.DoubleToInt64Bits(p.X)) * 1099511628211UL;
                h = (h ^ (ulong)BitConverter.DoubleToInt64Bits(p.Y)) * 1099511628211UL;
                h = (h ^ (ulong)BitConverter.DoubleToInt64Bits(p.Z)) * 1099511628211UL;
            }
            center = new((x0 + x1) * 0.5, (y0 + y1) * 0.5, (z0 + z1) * 0.5); half = new((x1 - x0) * 0.5, (y1 - y0) * 0.5, (z1 - z0) * 0.5);
        }
        UpsertNode(new SceneNodeSnapshot($"seam:{trail.SeamId}", SceneNodeKind.WeldSeam, new RigidTransform3d(Mat3d.Identity, center),
            half, $"seam:{trail.PointsBaseMm.Count}:{(trail.ArcActive ? 1 : 0)}:{h:X16}", trail.SourceSpanNodeId ?? trail.SeamId));
    }

    public void AddAllowedPoseEnvelope(AllowedPoseEnvelopeDto env)
    {
        ArgumentNullException.ThrowIfNull(env);
        var r = env.MaxRpyDeviationRad;
        if (string.IsNullOrWhiteSpace(env.EnvelopeId) || string.IsNullOrWhiteSpace(env.FrameId) || !env.CenterMm.IsFinite || !env.HalfExtentsMm.IsFinite ||
            env.HalfExtentsMm.X <= 0.0 || env.HalfExtentsMm.Y <= 0.0 || env.HalfExtentsMm.Z <= 0.0 || !env.Rotation.IsOrthonormal() ||
            !r.IsFinite || r.X < 0.0 || r.Y < 0.0 || r.Z < 0.0) throw new InvalidDataException($"Invalid AllowedPoseEnvelope '{env.EnvelopeId}'.");
        _envelopes[env.EnvelopeId] = env;
        string rpyKey = FormattableString.Invariant($"rpy:{(r.X == 0 ? 0 : r.X):R},{(r.Y == 0 ? 0 : r.Y):R},{(r.Z == 0 ? 0 : r.Z):R}");
        UpsertNode(new SceneNodeSnapshot($"env:{env.EnvelopeId}", SceneNodeKind.PoseEnvelope, new RigidTransform3d(env.Rotation, env.CenterMm), env.HalfExtentsMm, rpyKey, env.EnvelopeId));
    }

    public void UpsertNode(SceneNodeSnapshot node) { _attachedWorkpieces.Remove(node.NodeId); _current[node.NodeId] = node; }
    public void RemoveNode(string nodeId) { _attachedWorkpieces.Remove(nodeId); _current.Remove(nodeId); }

    public ImmutableSceneGraphSnapshot BuildDiffSnapshot(ulong sceneRevision, long timestampMs, double posTolMm = 1e-4, double rotTol = 1e-6)
    {
        List<SceneNodeSnapshot> nodes = new(_current.Count); List<string> changed = [], removed = [];
        foreach (var kv in _current.OrderBy(p => p.Key, StringComparer.Ordinal))
        {
            bool hl = _highlightedTag is not null && string.Equals(kv.Value.Tag, _highlightedTag, StringComparison.Ordinal);
            var n = kv.Value.Highlighted == hl ? kv.Value : kv.Value with { Highlighted = hl };
            nodes.Add(n);
            if (!_previous.TryGetValue(n.NodeId, out var prev) || !NodeEquivalent(prev, n, posTolMm, rotTol)) changed.Add(n.NodeId);
        }
        foreach (var prevKey in _previous.Keys.OrderBy(k => k, StringComparer.Ordinal)) if (!_current.ContainsKey(prevKey)) removed.Add(prevKey);
        _previous.Clear(); foreach (var n in nodes) _previous[n.NodeId] = n;
        return new ImmutableSceneGraphSnapshot(++_frameSeq, timestampMs, sceneRevision, nodes, changed, removed,
            [.. _obbs.OrderBy(p => p.Key, StringComparer.Ordinal).Select(p => p.Value)],
            [.. _seams.OrderBy(p => p.Key, StringComparer.Ordinal).Select(p => p.Value)],
            [.. _envelopes.OrderBy(p => p.Key, StringComparer.Ordinal).Select(p => p.Value)]);
    }

    private static bool NodeEquivalent(SceneNodeSnapshot a, SceneNodeSnapshot b, double posTolMm, double rotTol) =>
        a.Kind == b.Kind && a.Highlighted == b.Highlighted && string.Equals(a.MeshKey, b.MeshKey, StringComparison.Ordinal) &&
        string.Equals(a.Tag, b.Tag, StringComparison.Ordinal) && a.HalfExtentsMm.ApproxEquals(b.HalfExtentsMm, posTolMm) &&
        a.WorldTransform.ApproxEquals(b.WorldTransform, posTolMm, rotTol);
}
