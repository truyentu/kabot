using System.Buffers.Binary;
using System.Globalization;
using System.Numerics;
using System.Text;
using System.Xml;

namespace RobotHmi.Scene3D.Core;

public static class RobotPackageAndMeshLoader
{
    public const int MaxStlTriangles = 65_536;
    public const long MaxConfigBytes = 1024 * 1024;
    public const long MaxStlBytes = 16 * 1024 * 1024;
    private const double DegToRad = Math.PI / 180.0;

    public static string ResolveSafePath(string rootDir, string candidatePath, long maxBytes = MaxStlBytes)
    {
        if (string.IsNullOrWhiteSpace(rootDir) || string.IsNullOrWhiteSpace(candidatePath))
            throw new InvalidDataException("Root directory and candidate path must be non-empty.");
        if (rootDir.Any(c => c < 0x20 || c == 0x7F) || IsUncOrDevicePath(rootDir) ||
            candidatePath.Any(c => c < 0x20 || c == 0x7F) || IsUncOrDevicePath(candidatePath))
            throw new UnauthorizedAccessException("Unsafe path characters or UNC path rejected.");
        if (candidatePath.Split(['/', '\\']).Any(s => s == ".."))
            throw new UnauthorizedAccessException("Path traversal ('..') is forbidden.");
        string fullRoot = Path.TrimEndingDirectorySeparator(Path.GetFullPath(rootDir));
        if (!Directory.Exists(fullRoot)) throw new DirectoryNotFoundException($"Package root not found: {fullRoot}");
        if (IsReparseOrLink(fullRoot)) throw new UnauthorizedAccessException("Symlink/reparse root directory is forbidden.");
        string combined = Path.IsPathRooted(candidatePath) ? Path.GetFullPath(candidatePath) : Path.GetFullPath(Path.Combine(fullRoot, candidatePath));
        var cmp = OperatingSystem.IsWindows() ? StringComparison.OrdinalIgnoreCase : StringComparison.Ordinal;
        string rootPrefix = fullRoot.EndsWith(Path.DirectorySeparatorChar) ? fullRoot : fullRoot + Path.DirectorySeparatorChar;
        if (!combined.StartsWith(rootPrefix, cmp)) throw new UnauthorizedAccessException("Path escapes allowed package root.");
        string rel = combined[rootPrefix.Length..], cur = fullRoot;
        if (rel.Contains(':')) throw new UnauthorizedAccessException("Alternate data stream or colon in relative path rejected.");
        foreach (var seg in rel.Split(Path.DirectorySeparatorChar, StringSplitOptions.RemoveEmptyEntries))
        {
            cur = Path.Combine(cur, seg);
            if (!Path.Exists(cur)) throw new FileNotFoundException($"Asset path not found: {rel}");
            if (IsReparseOrLink(cur)) throw new UnauthorizedAccessException($"Symlink or junction rejected: {seg}");
        }
        var fi = new FileInfo(combined);
        if (!fi.Exists) throw new FileNotFoundException($"File not found: {rel}");
        if (fi.Length <= 0 || fi.Length > maxBytes) throw new InvalidDataException($"File size {fi.Length} exceeds cap ({maxBytes}).");
        return combined;
    }

    private static bool IsReparseOrLink(string path) =>
        (File.GetAttributes(path) & FileAttributes.ReparsePoint) != 0 ||
        (Directory.Exists(path) ? (FileSystemInfo)new DirectoryInfo(path) : new FileInfo(path)).LinkTarget is not null;

    public static RobotKinematicsModel3D LoadRobotYaml(string rootDir, string yamlPath) =>
        ParseRobotYaml(File.ReadAllText(ResolveSafePath(rootDir, yamlPath, MaxConfigBytes), Encoding.UTF8));

    public static RobotKinematicsModel3D ParseRobotYaml(string yamlText)
    {
        ArgumentNullException.ThrowIfNull(yamlText);
        if (yamlText.Length > 0 && yamlText[0] == '\uFEFF') yamlText = yamlText[1..];
        string name = "unnamed_robot", convention = "", family = "", topSec = "", subSec = "", jNested = ""; int jNestedIndent = -1;
        string? baseMesh = null;
        Vec3d tcpXyz = Vec3d.Zero, tcpRpyDeg = Vec3d.Zero, flangeXyz = Vec3d.Zero, flangeRpyDeg = Vec3d.Zero;
        Vec3d posBaseXyz = Vec3d.Zero, posBaseRpyDeg = Vec3d.Zero, posFpXyz = Vec3d.Zero, posFpRpyDeg = Vec3d.Zero;
        bool hasExtSection = false; double[]? homePos = null;
        List<JointBuilder> armBuilders = [], extBuilders = []; JointBuilder? curJ = null;
        foreach (var rawLine in yamlText.Split('\n'))
        {
            string line = StripComment(rawLine).TrimEnd();
            if (string.IsNullOrWhiteSpace(line)) continue;
            int indent = CountIndent(line); string trim = line.Trim();
            if (indent == 0)
            {
                curJ = null; topSec = ""; subSec = ""; jNested = ""; jNestedIndent = -1;
                if (TrySplitKv(trim, out var k, out var v)) { if (k == "name") name = Unquote(v); else if (k == "family") family = Unquote(v); else if (k is "base_mesh" or "base_visual_mesh") baseMesh = SanitizeMeshPath(v); else { topSec = k; if (k == "external_axes") hasExtSection = true; } }
                continue;
            }
            if (topSec == "safety") continue;
            if (topSec == "kinematics")
            {
                if (indent == 2 && !trim.StartsWith('-'))
                {
                    curJ = null; jNested = ""; jNestedIndent = -1; if (!TrySplitKv(trim, out var k, out var v)) continue;
                    subSec = string.IsNullOrEmpty(v) ? k : "";
                    if (k == "convention") convention = Unquote(v);
                    else if (k == "family") family = Unquote(v);
                    else if (k is "base_mesh" or "base_visual_mesh") baseMesh = SanitizeMeshPath(v);
                    else if (k == "tcp_xyz_mm") tcpXyz = ParseVec3(v);
                    else if (k == "tcp_rpy_deg") tcpRpyDeg = ParseVec3(v);
                    else if (k is "home_position_deg" or "home_position") homePos = ParseDoubleArray(v);
                }
                else if (subSec == "urdf" && indent >= 4 && TrySplitKv(trim, out var uk, out var uv))
                { if (uk == "flange_xyz_mm") flangeXyz = ParseVec3(uv); else if (uk == "flange_rpy_deg") flangeRpyDeg = ParseVec3(uv); }
                else if (subSec == "joints") curJ = ParseJointLine(trim, indent, armBuilders, curJ, isExternal: false, ref jNested, ref jNestedIndent);
            }
            else if (topSec == "external_axes")
            {
                if (indent == 2 && !trim.StartsWith('-'))
                {
                    curJ = null; jNested = ""; jNestedIndent = -1; if (!TrySplitKv(trim, out var k, out var v)) continue;
                    subSec = string.IsNullOrEmpty(v) ? k : "";
                    if (k == "base_xyz_mm") posBaseXyz = ParseVec3(v); else if (k == "base_rpy_deg") posBaseRpyDeg = ParseVec3(v);
                    else if (k == "faceplate_xyz_mm") posFpXyz = ParseVec3(v); else if (k == "faceplate_rpy_deg") posFpRpyDeg = ParseVec3(v);
                }
                else if (subSec == "joints") curJ = ParseJointLine(trim, indent, extBuilders, curJ, isExternal: true, ref jNested, ref jNestedIndent);
            }
        }
        if (family.Length > 0 && family is not ("serial_6r" or "cobot_7r" or "scara_4dof" or "gantry_cartesian" or "ext_track_and_positioner"))
            throw new InvalidDataException($"Unsupported kinematic family: '{family}'.");
        var convKind = convention switch { "standard_dh" => KinematicsConventionKind.StandardDh, "urdf_ndof" => KinematicsConventionKind.UrdfNdof, _ => throw new InvalidDataException($"Unsupported kinematics convention: '{convention}'.") };
        if (armBuilders.Count < NdofKinematics3D.MinJoints || armBuilders.Count > 7 || (armBuilders.Count + extBuilders.Count) > NdofKinematics3D.MaxJoints ||
            (convKind == KinematicsConventionKind.StandardDh && armBuilders.Count != 6))
            throw new InvalidDataException($"Invalid joint count: arm={armBuilders.Count}, ext={extBuilders.Count}.");
        if (homePos is not null && homePos.Length != armBuilders.Count)
            throw new InvalidDataException($"home_position length ({homePos.Length}) != arm_dof ({armBuilders.Count}).");
        var seenNames = new HashSet<string>(StringComparer.Ordinal);
        var joints = new List<JointSpec3D>(armBuilders.Count + extBuilders.Count);
        for (int i = 0; i < armBuilders.Count; i++)
        {
            var b = armBuilders[i];
            if (homePos is not null) b.SetHome(b.Kind == JointMotionKind.Revolute ? homePos[i] * DegToRad : homePos[i] * 1e-3);
            var sp = b.Build(convKind, ExternalAxisRole.Arm);
            if (!seenNames.Add(sp.Name)) throw new InvalidDataException($"Duplicate joint name '{sp.Name}'.");
            joints.Add(sp);
        }
        int trackCount = 0; bool seenPos = false;
        foreach (var b in extBuilders)
        {
            var role = b.HasExplicitRole ? b.Role : (b.Kind == JointMotionKind.Prismatic ? ExternalAxisRole.Track : ExternalAxisRole.Positioner);
            if (convKind == KinematicsConventionKind.StandardDh && (b.Kind != JointMotionKind.Revolute || role == ExternalAxisRole.Track))
                throw new InvalidDataException("standard_dh supports only rotary positioner external axes.");
            if (role == ExternalAxisRole.Track) { if (seenPos || ++trackCount > 3) throw new InvalidDataException("Invalid external track ordering/count."); }
            else seenPos = true;
            var sp = b.Build(KinematicsConventionKind.UrdfNdof, role);
            if (!seenNames.Add(sp.Name)) throw new InvalidDataException($"Duplicate joint name '{sp.Name}'.");
            joints.Add(sp);
        }
        var posCfg = new PositionerConfig3D(hasExtSection && (extBuilders.Count - trackCount) > 0, posBaseXyz, posBaseRpyDeg * DegToRad, posFpXyz, posFpRpyDeg * DegToRad, RigidTransform3d.Identity);
        return new RobotKinematicsModel3D(name, convKind, armBuilders.Count, extBuilders.Count, trackCount, flangeXyz, flangeRpyDeg * DegToRad, tcpXyz, tcpRpyDeg * DegToRad, posCfg, joints) { BaseMeshPath = baseMesh };
    }

    public static RobotKinematicsModel3D LoadRosUrdf(string rootDir, string urdfPath) =>
        ParseRosUrdf(File.ReadAllText(ResolveSafePath(rootDir, urdfPath, MaxConfigBytes), Encoding.UTF8));

    public static RobotKinematicsModel3D ParseRosUrdf(string xmlText)
    {
        ArgumentNullException.ThrowIfNull(xmlText);
        var settings = new XmlReaderSettings { DtdProcessing = DtdProcessing.Prohibit, XmlResolver = null, IgnoreComments = true, MaxCharactersInDocument = 4 * 1024 * 1024 };
        var doc = new XmlDocument { XmlResolver = null };
        using (var sr = new StringReader(xmlText)) using (var xr = XmlReader.Create(sr, settings)) doc.Load(xr);
        var root = doc.DocumentElement;
        if (root is null || root.Name != "robot") throw new InvalidDataException("URDF root element must be <robot>.");
        string name = string.IsNullOrWhiteSpace(root.GetAttribute("name")) ? "urdf_robot" : root.GetAttribute("name");
        var linkMeshes = new Dictionary<string, string?>(StringComparer.Ordinal);
        foreach (XmlElement el in root.GetElementsByTagName("link"))
        {
            string lname = el.GetAttribute("name");
            if (string.IsNullOrWhiteSpace(lname)) throw new InvalidDataException("URDF <link> missing name.");
            linkMeshes[lname] = el.SelectSingleNode("visual/geometry/mesh")?.Attributes?["filename"]?.Value;
        }
        var byParent = new Dictionary<string, XmlElement>(StringComparer.Ordinal);
        var children = new HashSet<string>(StringComparer.Ordinal);
        foreach (XmlElement je in root.GetElementsByTagName("joint"))
        {
            string parent = je.SelectSingleNode("parent")?.Attributes?["link"]?.Value ?? "";
            string child = je.SelectSingleNode("child")?.Attributes?["link"]?.Value ?? "";
            if (string.IsNullOrWhiteSpace(parent) || string.IsNullOrWhiteSpace(child)) throw new InvalidDataException("URDF <joint> missing parent/child.");
            if (!byParent.TryAdd(parent, je)) throw new InvalidDataException($"Branching URDF chain at '{parent}' unsupported.");
            children.Add(child);
        }
        var roots = linkMeshes.Keys.Where(l => !children.Contains(l)).ToList();
        if (roots.Count != 1) throw new InvalidDataException($"Expected 1 URDF root link, found {roots.Count}.");
        var joints = new List<JointSpec3D>(); var visited = new HashSet<string>(StringComparer.Ordinal); var seenJ = new HashSet<string>(StringComparer.Ordinal);
        string curLink = roots[0]; var fixedAccum = RigidTransform3d.Identity;
        while (byParent.TryGetValue(curLink, out var je))
        {
            if (!visited.Add(curLink)) throw new InvalidDataException("Cycle detected in URDF kinematic chain.");
            string jName = je.GetAttribute("name"), jType = je.GetAttribute("type");
            if (string.IsNullOrWhiteSpace(jName) || !seenJ.Add(jName)) throw new InvalidDataException($"Invalid or duplicate URDF joint '{jName}'.");
            string child = je.SelectSingleNode("child")!.Attributes!["link"]!.Value;
            var origEl = je.SelectSingleNode("origin") as XmlElement;
            Vec3d xyzMm = ParseSpaceVec3(origEl?.GetAttribute("xyz"), Vec3d.Zero) * 1000.0, rpyRad = ParseSpaceVec3(origEl?.GetAttribute("rpy"), Vec3d.Zero);
            if (!xyzMm.IsFinite || !rpyRad.IsFinite) throw new InvalidDataException($"Non-finite URDF origin on '{jName}'.");
            var localTf = fixedAccum.Multiply(RigidTransform3d.FromXyzRpy(xyzMm, rpyRad));
            if (jType == "fixed") { fixedAccum = localTf; }
            else
            {
                var kind = jType switch { "revolute" or "continuous" => JointMotionKind.Revolute, "prismatic" => JointMotionKind.Prismatic, _ => throw new InvalidDataException($"Unsupported URDF joint type '{jType}'.") };
                Vec3d axis = ParseSpaceVec3((je.SelectSingleNode("axis") as XmlElement)?.GetAttribute("xyz"), new Vec3d(1, 0, 0)).Normalize();
                var limEl = je.SelectSingleNode("limit") as XmlElement;
                double qMin = jType == "continuous" ? -Math.PI * 2 : ParseOptDouble(limEl?.GetAttribute("lower"), -Math.PI);
                double qMax = jType == "continuous" ? Math.PI * 2 : ParseOptDouble(limEl?.GetAttribute("upper"), Math.PI);
                if (!double.IsFinite(qMin) || !double.IsFinite(qMax) || !(qMin < qMax)) throw new InvalidDataException($"Invalid limits on URDF joint '{jName}'.");
                double homeSi = (qMin <= 0.0 && 0.0 <= qMax) ? 0.0 : 0.5 * (qMin + qMax);
                linkMeshes.TryGetValue(child, out var meshPath);
                joints.Add(new JointSpec3D(jName, kind, ExternalAxisRole.Arm, homeSi, qMin, qMax, null, new UrdfJointParams(localTf.P, localTf.R.ToRpy(), axis, 1.0), SanitizeMeshPath(meshPath, unquote: false)));
                fixedAccum = RigidTransform3d.Identity;
            }
            curLink = child;
        }
        if (joints.Count < NdofKinematics3D.MinJoints || joints.Count > NdofKinematics3D.MaxJoints)
            throw new InvalidDataException($"URDF movable joint count {joints.Count} outside 3..11.");
        linkMeshes.TryGetValue(roots[0], out var baseMesh);
        return new RobotKinematicsModel3D(name, KinematicsConventionKind.UrdfNdof, joints.Count, 0, 0,
            fixedAccum.P, fixedAccum.R.ToRpy(), Vec3d.Zero, Vec3d.Zero, PositionerConfig3D.Empty, joints) { BaseMeshPath = SanitizeMeshPath(baseMesh, unquote: false) };
    }

    public static TriangleMesh3D LoadStl(string rootDir, string stlPath, string? meshName = null)
    {
        string safe = ResolveSafePath(rootDir, stlPath, MaxStlBytes);
        return ParseStl(File.ReadAllBytes(safe), meshName ?? Path.GetFileNameWithoutExtension(safe));
    }

    public static IReadOnlyDictionary<string, TriangleMesh3D> LoadRobotVisualMeshes(string rootDir, RobotKinematicsModel3D model)
    {
        ArgumentNullException.ThrowIfNull(model);
        if (model.Joints is null || model.Joints.Any(j => j is null)) throw new InvalidDataException("Model joints collection or entry must not be null.");
        if (string.IsNullOrWhiteSpace(rootDir)) throw new InvalidDataException("Root directory must be non-empty.");
        if (rootDir.Any(c => c < 0x20 || c == 0x7F) || IsUncOrDevicePath(rootDir)) throw new UnauthorizedAccessException("Unsafe path characters or UNC root directory rejected.");
        string fullRoot = Path.TrimEndingDirectorySeparator(Path.GetFullPath(rootDir));
        if (!Directory.Exists(fullRoot)) throw new DirectoryNotFoundException($"Package root not found: {fullRoot}");
        if (IsReparseOrLink(fullRoot)) throw new UnauthorizedAccessException("Symlink/reparse root directory is forbidden.");
        var meshes = new Dictionary<string, TriangleMesh3D>(StringComparer.Ordinal);
        void TryLoad(string? meshPath)
        {
            if (string.IsNullOrWhiteSpace(meshPath) || meshes.ContainsKey(meshPath)) return;
            meshes[meshPath] = LoadStl(fullRoot, meshPath);
        }
        TryLoad(model.BaseMeshPath);
        foreach (var j in model.Joints) TryLoad(j.VisualMeshPath);
        return meshes.AsReadOnly();
    }

    public static TriangleMesh3D ParseStl(ReadOnlySpan<byte> data, string name = "mesh")
    {
        if (data.Length < 15 || data.Length > MaxStlBytes) throw new InvalidDataException("STL data empty, truncated, or exceeds 16 MiB cap.");
        if (data.Length >= 84)
        {
            uint triCount = BinaryPrimitives.ReadUInt32LittleEndian(data.Slice(80, 4));
            if (84L + (long)triCount * 50L == data.Length) return ParseBinaryStl(data, triCount, name);
        }
        return ParseAsciiStl(Encoding.ASCII.GetString(data), name);
    }

    private static TriangleMesh3D ParseBinaryStl(ReadOnlySpan<byte> data, uint triCount, string name)
    {
        if (triCount == 0 || triCount > MaxStlTriangles) throw new InvalidDataException($"Binary STL triangle count {triCount} outside 1..{MaxStlTriangles}.");
        int n = (int)triCount, off = 84;
        var verts = new Vector3[n * 3]; var norms = new Vector3[n * 3]; var idx = new int[n * 3];
        double minX = double.PositiveInfinity, minY = double.PositiveInfinity, minZ = double.PositiveInfinity;
        double maxX = double.NegativeInfinity, maxY = double.NegativeInfinity, maxZ = double.NegativeInfinity;
        for (int t = 0; t < n; t++, off += 50)
        {
            Vector3 fn = ReadFloat3(data, off), v0 = ReadFloat3(data, off + 12), v1 = ReadFloat3(data, off + 24), v2 = ReadFloat3(data, off + 36);
            if (!IsFinite(v0) || !IsFinite(v1) || !IsFinite(v2)) throw new InvalidDataException("STL contains NaN/Infinity vertex.");
            fn = SafeFaceNormal(fn, v0, v1, v2);
            int b = t * 3;
            verts[b] = v0; verts[b + 1] = v1; verts[b + 2] = v2; norms[b] = norms[b + 1] = norms[b + 2] = fn;
            idx[b] = b; idx[b + 1] = b + 1; idx[b + 2] = b + 2;
            UpdateBounds(v0, ref minX, ref minY, ref minZ, ref maxX, ref maxY, ref maxZ);
            UpdateBounds(v1, ref minX, ref minY, ref minZ, ref maxX, ref maxY, ref maxZ);
            UpdateBounds(v2, ref minX, ref minY, ref minZ, ref maxX, ref maxY, ref maxZ);
        }
        return new TriangleMesh3D(name, verts, norms, idx, n, new Vec3d(minX, minY, minZ), new Vec3d(maxX, maxY, maxZ));
    }

    private static TriangleMesh3D ParseAsciiStl(string text, string name)
    {
        List<Vector3> verts = [], norms = []; List<int> idx = [];
        double minX = double.PositiveInfinity, minY = double.PositiveInfinity, minZ = double.PositiveInfinity;
        double maxX = double.NegativeInfinity, maxY = double.NegativeInfinity, maxZ = double.NegativeInfinity;
        bool seenSolid = false, seenEndSolid = false, inFacet = false; Vector3 curNormal = Vector3.UnitZ;
        Span<Vector3> tri = stackalloc Vector3[3]; int vc = 0, triCount = 0;
        foreach (var raw in text.Split('\n'))
        {
            string line = raw.Trim(); if (line.Length == 0) continue;
            if (!seenSolid) { if (!line.StartsWith("solid", StringComparison.OrdinalIgnoreCase)) throw new InvalidDataException("Invalid ASCII STL header."); seenSolid = true; continue; }
            if (line.StartsWith("endsolid", StringComparison.OrdinalIgnoreCase)) { if (inFacet) throw new InvalidDataException("Unclosed ASCII STL facet."); seenEndSolid = true; break; }
            if (line.StartsWith("facet normal", StringComparison.OrdinalIgnoreCase))
            {
                var p = line.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
                if (inFacet || p.Length != 5) throw new InvalidDataException("Malformed ASCII STL facet normal.");
                curNormal = new((float)ParseD(p[2]), (float)ParseD(p[3]), (float)ParseD(p[4])); vc = 0; inFacet = true;
            }
            else if (line.StartsWith("vertex", StringComparison.OrdinalIgnoreCase))
            {
                var p = line.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
                if (!inFacet || p.Length != 4 || vc >= 3) throw new InvalidDataException("Malformed ASCII STL vertex.");
                var v = new Vector3((float)ParseD(p[1]), (float)ParseD(p[2]), (float)ParseD(p[3]));
                if (!IsFinite(v)) throw new InvalidDataException("ASCII STL contains NaN/Infinity vertex.");
                tri[vc++] = v;
            }
            else if (line.StartsWith("endfacet", StringComparison.OrdinalIgnoreCase))
            {
                if (!inFacet || vc != 3) throw new InvalidDataException("ASCII STL facet missing vertices.");
                if (++triCount > MaxStlTriangles) throw new InvalidDataException($"ASCII STL exceeds {MaxStlTriangles} triangles.");
                var fn = SafeFaceNormal(curNormal, tri[0], tri[1], tri[2]); int b = verts.Count;
                for (int i = 0; i < 3; i++) { verts.Add(tri[i]); norms.Add(fn); idx.Add(b + i); UpdateBounds(tri[i], ref minX, ref minY, ref minZ, ref maxX, ref maxY, ref maxZ); }
                vc = 0; inFacet = false;
            }
        }
        if (!seenEndSolid || triCount == 0) throw new InvalidDataException("ASCII STL missing endsolid or 0 triangles.");
        return new TriangleMesh3D(name, [.. verts], [.. norms], [.. idx], triCount, new Vec3d(minX, minY, minZ), new Vec3d(maxX, maxY, maxZ));
    }

    private sealed class JointBuilder
    {
        public string Name = ""; public JointMotionKind Kind = JointMotionKind.Revolute; public ExternalAxisRole Role = ExternalAxisRole.Arm;
        public bool HasHome, HasUrdfFields, HasExplicitRole, HomeUnitDeg, HomeUnitMm, LimitUnitDeg, LimitUnitMm;
        public double HomeSi, MinSi = -Math.PI, MaxSi = Math.PI, Sign = 1.0;
        public Dictionary<string, string>? DhFields; public DhLinkParams? Dh;
        public Vec3d OrigXyz = Vec3d.Zero, OrigRpyDeg = Vec3d.Zero, Axis = new(0, 0, 1); public string? Mesh;
        public void SetHome(double v) { HomeSi = v; HasHome = true; }
        public JointSpec3D Build(KinematicsConventionKind conv, ExternalAxisRole role)
        {
            if (Dh is null && DhFields is { Count: > 0 } dm)
                Dh = new DhLinkParams(ParseD(ReqMap(dm, "a_mm")), ParseD(ReqMap(dm, "alpha_deg")) * DegToRad, ParseD(ReqMap(dm, "d_mm")), ParseD(dm.GetValueOrDefault("theta_offset_deg", "0")) * DegToRad, ParseD(dm.GetValueOrDefault("sign", "1")));
            bool rev = Kind == JointMotionKind.Revolute;
            if ((rev && (LimitUnitMm || HomeUnitMm)) || (!rev && (LimitUnitDeg || HomeUnitDeg))) throw new InvalidDataException($"Unit mismatch on joint '{Name}'.");
            double home = HasHome ? HomeSi : ((MinSi <= 0.0 && 0.0 <= MaxSi) ? 0.0 : 0.5 * (MinSi + MaxSi));
            if (string.IsNullOrWhiteSpace(Name) || !(MinSi < MaxSi) || !double.IsFinite(home) || home < MinSi || home > MaxSi || Sign is not (1.0 or -1.0) || (Dh is not null && Dh.Sign is not (1.0 or -1.0)))
                throw new InvalidDataException($"Invalid joint specification '{Name}'.");
            if (conv == KinematicsConventionKind.UrdfNdof || HasUrdfFields)
            { double al = Axis.Length; if (!double.IsFinite(al) || Math.Abs(al - 1.0) > 1e-6) throw new InvalidDataException($"Axis on '{Name}' must be unit length."); }
            UrdfJointParams? u = (conv == KinematicsConventionKind.UrdfNdof || HasUrdfFields) ? new UrdfJointParams(OrigXyz, OrigRpyDeg * DegToRad, Axis.Normalize(), Sign) : null;
            if (conv == KinematicsConventionKind.StandardDh && role == ExternalAxisRole.Arm && (Dh is null || !rev)) throw new InvalidDataException($"DH joint '{Name}' must be revolute with dh.");
            return new JointSpec3D(Name, Kind, role, home, MinSi, MaxSi, Dh, u, Mesh);
        }
    }

    private static JointBuilder? ParseJointLine(string trim, int indent, List<JointBuilder> list, JointBuilder? cur, bool isExternal, ref string nested, ref int nestedIndent)
    {
        if (trim.StartsWith("- ", StringComparison.Ordinal)) { cur = new JointBuilder { Role = isExternal ? ExternalAxisRole.Positioner : ExternalAxisRole.Arm }; list.Add(cur); trim = trim[2..].Trim(); nested = ""; nestedIndent = -1; }
        if (cur is null || !TrySplitKv(trim, out var k, out var v)) return cur;
        if (indent <= nestedIndent && !string.IsNullOrEmpty(nested)) { nested = ""; nestedIndent = -1; }
        if (nested == "dh") { cur.DhFields ??= new(StringComparer.Ordinal); cur.DhFields[k] = v; return cur; }
        if (nested == "urdf") { ApplyUrdfField(cur, k, v); return cur; }
        if (nested == "limits") { ApplyLimitField(cur, k, v); return cur; }
        switch (k)
        {
            case "name": cur.Name = Unquote(v); break;
            case "revolute": cur.Kind = Unquote(v).Equals("true", StringComparison.OrdinalIgnoreCase) ? JointMotionKind.Revolute : JointMotionKind.Prismatic; break;
            case "type": cur.Kind = Unquote(v).ToLowerInvariant() switch { "revolute" or "rotary" => JointMotionKind.Revolute, "prismatic" or "linear" => JointMotionKind.Prismatic, var t => throw new InvalidDataException($"Unknown joint type '{t}'.") }; break;
            case "role": cur.HasExplicitRole = true; cur.Role = Unquote(v).ToLowerInvariant() switch { "track" => ExternalAxisRole.Track, "positioner" => ExternalAxisRole.Positioner, var r => throw new InvalidDataException($"Unknown axis role '{r}'.") }; break;
            case "home_deg": cur.SetHome(ParseD(v) * DegToRad); cur.HomeUnitDeg = true; break;
            case "home_mm": cur.SetHome(ParseD(v) * 1e-3); cur.HomeUnitMm = true; break;
            case "mesh" or "visual_mesh": cur.Mesh = SanitizeMeshPath(v); break;
            case "origin_xyz_mm" or "origin_rpy_deg" or "axis" or "sign": ApplyUrdfField(cur, k, v); break;
            case "dh": if (string.IsNullOrEmpty(v)) { nested = "dh"; nestedIndent = indent; } else { var dhm = ParseInlineMap(v); cur.Dh = new DhLinkParams(ParseD(ReqMap(dhm, "a_mm")), ParseD(ReqMap(dhm, "alpha_deg")) * DegToRad, ParseD(ReqMap(dhm, "d_mm")), ParseD(dhm.GetValueOrDefault("theta_offset_deg", "0")) * DegToRad, ParseD(dhm.GetValueOrDefault("sign", "1"))); } break;
            case "urdf": if (string.IsNullOrEmpty(v)) { nested = "urdf"; nestedIndent = indent; } else { foreach (var kv in ParseInlineMap(v)) ApplyUrdfField(cur, kv.Key, kv.Value); } break;
            case "limits": if (string.IsNullOrEmpty(v)) { nested = "limits"; nestedIndent = indent; } else { foreach (var kv in ParseInlineMap(v)) ApplyLimitField(cur, kv.Key, kv.Value); } break;
        }
        return cur;
    }

    private static void ApplyUrdfField(JointBuilder cur, string k, string v)
    {
        if (k == "origin_xyz_mm") cur.OrigXyz = ParseVec3(v); else if (k == "origin_rpy_deg") cur.OrigRpyDeg = ParseVec3(v);
        else if (k == "axis") cur.Axis = ParseVec3(v); else if (k == "sign") cur.Sign = ParseD(v);
        cur.HasUrdfFields = true;
    }
    private static void ApplyLimitField(JointBuilder cur, string k, string v)
    {
        if (k == "q_min_deg") { cur.MinSi = ParseD(v) * DegToRad; cur.LimitUnitDeg = true; } else if (k == "q_max_deg") { cur.MaxSi = ParseD(v) * DegToRad; cur.LimitUnitDeg = true; }
        else if (k == "q_min_mm") { cur.MinSi = ParseD(v) * 1e-3; cur.LimitUnitMm = true; } else if (k == "q_max_mm") { cur.MaxSi = ParseD(v) * 1e-3; cur.LimitUnitMm = true; }
    }

    private static string StripComment(string s) { int i = s.IndexOf('#'); return i >= 0 ? s[..i] : s; }
    private static int CountIndent(string s) { int n = 0; while (n < s.Length && s[n] == ' ') n++; return n; }
    private static bool IsUncOrDevicePath(string p) => p.Length >= 2 && (p[0] is '\\' or '/') && (p[1] is '\\' or '/');
    private static string Unquote(string s) => s.Trim().Trim('"', '\'');
    private static string? SanitizeMeshPath(string? raw, bool unquote = true)
    {
        if (raw is null) return null;
        if (raw.Any(c => c < 0x20 || c == 0x7F)) throw new InvalidDataException("Mesh path contains forbidden control characters.");
        string s = unquote ? Unquote(raw) : raw.Trim();
        return string.IsNullOrWhiteSpace(s) ? null : s;
    }
    private static bool TrySplitKv(string s, out string k, out string v) { int i = s.IndexOf(':'); if (i <= 0) { k = v = ""; return false; } k = s[..i].Trim(); v = s[(i + 1)..].Trim(); return true; }
    private static Dictionary<string, string> ParseInlineMap(string s)
    {
        s = s.Trim(); if (!s.StartsWith('{') || !s.EndsWith('}')) throw new InvalidDataException($"Expected inline YAML map: {s}");
        var map = new Dictionary<string, string>(StringComparer.Ordinal);
        for (int i = 1, depth = 0, start = 1; i <= s.Length - 1; i++)
        {
            char c = i < s.Length - 1 ? s[i] : ',';
            if (c == '[') depth++; else if (c == ']') depth--;
            else if (c == ',' && depth == 0) { var part = s[start..i].Trim(); if (part.Length > 0 && TrySplitKv(part, out var k, out var v)) map[k] = v; start = i + 1; }
        }
        return map;
    }
    private static double[] ParseDoubleArray(string s) { s = s.Trim(); if (!s.StartsWith('[') || !s.EndsWith(']')) throw new InvalidDataException($"Expected YAML array: {s}"); return [.. s[1..^1].Split(',', StringSplitOptions.RemoveEmptyEntries).Select(ParseD)]; }
    private static Vec3d ParseVec3(string s) { var a = ParseDoubleArray(s); if (a.Length != 3) throw new InvalidDataException("Expected 3 numbers."); return new(a[0], a[1], a[2]); }
    private static Vec3d ParseSpaceVec3(string? s, Vec3d def) { if (string.IsNullOrWhiteSpace(s)) return def; var p = s.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries); if (p.Length != 3) throw new InvalidDataException($"Expected 3 numbers: '{s}'."); return new(ParseD(p[0]), ParseD(p[1]), ParseD(p[2])); }
    private static string ReqMap(Dictionary<string, string> m, string k) => m.TryGetValue(k, out var v) ? v : throw new InvalidDataException($"Missing DH '{k}'.");
    private static double ParseD(string s) => double.TryParse(Unquote(s), NumberStyles.Float, CultureInfo.InvariantCulture, out double v) && double.IsFinite(v) ? v : throw new InvalidDataException($"Invalid number: '{s}'.");
    private static double ParseOptDouble(string? s, double fb) => string.IsNullOrWhiteSpace(s) ? fb : ParseD(s);
    private static Vector3 ReadFloat3(ReadOnlySpan<byte> d, int o) => new(BinaryPrimitives.ReadSingleLittleEndian(d.Slice(o, 4)), BinaryPrimitives.ReadSingleLittleEndian(d.Slice(o + 4, 4)), BinaryPrimitives.ReadSingleLittleEndian(d.Slice(o + 8, 4)));
    private static bool IsFinite(Vector3 v) => float.IsFinite(v.X) && float.IsFinite(v.Y) && float.IsFinite(v.Z);
    private static bool TryNormalizeDouble(double x, double y, double z, out Vector3 unit)
    {
        unit = Vector3.UnitZ;
        if (!double.IsFinite(x) || !double.IsFinite(y) || !double.IsFinite(z)) return false;
        double scale = Math.Max(Math.Abs(x), Math.Max(Math.Abs(y), Math.Abs(z)));
        if (scale <= 0.0) return false;
        double sx = x / scale, sy = y / scale, sz = z / scale;
        double len = Math.Sqrt(sx * sx + sy * sy + sz * sz), mag = scale * len;
        if (!double.IsFinite(len) || !double.IsFinite(mag) || mag <= 1e-6) return false;
        var res = new Vector3((float)(sx / len), (float)(sy / len), (float)(sz / len));
        if (!IsFinite(res)) return false;
        unit = res; return true;
    }
    private static Vector3 SafeFaceNormal(Vector3 n, Vector3 v0, Vector3 v1, Vector3 v2)
    {
        if (IsFinite(n) && TryNormalizeDouble(n.X, n.Y, n.Z, out var u)) return u;
        double e1x = (double)v1.X - v0.X, e1y = (double)v1.Y - v0.Y, e1z = (double)v1.Z - v0.Z;
        double e2x = (double)v2.X - v0.X, e2y = (double)v2.Y - v0.Y, e2z = (double)v2.Z - v0.Z;
        return TryNormalizeDouble(e1y * e2z - e1z * e2y, e1z * e2x - e1x * e2z, e1x * e2y - e1y * e2x, out var c) ? c : Vector3.UnitZ;
    }
    private static void UpdateBounds(Vector3 v, ref double minX, ref double minY, ref double minZ, ref double maxX, ref double maxY, ref double maxZ) { if (v.X < minX) minX = v.X; if (v.Y < minY) minY = v.Y; if (v.Z < minZ) minZ = v.Z; if (v.X > maxX) maxX = v.X; if (v.Y > maxY) maxY = v.Y; if (v.Z > maxZ) maxZ = v.Z; }
}
