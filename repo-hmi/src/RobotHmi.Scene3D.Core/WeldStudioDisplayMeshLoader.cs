using System.Buffers.Binary;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;

namespace RobotHmi.Scene3D.Core;

public sealed record WeldStudioDisplayMeshDto(
    string WorkpieceFrameId, string StlRelativeUri, string StlSha256, long ByteLength, int TriangleCount,
    string NodeId, string MeshKey, RigidTransform3d TWorldWorkpiece, RigidTransform3d TBaseWorkpiece, TriangleMesh3D Mesh);

/// <summary>Fail-closed loader for WeldStudio SW07-CAD "weldstudio.cad_display_mesh/1" and normalized Binary STL (SDK v0.1.4).</summary>
public static class WeldStudioDisplayMeshLoader
{
    public const string SchemaId = "weldstudio.cad_display_mesh/1", TargetNodeId = "cad:workpiece", TargetMeshKey = "cad_workpiece";
    private const double QuatTol = 1e-5, OrthoTol = 1e-4, TransTolMm = 1e-3, MaxCoordMm = 1e6;

    public static WeldStudioDisplayMeshDto Load(string sandboxRootDir, string relativeManifestPath, RigidTransform3d? tWorldRobotBase = null)
    {
        var robotBase = tWorldRobotBase ?? RigidTransform3d.Identity;
        if (!robotBase.IsFinite || !robotBase.R.IsOrthonormal(OrthoTol) || !InBounds(robotBase.P))
            throw new InvalidDataException("tWorldRobotBase must be finite bounded orthonormal SE(3).");

        string safeManifest = RobotPackageAndMeshLoader.ResolveSafePath(sandboxRootDir, relativeManifestPath, RobotPackageAndMeshLoader.MaxConfigBytes);
        string json = StrictUtf8.GetString(ReadBounded(safeManifest, RobotPackageAndMeshLoader.MaxConfigBytes));
        using var doc = ParseJsonStrict(json.Length > 0 && json[0] == '\uFEFF' ? json[1..] : json);
        CheckNoDuplicateKeysRecursive(doc.RootElement, 0);
        var root = ReadObjNoDup(doc.RootElement, "root");
        if (ReqStr(root, "schema_id") != SchemaId || ReqStr(root, "units") != "mm" || ReqStr(root, "coordinate_handedness") != "right_handed" ||
            ReqStr(root, "stl_format") != "binary_little_endian" || ReqStr(root, "cypweld_quaternion_convention") != "xyzw" ||
            ReqStr(root, "controller_scene3d_quaternion_convention") != "wxyz")
            throw new InvalidDataException("Invalid display mesh schema, units, handedness, format, or quaternion convention.");
        if (!ReqBool(root, "hmi_sil_compatible") || ReqBool(root, "hardware_validated") || ReqBool(root, "live_acquisition") ||
            (root.TryGetValue("nominal_cad_not_as_built", out var nomEl) && !ReqBoolVal(nomEl, "nominal_cad_not_as_built")))
            throw new InvalidDataException("SIL safety/provenance locks violated.");

        var lim = root.TryGetValue("hmi_target_limits", out var limEl) ? ReadObjNoDup(limEl, "hmi_target_limits") : throw new InvalidDataException("Missing hmi_target_limits.");
        int limTri = ReqInt(lim, "max_triangles"); long limBytes = ReqLong(lim, "max_bytes");
        if (limTri < 1 || limTri > RobotPackageAndMeshLoader.MaxStlTriangles || limBytes < 134 || limBytes > RobotPackageAndMeshLoader.MaxStlBytes)
            throw new InvalidDataException("hmi_target_limits outside RobotHmi.Scene3D.Core caps.");

        string wpFrameId = ReqSafeId(root, "workpiece_frame_id"), stlRelUri = ReqStr(root, "stl_relative_uri");
        if (stlRelUri.StartsWith('/') || stlRelUri.StartsWith('\\') || Path.IsPathRooted(stlRelUri))
            throw new UnauthorizedAccessException("stl_relative_uri must be a relative path inside sandbox root.");
        string stlSha = ReqHex64(root, "stl_sha256"); int triCount = ReqInt(root, "triangle_count"); long byteLen = ReqLong(root, "byte_length");
        if (triCount < 1 || triCount > limTri || byteLen != 84L + 50L * triCount || byteLen > limBytes)
            throw new InvalidDataException("triangle_count or byte_length violates Binary STL or hmi_target_limits.");
        if ((root.TryGetValue("hmi_target_scene_node_id", out var nidEl) && ReqStrVal(nidEl, "hmi_target_scene_node_id") != TargetNodeId) ||
            (root.TryGetValue("hmi_target_mesh_key", out var mkEl) && ReqStrVal(mkEl, "hmi_target_mesh_key") != TargetMeshKey))
            throw new InvalidDataException($"Target node/mesh key must be '{TargetNodeId}' / '{TargetMeshKey}'.");
        if (!root.TryGetValue("t_world_from_workpiece", out var tfEl)) throw new InvalidDataException("Missing t_world_from_workpiece.");

        var tWorldWp = ParseRigidTransform(tfEl);
        var tBaseWp = robotBase.Inverse().Multiply(tWorldWp);
        if (!tBaseWp.IsFinite || !tBaseWp.R.IsOrthonormal(OrthoTol) || !InBounds(tBaseWp.P))
            throw new InvalidDataException("Computed T_base_workpiece is not finite bounded orthonormal SE(3).");

        string safeStl = RobotPackageAndMeshLoader.ResolveSafePath(sandboxRootDir, stlRelUri, limBytes);
        byte[] raw = ReadBounded(safeStl, limBytes);
        if (raw.Length != byteLen || Encoding.ASCII.GetString(raw, 0, 5).Equals("solid", StringComparison.OrdinalIgnoreCase) ||
            BinaryPrimitives.ReadUInt32LittleEndian(raw.AsSpan(80, 4)) != (uint)triCount)
            throw new InvalidDataException("Binary STL header, size, or triangle count mismatch.");
        string actualSha = Convert.ToHexString(SHA256.HashData(raw)).ToLowerInvariant();
        if (!string.Equals(actualSha, stlSha, StringComparison.Ordinal)) throw new InvalidDataException("STL SHA-256 mismatch.");

        var mesh = RobotPackageAndMeshLoader.ParseStl(raw, TargetMeshKey);
        if (mesh.TriangleCount != triCount) throw new InvalidDataException("Parsed STL triangle count mismatch.");
        return new(wpFrameId, stlRelUri, actualSha, byteLen, triCount, TargetNodeId, TargetMeshKey, tWorldWp, tBaseWp, mesh);
    }

    private static RigidTransform3d ParseRigidTransform(JsonElement el)
    {
        var tf = ReadObjNoDup(el, "t_world_from_workpiece");
        double[] tr = ReqDoubles(tf, "translation_mm", 3), qx = ReqDoubles(tf, "rotation_xyzw", 4), qw = ReqDoubles(tf, "rotation_wxyz_mirror", 4), m = ReqDoubles(tf, "matrix_4x4_row_major", 16);
        var tVec = new Vec3d(tr[0], tr[1], tr[2]);
        if (!InBounds(tVec) || Math.Abs(qw[0] - qx[3]) > QuatTol || Math.Abs(qw[1] - qx[0]) > QuatTol || Math.Abs(qw[2] - qx[1]) > QuatTol || Math.Abs(qw[3] - qx[2]) > QuatTol)
            throw new InvalidDataException("translation_mm out of range or rotation_wxyz_mirror disagrees with rotation_xyzw.");
        var rXyzw = Mat3d.FromQuaternionWxyz(qx[3], qx[0], qx[1], qx[2], QuatTol);
        var rMat = new Mat3d(m[0], m[1], m[2], m[4], m[5], m[6], m[8], m[9], m[10]);
        if (Math.Abs(m[12]) > 1e-6 || Math.Abs(m[13]) > 1e-6 || Math.Abs(m[14]) > 1e-6 || Math.Abs(m[15] - 1.0) > 1e-6 ||
            !rMat.IsOrthonormal(OrthoTol) || !rXyzw.ApproxEquals(rMat, OrthoTol) || !tVec.ApproxEquals(new Vec3d(m[3], m[7], m[11]), TransTolMm))
            throw new InvalidDataException("Rigid transform fields are non-orthonormal or mutually inconsistent.");
        return new(rMat, tVec);
    }

    private static readonly UTF8Encoding StrictUtf8 = new(encoderShouldEmitUTF8Identifier: false, throwOnInvalidBytes: true);
    private static bool InBounds(Vec3d v) => v.IsFinite && v.Length <= MaxCoordMm;
    private static void CheckNoDuplicateKeysRecursive(JsonElement el, int depth)
    {
        if (depth > 64) throw new InvalidDataException("JSON nesting exceeds maximum depth.");
        if (el.ValueKind == JsonValueKind.Object)
        {
            var seen = new HashSet<string>(StringComparer.Ordinal);
            foreach (var p in el.EnumerateObject())
            {
                if (!seen.Add(p.Name)) throw new InvalidDataException($"Duplicate key '{p.Name}'.");
                CheckNoDuplicateKeysRecursive(p.Value, depth + 1);
            }
        }
        else if (el.ValueKind == JsonValueKind.Array)
        {
            foreach (var item in el.EnumerateArray()) CheckNoDuplicateKeysRecursive(item, depth + 1);
        }
    }
    private static byte[] ReadBounded(string path, long maxBytes)
    {
        using var fs = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read); using var ms = new MemoryStream();
        byte[] buf = new byte[Math.Min(65536, (int)Math.Min(maxBytes + 1, int.MaxValue))];
        for (long tot = 0; ; ) { int r = fs.Read(buf, 0, buf.Length); if (r <= 0) return ms.ToArray(); if ((tot += r) > maxBytes) throw new InvalidDataException($"File exceeds {maxBytes} B."); ms.Write(buf, 0, r); }
    }
    private static JsonDocument ParseJsonStrict(string json)
    { try { return JsonDocument.Parse(json, new JsonDocumentOptions { AllowTrailingCommas = false, CommentHandling = JsonCommentHandling.Disallow }); } catch (JsonException ex) { throw new InvalidDataException($"Malformed JSON: {ex.Message}", ex); } }
    private static Dictionary<string, JsonElement> ReadObjNoDup(JsonElement el, string ctx)
    { if (el.ValueKind != JsonValueKind.Object) throw new InvalidDataException($"Expected object '{ctx}'."); var m = new Dictionary<string, JsonElement>(StringComparer.Ordinal); foreach (var p in el.EnumerateObject()) if (!m.TryAdd(p.Name, p.Value)) throw new InvalidDataException($"Duplicate key '{p.Name}'."); return m; }
    private static string ReqStr(Dictionary<string, JsonElement> o, string k) => o.TryGetValue(k, out var v) ? ReqStrVal(v, k) : throw new InvalidDataException($"Missing '{k}'.");
    private static string ReqStrVal(JsonElement v, string k) => v.ValueKind == JsonValueKind.String && v.GetString() is { Length: > 0 } s ? s : throw new InvalidDataException($"Invalid '{k}'.");
    private static bool ReqBool(Dictionary<string, JsonElement> o, string k) => o.TryGetValue(k, out var v) ? ReqBoolVal(v, k) : throw new InvalidDataException($"Missing bool '{k}'.");
    private static bool ReqBoolVal(JsonElement v, string k) => v.ValueKind is JsonValueKind.True or JsonValueKind.False ? v.GetBoolean() : throw new InvalidDataException($"Invalid bool '{k}'.");
    private static int ReqInt(Dictionary<string, JsonElement> o, string k) => o.TryGetValue(k, out var v) && v.ValueKind == JsonValueKind.Number && v.TryGetInt32(out int i) ? i : throw new InvalidDataException($"Missing int '{k}'.");
    private static long ReqLong(Dictionary<string, JsonElement> o, string k) => o.TryGetValue(k, out var v) && v.ValueKind == JsonValueKind.Number && v.TryGetInt64(out long l) ? l : throw new InvalidDataException($"Missing long '{k}'.");
    private static string ReqSafeId(Dictionary<string, JsonElement> o, string k) { string s = ReqStr(o, k); if (s.Length > 64 || s.Any(c => c < 0x21 || c > 0x7E)) throw new InvalidDataException($"Invalid id '{k}'."); return s; }
    private static string ReqHex64(Dictionary<string, JsonElement> o, string k) { string s = ReqStr(o, k); if (s.Length != 64 || !s.All(Uri.IsHexDigit)) throw new InvalidDataException($"Invalid sha256 '{k}'."); return s.ToLowerInvariant(); }
    private static double[] ReqDoubles(Dictionary<string, JsonElement> o, string k, int n)
    { if (!o.TryGetValue(k, out var v) || v.ValueKind != JsonValueKind.Array || v.GetArrayLength() != n) throw new InvalidDataException($"Expected array[{n}] '{k}'."); var a = new double[n]; int i = 0; foreach (var x in v.EnumerateArray()) { if (x.ValueKind != JsonValueKind.Number || !x.TryGetDouble(out double d) || !double.IsFinite(d)) throw new InvalidDataException($"Non-finite '{k}[{i}]'."); a[i++] = d; } return a; }
}
