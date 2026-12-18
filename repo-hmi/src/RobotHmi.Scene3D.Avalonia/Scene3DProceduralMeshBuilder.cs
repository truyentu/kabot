using System.Numerics;
using RobotHmi.Scene3D.Core;

namespace RobotHmi.Scene3D.Avalonia;

/// <summary>Clean-room procedural 3D geometry &amp; Blinn-Phong lighting helpers (ADR-005, 0 OEM STL, 0 unsafe).</summary>
public static class Scene3DProceduralMeshBuilder
{
    public const int VertexFloatStride = 10; // clip(X,Y,Z,W) + worldNormal(X,Y,Z) + rgb(R,G,B); normal (0,0,0) = unlit
    private static readonly Vector3 KeyDir = Vector3.Normalize(new(0.42f, 0.55f, 0.72f)), FillDir = Vector3.Normalize(new(-0.55f, -0.40f, 0.50f)), KeyHalf = Vector3.Normalize(KeyDir + Vector3.UnitZ);

    public static Vector3 EvaluateBlinnPhongShade(Vector3 worldNormal, Vector3 baseColor)
    {
        float len = worldNormal.Length();
        if (!float.IsFinite(len) || len < 0.01f) return Vector3.Clamp(baseColor, Vector3.Zero, Vector3.One);
        var n = worldNormal / len; float ndl1 = Vector3.Dot(n, KeyDir);
        float d1 = MathF.Max(ndl1, 0f) + 0.30f * MathF.Max(-ndl1, 0f), d2 = MathF.Max(Vector3.Dot(n, FillDir), 0f), spec = MathF.Pow(MathF.Max(Vector3.Dot(n, KeyHalf), 0f), 28f) * 0.22f;
        return Vector3.Clamp(baseColor * (0.32f + 0.58f * d1 + 0.22f * d2) + new Vector3(spec), Vector3.Zero, Vector3.One);
    }

    public static Vector3 EvaluateSpeedHeatmapColor(double speedMmPerSec, double refMaxSpeedMmPerSec = 150.0)
    {
        double denom = double.IsFinite(refMaxSpeedMmPerSec) && refMaxSpeedMmPerSec > 1e-3 ? refMaxSpeedMmPerSec : 150.0;
        float t = double.IsFinite(speedMmPerSec) ? (float)Math.Clamp(speedMmPerSec / denom, 0.0, 1.0) : 0f;
        return t < 0.33f ? Vector3.Lerp(new(0.12f, 0.50f, 0.95f), new(0.10f, 0.88f, 0.85f), t / 0.33f)
             : t < 0.66f ? Vector3.Lerp(new(0.10f, 0.88f, 0.85f), new(0.95f, 0.82f, 0.14f), (t - 0.33f) / 0.33f)
             : Vector3.Lerp(new(0.95f, 0.82f, 0.14f), new(1.00f, 0.24f, 0.08f), (t - 0.66f) / 0.34f);
    }

    public static void AppendVertex(List<float> dst, Vector4 clip, Vector3 nrm, Vector3 col)
    {
        ArgumentNullException.ThrowIfNull(dst);
        dst.Add(clip.X); dst.Add(clip.Y); dst.Add(clip.Z); dst.Add(clip.W); dst.Add(nrm.X); dst.Add(nrm.Y); dst.Add(nrm.Z); dst.Add(col.X); dst.Add(col.Y); dst.Add(col.Z);
    }

    public static void AppendLine(List<float> lines, Vector3 a, Vector3 b, Matrix4x4 vp, Vector3 col)
    {
        ArgumentNullException.ThrowIfNull(lines);
        if (!IsFinite(a) || !IsFinite(b)) return;
        AppendVertex(lines, Vector4.Transform(new Vector4(a, 1f), vp), Vector3.Zero, col);
        AppendVertex(lines, Vector4.Transform(new Vector4(b, 1f), vp), Vector3.Zero, col);
    }

    public static void AppendLitTriangleMesh(List<float> tris, TriangleMesh3D mesh, RigidTransform3d tf, Matrix4x4 vp, Vector3 col)
    {
        ArgumentNullException.ThrowIfNull(tris); ArgumentNullException.ThrowIfNull(mesh);
        if (!tf.IsFinite || !tf.R.IsOrthonormal() || mesh.Vertices is null || mesh.Indices is null) return;
        var mvp = tf.ToNumericsMatrix4x4() * vp;
        var normals = mesh.Normals;
        for (int i = 0; i + 2 < mesh.Indices.Length; i += 3)
        {
            int i0 = mesh.Indices[i], i1 = mesh.Indices[i + 1], i2 = mesh.Indices[i + 2];
            if ((uint)i0 >= (uint)mesh.Vertices.Length || (uint)i1 >= (uint)mesh.Vertices.Length || (uint)i2 >= (uint)mesh.Vertices.Length) continue;
            var v0 = mesh.Vertices[i0]; var v1 = mesh.Vertices[i1]; var v2 = mesh.Vertices[i2];
            if (!IsFinite(v0) || !IsFinite(v1) || !IsFinite(v2)) continue;
            var fbN = Vector3.Cross(v1 - v0, v2 - v0);
            for (int k = 0; k < 3; k++)
            {
                int vi = mesh.Indices[i + k];
                bool hasVNorm = normals is not null && (uint)vi < (uint)normals.Length && IsFinite(normals[vi]) && normals[vi].LengthSquared() > 1e-12f;
                var ln = hasVNorm ? normals![vi] : fbN;
                var wn = tf.R.Multiply(new Vec3d(ln.X, ln.Y, ln.Z)).ToVector3();
                float nl = wn.Length(); wn = float.IsFinite(nl) && nl > 1e-6f ? wn / nl : Vector3.UnitZ;
                AppendVertex(tris, Vector4.Transform(new Vector4(mesh.Vertices[vi], 1f), mvp), wn, col);
            }
        }
    }

    public static void AppendFloorGridAndWorldTriad(List<float> lines, Matrix4x4 vp, bool showGrid, bool showFrames)
    {
        ArgumentNullException.ThrowIfNull(lines);
        if (showGrid)
            for (int v = -2000; v <= 2000; v += 250)
            {
                var c = v % 1000 == 0 ? new Vector3(0.24f, 0.33f, 0.42f) : new Vector3(0.15f, 0.21f, 0.27f);
                AppendLine(lines, new(v, -2000f, 0f), new(v, 2000f, 0f), vp, c);
                AppendLine(lines, new(-2000f, v, 0f), new(2000f, v, 0f), vp, c);
            }
        if (showFrames) AppendFrameTriad(lines, RigidTransform3d.Identity, 240.0, vp);
    }

    public static void AppendFrameTriad(List<float> lines, RigidTransform3d tf, double lenMm, Matrix4x4 vp)
    {
        ArgumentNullException.ThrowIfNull(lines);
        if (!double.IsFinite(lenMm) || lenMm <= 0.0 || !tf.IsFinite) return;
        var o = tf.P.ToVector3();
        AppendLine(lines, o, tf.TransformPoint(new Vec3d(lenMm, 0, 0)).ToVector3(), vp, new(0.95f, 0.24f, 0.22f));
        AppendLine(lines, o, tf.TransformPoint(new Vec3d(0, lenMm, 0)).ToVector3(), vp, new(0.22f, 0.88f, 0.36f));
        AppendLine(lines, o, tf.TransformPoint(new Vec3d(0, 0, lenMm)).ToVector3(), vp, new(0.24f, 0.56f, 1.00f));
    }

    public static void AppendProceduralRobotArm(List<float> tris, IReadOnlyList<Vec3d> chain, bool hasFlange, bool hasTcp, bool highlighted, Matrix4x4 vp, bool isGhost = false)
    {
        ArgumentNullException.ThrowIfNull(tris);
        if (chain is null || chain.Count < 2) return;
        float rs = isGhost ? 0.82f : 1.0f;
        var baseCol = isGhost ? new Vector3(0.16f, 0.62f, 0.76f) : highlighted ? new Vector3(1f, 0.85f, 0.10f) : new Vector3(0.23f, 0.30f, 0.34f);
        var armCol = isGhost ? RobotMaterialPalette.GhostArmColor : highlighted ? new Vector3(1f, 0.85f, 0.10f) : new Vector3(0.92f, 0.42f, 0.05f);
        var wristCol = isGhost ? new Vector3(0.32f, 0.78f, 0.90f) : new Vector3(0.26f, 0.33f, 0.38f);
        var jointCol = isGhost ? new Vector3(0.60f, 0.92f, 0.98f) : new Vector3(0.84f, 0.88f, 0.90f);
        var tcpCol = isGhost ? RobotMaterialPalette.GhostTcpColor : new Vector3(0.76f, 0.48f, 0.22f);

        var pBase = chain[0].ToVector3();
        AppendCylinder(tris, pBase, pBase + new Vector3(0f, 0f, 75f), 115f * rs, 95f * rs, vp, baseCol, 12);
        int armEnd = chain.Count - 1 - (hasTcp ? 1 : 0), span = Math.Max(1, armEnd);
        for (int i = 0; i < armEnd; i++)
        {
            float r0 = MathF.Max(22f, 56f - 28f * i / span) * rs, r1 = MathF.Max(20f, 52f - 28f * (i + 1) / span) * rs;
            var a = chain[i].ToVector3();
            AppendCylinder(tris, a, chain[i + 1].ToVector3(), r0, r1, vp, (hasFlange && i == armEnd - 1) ? wristCol : armCol, 10);
            if (i > 0) AppendSphere(tris, a, r0 * 0.92f, vp, jointCol, 5, 8);
        }
        var fl = chain[armEnd].ToVector3();
        AppendSphere(tris, fl, 24f * rs, vp, wristCol, 5, 8);
        if (hasTcp && armEnd + 1 < chain.Count) AppendCylinder(tris, fl, chain[armEnd + 1].ToVector3(), 18f * rs, 5f * rs, vp, tcpCol, 10);
    }

    public static void AppendProceduralPositioner(List<float> tris, List<float> lines, SceneNodeSnapshot node, bool highlighted, Matrix4x4 vp)
    {
        ArgumentNullException.ThrowIfNull(tris); ArgumentNullException.ThrowIfNull(lines); ArgumentNullException.ThrowIfNull(node);
        if (!node.WorldTransform.IsFinite || !node.WorldTransform.R.IsOrthonormal()) return;
        var col = highlighted ? new Vector3(1f, 0.85f, 0.10f) : new Vector3(0.38f, 0.47f, 0.52f);
        AppendCylinder(tris, node.WorldTransform.TransformPoint(new Vec3d(0, 0, -20)).ToVector3(), node.WorldTransform.TransformPoint(new Vec3d(0, 0, 16)).ToVector3(), 155f, 160f, vp, col, 14);
        AppendLine(lines, node.WorldTransform.TransformPoint(new Vec3d(0, 0, 18)).ToVector3(), node.WorldTransform.TransformPoint(new Vec3d(140, 0, 18)).ToVector3(), vp, new(1f, 0.50f, 0.12f));
    }

    public static void AppendBoxWireframe(List<float> lines, SceneNodeSnapshot node, Matrix4x4 vp, Vector3 col)
    {
        ArgumentNullException.ThrowIfNull(lines); ArgumentNullException.ThrowIfNull(node);
        if (!node.WorldTransform.IsFinite || !node.WorldTransform.R.IsOrthonormal() || !node.HalfExtentsMm.IsFinite) return;
        double hx = Math.Clamp(node.HalfExtentsMm.X, 8.0, 20000.0), hy = Math.Clamp(node.HalfExtentsMm.Y, 8.0, 20000.0), hz = Math.Clamp(node.HalfExtentsMm.Z, 8.0, 20000.0);
        Span<Vec3d> c = stackalloc Vec3d[8];
        for (int i = 0; i < 8; i++) c[i] = node.WorldTransform.TransformPoint(new Vec3d((i & 1) == 0 ? -hx : hx, (i & 2) == 0 ? -hy : hy, (i & 4) == 0 ? -hz : hz));
        ReadOnlySpan<int> edges = [0, 1, 2, 3, 4, 5, 6, 7, 0, 2, 1, 3, 4, 6, 5, 7, 0, 4, 1, 5, 2, 6, 3, 7];
        for (int e = 0; e < edges.Length; e += 2) AppendLine(lines, c[edges[e]].ToVector3(), c[edges[e + 1]].ToVector3(), vp, col);
    }

    public static void AppendCylinder(List<float> tris, Vector3 p0, Vector3 p1, float r0, float r1, Matrix4x4 vp, Vector3 col, int segs = 12)
    {
        ArgumentNullException.ThrowIfNull(tris);
        if (!IsFinite(p0) || !IsFinite(p1)) return;
        var d = p1 - p0; float len = d.Length();
        if (!float.IsFinite(len + r0 + r1) || len < 1e-2f || r0 < 0f || r1 < 0f || segs < 4) return;
        var axis = d / len; var u = Vector3.Normalize(Vector3.Cross(axis, MathF.Abs(axis.Z) < 0.9f ? Vector3.UnitZ : Vector3.UnitX));
        var v = Vector3.Cross(axis, u); float slope = (r0 - r1) / len;
        for (int i = 0; i < segs; i++)
        {
            float a0 = i * (MathF.Tau / segs), a1 = (i + 1) * (MathF.Tau / segs);
            var d0 = MathF.Cos(a0) * u + MathF.Sin(a0) * v; var d1 = MathF.Cos(a1) * u + MathF.Sin(a1) * v;
            var n0 = Vector3.Normalize(d0 + axis * slope); var n1 = Vector3.Normalize(d1 + axis * slope);
            Vector3 b0 = p0 + d0 * r0, b1 = p0 + d1 * r0, t0 = p1 + d0 * r1, t1 = p1 + d1 * r1;
            EmitTri(tris, b0, b1, t1, n0, n1, n1, vp, col); EmitTri(tris, b0, t1, t0, n0, n1, n0, vp, col);
            EmitTri(tris, p0, b1, b0, -axis, -axis, -axis, vp, col); EmitTri(tris, p1, t0, t1, axis, axis, axis, vp, col);
        }
    }

    public static void AppendSphere(List<float> tris, Vector3 center, float radius, Matrix4x4 vp, Vector3 col, int rings = 5, int segs = 8)
    {
        ArgumentNullException.ThrowIfNull(tris);
        if (!IsFinite(center) || !float.IsFinite(radius) || radius < 1e-2f || rings < 2 || segs < 4) return;
        for (int r = 0; r < rings; r++)
        {
            float ph0 = -MathF.PI * 0.5f + MathF.PI * r / rings, ph1 = -MathF.PI * 0.5f + MathF.PI * (r + 1) / rings, cp0 = MathF.Cos(ph0), sp0 = MathF.Sin(ph0), cp1 = MathF.Cos(ph1), sp1 = MathF.Sin(ph1);
            for (int s = 0; s < segs; s++)
            {
                float th0 = s * (MathF.Tau / segs), th1 = (s + 1) * (MathF.Tau / segs);
                Vector3 n00 = new(cp0 * MathF.Cos(th0), cp0 * MathF.Sin(th0), sp0), n10 = new(cp0 * MathF.Cos(th1), cp0 * MathF.Sin(th1), sp0);
                Vector3 n01 = new(cp1 * MathF.Cos(th0), cp1 * MathF.Sin(th0), sp1), n11 = new(cp1 * MathF.Cos(th1), cp1 * MathF.Sin(th1), sp1);
                EmitTri(tris, center + n00 * radius, center + n10 * radius, center + n11 * radius, n00, n10, n11, vp, col);
                EmitTri(tris, center + n00 * radius, center + n11 * radius, center + n01 * radius, n00, n11, n01, vp, col);
            }
        }
    }

    private static bool IsFinite(Vector3 v) => float.IsFinite(v.X) && float.IsFinite(v.Y) && float.IsFinite(v.Z);
    private static void EmitTri(List<float> tris, Vector3 a, Vector3 b, Vector3 c, Vector3 na, Vector3 nb, Vector3 nc, Matrix4x4 vp, Vector3 col)
    { AppendVertex(tris, Vector4.Transform(new Vector4(a, 1f), vp), na, col); AppendVertex(tris, Vector4.Transform(new Vector4(b, 1f), vp), nb, col); AppendVertex(tris, Vector4.Transform(new Vector4(c, 1f), vp), nc, col); }
}
