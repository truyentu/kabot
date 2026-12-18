using System.Numerics;

namespace RobotHmi.Scene3D.Core;

public enum KinematicsConventionKind { StandardDh, UrdfNdof }
public enum JointMotionKind { Revolute, Prismatic }
public enum ExternalAxisRole { Arm, Track, Positioner }
public enum WorkpieceAttachmentFrame { WorldBase, PositionerFaceplate }
public enum SceneNodeKind { RobotLink, Flange, Tcp, PositionerLink, WorkpieceFrame, WorkspaceZone, Obstacle, WeldSeam, PoseEnvelope, CustomMesh }

public readonly record struct Vec3d(double X, double Y, double Z)
{
    public static readonly Vec3d Zero = new(0.0, 0.0, 0.0);
    public bool IsFinite => double.IsFinite(X) && double.IsFinite(Y) && double.IsFinite(Z);
    public double Length => Math.Sqrt(X * X + Y * Y + Z * Z);
    public Vector3 ToVector3() => new((float)X, (float)Y, (float)Z);
    public static Vec3d operator +(Vec3d a, Vec3d b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static Vec3d operator -(Vec3d a, Vec3d b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static Vec3d operator *(Vec3d a, double s) => new(a.X * s, a.Y * s, a.Z * s);
    public static double Dot(Vec3d a, Vec3d b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
    public static Vec3d Cross(Vec3d a, Vec3d b) => new(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
    public Vec3d Normalize()
    { double len = Length; return double.IsFinite(len) && len > 1e-12 ? new(X / len, Y / len, Z / len) : throw new InvalidDataException("Degenerate zero-length vector."); }
    public bool ApproxEquals(Vec3d o, double tol) => Math.Abs(X - o.X) <= tol && Math.Abs(Y - o.Y) <= tol && Math.Abs(Z - o.Z) <= tol;
}

public readonly record struct Mat3d(double M00, double M01, double M02, double M10, double M11, double M12, double M20, double M21, double M22)
{
    public static readonly Mat3d Identity = new(1, 0, 0, 0, 1, 0, 0, 0, 1);
    public bool IsFinite => double.IsFinite(M00) && double.IsFinite(M01) && double.IsFinite(M02) && double.IsFinite(M10) && double.IsFinite(M11) && double.IsFinite(M12) && double.IsFinite(M20) && double.IsFinite(M21) && double.IsFinite(M22);
    public Mat3d Transpose() => new(M00, M10, M20, M01, M11, M21, M02, M12, M22);
    public double Determinant() => M00 * (M11 * M22 - M12 * M21) - M01 * (M10 * M22 - M12 * M20) + M02 * (M10 * M21 - M11 * M20);
    public Vec3d Multiply(Vec3d v) => new(M00 * v.X + M01 * v.Y + M02 * v.Z, M10 * v.X + M11 * v.Y + M12 * v.Z, M20 * v.X + M21 * v.Y + M22 * v.Z);
    public Mat3d Multiply(Mat3d b) => new(
        M00 * b.M00 + M01 * b.M10 + M02 * b.M20, M00 * b.M01 + M01 * b.M11 + M02 * b.M21, M00 * b.M02 + M01 * b.M12 + M02 * b.M22,
        M10 * b.M00 + M11 * b.M10 + M12 * b.M20, M10 * b.M01 + M11 * b.M11 + M12 * b.M21, M10 * b.M02 + M11 * b.M12 + M12 * b.M22,
        M20 * b.M00 + M21 * b.M10 + M22 * b.M20, M20 * b.M01 + M21 * b.M11 + M22 * b.M21, M20 * b.M02 + M21 * b.M12 + M22 * b.M22);
    public bool IsOrthonormal(double tol = 1e-4)
    {
        if (!IsFinite) return false;
        var p = Transpose().Multiply(this);
        return Math.Abs(p.M00 - 1) <= tol && Math.Abs(p.M11 - 1) <= tol && Math.Abs(p.M22 - 1) <= tol && Math.Abs(p.M01) <= tol && Math.Abs(p.M02) <= tol && Math.Abs(p.M10) <= tol && Math.Abs(p.M12) <= tol && Math.Abs(p.M20) <= tol && Math.Abs(p.M21) <= tol && Math.Abs(Determinant() - 1.0) <= tol;
    }
    public static Mat3d FromRpy(Vec3d rpyRad)
    {
        double cr = Math.Cos(rpyRad.X), sr = Math.Sin(rpyRad.X), cp = Math.Cos(rpyRad.Y), sp = Math.Sin(rpyRad.Y), cy = Math.Cos(rpyRad.Z), sy = Math.Sin(rpyRad.Z);
        return new(cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, -sp, cp * sr, cp * cr);
    }
    public static Mat3d FromAxisAngle(Vec3d axis, double angleRad)
    {
        var u = axis.Normalize(); double c = Math.Cos(angleRad), s = Math.Sin(angleRad), v = 1.0 - c;
        return new(u.X * u.X * v + c, u.X * u.Y * v - u.Z * s, u.X * u.Z * v + u.Y * s, u.Y * u.X * v + u.Z * s, u.Y * u.Y * v + c, u.Y * u.Z * v - u.X * s, u.Z * u.X * v - u.Y * s, u.Z * u.Y * v + u.X * s, u.Z * u.Z * v + c);
    }
    public static Mat3d FromQuaternionWxyz(double w, double x, double y, double z, double unitTol = 1e-3)
    {
        double n = Math.Sqrt(w * w + x * x + y * y + z * z);
        if (!double.IsFinite(n) || Math.Abs(n - 1.0) > unitTol) throw new InvalidDataException("Quaternion must be finite and unit-length.");
        w /= n; x /= n; y /= n; z /= n;
        return new(1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x), 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y));
    }
    public Vec3d ToRpy()
    {
        double cp = Math.Sqrt(M00 * M00 + M10 * M10), pitch = Math.Atan2(-M20, cp);
        double roll = cp > 1e-9 ? Math.Atan2(M21, M22) : (-M20 >= 0.0 ? Math.Atan2(M01, M11) : Math.Atan2(-M01, M11));
        return new(CleanZ(roll), CleanZ(pitch), CleanZ(cp > 1e-9 ? Math.Atan2(M10, M00) : 0.0));
    }
    public bool ApproxEquals(Mat3d o, double tol) =>
        Math.Abs(M00 - o.M00) <= tol && Math.Abs(M01 - o.M01) <= tol && Math.Abs(M02 - o.M02) <= tol && Math.Abs(M10 - o.M10) <= tol && Math.Abs(M11 - o.M11) <= tol && Math.Abs(M12 - o.M12) <= tol && Math.Abs(M20 - o.M20) <= tol && Math.Abs(M21 - o.M21) <= tol && Math.Abs(M22 - o.M22) <= tol;
    private static double CleanZ(double v) => Math.Abs(v) < 1e-12 ? 0.0 : v;
}

public readonly record struct RigidTransform3d(Mat3d R, Vec3d P)
{
    public static readonly RigidTransform3d Identity = new(Mat3d.Identity, Vec3d.Zero);
    public bool IsFinite => R.IsFinite && P.IsFinite;
    public static RigidTransform3d FromXyzRpy(Vec3d xyzMm, Vec3d rpyRad) => new(Mat3d.FromRpy(rpyRad), xyzMm);
    public RigidTransform3d Multiply(RigidTransform3d b) => new(R.Multiply(b.R), P + R.Multiply(b.P));
    public Vec3d TransformPoint(Vec3d p) => P + R.Multiply(p);
    public RigidTransform3d Inverse() { var rt = R.Transpose(); return new(rt, rt.Multiply(P * -1.0)); }
    public double[] ToRowMajor16() => [R.M00, R.M01, R.M02, P.X, R.M10, R.M11, R.M12, P.Y, R.M20, R.M21, R.M22, P.Z, 0, 0, 0, 1];
    public Matrix4x4 ToNumericsMatrix4x4() => new((float)R.M00, (float)R.M10, (float)R.M20, 0f, (float)R.M01, (float)R.M11, (float)R.M21, 0f, (float)R.M02, (float)R.M12, (float)R.M22, 0f, (float)P.X, (float)P.Y, (float)P.Z, 1f);
    public bool ApproxEquals(RigidTransform3d o, double posTolMm, double rotTol) => P.ApproxEquals(o.P, posTolMm) && R.ApproxEquals(o.R, rotTol);
}

public sealed record DhLinkParams(double AMm, double AlphaRad, double DMm, double ThetaOffsetRad, double Sign);
public sealed record UrdfJointParams(Vec3d OriginXyzMm, Vec3d OriginRpyRad, Vec3d Axis, double Sign);
public sealed record JointSpec3D(string Name, JointMotionKind Kind, ExternalAxisRole Role, double HomeSi, double MinSi, double MaxSi, DhLinkParams? Dh, UrdfJointParams? Urdf, string? VisualMeshPath = null);
public sealed record PositionerConfig3D(bool Configured, Vec3d BaseXyzMm, Vec3d BaseRpyRad, Vec3d FaceplateXyzMm, Vec3d FaceplateRpyRad, RigidTransform3d WorkpieceMount)
{ public static readonly PositionerConfig3D Empty = new(false, Vec3d.Zero, Vec3d.Zero, Vec3d.Zero, Vec3d.Zero, RigidTransform3d.Identity); }
public sealed record RobotKinematicsModel3D(string Name, KinematicsConventionKind Convention, int ArmDof, int ExtDof, int ExtTrackCount,
    Vec3d FlangeXyzMm, Vec3d FlangeRpyRad, Vec3d TcpXyzMm, Vec3d TcpRpyRad, PositionerConfig3D Positioner, IReadOnlyList<JointSpec3D> Joints)
{
    public string? BaseMeshPath { get; init; }
}
public sealed record JointFramePose3D(string JointName, ExternalAxisRole Role, RigidTransform3d WorldPose);
public sealed record FkResult3D(RigidTransform3d WorldFlange, RigidTransform3d WorldTcp, RigidTransform3d WorldWorkpiece,
    RigidTransform3d WorkpieceRelativeTcp, Vec3d WorldTcpRpyRad, Vec3d WorkpieceTcpRpyRad, IReadOnlyList<JointFramePose3D> JointFrames);
public sealed record TriangleMesh3D(string Name, Vector3[] Vertices, Vector3[] Normals, int[] Indices, int TriangleCount, Vec3d BoundsMinMm, Vec3d BoundsMaxMm);
public sealed record SceneObb3D(string Id, string Category, string ModeOrKind, Vec3d CenterBaseMm, Vec3d HalfExtentsMm, Mat3d RotationBase, bool IsViolation);
public sealed record AllowedPoseEnvelopeDto(string EnvelopeId, string FrameId, Vec3d CenterMm, Vec3d HalfExtentsMm, Mat3d Rotation, Vec3d MaxRpyDeviationRad);
public sealed record WeldSeamTrail3D(string SeamId, string FrameId, IReadOnlyList<Vec3d> PointsBaseMm, bool ArcActive, string? SourceSpanNodeId = null);
public sealed record SceneNodeSnapshot(string NodeId, SceneNodeKind Kind, RigidTransform3d WorldTransform, Vec3d HalfExtentsMm, string? MeshKey = null, string? Tag = null, bool Highlighted = false);
public readonly record struct ImmutableSceneGraphSnapshot(ulong FrameSequence, long TimestampMs, ulong SceneRevision,
    IReadOnlyList<SceneNodeSnapshot> Nodes, IReadOnlyList<string> ChangedNodeIds, IReadOnlyList<string> RemovedNodeIds,
    IReadOnlyList<SceneObb3D> Obbs, IReadOnlyList<WeldSeamTrail3D> WeldSeamTrails, IReadOnlyList<AllowedPoseEnvelopeDto> PoseEnvelopes);
