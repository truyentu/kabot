using System.Numerics;
using Avalonia;
using RobotHmi.Scene3D.Core;

namespace RobotHmi.Scene3D.Avalonia;

public enum Scene3DCameraPreset { Perspective, TopXY, FrontXZ, SideYZ, Tcp, Fit }

/// <summary>Pure-math 3D camera rig: Orbit/Pan/Zoom, six presets (ISO/Top/Front/Side/TCP/Fit), pick ray, overlay basis, and screen projection.</summary>
public sealed class Scene3DCameraRig
{
    public const float MinDistanceMm = 150f, MaxDistanceMm = 20000f, MinPitchRad = -1.52f, MaxPitchRad = 1.52f, FovYRad = MathF.PI / 4f;
    public const float DefaultYawRad = 0.72f, DefaultPitchRad = 0.45f, DefaultDistanceMm = 2600.0f;
    public static readonly Vector3 DefaultTargetMm = new(200f, 0f, 400f);
    private const float OrbitRadPerPx = 0.008f, MaxTargetCoordMm = 1e5f;

    public Scene3DCameraPreset Preset { get; private set; } = Scene3DCameraPreset.Perspective;
    public float YawRad { get; set; } = DefaultYawRad;
    public float PitchRad { get; set; } = DefaultPitchRad;
    public float DistanceMm { get; set; } = DefaultDistanceMm;
    public Vector3 TargetMm { get; set; } = DefaultTargetMm;
    public float MinDistanceMmOverride { get; set; } = MinDistanceMm;

    public Vector3 GetEyePosition()
    {
        float d = SanitizeDist(), p = SanitizePitch(), y = SanitizeYaw(), cp = MathF.Cos(p);
        return ClampTarget(TargetMm) + new Vector3(d * cp * MathF.Cos(y), d * cp * MathF.Sin(y), d * MathF.Sin(p));
    }

    public void ResetDefault() => ResetTo(DefaultYawRad, DefaultPitchRad, DefaultDistanceMm, DefaultTargetMm);

    public void ResetTo(float yawRad, float pitchRad, float distanceMm, Vector3 targetMm)
    {
        Preset = Scene3DCameraPreset.Perspective;
        YawRad = float.IsFinite(yawRad) ? yawRad : DefaultYawRad;
        PitchRad = Math.Clamp(float.IsFinite(pitchRad) ? pitchRad : DefaultPitchRad, MinPitchRad, MaxPitchRad);
        DistanceMm = Math.Clamp(float.IsFinite(distanceMm) ? distanceMm : DefaultDistanceMm, EffectiveMinDist(), MaxDistanceMm);
        TargetMm = ClampTarget(targetMm);
    }

    public void FitBounds(Vec3d boundsMinMm, Vec3d boundsMaxMm) =>
        ApplyPreset(Scene3DCameraPreset.Fit, boundsMinMm: boundsMinMm, boundsMaxMm: boundsMaxMm);

    public void ApplyPreset(Scene3DCameraPreset preset, Vec3d? tcpPosMm = null, Vec3d? boundsMinMm = null, Vec3d? boundsMaxMm = null)
    {
        var normalized = Enum.IsDefined(preset) ? preset : Scene3DCameraPreset.Perspective;
        Preset = normalized;
        switch (normalized)
        {
            case Scene3DCameraPreset.TopXY: YawRad = 0f; PitchRad = 1.50f; break;
            case Scene3DCameraPreset.FrontXZ: YawRad = 0f; PitchRad = 0.05f; break;
            case Scene3DCameraPreset.SideYZ: YawRad = MathF.PI / 2f; PitchRad = 0.05f; break;
            case Scene3DCameraPreset.Tcp:
                YawRad = DefaultYawRad; PitchRad = 0.42f;
                if (tcpPosMm is { IsFinite: true } tcp) { TargetMm = ClampTarget(tcp); DistanceMm = 650f; }
                break;
            case Scene3DCameraPreset.Fit:
                YawRad = DefaultYawRad; PitchRad = DefaultPitchRad;
                if (boundsMinMm is { IsFinite: true } bMin && boundsMaxMm is { IsFinite: true } bMax)
                {
                    TargetMm = ClampTarget(bMin * 0.5 + bMax * 0.5);
                    double halfDiag = (bMax * 0.5 - bMin * 0.5).Length;
                    double fitDist = double.IsFinite(halfDiag) ? Math.Max(120.0, halfDiag) / MathF.Sin(FovYRad * 0.5f) * 1.15 : MaxDistanceMm;
                    DistanceMm = (float)Math.Clamp(fitDist, EffectiveMinDist(), MaxDistanceMm);
                }
                break;
            default: YawRad = DefaultYawRad; PitchRad = DefaultPitchRad; break;
        }
    }

    public void OrbitByPixels(double dx, double dy)
    {
        if (!double.IsFinite(dx) || !double.IsFinite(dy)) return;
        double newYaw = SanitizeYaw() - dx * OrbitRadPerPx, newPitch = SanitizePitch() + dy * OrbitRadPerPx;
        if (double.IsFinite(newYaw) && Math.Abs(newYaw) <= 1e6) YawRad = (float)newYaw;
        if (double.IsFinite(newPitch)) PitchRad = (float)Math.Clamp(newPitch, MinPitchRad, MaxPitchRad);
    }

    public void OrbitByRadians(float deltaYawRad, float deltaPitchRad)
    {
        if (!float.IsFinite(deltaYawRad) || !float.IsFinite(deltaPitchRad)) return;
        double newYaw = (double)SanitizeYaw() + deltaYawRad, newPitch = (double)SanitizePitch() + deltaPitchRad;
        if (double.IsFinite(newYaw) && Math.Abs(newYaw) <= 1e6) YawRad = (float)newYaw;
        if (double.IsFinite(newPitch)) PitchRad = (float)Math.Clamp(newPitch, MinPitchRad, MaxPitchRad);
    }

    public void PanByPixels(double dx, double dy, double viewportHeight)
    {
        if (!double.IsFinite(dx) || !double.IsFinite(dy) || !double.IsFinite(viewportHeight) || viewportHeight <= 1.0) return;
        var tgt = ClampTarget(TargetMm);
        var (right, up, _) = ComputeCameraBasis(tgt);
        double scale = 2.0 * SanitizeDist() * Math.Tan(FovYRad * 0.5) / viewportHeight;
        double ox = (-right.X * dx + up.X * dy) * scale, oy = (-right.Y * dx + up.Y * dy) * scale, oz = (-right.Z * dx + up.Z * dy) * scale;
        if (!double.IsFinite(ox) || !double.IsFinite(oy) || !double.IsFinite(oz)) return;
        TargetMm = ClampTarget(new Vec3d(tgt.X + ox, tgt.Y + oy, tgt.Z + oz));
    }

    public void ZoomByWheel(double deltaY)
    {
        if (double.IsFinite(deltaY) && deltaY != 0.0)
            DistanceMm = Math.Clamp(SanitizeDist() * MathF.Pow(0.88f, (float)Math.Clamp(deltaY, -10.0, 10.0)), EffectiveMinDist(), MaxDistanceMm);
    }

    public void ZoomByFactor(float factor)
    {
        if (float.IsFinite(factor) && factor > 0f)
            DistanceMm = Math.Clamp(SanitizeDist() * factor, EffectiveMinDist(), MaxDistanceMm);
    }

    public Matrix4x4 ComputeViewProj(double width, double height)
    {
        double w = double.IsFinite(width) && width > 1.0 ? width : 800.0;
        double h = double.IsFinite(height) && height > 1.0 ? height : 600.0;
        float aspect = (float)Math.Clamp(w / h, 0.1, 100.0);
        return Matrix4x4.CreateLookAt(GetEyePosition(), ClampTarget(TargetMm), Vector3.UnitZ) *
               Matrix4x4.CreatePerspectiveFieldOfView(FovYRad, aspect, 10f, 50000f);
    }

    public (Vector3 Right, Vector3 Up, Vector3 Forward, Matrix4x4 ViewProj) GetOverlayCameraState(double width, double height)
    {
        var (right, up, fwd) = ComputeCameraBasis(ClampTarget(TargetMm));
        return (right, up, fwd, ComputeViewProj(width, height));
    }

    public (Vec3d Origin, Vec3d Dir) BuildWorldPickRay(double sx, double sy, double w, double h)
    {
        if (!double.IsFinite(sx) || !double.IsFinite(sy) || !double.IsFinite(w) || !double.IsFinite(h) || w <= 1.0 || h <= 1.0)
            return (new Vec3d(0, 0, 1000), new Vec3d(0, 0, -1));
        var eye = GetEyePosition();
        var (right, up, fwd) = ComputeCameraBasis(ClampTarget(TargetMm));
        double nx = (2.0 * sx / w) - 1.0, ny = 1.0 - (2.0 * sy / h);
        double tanHalf = Math.Tan(FovYRad * 0.5), aspect = Math.Clamp(w / h, 0.1, 100.0);
        var dir = new Vec3d(fwd.X, fwd.Y, fwd.Z) + new Vec3d(right.X, right.Y, right.Z) * (nx * tanHalf * aspect) + new Vec3d(up.X, up.Y, up.Z) * (ny * tanHalf);
        double len = dir.Length;
        if (!dir.IsFinite || !double.IsFinite(len) || len <= 1e-9) return (new Vec3d(0, 0, 1000), new Vec3d(0, 0, -1));
        var unitDir = dir * (1.0 / len);
        return (new Vec3d(eye.X, eye.Y, eye.Z) + unitDir * 10.0, unitDir);
    }

    public bool ProjectToScreen(Vec3d p, Matrix4x4 vp, double w, double h, out Point screen)
    {
        screen = default;
        if (!p.IsFinite || !double.IsFinite(w) || !double.IsFinite(h) || w <= 1.0 || h <= 1.0) return false;
        var c = Vector4.Transform(new Vector4(p.ToVector3(), 1f), vp);
        if (!float.IsFinite(c.W) || MathF.Abs(c.W) < 1e-6f || c.W < 0f) return false;
        double sx = ((c.X / c.W) + 1.0) * 0.5 * w, sy = (1.0 - (c.Y / c.W)) * 0.5 * h;
        if (!double.IsFinite(sx) || !double.IsFinite(sy)) return false;
        screen = new Point(sx, sy);
        return true;
    }

    private (Vector3 Right, Vector3 Up, Vector3 Forward) ComputeCameraBasis(Vector3 target)
    {
        var diff = target - GetEyePosition();
        var fwd = diff.LengthSquared() > 1e-6f ? Vector3.Normalize(diff) : -Vector3.UnitX;
        var right = Vector3.Cross(fwd, Vector3.UnitZ);
        right = right.LengthSquared() > 1e-6f ? Vector3.Normalize(right) : Vector3.UnitX;
        return (right, Vector3.Normalize(Vector3.Cross(right, fwd)), fwd);
    }

    private float EffectiveMinDist() => Math.Clamp(float.IsFinite(MinDistanceMmOverride) ? MinDistanceMmOverride : MinDistanceMm, 10f, MaxDistanceMm);
    private float SanitizeYaw() => float.IsFinite(YawRad) ? YawRad : DefaultYawRad;
    private float SanitizeDist() => Math.Clamp(float.IsFinite(DistanceMm) ? DistanceMm : DefaultDistanceMm, EffectiveMinDist(), MaxDistanceMm);
    private float SanitizePitch() => Math.Clamp(float.IsFinite(PitchRad) ? PitchRad : DefaultPitchRad, MinPitchRad, MaxPitchRad);
    private static Vector3 ClampTarget(Vec3d v) => new(
        (float)Math.Clamp(double.IsFinite(v.X) ? v.X : 0.0, -MaxTargetCoordMm, MaxTargetCoordMm),
        (float)Math.Clamp(double.IsFinite(v.Y) ? v.Y : 0.0, -MaxTargetCoordMm, MaxTargetCoordMm),
        (float)Math.Clamp(double.IsFinite(v.Z) ? v.Z : 0.0, -MaxTargetCoordMm, MaxTargetCoordMm));
    private static Vector3 ClampTarget(Vector3 v) => new(
        Math.Clamp(float.IsFinite(v.X) ? v.X : 0f, -MaxTargetCoordMm, MaxTargetCoordMm),
        Math.Clamp(float.IsFinite(v.Y) ? v.Y : 0f, -MaxTargetCoordMm, MaxTargetCoordMm),
        Math.Clamp(float.IsFinite(v.Z) ? v.Z : 0f, -MaxTargetCoordMm, MaxTargetCoordMm));
}
