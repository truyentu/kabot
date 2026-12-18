using System.Globalization;
using Avalonia;
using RobotHmi.Abstractions;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using RobotHmi.Studio.Bridge;

namespace RobotHmi.Studio;

public sealed record StudioLaunchOptions(
    string? RepEndpoint, string? PubEndpoint, string? PackagesDir, string? RobotYamlPath,
    string? DisplayMeshRootDir, string? DisplayMeshManifestPath, RigidTransform3d? TWorldRobotBase)
{
    public static readonly StudioLaunchOptions Empty = new(null, null, null, null, null, null, null);
    public WorkpieceAttachmentFrame WorkpieceAttachment { get; init; } = WorkpieceAttachmentFrame.WorldBase;

    public static StudioLaunchOptions Parse(string[] args)
    {
        ArgumentNullException.ThrowIfNull(args);
        string? rep = ReadArg(args, "--rep"), pub = ReadArg(args, "--pub"), pkg = ReadArg(args, "--packages-dir"), yaml = ReadArg(args, "--robot-yaml"), mr = ReadArg(args, "--display-mesh-root"), mm = ReadArg(args, "--display-mesh"), bp = ReadArg(args, "--robot-base-xyz-rpy-deg"), wa = ReadArg(args, "--workpiece-attach");
        if ((rep is null) != (pub is null) || (yaml is not null && pkg is null) || (mr is null) != (mm is null))
            throw new ArgumentException("Paired CLI options (--rep/--pub, --display-mesh-root/--display-mesh) must be provided together and --robot-yaml requires --packages-dir.");
        var attach = wa is null ? WorkpieceAttachmentFrame.WorldBase : wa.ToLowerInvariant() switch
        { "world" or "base" => WorkpieceAttachmentFrame.WorldBase, "positioner" or "e1" or "faceplate" => WorkpieceAttachmentFrame.PositionerFaceplate, _ => throw new ArgumentException($"Invalid '--workpiece-attach' value '{wa}'.") };
        return new(rep, pub, pkg, yaml, mr, mm, string.IsNullOrWhiteSpace(bp) ? null : ParseXyzRpyDeg(bp)) { WorkpieceAttachment = attach };
    }

    internal static string? ReadArg(string[] args, string key)
    {
        string? found = null;
        for (int i = 0; i < args.Length; i++)
        {
            string? a = args[i];
            if (a is null) continue;
            if (a.StartsWith(key + "=", StringComparison.OrdinalIgnoreCase))
            { if (found is not null) throw new ArgumentException($"Duplicate '{key}'."); string v = a[(key.Length + 1)..]; found = string.IsNullOrWhiteSpace(v) ? throw new ArgumentException($"Missing '{key}'.") : v; }
            else if (string.Equals(a, key, StringComparison.OrdinalIgnoreCase))
            { if (found is not null) throw new ArgumentException($"Duplicate '{key}'."); found = i + 1 < args.Length && !string.IsNullOrWhiteSpace(args[i + 1]) && !args[i + 1].StartsWith("--", StringComparison.Ordinal) ? args[++i] : throw new ArgumentException($"Missing '{key}'."); }
        }
        return found;
    }

    private static RigidTransform3d ParseXyzRpyDeg(string csv)
    {
        var p = csv.Split(',', StringSplitOptions.TrimEntries); if (p.Length != 6) throw new ArgumentException("Expected 6 CSV values.");
        var v = new double[6];
        for (int i = 0; i < 6; i++) if (!double.TryParse(p[i], NumberStyles.Float, CultureInfo.InvariantCulture, out v[i]) || !double.IsFinite(v[i]) || (i < 3 && Math.Abs(v[i]) > 1e6)) throw new ArgumentException($"Invalid value[{i}].");
        const double d2r = Math.PI / 180.0; return RigidTransform3d.FromXyzRpy(new Vec3d(v[0], v[1], v[2]), new Vec3d(v[3] * d2r, v[4] * d2r, v[5] * d2r));
    }
}

public static class Program
{
    [STAThread]
    public static int Main(string[] args)
    {
        args ??= [];
        if (args.Any(a => string.Equals(a, "--headless-smoke", StringComparison.OrdinalIgnoreCase)))
            return RunHeadlessSmoke(args);
        try { App.LaunchOptions = StudioLaunchOptions.Parse(args); }
        catch (ArgumentException ex) { Console.Error.WriteLine($"[STUDIO_CLI_ERROR] {ex.Message}"); return 2; }
        BuildAvaloniaApp().StartWithClassicDesktopLifetime(args);
        return 0;
    }

    public static AppBuilder BuildAvaloniaApp() => AppBuilder.Configure<App>().UsePlatformDetect().LogToTrace();

    private static int RunHeadlessSmoke(string[] args)
    {
        string? rep, pub;
        try
        {
            rep = StudioLaunchOptions.ReadArg(args, "--rep");
            pub = StudioLaunchOptions.ReadArg(args, "--pub");
            if ((rep is null) != (pub is null))
                throw new ArgumentException("Paired CLI options (--rep/--pub) must be provided together.");
        }
        catch (ArgumentException ex) { Console.Error.WriteLine($"[STUDIO_CLI_ERROR] {ex.Message}"); return 2; }
        using var session = new StudioDaemonSession(SafetyBannerGuard.MaxDisconnectReactionMs);
        if (!session.LastSafetyBanner.MotionLocked) return 2;
        if (!string.IsNullOrWhiteSpace(rep) && !string.IsNullOrWhiteSpace(pub))
        {
            if (!session.Connect(rep, pub)) return 3;
            var snap = session.PollNow();
            if (snap.Freshness != ConnectionFreshnessState.ConnectedFresh) return 4;
            Console.WriteLine($"[STUDIO_HEADLESS_SMOKE_PASS] schema={session.NegotiatedSchemaVersion} mode={snap.OperatingMode}");
            return 0;
        }
        Console.WriteLine($"[STUDIO_HEADLESS_SMOKE_PASS] offline banner={session.LastSafetyBanner.State}");
        return 0;
    }
}
