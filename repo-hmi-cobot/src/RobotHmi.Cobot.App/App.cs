using Avalonia;
using Avalonia.Controls.ApplicationLifetimes;
using Avalonia.Themes.Fluent;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.Shell;

namespace RobotHmi.Cobot;

public sealed class App : Application
{
    public static CobotLaunchOptions LaunchOptions { get; set; } = CobotLaunchOptions.Empty;

    public override void Initialize()
    {
        Styles.Add(new FluentTheme());
    }

    public static (OmniCoreMainWindow Window, CobotDaemonClient Client, Action Cleanup) CreateStandaloneDesktopSession()
    {
        var client = new CobotDaemonClient(SafetyBannerGuard.MaxDisconnectReactionMs);
        OmniCoreMainWindow win;
        try { win = new OmniCoreMainWindow(daemonClient: client, autoLoadStandardTechPacks: false); }
        catch { client.Dispose(); throw; }

        int disposed = 0;
        Action cleanup = () =>
        {
            if (Interlocked.Exchange(ref disposed, 1) != 0) return;
            try { client.Dispose(); } catch { }
        };
        win.Closed += (_, _) => cleanup();
        return (win, client, cleanup);
    }

    public override void OnFrameworkInitializationCompleted()
    {
        if (ApplicationLifetime is IClassicDesktopStyleApplicationLifetime desktop)
        {
            var (win, _, cleanup) = CreateStandaloneDesktopSession();
            desktop.MainWindow = win;
            desktop.Exit += (_, _) => cleanup();
            _ = ApplyLaunchOptionsSafe(win, LaunchOptions, out _);
        }
        base.OnFrameworkInitializationCompleted();
    }

    public static bool ApplyLaunchOptionsSafe(OmniCoreMainWindow win, CobotLaunchOptions opt, out string error)
    {
        ArgumentNullException.ThrowIfNull(win);
        ArgumentNullException.ThrowIfNull(opt);
        error = "";
        try
        {
            opt.ValidateEndpointsOrThrow();
            if (!string.IsNullOrWhiteSpace(opt.PackagesDir))
                win.ViewportStage.RobotVisualSync?.ConfigurePackagesDirectory(opt.PackagesDir, opt.RobotYamlPath);
            if (opt.HasDaemonEndpoints)
            {
                win.HeaderBar.SetEndpoints(opt.RepEndpoint!, opt.PubEndpoint!);
                if (!win.TryReconnectDaemon(opt.RepEndpoint!, opt.PubEndpoint!))
                {
                    error = $"Failed to connect to controller daemon ({opt.RepEndpoint} / {opt.PubEndpoint}).";
                    Console.Error.WriteLine($"[COBOT_LAUNCH_ERROR] {error}");
                    return false;
                }
            }
            return true;
        }
        catch (Exception ex) when (ex is IOException or InvalidDataException or UnauthorizedAccessException or ArgumentException or InvalidOperationException)
        {
            error = ex.Message;
            Console.Error.WriteLine($"[COBOT_LAUNCH_ERROR] {error}");
            return false;
        }
    }
}
