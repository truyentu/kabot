using Avalonia;
using Avalonia.Controls.ApplicationLifetimes;
using Avalonia.Styling;
using Avalonia.Themes.Fluent;
using RobotHmi.Abstractions;
using RobotHmi.Scene3D.Core;
using RobotHmi.Studio.Bridge;
using RobotHmi.Studio.Shell;

namespace RobotHmi.Studio;

public sealed class App : Application
{
    public static StudioLaunchOptions LaunchOptions { get; set; } = StudioLaunchOptions.Empty;

    public override void Initialize()
    {
        RequestedThemeVariant = ThemeVariant.Dark;
        Styles.Add(new FluentTheme());
    }

    public override void OnFrameworkInitializationCompleted()
    {
        if (ApplicationLifetime is IClassicDesktopStyleApplicationLifetime desktop)
        {
            var win = new StudioMainWindow();
            desktop.MainWindow = win;
            _ = ApplyLaunchOptionsSafe(win, LaunchOptions, out _);
        }
        base.OnFrameworkInitializationCompleted();
    }

    public static bool ApplyLaunchOptionsSafe(StudioMainWindow win, StudioLaunchOptions opt, out string error)
    {
        error = "";
        try
        {
            if (!Enum.IsDefined(opt.WorkpieceAttachment)) throw new ArgumentException("Invalid WorkpieceAttachment.");
            if (!string.IsNullOrWhiteSpace(opt.PackagesDir)) win.ConfigureRobotPackagesDirectory(opt.PackagesDir, opt.RobotYamlPath);
            if (!string.IsNullOrWhiteSpace(opt.DisplayMeshRootDir) && !string.IsNullOrWhiteSpace(opt.DisplayMeshManifestPath))
            {
                win.OlpWorkflow.LoadWeldStudioDisplayMesh(opt.DisplayMeshRootDir, opt.DisplayMeshManifestPath, opt.TWorldRobotBase);
                if (opt.WorkpieceAttachment == WorkpieceAttachmentFrame.PositionerFaceplate && !win.SetWorkpieceAttachmentFromUi(WorkpieceAttachmentFrame.PositionerFaceplate))
                { win.OlpWorkflow.ClearWorkpiece(); throw new InvalidOperationException("Cannot attach workpiece to positioner faceplate: active robot has no configured positioner."); }
                win.RefreshLocalTwinUiState();
            }
            if (!string.IsNullOrWhiteSpace(opt.RepEndpoint) && !string.IsNullOrWhiteSpace(opt.PubEndpoint))
            {
                var session = new StudioDaemonSession(SafetyBannerGuard.MaxDisconnectReactionMs);
                win.AttachDaemonSession(session, takeOwnership: true);
                if (!session.Connect(opt.RepEndpoint, opt.PubEndpoint)) { error = "Failed to connect daemon."; win.ReportStartupError(error); return false; }
            }
            return true;
        }
        catch (Exception ex) when (ex is IOException or InvalidDataException or UnauthorizedAccessException or ArgumentException or InvalidOperationException)
        { error = ex.Message; Console.Error.WriteLine($"[STUDIO_LAUNCH_ERROR] {error}"); win.ReportStartupError(error); return false; }
    }
}
