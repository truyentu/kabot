using System.IO;
using System.Windows;
using System.Windows.Threading;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Bridge;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Shell;

namespace RobotController.UI;

public partial class App : Application
{
    private HmiShellViewModel? _shellVm;

    public static (HmiShellView Window, HmiShellViewModel ViewModel, HmiSessionContext Session) CreateApprovedShell(
        HmiLaunchOptions options,
        Dispatcher dispatcher,
        IIpcClientService? ipcOverride = null)
    {
        ArgumentNullException.ThrowIfNull(options);
        ArgumentNullException.ThrowIfNull(dispatcher);
        if (options.Mode != HmiMode.Approved)
            throw new ArgumentException("repo-hmi-kuka supports only HmiMode.Approved.", nameof(options));

        Directory.CreateDirectory(options.Workspace);
        var ipc = ipcOverride ?? new GenericDaemonIpcAdapter();
        var session = new HmiSessionContext(ipc, options, action =>
        {
            if (dispatcher.CheckAccess()) action();
            else dispatcher.BeginInvoke(action, DispatcherPriority.Send);
        });
        var vm = new HmiShellViewModel(session, options);
        string? pkgDir = options.PackagesDir ?? Environment.GetEnvironmentVariable("ROBOTHMI_REAL_ROBOTS_DIR") ?? Environment.GetEnvironmentVariable("ROBOTHMI_PACKAGES_DIR");
        if (!string.IsNullOrWhiteSpace(pkgDir) && Directory.Exists(pkgDir))
        {
            try { vm.RobotVisualSync.ConfigurePackagesDirectory(pkgDir, options.RobotYaml); vm.CellPackage.SyncFromCatalogAndRuntime(); }
            catch (Exception ex) when (ex is IOException or InvalidDataException or UnauthorizedAccessException or ArgumentException) { }
        }
        var shell = new HmiShellView(vm) { WindowStartupLocation = WindowStartupLocation.CenterScreen };
        return (shell, vm, session);
    }

    protected override void OnStartup(StartupEventArgs e)
    {
        base.OnStartup(e);
        bool staSmoke = e.Args.Any(a => string.Equals(a, "--sta-smoke", StringComparison.OrdinalIgnoreCase));
        var filteredArgs = e.Args.Where(a => !string.Equals(a, "--sta-smoke", StringComparison.OrdinalIgnoreCase)).ToArray();

        HmiLaunchOptions options;
        try { options = HmiLaunchOptions.Parse(filteredArgs); }
        catch (ArgumentException ex)
        {
            if (!staSmoke)
                MessageBox.Show(ex.Message, "Invalid HMI launch options", MessageBoxButton.OK, MessageBoxImage.Error);
            Shutdown(2);
            return;
        }

        var (shell, vm, _) = CreateApprovedShell(options, Dispatcher);
        _shellVm = vm;
        MainWindow = shell;
        if (staSmoke)
        {
            shell.ShowInTaskbar = false;
            shell.WindowState = WindowState.Minimized;
            shell.Show();
            Console.WriteLine($"[KUKA_STA_WPF_SMOKE_PASS] screen={vm.Screen} mode={options.Mode}");
            shell.Close();
            Shutdown(0);
            return;
        }

        shell.Show();
        shell.Activate();
    }

    protected override void OnExit(ExitEventArgs e)
    {
        _shellVm?.Dispose();
        base.OnExit(e);
    }
}
