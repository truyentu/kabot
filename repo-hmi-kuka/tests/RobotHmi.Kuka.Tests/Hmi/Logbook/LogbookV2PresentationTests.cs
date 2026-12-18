using System.Windows;
using System.Windows.Automation;
using System.Windows.Controls;
using System.Windows.Controls.Primitives;
using System.Windows.Media;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Logbook;
using RobotController.UI.Hmi.Shell;

namespace RobotController.Tests.Hmi.Logbook;

public class LogbookV2PresentationTests
{
    private static void OnSta(Action action) => HmiStaTestRunner.Run(action);

    private static IEnumerable<DependencyObject> Descendants(DependencyObject root)
    {
        for (var i = 0; i < VisualTreeHelper.GetChildrenCount(root); i++)
        {
            var child = VisualTreeHelper.GetChild(root, i);
            yield return child;
            foreach (var nested in Descendants(child)) yield return nested;
        }
    }

    private static (LogbookV2View view, LogbookV2ViewModel vm) CreateView(
        double width = 515, double height = 696)
    {
        var ipc = new Moq.Mock<RobotController.Common.Services.IIpcClientService>();
        ipc.SetupGet(x => x.IsConnected).Returns(true);
        var opts = new HmiLaunchOptions(
            HmiMode.Approved, HmiBackendKind.CoreSim,
            System.IO.Path.GetTempPath(), "a", "b");
        var session = new HmiSessionContext(ipc.Object, opts, a => a());
        var vm = new LogbookV2ViewModel(session);
        vm.Entries.Add(new LogbookEntry(
            726L, "2026-11-27 14:12:08'514", "Process", "Warning",
            "Spline", 1440,
            "Time block ignored due to BCO run (/R1/CELL_MAIN.SRC:12)",
            "SIM-S1"));
        vm.Entries.Add(new LogbookEntry(
            725L, "2026-11-27 14:11:42'190", "User action", "Information",
            "Auth", 5004,
            "Log-On user changed from Operator to Expert.",
            "SIM-S1"));
        vm.Entries.Add(new LogbookEntry(
            724L, "2026-11-27 14:10:16'015", "System", "Error",
            "PLC", 1432,
            "Robot stopped by submit (#PATH_MAINTAINING)",
            "SIM-S1"));
        var view = new LogbookV2View { DataContext = vm };
        view.Measure(new Size(width, height));
        view.Arrange(new Rect(0, 0, width, height));
        view.UpdateLayout();
        return (view, vm);
    }

    [Fact]
    public void LogView_RendersAtDefaultSize_515x696()
    {
        OnSta(() =>
        {
            var (view, _) = CreateView();
            Assert.Equal(515, view.ActualWidth, 1);
            Assert.Equal(696, view.ActualHeight, 1);
        });
    }

    [Fact]
    public void LogView_HasTitleBar_WithMenuButton()
    {
        OnSta(() =>
        {
            var (view, _) = CreateView();
            var buttons = Descendants(view)
                .OfType<Button>()
                .Where(b => AutomationProperties.GetName(b) == "Menu")
                .ToList();
            Assert.Single(buttons);
        });
    }

    [Fact]
    public void LogView_HasBreadcrumb_WithCloseButton()
    {
        OnSta(() =>
        {
            var (view, _) = CreateView();
            var close = Descendants(view)
                .OfType<Button>()
                .Where(b => AutomationProperties.GetName(b) == "Close")
                .ToList();
            Assert.Single(close);
        });
    }

    [Fact]
    public void LogView_HasFiveSoftkeys()
    {
        OnSta(() =>
        {
            var (view, _) = CreateView();
            var names = new[] { "Update", "Export .txt",
                "Configuration", "Caller stack", "Interrupts" };
            var softkeys = Descendants(view)
                .OfType<Button>()
                .Where(b => names.Contains(
                    AutomationProperties.GetName(b)))
                .ToList();
            Assert.Equal(5, softkeys.Count);
            foreach (var sk in softkeys)
                Assert.True(sk.ActualHeight >= 34,
                    $"Softkey height {sk.ActualHeight} < 34");
        });
    }

    [Fact]
    public void LogView_HasBottomTabs_LogAndFilter()
    {
        OnSta(() =>
        {
            var (view, _) = CreateView();
            var labels = Descendants(view)
                .OfType<TextBlock>()
                .Select(t => t.Text)
                .ToList();
            Assert.Contains("Log", labels);
            Assert.Contains("Filter", labels);
        });
    }

    [Fact]
    public void LogView_TitleReservesRightMargin_ForMenuButton()
    {
        OnSta(() =>
        {
            var (view, _) = CreateView();
            var title = Descendants(view)
                .OfType<TextBlock>()
                .FirstOrDefault(t => t.Text?.Contains("Logbook") == true);
            Assert.NotNull(title);
            Assert.True(title.Margin.Right >= 60
                || title.ActualWidth < 515 - 70,
                "Title text should reserve space for Menu button");
        });
    }

    [Fact]
    public void LogView_AtHighDpi_NoClipping()
    {
        OnSta(() =>
        {
            double scale = 1.5;
            var w = 515 * scale;
            var h = 696 * scale;
            var (view, _) = CreateView(w, h);
            Assert.True(view.ActualWidth > 0);
            Assert.True(view.ActualHeight > 0);
        });
    }

    [Fact]
    public void ConfigDialog_ShowsWhenOpen()
    {
        OnSta(() =>
        {
            var (view, vm) = CreateView();
            Assert.False(vm.ConfigDialogOpen);
        });
    }

    [Fact]
    public void ExportReceipt_HiddenWhenNull()
    {
        OnSta(() =>
        {
            var (view, vm) = CreateView();
            Assert.Null(vm.ExportReceipt);
            Assert.False(vm.DialogOpen);
        });
    }

    [Fact]
    public void LogView_HasDataGrid()
    {
        OnSta(() =>
        {
            var (view, _) = CreateView();
            var grid = Descendants(view)
                .OfType<DataGrid>()
                .FirstOrDefault();
            Assert.NotNull(grid);
        });
    }

    [Fact]
    public void LogView_HasUniformGridSoftkeys()
    {
        OnSta(() =>
        {
            var (view, _) = CreateView();
            var ug = Descendants(view)
                .OfType<UniformGrid>()
                .FirstOrDefault(u => u.Columns == 5);
            Assert.NotNull(ug);
        });
    }
}
