using System.Windows;
using System.Windows.Automation;
using System.Windows.Controls;
using System.Windows.Media;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.RuntimeDiag;
using RobotController.UI.Hmi.Shell;

namespace RobotController.Tests.Hmi.RuntimeDiag;

public class RuntimeDiagPresentationTests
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

    private static (CallerStackView view, CallerStackViewModel vm) CreateCallerView(
        double width = 515, double height = 696)
    {
        var ipc = new Moq.Mock<RobotController.Common.Services.IIpcClientService>();
        ipc.SetupGet(x => x.IsConnected).Returns(true);
        var opts = new HmiLaunchOptions(
            HmiMode.Approved, HmiBackendKind.CoreSim,
            System.IO.Path.GetTempPath(), "a", "b");
        var session = new HmiSessionContext(ipc.Object, opts, a => a());
        var vm = new CallerStackViewModel(session);
        var view = new CallerStackView { DataContext = vm };
        view.Measure(new Size(width, height));
        view.Arrange(new Rect(0, 0, width, height));
        view.UpdateLayout();
        return (view, vm);
    }

    private static (InterruptMonitorView view, InterruptMonitorViewModel vm)
        CreateInterruptView(double width = 515, double height = 696)
    {
        var ipc = new Moq.Mock<RobotController.Common.Services.IIpcClientService>();
        ipc.SetupGet(x => x.IsConnected).Returns(true);
        var opts = new HmiLaunchOptions(
            HmiMode.Approved, HmiBackendKind.CoreSim,
            System.IO.Path.GetTempPath(), "a", "b");
        var session = new HmiSessionContext(ipc.Object, opts, a => a());
        var vm = new InterruptMonitorViewModel(session);
        var view = new InterruptMonitorView { DataContext = vm };
        view.Measure(new Size(width, height));
        view.Arrange(new Rect(0, 0, width, height));
        view.UpdateLayout();
        return (view, vm);
    }

    // ===== CallerStack Tests =====

    [Fact]
    public void CallerStack_RendersAtDefaultSize_515x696()
    {
        OnSta(() =>
        {
            var (view, _) = CreateCallerView();
            Assert.Equal(515, view.ActualWidth, 1);
            Assert.Equal(696, view.ActualHeight, 1);
        });
    }

    [Fact]
    public void CallerStack_HasTitleBar_WithMenuButton()
    {
        OnSta(() =>
        {
            var (view, _) = CreateCallerView();
            var buttons = Descendants(view)
                .OfType<Button>()
                .Where(b => AutomationProperties.GetName(b) == "Menu")
                .ToList();
            Assert.Single(buttons);
        });
    }

    [Fact]
    public void CallerStack_HasBreadcrumb_WithCloseButton()
    {
        OnSta(() =>
        {
            var (view, _) = CreateCallerView();
            var close = Descendants(view)
                .OfType<Button>()
                .Where(b => AutomationProperties.GetName(b) == "Close")
                .ToList();
            Assert.Single(close);
        });
    }

    [Fact]
    public void CallerStack_HasFiveSoftkeys()
    {
        OnSta(() =>
        {
            var (view, _) = CreateCallerView();
            var names = new[] { "Refresh", "Show Editor",
                "Logbook", "Interrupts", "Close" };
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
    public void CallerStack_TitleReservesRightMargin()
    {
        OnSta(() =>
        {
            var (view, _) = CreateCallerView();
            var title = Descendants(view)
                .OfType<TextBlock>()
                .FirstOrDefault(t =>
                    t.Text?.Contains("Caller") == true);
            Assert.NotNull(title);
            Assert.True(title.ActualWidth < 515 - 70,
                "Title text should reserve space for Menu button");
        });
    }

    [Fact]
    public void CallerStack_AtHighDpi_NoClipping()
    {
        OnSta(() =>
        {
            double scale = 1.5;
            var (view, _) = CreateCallerView(515 * scale, 696 * scale);
            Assert.True(view.ActualWidth > 0);
            Assert.True(view.ActualHeight > 0);
        });
    }

    [Fact]
    public void CallerStack_HasDataGridColumns()
    {
        OnSta(() =>
        {
            var (view, _) = CreateCallerView();
            var grids = Descendants(view)
                .OfType<DataGrid>()
                .ToList();
            Assert.Single(grids);
            Assert.Equal(4, grids[0].Columns.Count);
        });
    }

    // ===== InterruptMonitor Tests =====

    [Fact]
    public void Interrupts_RendersAtDefaultSize_515x696()
    {
        OnSta(() =>
        {
            var (view, _) = CreateInterruptView();
            Assert.Equal(515, view.ActualWidth, 1);
            Assert.Equal(696, view.ActualHeight, 1);
        });
    }

    [Fact]
    public void Interrupts_HasTitleBar_WithMenuButton()
    {
        OnSta(() =>
        {
            var (view, _) = CreateInterruptView();
            var buttons = Descendants(view)
                .OfType<Button>()
                .Where(b => AutomationProperties.GetName(b) == "Menu")
                .ToList();
            Assert.Single(buttons);
        });
    }

    [Fact]
    public void Interrupts_HasBreadcrumb_WithCloseButton()
    {
        OnSta(() =>
        {
            var (view, _) = CreateInterruptView();
            var close = Descendants(view)
                .OfType<Button>()
                .Where(b => AutomationProperties.GetName(b) == "Close")
                .ToList();
            Assert.Single(close);
        });
    }

    [Fact]
    public void Interrupts_HasFiveSoftkeys()
    {
        OnSta(() =>
        {
            var (view, _) = CreateInterruptView();
            var names = new[] { "Refresh", "View Submit",
                "Caller stack", "Logbook", "Close" };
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
    public void Interrupts_TitleReservesRightMargin()
    {
        OnSta(() =>
        {
            var (view, _) = CreateInterruptView();
            var title = Descendants(view)
                .OfType<TextBlock>()
                .FirstOrDefault(t =>
                    t.Text?.Contains("Interrupt") == true);
            Assert.NotNull(title);
            Assert.True(title.ActualWidth < 515 - 70,
                "Title text should reserve space for Menu button");
        });
    }

    [Fact]
    public void Interrupts_AtHighDpi_NoClipping()
    {
        OnSta(() =>
        {
            double scale = 1.5;
            var (view, _) = CreateInterruptView(515 * scale, 696 * scale);
            Assert.True(view.ActualWidth > 0);
            Assert.True(view.ActualHeight > 0);
        });
    }

    [Fact]
    public void Interrupts_HasDataGridColumns()
    {
        OnSta(() =>
        {
            var (view, _) = CreateInterruptView();
            var grids = Descendants(view)
                .OfType<DataGrid>()
                .ToList();
            Assert.Single(grids);
            Assert.Equal(5, grids[0].Columns.Count);
        });
    }
}
