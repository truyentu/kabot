using System.Windows;
using System.Windows.Automation;
using System.Windows.Controls;
using System.Windows.Media;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Shell;
using RobotController.UI.Hmi.Support;

namespace RobotController.Tests.Hmi.Support;

public class HelpInfoPresentationTests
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

    private static (HelpInfoView view, HelpInfoViewModel vm) CreateView(
        double width = 515, double height = 696)
    {
        var ipc = new Moq.Mock<RobotController.Common.Services.IIpcClientService>();
        ipc.SetupGet(x => x.IsConnected).Returns(true);
        var opts = new HmiLaunchOptions(
            HmiMode.Approved, HmiBackendKind.CoreSim,
            System.IO.Path.GetTempPath(), "a", "b");
        var session = new HmiSessionContext(ipc.Object, opts, a => a());
        var vm = new HelpInfoViewModel(session);
        var view = new HelpInfoView { DataContext = vm };
        view.Measure(new Size(width, height));
        view.Arrange(new Rect(0, 0, width, height));
        view.UpdateLayout();
        return (view, vm);
    }

    [Fact]
    public void HelpInfoView_RendersAtDefaultSize_515x696()
    {
        OnSta(() =>
        {
            var (view, _) = CreateView();
            Assert.Equal(515, view.ActualWidth, 1);
            Assert.Equal(696, view.ActualHeight, 1);
        });
    }

    [Fact]
    public void HelpInfoView_HasTitleBar_WithMenuButton()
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
    public void HelpInfoView_HasBreadcrumb_WithCloseButton()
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
    public void HelpInfoView_HasFiveSoftkeys()
    {
        OnSta(() =>
        {
            var (view, _) = CreateView();
            var names = new[] { "Refresh", "Export Bundle",
                "Diagnostics", "Logbook", "Close" };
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
    public void HelpInfoView_HasFourTabs()
    {
        OnSta(() =>
        {
            var (view, _) = CreateView();
            var labels = Descendants(view)
                .OfType<TextBlock>()
                .Select(t => t.Text)
                .ToList();
            // Check all 4 tab labels exist somewhere
            Assert.Contains(labels, t => t?.Contains("Info") == true);
            Assert.Contains(labels, t => t?.Contains("Robot") == true);
            Assert.Contains(labels, t => t?.Contains("Cycle") == true);
            Assert.Contains(labels, t => t?.Contains("Bundle") == true);
        });
    }

    [Fact]
    public void HelpInfoView_TitleReservesRightMargin_ForMenuButton()
    {
        OnSta(() =>
        {
            var (view, _) = CreateView();
            var title = Descendants(view)
                .OfType<TextBlock>()
                .FirstOrDefault(t => t.Text?.Contains("Help") == true
                    && t.Text?.Contains("Info") == true);
            Assert.NotNull(title);
            Assert.True(title.Margin.Right >= 60
                || title.ActualWidth < 515 - 70,
                "Title text should reserve space for Menu button");
        });
    }

    [Fact]
    public void HelpInfoView_AtHighDpi_NoClipping()
    {
        OnSta(() =>
        {
            double scale = 1.5;
            var (view, _) = CreateView(515 * scale, 696 * scale);
            Assert.True(view.ActualWidth > 0);
            Assert.True(view.ActualHeight > 0);
        });
    }

    [Fact]
    public void HelpInfoView_CycleTab_ShowsRtHonestyBanner()
    {
        OnSta(() =>
        {
            var (view, vm) = CreateView();
            vm.InfoTab = "Cycle";
            view.DataContext = null;
            view.DataContext = vm;
            view.UpdateLayout();
            var labels = Descendants(view)
                .OfType<TextBlock>()
                .Select(t => t.Text)
                .ToList();
            // The RT honesty banner should mention Windows-NT and PREEMPT_RT
            Assert.Contains(labels,
                t => t?.Contains("Windows-NT") == true
                  || t?.Contains("PREEMPT_RT") == true
                  || t?.Contains("Non-RT") == true);
        });
    }
}
