using System.IO;
using System.Windows;
using System.Xml.Linq;
using RobotController.Tests.Hmi.Shell;
using RobotController.UI.Hmi.Monitoring;
using RobotController.UI.Hmi.Shell;

namespace RobotController.Tests.Hmi.Monitoring;

public class MotionMonitoringPresentationTests
{
    private static string Source(string name)
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir != null && !Directory.Exists(Path.Combine(dir.FullName, "src"))) dir = dir.Parent;
        return File.ReadAllText(Path.Combine(dir!.FullName, "src/RobotHmi.Kuka.App/Hmi/Monitoring", name));
    }

    [Fact]
    public void MonitoringRouteIsImplementedWithOneOwner()
    {
        Assert.Contains("E05B-MONITORING-R01", HmiShellViewModel.ImplementedScreens);
    }

    [Fact]
    public void ViewPinsSafetyBannerThreeVariantsAndCommandFooter()
    {
        var source = Source("MotionMonitoringView.xaml");
        var doc = XDocument.Parse(source);
        XNamespace x = "http://schemas.microsoft.com/winfx/2006/xaml";
        foreach (var token in new[]
        {
            "CONFIG_SIM policy",
            "current/torque sensors UNAVAILABLE",
            "STOP1",
            "Warm-up",
            "Collision (CD)",
            "Legacy Torque",
            "$WARMUP_",
            "TMx",
            "$TORQ_DIFF",
            "UNKNOWN",
            "SetDefault"
        })
        {
            Assert.Contains(token, source);
        }
        var footer = doc.Descendants().Single(e => (string?)e.Attribute(x + "Name") == "MonitoringFooter");
        foreach (var cmd in new[]
        {
            "StopCommand",
            "BackCommand",
            "CancelCommand",
            "ValidateCommand",
            "SaveWarmupCommand",
            "ToggleCollisionKcpCommand",
            "SaveCollisionOffsetsCommand",
            "SetTorqueDefaultCommand",
            "SaveTorqueCommand"
        })
        {
            Assert.Contains(cmd, footer.ToString());
        }
    }

    [Fact]
    public void AllVariantsAndPinnedOrangeStateArrangeIn515x696WithoutBindingErrors() => ShellLayoutTests.OnSta(() =>
    {
        using var f = new MotionMonitoringFixture(withProgram: true);
        var view = new MotionMonitoringView { DataContext = f.Vm };
        view.Measure(new Size(515, 696));
        view.Arrange(new Rect(0, 0, 515, 696));
        view.UpdateLayout();
        Assert.Equal(515, view.ActualWidth, 3);
        Assert.Equal(696, view.ActualHeight, 3);

        foreach (var variant in f.Vm.Variants)
        {
            f.Vm.SelectedVariant = variant;
            view.Measure(new Size(515, 696));
            view.Arrange(new Rect(0, 0, 515, 696));
            view.UpdateLayout();
        }

        // Exercise orange pinned state + hidden Activate
        f.Vm.SelectedVariant = MonitoringVariant.Collision;
        f.Vm.SelectedBlockTmId = "TM2";
        f.Vm.DecrementTorqueCommand.Execute(null);
        Assert.True(f.Vm.IsCollisionOffsetDirty);
        Assert.False(f.Vm.ShowCollisionActivateButton);
        view.Measure(new Size(515, 696));
        view.Arrange(new Rect(0, 0, 515, 696));
        view.UpdateLayout();
        f.Vm.Cancel();
        Assert.Equal("Set MonOn", f.Vm.CollisionActivateCaption);
        Assert.True(f.Vm.CollisionActivateCaption.Length <= 14);
        f.Facts["monitoring"]!["collision"]!["kcp_mon_state"] = "MonOn";
        f.Publish();
        Assert.Equal("Set MonOff", f.Vm.CollisionActivateCaption);
        Assert.True(f.Vm.CollisionActivateCaption.Length <= 14);
    });
}
