using System.IO;
using System.Windows;
using System.Xml.Linq;
using RobotController.Tests.Hmi.Shell;
using RobotController.UI.Hmi.Shell;
using RobotController.UI.Hmi.SystemConfig;

namespace RobotController.Tests.Hmi.SystemConfig;

public class SystemConfigPresentationTests
{
    private static string Source(string name)
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir != null && !Directory.Exists(Path.Combine(dir.FullName, "src"))) dir = dir.Parent;
        return File.ReadAllText(Path.Combine(dir!.FullName, "src/RobotHmi.Kuka.App/Hmi/SystemConfig", name));
    }

    [Fact]
    public void RoutePinnedWithSingleOwnerViewUsesDisabledStylesShortFooterLabelsAndNoAccessKeyUnderscoreEating()
    {
        Assert.Contains("E05E-SYSTEM-R01", HmiShellViewModel.ImplementedScreens);

        var source = Source("SystemConfigView.xaml");
        var doc = XDocument.Parse(source);
        XNamespace x = "http://schemas.microsoft.com/winfx/2006/xaml";

        Assert.Contains("SysOrangeAction", source);
        Assert.Contains("MONITOR RAMP ONLY", source);
        Assert.Contains("SGTLCRC", source);
        Assert.DoesNotContain("Content=\"$ECO_LEVEL", source);
        Assert.Contains("Text=\"{Binding ProvenanceBanner}\"", source);
        Assert.Contains("TextWrapping=\"NoWrap\"", source);

        var footer = doc.Descendants().Single(e => (string?)e.Attribute(x + "Name") == "SystemConfigFooter");
        var footerButtons = footer.Descendants().Where(e => e.Name.LocalName == "Button").ToList();
        Assert.NotEmpty(footerButtons);
        foreach (var btn in footerButtons)
        {
            var label = (string?)btn.Attribute("Content") ?? "";
            Assert.True(label.Length <= 14, $"Footer label '{label}' exceeds 14 chars and risks clipping at 515px");
        }
    }

    [Fact]
    public void AllFourTabsMonitorModeAndLeaveOverlayArrangeCleanlyIn515x696() => ShellLayoutTests.OnSta(() =>
    {
        using var f = new SystemConfigFixture();
        var view = new SystemConfigView { DataContext = f.Vm };

        foreach (var variant in f.Vm.Variants)
        {
            f.Vm.SelectedVariant = variant;
            view.Measure(new Size(515, 696));
            view.Arrange(new Rect(0, 0, 515, 696));
            view.UpdateLayout();
            Assert.Equal(515, view.ActualWidth, 3);
            Assert.Equal(696, view.ActualHeight, 3);
        }

        // Exercise Variables Monitor mode
        f.Vm.SelectedVariant = SystemConfigVariant.Variables;
        f.Vm.SwitchToMonitorCommand.Execute(null);
        view.Measure(new Size(515, 696));
        view.Arrange(new Rect(0, 0, 515, 696));
        view.UpdateLayout();
        f.Vm.SwitchToConfigCommand.Execute(null);

        // Exercise Network DHCP + Dirty Leave overlay
        f.Vm.SelectedVariant = SystemConfigVariant.Network;
        f.Vm.NetAddressType = "DHCP";
        Assert.False(f.Vm.RequestLeave());
        Assert.True(f.Vm.LeavePrompt);
        view.Measure(new Size(515, 696));
        view.Arrange(new Rect(0, 0, 515, 696));
        view.UpdateLayout();
        f.Vm.KeepCommand.Execute(null);
    });

    [Fact]
    public void PeriodicSyncDoesNotChurnCollections()
    {
        using var f = new SystemConfigFixture();
        int groupEvents = 0, nicEvents = 0;
        f.Vm.VarGroups.CollectionChanged += (_, _) => groupEvents++;
        f.Vm.NetworkNics.CollectionChanged += (_, _) => nicEvents++;

        f.Publish();
        f.Publish();

        Assert.Equal(0, groupEvents);
        Assert.Equal(0, nicEvents);
    }

    [Fact]
    public void LiveNativeCatches_AlignedRightRailMarginAndCompactGroupTabHorizontalScrollbar()
    {
        var source = Source("SystemConfigView.xaml");
        var doc = XDocument.Parse(source);

        var delGrp = doc.Descendants().Single(e =>
            e.Name.LocalName == "Button" && (string?)e.Attribute("Content") == "Del Grp");
        Assert.Equal("0", (string?)delGrp.Attribute("Margin"));

        var groupScrollBarStyle = doc.Descendants().FirstOrDefault(e =>
            e.Name.LocalName == "Setter" &&
            (string?)e.Attribute("Property") == "Height" &&
            (string?)e.Attribute("Value") == "7");
        Assert.NotNull(groupScrollBarStyle);
    }
}
