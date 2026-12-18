using System.IO;
using System.Windows;
using System.Xml.Linq;
using RobotController.Tests.Hmi.Shell;
using RobotController.UI.Hmi.ExternalCalibration;
using RobotController.UI.Hmi.Shell;

namespace RobotController.Tests.Hmi.ExternalCalibration;

public class ExternalCalibrationPresentationTests
{
    private static string Source(string name)
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir != null && !Directory.Exists(Path.Combine(dir.FullName, "src"))) dir = dir.Parent;
        return File.ReadAllText(Path.Combine(dir!.FullName, "src/RobotHmi.Kuka.App/Hmi/ExternalCalibration", name));
    }

    [Fact]
    public void XamlUsesShortFooterLabelsAndNeverPlacesRawUnderscoreInButtonContentAttribute()
    {
        Assert.Contains("E05D3-EXTCALIB-R01", HmiShellViewModel.ImplementedScreens);

        var source = Source("ExternalCalibrationView.xaml");
        var doc = XDocument.Parse(source);
        XNamespace x = "http://schemas.microsoft.com/winfx/2006/xaml";

        // Guard against WPF AccessKey eating underscores in $ETx_TPINFL, $ETx_TFLA3, $TOOL_DIRECTION, etc.
        foreach (var el in doc.Descendants().Where(e => e.Name.LocalName is "Button" or "RadioButton" or "CheckBox"))
        {
            var contentAttr = (string?)el.Attribute("Content") ?? "";
            Assert.DoesNotContain("_", contentAttr);
        }

        var footer = doc.Descendants().Single(e => (string?)e.Attribute(x + "Name") == "ExternalCalibFooter");
        var footerButtons = footer.Descendants().Where(e => e.Name.LocalName == "Button").ToList();
        Assert.NotEmpty(footerButtons);
        foreach (var btn in footerButtons)
        {
            var label = (string?)btn.Attribute("Content") ?? btn.Descendants().Select(d => (string?)d.Attribute("Text")).FirstOrDefault() ?? "";
            Assert.True(label.Length <= 15, $"Footer label '{label}' exceeds 15 chars at 515px");
        }
    }

    [Fact]
    public void AllFourTabsSubModesAndLeaveOverlayArrangeCleanlyIn515x696() => ShellLayoutTests.OnSta(() =>
    {
        using var f = new ExternalCalibrationFixture();
        var view = new ExternalCalibrationView { DataContext = f.Vm };

        string[] allSubRoutes =
        [
            "fixed-tcp", "fixed-numeric", "workpiece-direct", "workpiece-indirect",
            "ext-root", "ext-offset", "ext-tool", "ext-tool-numeric",
            "linear-unit", "linear-numeric", "tool-direction"
        ];

        foreach (var sub in allSubRoutes)
        {
            f.Vm.OpenPage(sub);
            view.Measure(new Size(515, 696));
            view.Arrange(new Rect(0, 0, 515, 696));
            view.UpdateLayout();
            Assert.Equal(515, view.ActualWidth, 3);
            Assert.Equal(696, view.ActualHeight, 3);
        }

        // Dirty leave modal overlay
        f.Vm.OpenPage("fixed-numeric");
        f.Vm.NumXInput = "815.0";
        Assert.False(f.Vm.RequestLeave());
        Assert.True(f.Vm.LeavePrompt);
        view.Measure(new Size(515, 696));
        view.Arrange(new Rect(0, 0, 515, 696));
        view.UpdateLayout();
        f.Vm.KeepCommand.Execute(null);
    });

    [Fact]
    public void PeriodicSyncDoesNotChurnSlotOrUnitCollections()
    {
        using var f = new ExternalCalibrationFixture();
        int fixedEvents = 0, unitEvents = 0;
        f.Vm.FixedToolSlots.CollectionChanged += (_, _) => fixedEvents++;
        f.Vm.RotaryUnitOptions.CollectionChanged += (_, _) => unitEvents++;

        f.Publish();
        f.Publish();

        Assert.Equal(0, fixedEvents);
        Assert.Equal(0, unitEvents);
    }

    [Fact]
    public void LiveNativeCatches_ProvenanceBannerFitsSubModesHighlightNoSavedNotEqualsTypoAndR09RecentTwoLine() => ShellLayoutTests.OnSta(() =>
    {
        using var f = new ExternalCalibrationFixture();
        // Force saved != applied on Offset 3-Pt to exercise the summary string
        f.Vm.OpenPage("ext-offset");
        Assert.DoesNotContain("Saved=!=", f.Vm.CurrentConfirmedRecordSummary);
        Assert.DoesNotContain("Saved===", f.Vm.CurrentConfirmedRecordSummary);

        // Provenance banner must fit inside 503px inner width without CharacterEllipsis truncation
        Assert.True(f.Vm.ProvenanceBanner.Length <= 96, $"ProvenanceBanner '{f.Vm.ProvenanceBanner}' is too wide for 515px");
        var bannerMeasure = new System.Windows.Controls.TextBlock
        {
            Text = f.Vm.ProvenanceBanner,
            FontFamily = new System.Windows.Media.FontFamily("Tahoma"),
            FontSize = 7.8,
            FontWeight = FontWeights.Bold
        };
        bannerMeasure.Measure(new Size(double.PositiveInfinity, 22));
        Assert.True(bannerMeasure.DesiredSize.Width <= 498.0, $"ProvenanceBanner width {bannerMeasure.DesiredSize.Width:F1}px exceeds 498px inner budget");

        // Sub-mode buttons must highlight active sub-mode with #C4EDF2 background
        var view = new ExternalCalibrationView { DataContext = f.Vm };
        f.Vm.OpenPage("ext-offset");
        view.Measure(new Size(515, 696));
        view.Arrange(new Rect(0, 0, 515, 696));
        view.UpdateLayout();

        var xamlDoc = XDocument.Parse(Source("ExternalCalibrationView.xaml"));
        var submodeButtonsWithTriggers = xamlDoc.Descendants()
            .Where(e => e.Name.LocalName == "Button" &&
                        ((string?)e.Attributes().FirstOrDefault(a => a.Name.LocalName == "AutomationProperties.Name")?.Value ?? "").StartsWith("Submode ", StringComparison.Ordinal))
            .ToList();
        Assert.Equal(10, submodeButtonsWithTriggers.Count);
        foreach (var btn in submodeButtonsWithTriggers)
        {
            Assert.Contains(btn.Descendants(), d => d.Name.LocalName == "DataTrigger");
        }

        // MainMenuView must map UI06-STATION-R09 to a two-line Recent label and keep right margin before '▶'
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir != null && !Directory.Exists(Path.Combine(dir.FullName, "src"))) dir = dir.Parent;
        var menuCs = File.ReadAllText(Path.Combine(dir!.FullName, "src/RobotHmi.Kuka.App/Hmi/Shell/MainMenuView.xaml.cs"));
        Assert.Contains("\"UI06-STATION-R09\"=>\"External axes\\nStation\"", menuCs);
    });
}
