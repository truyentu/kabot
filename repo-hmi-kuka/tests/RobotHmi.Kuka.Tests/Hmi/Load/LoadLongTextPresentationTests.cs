using System.IO;
using System.Windows;
using System.Xml.Linq;
using RobotController.Tests.Hmi.Shell;
using RobotController.UI.Hmi.Load;
using RobotController.UI.Hmi.Shell;

namespace RobotController.Tests.Hmi.Load;

public class LoadLongTextPresentationTests
{
    private static string Source(string name)
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir != null && !Directory.Exists(Path.Combine(dir.FullName, "src"))) dir = dir.Parent;
        return File.ReadAllText(Path.Combine(dir!.FullName, "src/RobotHmi.Kuka.App/Hmi/Load", name));
    }

    [Fact]
    public void RoutePinnedWithSingleOwnerViewUsesDisabledStylesShortFooterLabelsAndNoAccessKeyUnderscoreEating()
    {
        Assert.Contains("E05D2-LOAD-R01", HmiShellViewModel.ImplementedScreens);

        var source = Source("LoadLongTextView.xaml");
        var doc = XDocument.Parse(source);
        XNamespace x = "http://schemas.microsoft.com/winfx/2006/xaml";

        Assert.Contains("LoadOrangeAction", source);
        Assert.Contains("LoadDangerAction", source);
        Assert.Contains("DEFINITION POSTURE ONLY", source);
        Assert.Contains("Delete existing", source);
        Assert.DoesNotContain("Content=\"$LDC_LOADED", source);

        var footer = doc.Descendants().Single(e => (string?)e.Attribute(x + "Name") == "LoadFooter");
        var footerButtons = footer.Descendants().Where(e => e.Name.LocalName == "Button").ToList();
        Assert.NotEmpty(footerButtons);
        foreach (var btn in footerButtons)
        {
            var label = (string?)btn.Attribute("Content") ?? "";
            Assert.True(label.Length <= 14, $"Footer label '{label}' exceeds 14 chars and risks clipping at 515px");
        }
    }

    [Fact]
    public void AllThreeTabsSubTabsAndOverlaysArrangeCleanlyIn515x696() => ShellLayoutTests.OnSta(() =>
    {
        using var f = new LoadLongTextFixture();
        var view = new LoadLongTextView { DataContext = f.Vm };

        foreach (var variant in f.Vm.Variants)
        {
            f.Vm.SelectedVariant = variant;
            view.Measure(new Size(515, 696));
            view.Arrange(new Rect(0, 0, 515, 696));
            view.UpdateLayout();
            Assert.Equal(515, view.ActualWidth, 3);
            Assert.Equal(696, view.ActualHeight, 3);
        }

        // Exercise Import sub-tab
        f.Vm.SelectedVariant = LoadLongTextVariant.LongTexts;
        f.Vm.SelectedLongTextSubTab = LongTextSubTab.Import;
        view.Measure(new Size(515, 696));
        view.Arrange(new Rect(0, 0, 515, 696));
        view.UpdateLayout();

        // Exercise dirty leave overlay
        f.Vm.SelectedVariant = LoadLongTextVariant.Payload;
        f.Vm.RestoreDefaultPayloadCommand.Execute(null);
        Assert.False(f.Vm.RequestLeave());
        Assert.True(f.Vm.LeavePrompt);
        view.Measure(new Size(515, 696));
        view.Arrange(new Rect(0, 0, 515, 696));
        view.UpdateLayout();
        f.Vm.KeepCommand.Execute(null);
    });

    [Fact]
    public void LiveNativeCatches_StableCollectionsAcrossPeriodicSyncAndCleanSingleLineProvenance()
    {
        // 1. Periodic 1 Hz SYNC with unchanged load_data / long_texts must NOT Clear/Rebuild ToolItems or CatalogPreviewRows
        // (prevents WPF ComboBox dropdown from snapping shut while selecting tool_default).
        using var f = new LoadLongTextFixture();
        int toolCollectionEvents = 0;
        int catalogCollectionEvents = 0;
        f.Vm.ToolItems.CollectionChanged += (_, _) => toolCollectionEvents++;
        f.Vm.CatalogPreviewRows.CollectionChanged += (_, _) => catalogCollectionEvents++;

        f.Vm.SelectedTool = f.Vm.ToolItems.Single(t => t.ToolId == "tool_default");
        Assert.True(f.Vm.IsSelectedToolReadOnly);

        f.Publish();
        f.Publish();

        Assert.Equal(0, toolCollectionEvents);
        Assert.Equal(0, catalogCollectionEvents);
        Assert.Equal("tool_default", f.Vm.SelectedTool!.ToolId);
        Assert.True(f.Vm.IsSelectedToolReadOnly);

        // 2. Single-line provenance banner (no 2-line wrap of 'untouched') & scrollbar-aligned R11 Owner header.
        var source = Source("LoadLongTextView.xaml");
        Assert.Contains("Text=\"{Binding ProvenanceBanner}\" FontSize=\"8.15\" FontWeight=\"Bold\" Foreground=\"#233D44\" TextWrapping=\"NoWrap\"", source);
        Assert.Contains("Padding=\"4,2,20,2\"", source);
    }
}
