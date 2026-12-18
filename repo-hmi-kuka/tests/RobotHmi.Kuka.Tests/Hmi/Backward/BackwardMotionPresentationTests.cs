using System.IO;
using System.Windows;
using System.Xml.Linq;
using RobotController.Tests.Hmi.Shell;
using RobotController.UI.Hmi.Backward;
using RobotController.UI.Hmi.Shell;

namespace RobotController.Tests.Hmi.Backward;

public class BackwardMotionPresentationTests
{
    private static string Source(string name)
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir != null && !Directory.Exists(Path.Combine(dir.FullName, "src"))) dir = dir.Parent;
        return File.ReadAllText(Path.Combine(dir!.FullName, "src/RobotHmi.Kuka.App/Hmi/Backward", name));
    }

    [Fact]
    public void RoutePinnedWithSingleOwnerViewUsesSafeUnderscoresShortFooterLabelsAndSingleLineProvenance()
    {
        Assert.Contains("E05F-BACKWARD-R01", HmiShellViewModel.ImplementedScreens);

        var source = Source("BackwardMotionView.xaml");
        var doc = XDocument.Parse(source);
        XNamespace x = "http://schemas.microsoft.com/winfx/2006/xaml";

        Assert.Contains("BwdOrangeAction", source);
        Assert.Contains("Caution! Robot is moving backwards.", source);
        Assert.DoesNotContain("Content=\"BACKWARD_STEP", source);
        Assert.DoesNotContain("Content=\"BACKWARD_WARNING", source);
        Assert.Contains("Text=\"{Binding ProvenanceBanner}\"", source);

        var footer = doc.Descendants().Single(e => (string?)e.Attribute(x + "Name") == "BackwardMotionFooter");
        var footerButtons = footer.Descendants().Where(e => e.Name.LocalName == "Button").ToList();
        Assert.NotEmpty(footerButtons);
        foreach (var btn in footerButtons)
        {
            var label = (string?)btn.Attribute("Content") ?? "";
            Assert.True(label.Length <= 14, $"Footer label '{label}' exceeds 14 chars and risks clipping at 515px");
        }
    }

    [Fact]
    public void AllThreeTabsDirtyOverlayAndStickyUnknownArrangeCleanlyIn515x696() => ShellLayoutTests.OnSta(() =>
    {
        using var f = new BackwardMotionFixture();
        var view = new BackwardMotionView { DataContext = f.Vm };

        foreach (var variant in f.Vm.Variants)
        {
            f.Vm.SelectedVariant = variant;
            view.Measure(new Size(515, 696));
            view.Arrange(new Rect(0, 0, 515, 696));
            view.UpdateLayout();
            Assert.Equal(515, view.ActualWidth, 3);
            Assert.Equal(696, view.ActualHeight, 3);
        }

        // Dirty leave modal arrangement
        f.Vm.SelectedVariant = BackwardMotionVariant.Config;
        f.Vm.MovementsInput = "75";
        Assert.False(f.Vm.RequestLeave());
        Assert.True(f.Vm.LeavePrompt);
        view.Measure(new Size(515, 696));
        view.Arrange(new Rect(0, 0, 515, 696));
        view.UpdateLayout();
        f.Vm.KeepCommand.Execute(null);
    });

    [Fact]
    public void PeriodicSyncDoesNotChurnFenceCollection()
    {
        using var f = new BackwardMotionFixture();
        int fenceEvents = 0;
        f.Vm.FenceRows.CollectionChanged += (_, _) => fenceEvents++;

        f.Publish();
        f.Publish();

        Assert.Equal(0, fenceEvents);
    }

    [Fact]
    public void LiveNativeCatches_FenceTemplateWrapsMenuLeafFitsAndCardHeadersStayCompact() => ShellLayoutTests.OnSta(() =>
    {
        var source = Source("BackwardMotionView.xaml");
        var doc = XDocument.Parse(source);

        // 1. FenceRows DataTemplate TextBlocks must explicitly declare TextWrapping="Wrap" (DataTemplate boundary)
        var detailBlock = doc.Descendants().Single(e =>
            e.Name.LocalName == "TextBlock" &&
            (string?)e.Attribute("Text") == "{Binding Detail}");
        Assert.Equal("Wrap", (string?)detailBlock.Attribute("TextWrapping"));

        // 2. Notice strip wraps cleanly up to 2 lines instead of single-line ellipsis truncation
        var noticeBlock = doc.Descendants().Single(e =>
            e.Name.LocalName == "TextBlock" &&
            (string?)e.Attribute("Text") == "{Binding Notice}");
        Assert.Equal("Wrap", (string?)noticeBlock.Attribute("TextWrapping"));

        // 3. Compact card headers prevent 2nd-line orphan wrap beside right status badges
        Assert.Contains("Saved YAML vs Cold-Reloaded SIM (PDF 188)", source);
        Assert.Contains("Two-Step BACKWARD_WARNING Dry-Run (0 Motion)", source);

        // 4. 29-char leaf label "Configuration (BACKWARD_STEP)" uses <= 9.2pt font in 164px MainMenuView column
        using var f = new BackwardMotionFixture();
        using var shell = new HmiShellViewModel(f.Session, new(RobotController.UI.Hmi.Foundation.HmiMode.Approved, RobotController.UI.Hmi.Foundation.HmiBackendKind.CoreSim, Path.GetTempPath(), "a", "b"));
        shell.Menu.Open();
        shell.Menu.Choose("root", MainMenuModel.Tree["root"].Items.Single(i => i.Child == "configuration"));
        shell.Menu.Choose("configuration", MainMenuModel.Tree["configuration"].Items.Single(i => i.Child == "misc"));
        shell.Menu.Choose("misc", MainMenuModel.Tree["misc"].Items.Single(i => i.Child == "backward-motion"));

        var menuView = new MainMenuView { DataContext = shell };
        menuView.Measure(new Size(597, 750));
        menuView.Arrange(new Rect(0, 0, 597, 750));
        menuView.UpdateLayout();

        var leafBtn = FindButtons(menuView).Single(b => (b.Content as string) == "Configuration (BACKWARD_STEP)");
        Assert.True(leafBtn.FontSize <= 9.2, $"Expected FontSize <= 9.2 for 29-char leaf button, got {leafBtn.FontSize}");
    });

    private static IEnumerable<System.Windows.Controls.Button> FindButtons(DependencyObject root)
    {
        int count = System.Windows.Media.VisualTreeHelper.GetChildrenCount(root);
        for (int i = 0; i < count; i++)
        {
            var child = System.Windows.Media.VisualTreeHelper.GetChild(root, i);
            if (child is System.Windows.Controls.Button b) yield return b;
            foreach (var sub in FindButtons(child)) yield return sub;
        }
    }
}
