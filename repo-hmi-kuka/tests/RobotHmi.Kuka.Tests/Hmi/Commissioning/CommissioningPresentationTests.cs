using System.IO;
using System.Windows;
using System.Windows.Controls;
using System.Xml.Linq;
using RobotController.Tests.Hmi.Shell;
using RobotController.UI.Hmi.Commissioning;
using RobotController.UI.Hmi.Shell;

namespace RobotController.Tests.Hmi.Commissioning;

public class CommissioningPresentationTests
{
    private static string Source(string name)
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir != null && !Directory.Exists(Path.Combine(dir.FullName, "src"))) dir = dir.Parent;
        return File.ReadAllText(Path.Combine(dir!.FullName, "src/RobotHmi.Kuka.App/Hmi/Commissioning", name));
    }

    [Fact]
    public void CommissioningRouteIsImplementedWithOneOwner()
    {
        Assert.Contains("E05C-COMMISSIONING-R01", HmiShellViewModel.ImplementedScreens);
    }

    [Fact]
    public void ViewPinsSafetyBannerFourVariantsAndShortFooterLabels()
    {
        var source = Source("CommissioningView.xaml");
        var doc = XDocument.Parse(source);
        XNamespace x = "http://schemas.microsoft.com/winfx/2006/xaml";
        foreach (var token in new[]
        {
            "Software limits",
            "Mastering &amp; EMD",
            "Reference",
            "Unmaster",
            "Connection to EMD",
            "EMD in mastering range",
            "$MAMES",
            "MEMD A6 Line-Mark Exception",
            "DOES NOT deactivate software limit switches"
        })
        {
            Assert.Contains(token, source);
        }

        var footer = doc.Descendants().Single(e => (string?)e.Attribute(x + "Name") == "CommissioningFooter");
        foreach (var btn in footer.Descendants().Where(e => e.Name.LocalName == "Button"))
        {
            var label = (string?)btn.Attribute("Content") ?? "";
            Assert.True(label.Length <= 14, $"Footer button label '{label}' exceeds 14 chars and risks clipping at 515px width");
        }
    }

    [Fact]
    public void AllFourVariantsAutoRunningAndUnmasterConfirmArrangeIn515x696WithoutBindingErrors() => ShellLayoutTests.OnSta(() =>
    {
        using var f = new CommissioningFixture(withD500: true);
        var view = new CommissioningView { DataContext = f.Vm };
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

        // Exercise Unmaster A4 cascade confirmation
        f.Vm.SelectedVariant = CommissioningVariant.Unmaster;
        f.Vm.SelectedUnmasterAxis = "A4";
        f.Vm.RequestUnmasterCommand.Execute(null);
        Assert.True(f.Vm.UnmasterConfirmOpen);
        view.Measure(new Size(515, 696));
        view.Arrange(new Rect(0, 0, 515, 696));
        view.UpdateLayout();
        f.Vm.CancelUnmasterCommand.Execute(null);

        // Exercise Auto detection running layout (Fig. 5-20)
        using var autoFix = new CommissioningFixture(withD500: true, autoState: "RUNNING");
        var autoView = new CommissioningView { DataContext = autoFix.Vm };
        autoView.Measure(new Size(515, 696));
        autoView.Arrange(new Rect(0, 0, 515, 696));
        autoView.UpdateLayout();
        Assert.Equal("Minimum", autoFix.Vm.LimitsCol1Header);
        Assert.Equal("Maximum", autoFix.Vm.LimitsCol3Header);
    });

    [Fact]
    public void VisualPolishCatches_CompactExternalSourceWideStateColumnsNoDuplicatePrefixAndDisabledActionStyles()
    {
        var source = Source("CommissioningView.xaml");
        Assert.DoesNotContain("Background=\"#F77F22\"", source);
        Assert.Contains("CommOrangeAction", source);
        Assert.Contains("Width=\"134\"", source);
        Assert.Contains("Width=\"118\"", source);

        using var f = new CommissioningFixture(withD500: true);
        Assert.Equal("Confirmed", f.Vm.StateCaption);
        var e1 = f.Vm.MasteringRows.Single(r => r.Name == "E1");
        Assert.True(e1.SourceCaption.Length <= 11, $"External SourceCaption '{e1.SourceCaption}' clips in 515px Mastering table");

        f.Vm.EditCommand.Execute(null);
        Assert.Equal("Draft", f.Vm.StateCaption);
        f.Vm.LimitRows[1].NegativeInput = "-115";
        Assert.DoesNotContain("A2: A2:", f.Vm.ValidationSummary);

        foreach (var r in f.Vm.LimitRows)
        {
            r.NegativeInput = "0";
            r.PositiveInput = "0";
        }
        Assert.True(f.Vm.LimitsGuidanceNote.Length <= 185, $"8-axis error callout too tall ({f.Vm.LimitsGuidanceNote.Length} chars)");
    }
}
