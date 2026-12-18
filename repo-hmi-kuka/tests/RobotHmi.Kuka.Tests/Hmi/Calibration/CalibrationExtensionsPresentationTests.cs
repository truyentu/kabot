using System.IO;
using System.Windows;
using System.Xml.Linq;
using RobotController.Tests.Hmi.Shell;
using RobotController.UI.Hmi.Calibration;
using RobotController.UI.Hmi.Shell;

namespace RobotController.Tests.Hmi.Calibration;

public class CalibrationExtensionsPresentationTests
{
    private static string Source(string name)
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir != null && !Directory.Exists(Path.Combine(dir.FullName, "src"))) dir = dir.Parent;
        return File.ReadAllText(Path.Combine(dir!.FullName, "src/RobotHmi.Kuka.App/Hmi/Calibration", name));
    }

    [Fact]
    public void RoutesAreImplementedWithSingleOwnerAndViewUsesShortFooterLabelsAndDisabledStyles()
    {
        Assert.Contains("E05D1-CALIBRATION-R01", HmiShellViewModel.ImplementedScreens);
        Assert.Contains("UI05-ABC-WORLD-R08", HmiShellViewModel.ImplementedScreens);

        var source = Source("CalibrationExtensionsView.xaml");
        var doc = XDocument.Parse(source);
        XNamespace x = "http://schemas.microsoft.com/winfx/2006/xaml";

        Assert.Contains("CalOrangeAction", source);
        Assert.DoesNotContain("Background=\"#F77F22\"", source);
        foreach (var token in new[]
        {
            "Min. distance (Tool):",
            "Min. distance (Base):",
            "Min. angle:",
            "Max. error:",
            "ABC World",
            "ABC 2-pt",
            "XYZ Ref",
            "Base Indir",
            "DEFERRED"
        })
        {
            Assert.Contains(token, source);
        }

        var footer = doc.Descendants().Single(e => (string?)e.Attribute(x + "Name") == "CalibrationFooter");
        foreach (var btn in footer.Descendants().Where(e => e.Name.LocalName == "Button"))
        {
            var label = (string?)btn.Attribute("Content") ?? "";
            Assert.True(label.Length <= 14, $"Footer label '{label}' exceeds 14 chars and risks clipping at 515px");
        }
    }

    [Fact]
    public void AllFiveVariantsAndOverlaysArrangeCleanlyIn515x696WithoutBindingErrors() => ShellLayoutTests.OnSta(() =>
    {
        using var f = new CalibrationExtensionsFixture();
        var view = new CalibrationExtensionsView { DataContext = f.Vm };

        foreach (var variant in f.Vm.Variants)
        {
            f.Vm.SelectedVariant = variant;
            view.Measure(new Size(515, 696));
            view.Arrange(new Rect(0, 0, 515, 696));
            view.UpdateLayout();
            Assert.Equal(515, view.ActualWidth, 3);
            Assert.Equal(696, view.ActualHeight, 3);
        }

        // Exercise dirty leave overlay
        f.Vm.SelectedVariant = CalibrationExtVariant.Tolerances;
        f.Vm.RestoreDefaultTolerancesCommand.Execute(null);
        Assert.False(f.Vm.RequestLeave());
        Assert.True(f.Vm.LeavePrompt);
        view.Measure(new Size(515, 696));
        view.Arrange(new Rect(0, 0, 515, 696));
        view.UpdateLayout();
        f.Vm.KeepCommand.Execute(null);
    });

    [Fact]
    public void VisualPolishCatches_NoAccessKeyUnderscoreEatingAndIdleSampleGated()
    {
        var source = Source("CalibrationExtensionsView.xaml");
        // RadioButton/CheckBox Content strings with raw single '_' swallow the underscore as a WPF AccessKey mnemonic (+X_TOOL -> +XTOOL).
        Assert.DoesNotContain("Content=\"5D (+X_TOOL", source);
        Assert.DoesNotContain("Content=\"SIM alignment confirmed (+X_TOOL", source);
        Assert.Contains("Text=\"5D (+X_TOOL ∥ −Z_WORLD; roll auto)\"", source);
        Assert.Contains("Text=\"SIM alignment confirmed (+X_TOOL ∥ −Z_WORLD · +X tool dir fixed)\"", source);

        // Stale core current_sample from a prior session must never display while IsMethodActive == false.
        using var f = new CalibrationExtensionsFixture();
        f.Facts["calibration"] = System.Text.Json.Nodes.JsonNode.Parse("""
            {"valid":false,"token":"","current_sample":{"source":"SYNTHETIC","frame":"FLANGE_IN_WORLD","pose":[500,120,740,0,0,0],"id":"stale-1"}}
            """);
        f.Publish();
        Assert.False(f.Vm.IsMethodActive);
        Assert.StartsWith("Start session", f.Vm.CurrentSampleCaption);
    }
}
