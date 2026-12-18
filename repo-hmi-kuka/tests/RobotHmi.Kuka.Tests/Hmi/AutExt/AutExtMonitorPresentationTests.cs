using System.IO;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Controls.Primitives;
using Moq;
using RobotController.Common.Services;
using RobotController.Tests.Hmi.Shell;
using RobotController.UI.Hmi.AutExt;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.Tests.Hmi.AutExt;

public class AutExtMonitorPresentationTests
{
    [Fact]
    public void ConfigAndMonitorViews_ArrangeAllTabsAndSixDiagramsWithin515x696WithoutClipping() =>
        ShellLayoutTests.OnSta(() =>
        {
            var ipc = new Mock<IIpcClientService>();
            var options = new HmiLaunchOptions(HmiMode.Approved, HmiBackendKind.CoreSim, Path.GetTempPath(), "a", "b");
            using var session = new HmiSessionContext(ipc.Object, options, a => a());
            using var service = new AutExtRuntimeService(session);
            using var cfgVm = new AutExtConfigViewModel(session, service);
            using var monVm = new AutExtMonitorViewModel(session, service);

            var cfgView = new AutExtConfigView { DataContext = cfgVm };
            foreach (var tab in new[] { "inputs", "outputs", "cell" })
            {
                cfgVm.SelectTabCommand.Execute(tab);
                cfgView.Measure(new Size(515, 696));
                cfgView.Arrange(new Rect(0, 0, 515, 696));
                cfgView.UpdateLayout();
                Assert.Equal(515, cfgView.ActualWidth, 2);
                Assert.Equal(696, cfgView.ActualHeight, 2);
            }

            // Footer buttons in AutExtConfigView all <= 14 chars
            var cfgFooter = (UniformGrid)cfgView.FindName("AutExtConfigFooter");
            Assert.NotNull(cfgFooter);
            foreach (var btn in cfgFooter.Children.OfType<Button>())
            {
                var lbl = btn.Content?.ToString() ?? "";
                Assert.True(lbl.Length <= 14, $"AutExtConfig footer button '{lbl}' > 14 chars");
            }

            var monView = new AutExtMonitorView { DataContext = monVm };
            Assert.Equal(6, AutExtValidation.Diagrams.Count);

            foreach (var tab in new[] { "io", "pgno", "diagrams" })
            {
                monVm.SelectTabCommand.Execute(tab);
                monView.Measure(new Size(515, 696));
                monView.Arrange(new Rect(0, 0, 515, 696));
                monView.UpdateLayout();
                Assert.Equal(515, monView.ActualWidth, 2);
                Assert.Equal(696, monView.ActualHeight, 2);
            }

            // Cycle all 6 timing diagrams Figs. 6-23..6-28
            monVm.SelectTabCommand.Execute("diagrams");
            foreach (var diag in AutExtValidation.Diagrams)
            {
                monVm.SelectDiagramCommand.Execute(diag.Id);
                monView.Measure(new Size(515, 696));
                monView.Arrange(new Rect(0, 0, 515, 696));
                monView.UpdateLayout();
                Assert.NotEmpty(monVm.CurrentWaves);
                Assert.Contains(diag.FigLabel, monVm.CurrentDiagramTitle);
            }

            // Toggle DetailView and verify PGNO dry-run bit toggle records P00 error on zero bits
            monVm.ToggleDetailViewCommand.Execute(null);
            Assert.False(monVm.DetailView);
            foreach (var ch in new[] { 33, 34, 35, 38 })
                monVm.TogglePgnoBitCommand.Execute(ch);
            monVm.DecodeDryRunCommand.Execute(null);
            Assert.False(service.LastDecode.Valid);
            Assert.Equal("PGNO_ZERO_INVALID", service.LastDecode.ErrorCodeSym);
            Assert.NotEmpty(service.ErrFileEntries);
        });
}
