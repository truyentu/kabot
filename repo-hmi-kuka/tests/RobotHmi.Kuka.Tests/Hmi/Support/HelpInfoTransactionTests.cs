using System.IO;
using System.Text.Json;
using Moq;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Shell;
using RobotController.UI.Hmi.Support;

namespace RobotController.Tests.Hmi.Support;

public class HelpInfoTransactionTests
{
    private sealed class F : IDisposable
    {
        public Mock<IIpcClientService> Ipc = new();
        public HmiSessionContext Session;
        public HmiShellViewModel Shell;
        public HelpInfoViewModel Help => Shell.HelpInfo;
        public F()
        {
            var options = new HmiLaunchOptions(
                HmiMode.Approved, HmiBackendKind.CoreSim,
                Path.Combine(Path.GetTempPath(),
                    "help-info-tx-" + Guid.NewGuid().ToString("N")),
                "a", "b");
            Ipc.SetupGet(x => x.IsConnected).Returns(true);
            Session = new(Ipc.Object, options, a => a());
            Shell = new(Session, options);
        }
        public void Dispose() => Shell.Dispose();
    }

    // --- OpenPage 0 IPC ---
    [Theory]
    [InlineData(null)]
    [InlineData("info")]
    [InlineData("robot")]
    [InlineData("cycle")]
    [InlineData("bundle")]
    public void OpenPage_IssuesZeroIpc(string? selectionId)
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI09-HELP-INFO-R01");
        f.Help.OpenPage(selectionId);
        Assert.DoesNotContain(f.Ipc.Invocations,
            i => i.Method.Name == "SendHmiRequestAsync");
    }

    [Fact]
    public void HelpInfo_IsNotBusyOnOpen()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI09-HELP-INFO-R01");
        Assert.False(f.Help.Busy);
    }

    // --- Tab switching ---
    [Theory]
    [InlineData("info", "Info")]
    [InlineData("robot", "Robot")]
    [InlineData("cycle", "Cycle")]
    [InlineData("bundle", "Bundle")]
    public void OpenPage_SelectsCorrectTab(string selectionId, string expectedTab)
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI09-HELP-INFO-R01");
        f.Help.OpenPage(selectionId);
        Assert.Equal(expectedTab, f.Help.InfoTab);
    }

    [Fact]
    public void TabSwitch_IssuesZeroIpc()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI09-HELP-INFO-R01");
        f.Help.InfoTab = "Robot";
        f.Help.InfoTab = "Cycle";
        f.Help.InfoTab = "Bundle";
        f.Help.InfoTab = "Info";
        Assert.DoesNotContain(f.Ipc.Invocations,
            i => i.Method.Name == "SendHmiRequestAsync");
    }

    // --- RefreshCommand requires connection ---
    [Fact]
    public void RefreshCommand_RequiresConnection()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI09-HELP-INFO-R01");
        // Not connected/fresh -> CanExecute should be false
        Assert.False(f.Help.RefreshCommand.CanExecute(null));
    }

    // --- ResetCycleCounters gated to Expert ---
    [Fact]
    public void ResetCycleCounters_GatedToExpert()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI09-HELP-INFO-R01");
        Assert.False(f.Help.ResetCycleCountersCommand.CanExecute(null));
    }

    // --- Bundle label validation ---
    [Fact]
    public void InvalidBundleLabel_BlocksExportWithZeroIpc()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI09-HELP-INFO-R01");
        f.Help.OpenPage("bundle");
        f.Help.BundleLabel = "../escape";
        Assert.NotNull(f.Help.BundleLabelError);
        Assert.False(f.Help.ExportBundleCommand.CanExecute(null));
        Assert.DoesNotContain(f.Ipc.Invocations,
            i => i.Method.Name == "SendHmiRequestAsync");
    }

    [Fact]
    public void ValidBundleLabel_ClearsError()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI09-HELP-INFO-R01");
        f.Help.OpenPage("bundle");
        f.Help.BundleLabel = "valid_label-01";
        Assert.Null(f.Help.BundleLabelError);
    }

    // --- Navigation ---
    [Fact]
    public void NavigateCommand_WorksForDiagnostics()
    {
        using var f = new F();
        string? navigated = null;
        f.Help.NavigationRequested += id => navigated = id;
        f.Shell.NavigateCommand.Execute("UI09-HELP-INFO-R01");
        f.Help.NavigateCommand.Execute("UI08-DIAGNOSTICS-R11");
        Assert.Equal("UI08-DIAGNOSTICS-R11", navigated);
    }

    [Fact]
    public void NavigateCommand_WorksForLogbook()
    {
        using var f = new F();
        string? navigated = null;
        f.Help.NavigationRequested += id => navigated = id;
        f.Shell.NavigateCommand.Execute("UI09-HELP-INFO-R01");
        f.Help.NavigateCommand.Execute("UI08-LOG-R11");
        Assert.Equal("UI08-LOG-R11", navigated);
    }

    [Fact]
    public void NavigateCommand_WorksForClose()
    {
        using var f = new F();
        string? navigated = null;
        f.Help.NavigationRequested += id => navigated = id;
        f.Shell.NavigateCommand.Execute("UI09-HELP-INFO-R01");
        f.Help.NavigateCommand.Execute("close");
        Assert.Equal("close", navigated);
    }

    // --- Title and breadcrumb ---
    [Fact]
    public void Title_ReturnsCorrectValue()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI09-HELP-INFO-R01");
        Assert.Equal("Help / Info", f.Help.Title);
    }

    [Fact]
    public void Breadcrumb_UpdatesForBundleTab()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI09-HELP-INFO-R01");
        f.Help.OpenPage("bundle");
        Assert.Contains("Support bundle", f.Help.Breadcrumb);
    }
}
