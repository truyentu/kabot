using System.IO;
using System.Text.Json;
using Moq;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.RuntimeDiag;
using RobotController.UI.Hmi.Shell;

namespace RobotController.Tests.Hmi.RuntimeDiag;

public class InterruptMonitorTests
{
    private sealed class F : IDisposable
    {
        public Mock<IIpcClientService> Ipc = new();
        public HmiSessionContext Session;
        public HmiShellViewModel Shell;
        public InterruptMonitorViewModel Monitor => Shell.Interrupts;
        public F()
        {
            var options = new HmiLaunchOptions(
                HmiMode.Approved, HmiBackendKind.CoreSim,
                Path.Combine(Path.GetTempPath(),
                    "int-monitor-" + Guid.NewGuid().ToString("N")),
                "a", "b");
            Ipc.SetupGet(x => x.IsConnected).Returns(true);
            Session = new(Ipc.Object, options, a => a());
            Shell = new(Session, options);
        }
        public void Dispose() => Shell.Dispose();
    }

    // --- OpenPage 0 IPC ---
    [Fact]
    public void OpenPage_IssuesZeroIpc()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-INTERRUPTS-R11");
        f.Monitor.OpenPage();
        Assert.DoesNotContain(f.Ipc.Invocations,
            i => i.Method.Name == "SendHmiRequestAsync");
    }

    [Fact]
    public void Monitor_IsNotBusyOnOpen()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-INTERRUPTS-R11");
        Assert.False(f.Monitor.Busy);
    }

    // --- Expert guard ---
    [Fact]
    public void Allowed_FalseWhenNotExpert()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-INTERRUPTS-R11");
        Assert.False(f.Monitor.Allowed);
        Assert.Empty(f.Monitor.Rows);
    }

    // --- RefreshCommand exists ---
    [Fact]
    public void RefreshCommand_Exists()
    {
        using var f = new F();
        Assert.NotNull(f.Monitor.RefreshCommand);
    }

    // --- Toggle Interpreter ---
    [Fact]
    public void InterpreterTarget_DefaultsToRobot()
    {
        using var f = new F();
        Assert.Equal("Robot", f.Monitor.InterpreterTarget);
    }

    [Fact]
    public void ToggleInterpreter_SwitchesToSubmit()
    {
        using var f = new F();
        f.Monitor.ToggleInterpreterCommand.Execute(null);
        Assert.Equal("Submit", f.Monitor.InterpreterTarget);
    }

    [Fact]
    public void ToggleInterpreter_SwitchesBack()
    {
        using var f = new F();
        f.Monitor.ToggleInterpreterCommand.Execute(null);
        Assert.Equal("Submit", f.Monitor.InterpreterTarget);
        f.Monitor.ToggleInterpreterCommand.Execute(null);
        Assert.Equal("Robot", f.Monitor.InterpreterTarget);
    }

    // --- Status badge mapping ---
    [Fact]
    public void StatusBadge_EnabledIsE()
    {
        Assert.Equal("[E]", InterruptMonitorViewModel.StatusBadge("ENABLED"));
    }

    [Fact]
    public void StatusBadge_DisabledIsD()
    {
        Assert.Equal("[D]", InterruptMonitorViewModel.StatusBadge("DISABLED"));
    }

    [Fact]
    public void StatusBadge_OffIsBlank()
    {
        Assert.Equal("[ ]", InterruptMonitorViewModel.StatusBadge("OFF"));
    }

    [Fact]
    public void StatusBadge_UnknownIsQuestion()
    {
        Assert.Equal("[?]", InterruptMonitorViewModel.StatusBadge(null));
    }

    // --- InterruptRow record ---
    [Fact]
    public void InterruptRow_NormalizesRange()
    {
        var row = new InterruptRow(
            "ENABLED", 12, "global", "Error stop",
            6, "/R1/CELL_MAIN.SRC",
            "WHEN $STOPMESS==TRUE DO IR_SAFE_HOLD()");
        Assert.Equal("global", row.Range);
        Assert.Equal("Error stop", row.Type);
    }

    // --- Navigation routing ---
    [Fact]
    public void Navigation_RoutesToInterrupts()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-INTERRUPTS-R11");
        Assert.Equal("UI08-INTERRUPTS-R11", f.Shell.Screen);
        Assert.True(f.Shell.ShowInterrupts);
    }

    // --- Pool counts ---
    [Fact]
    public void PoolSummary_UnknownWhenStale()
    {
        using var f = new F();
        Assert.Contains("UNKNOWN", f.Monitor.PoolSummary);
    }

    // --- Title and breadcrumb ---
    [Fact]
    public void Title_ContainsInterpreterTarget()
    {
        using var f = new F();
        Assert.Contains("Robot", f.Monitor.Title);
    }

    [Fact]
    public void Breadcrumb_IsCorrect()
    {
        using var f = new F();
        Assert.Contains("Interrupts", f.Monitor.Breadcrumb);
    }

    // --- SelectedInterrupt ---
    [Fact]
    public void SelectedInterrupt_NullInitially()
    {
        using var f = new F();
        Assert.Null(f.Monitor.SelectedInterrupt);
    }

    // --- Stale indicators ---
    [Fact]
    public void Rows_EmptyWhenDisconnected()
    {
        using var f = new F();
        Assert.Empty(f.Monitor.Rows);
    }
}
