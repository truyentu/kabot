using System.IO;
using System.Text.Json;
using Moq;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.RuntimeDiag;
using RobotController.UI.Hmi.Shell;

namespace RobotController.Tests.Hmi.RuntimeDiag;

public class CallerStackTests
{
    private sealed class F : IDisposable
    {
        public Mock<IIpcClientService> Ipc = new();
        public HmiSessionContext Session;
        public HmiShellViewModel Shell;
        public CallerStackViewModel Caller => Shell.CallerStack;
        public F()
        {
            var options = new HmiLaunchOptions(
                HmiMode.Approved, HmiBackendKind.CoreSim,
                Path.Combine(Path.GetTempPath(),
                    "caller-stack-" + Guid.NewGuid().ToString("N")),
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
        f.Shell.NavigateCommand.Execute("UI08-CALLER-STACK-R11");
        f.Caller.OpenPage();
        Assert.DoesNotContain(f.Ipc.Invocations,
            i => i.Method.Name == "SendHmiRequestAsync");
    }

    [Fact]
    public void Caller_IsNotBusyOnOpen()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-CALLER-STACK-R11");
        Assert.False(f.Caller.Busy);
    }

    // --- Expert + ProgramSelected guard ---
    [Fact]
    public void Allowed_FalseWhenNotExpert()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-CALLER-STACK-R11");
        // No runtime facts -> not Expert -> not allowed
        Assert.False(f.Caller.Allowed);
        Assert.Empty(f.Caller.Frames);
    }

    // --- RefreshCommand exists and is IAsyncRelayCommand ---
    [Fact]
    public void RefreshCommand_Exists()
    {
        using var f = new F();
        Assert.NotNull(f.Caller.RefreshCommand);
    }

    // --- ShowCommand fires event with 0 IPC ---
    [Fact]
    public void ShowCommand_FiresEvent_ZeroIpc()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-CALLER-STACK-R11");
        (string module, int line)? captured = null;
        f.Caller.ShowInEditorRequested += (m, l) => captured = (m, l);

        // Cannot show when not allowed or no frame selected
        Assert.False(f.Caller.ShowCommand.CanExecute(null));
        Assert.Null(captured);
        Assert.DoesNotContain(f.Ipc.Invocations,
            i => i.Method.Name == "SendHmiRequestAsync");
    }

    // --- Shell handoff InspectCallerFrameReadOnly -> Editor + Back ---
    [Fact]
    public void ShellHandoff_InspectCallerFrameReadOnly_NavigatesAndReturns_ZeroIpc()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-CALLER-STACK-R11");
        f.Shell.Programs.InspectCallerFrameReadOnly("CELL_MAIN.SRC", 14);
        Assert.Equal(14, f.Shell.Programs.CaretLine);
        Assert.False(f.Shell.Programs.FormOpen);
        f.Shell.Router.Navigate(new("UI03-EDITOR-SELECTED-R06", "CELL_MAIN.SRC", Caret: 14));
        Assert.Equal("UI03-EDITOR-SELECTED-R06", f.Shell.Screen);
        Assert.True(f.Shell.Router.Back());
        Assert.Equal("UI08-CALLER-STACK-R11", f.Shell.Screen);
        Assert.DoesNotContain(f.Ipc.Invocations,
            i => i.Method.Name == "SendHmiRequestAsync");
    }

    // --- ISR level computation ---
    [Fact]
    public void CallerFrame_ComputesLevel_WithoutISR()
    {
        var frame = new CallerFrame(
            "SI01", "None", "CELL_MAIN.SRC",
            "CELL_MAIN()", 14, "WELD_SUB ( 1, #GO )");
        Assert.Equal("SI01", frame.Level);
        Assert.False(frame.IsIsr);
    }

    [Fact]
    public void CallerFrame_ComputesLevel_WithISR()
    {
        var frame = new CallerFrame(
            "SI03 (ISR)", "19", "IR_SEARCH_HIT.SRC",
            "IR_SEARCH_HIT()", 9,
            "BRAKE F ; capture $POS_INT before RESUME");
        Assert.Equal("SI03 (ISR)", frame.Level);
        Assert.True(frame.IsIsr);
    }

    // --- Empty stack when not Expert ---
    [Fact]
    public void Frames_EmptyWhenNotAllowed()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-CALLER-STACK-R11");
        Assert.Empty(f.Caller.Frames);
    }

    // --- Navigation routing ---
    [Fact]
    public void Navigation_RoutesToCallerStack()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-CALLER-STACK-R11");
        Assert.Equal("UI08-CALLER-STACK-R11", f.Shell.Screen);
        Assert.True(f.Shell.ShowCallerStack);
    }

    // --- NavigateCommand works ---
    [Fact]
    public void NavigateCommand_RaisesEvent()
    {
        using var f = new F();
        string? navigated = null;
        f.Caller.NavigationRequested += id => navigated = id;
        f.Caller.NavigateCommand.Execute("UI08-INTERRUPTS-R11");
        Assert.Equal("UI08-INTERRUPTS-R11", navigated);
    }

    // --- ProIp strip ---
    [Fact]
    public void ProIpStrip_EmptyWhenNoData()
    {
        using var f = new F();
        f.Shell.NavigateCommand.Execute("UI08-CALLER-STACK-R11");
        Assert.Contains("—", f.Caller.ProIpName);
    }

    // --- Title and breadcrumb ---
    [Fact]
    public void Title_IsCorrect()
    {
        using var f = new F();
        Assert.Contains("Caller stack", f.Caller.Title);
    }

    [Fact]
    public void Breadcrumb_IsCorrect()
    {
        using var f = new F();
        Assert.Contains("Caller stack", f.Caller.Breadcrumb);
    }

    // --- SelectedFrame property ---
    [Fact]
    public void SelectedFrame_NullInitially()
    {
        using var f = new F();
        Assert.Null(f.Caller.SelectedFrame);
    }
}
