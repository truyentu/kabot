using Moq;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Submit;

namespace RobotController.Tests.Hmi.Submit;

public class SubmitConfigPresentationTests
{
    private static (HmiSessionContext session,
        SubmitRuntimeService svc,
        SubmitConfigViewModel vm) Create()
    {
        var ipc = new Mock<IIpcClientService>();
        var opts = new HmiLaunchOptions(
            HmiMode.Approved, HmiBackendKind.CoreSim,
            "isolated", "a", "b");
        var session = new HmiSessionContext(
            ipc.Object, opts, a => a());
        var svc = new SubmitRuntimeService(session);
        var vm = new SubmitConfigViewModel(session, svc);
        return (session, svc, vm);
    }

    [Fact]
    public void DefaultTab_IsLifecycle()
    {
        var (session, _, vm) = Create();
        Assert.Equal("Lifecycle", vm.SelectedTab);
        session.Dispose();
    }

    [Fact]
    public void TabSwitching_WorksCorrectly()
    {
        var (session, _, vm) = Create();
        vm.SelectedTab = "Folds";
        Assert.Equal("Folds", vm.SelectedTab);
        vm.SelectedTab = "Conflicts";
        Assert.Equal("Conflicts", vm.SelectedTab);
        vm.SelectedTab = "Lifecycle";
        Assert.Equal("Lifecycle", vm.SelectedTab);
        session.Dispose();
    }

    [Fact]
    public void CpuWarning_AlwaysPresent()
    {
        var (session, _, vm) = Create();
        Assert.Contains("12 ms", vm.CpuWarning);
        Assert.Contains("§12.1", vm.CpuWarning);
        session.Dispose();
    }

    [Fact]
    public void OvProWarning_PresentInT1()
    {
        var (session, svc, vm) = Create();
        SeedFacts(session, "Expert", "T1");
        svc.Refresh();
        Assert.Contains("$OV_PRO", vm.OvProWarning);
        Assert.Contains("PROHIBITED", vm.OvProWarning);
        session.Dispose();
    }

    [Fact]
    public void OvProWarning_EmptyInAut()
    {
        var (session, svc, vm) = Create();
        SeedFacts(session, "Expert", "AUT");
        svc.Refresh();
        Assert.Empty(vm.OvProWarning);
        session.Dispose();
    }

    [Fact]
    public void Notice_UpdatesOnRefresh()
    {
        var (session, _, vm) = Create();
        vm.Notice = "Test notice";
        Assert.Equal("Test notice", vm.Notice);
        session.Dispose();
    }

    [Fact]
    public void StatusDetail_UnknownWhenDisconnected()
    {
        var (session, svc, _) = Create();
        Assert.Contains("UNKNOWN", svc.StatusDetail);
        session.Dispose();
    }

    [Fact]
    public void StatusDetail_ShowsColorAndStateWhenConnected()
    {
        var (session, svc, _) = Create();
        SeedFacts(session, "Expert", "T1",
            "RUNNING", "Green");
        svc.Refresh();
        Assert.Contains("GREEN", svc.StatusDetail);
        Assert.Contains("RUNNING", svc.StatusDetail);
        session.Dispose();
    }

    [Fact]
    public void StatusLabel_ShowsSWhenKnown()
    {
        var (session, svc, _) = Create();
        SeedFacts(session, "Expert", "T1",
            "RUNNING", "Green");
        svc.Refresh();
        Assert.Equal("S", svc.StatusLabel);
        session.Dispose();
    }

    [Fact]
    public void StatusLabel_ShowsQuestionMarkWhenUnknown()
    {
        var (session, svc, _) = Create();
        Assert.Equal("?", svc.StatusLabel);
        session.Dispose();
    }

    [Fact]
    public void RuntimeService_AdoptsSubmitManagerFromFacts()
    {
        var (session, svc, _) = Create();
        SeedFacts(session, "Expert", "T1",
            "RUNNING", "Green", ip: 42);
        svc.Refresh();
        Assert.Equal(SubmitState.Running, svc.State);
        Assert.Equal(SubmitIconColor.Green, svc.IconColor);
        Assert.Equal(42, svc.CurrentIp);
        session.Dispose();
    }

    [Fact]
    public void RuntimeService_SharedOutputConflictsPopulated()
    {
        var (session, svc, _) = Create();
        SeedFactsWithConflicts(session);
        svc.Refresh();
        Assert.Single(svc.SharedOutputConflicts);
        Assert.Equal(30,
            svc.SharedOutputConflicts[0].Channel);
        session.Dispose();
    }

    private static void SeedFacts(
        HmiSessionContext session,
        string role, string mode,
        string state = "DESELECTED",
        string iconColor = "Gray",
        int ip = 0)
    {
        if (!session.State.IsConnected)
            session.State.BeginConnection();
        var meta = new RobotController.Common.Messages
            .HmiMetadata
        {
            Schema = 1, SourceSession = "SIM",
            SourceSequence = 1, ContextRevision = 1,
            CapabilityRevision = 1, Quality = "VALID"
        };
        var facts = System.Text.Json.JsonSerializer
            .SerializeToElement(new
            {
                hmi_meta = meta, role,
                sim_mode = mode,
                execution_state = "IDLE",
                jog_moving = false,
                worker_active = false,
                virtual_enable = false,
                submit_manager = new
                {
                    state, icon_color = iconColor,
                    current_ip = ip,
                    revision = "1", source = "",
                    sps_path = "/R1/System/SPS.SUB",
                    last_error = "",
                    config_dat_error_deselected = false,
                    initialized = false,
                    shared_output_conflicts =
                        Array.Empty<object>()
                }
            });
        session.State.Accept("status", meta, facts, true);
        session.State.Accept("hmi", meta, facts);
    }

    private static void SeedFactsWithConflicts(
        HmiSessionContext session)
    {
        if (!session.State.IsConnected)
            session.State.BeginConnection();
        var meta = new RobotController.Common.Messages
            .HmiMetadata
        {
            Schema = 1, SourceSession = "SIM",
            SourceSequence = 1, ContextRevision = 1,
            CapabilityRevision = 1, Quality = "VALID"
        };
        var facts = System.Text.Json.JsonSerializer
            .SerializeToElement(new
            {
                hmi_meta = meta,
                role = "Expert",
                sim_mode = "T1",
                execution_state = "IDLE",
                jog_moving = false,
                worker_active = false,
                virtual_enable = false,
                submit_manager = new
                {
                    state = "RUNNING",
                    icon_color = "Green",
                    current_ip = 5,
                    revision = "1", source = "",
                    sps_path = "/R1/System/SPS.SUB",
                    last_error = "",
                    config_dat_error_deselected = false,
                    initialized = true,
                    shared_output_conflicts = new[]
                    {
                        new
                        {
                            channel = 30,
                            signal_name = "$OUT[30]",
                            robot_writer = "WELD_DEMO",
                            submit_writer = "SPS.SUB",
                            write_kind = "DIRECT",
                            severity = "WARNING"
                        }
                    }
                }
            });
        session.State.Accept("status", meta, facts, true);
        session.State.Accept("hmi", meta, facts);
    }
}
