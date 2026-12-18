using System.Text.Json;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Submit;

namespace RobotController.Tests.Hmi.Submit;

public class SubmitConfigTransactionTests
{
    private static (Mock<IIpcClientService> ipc,
        HmiSessionContext session,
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
        return (ipc, session, svc, vm);
    }

    [Fact]
    public void CanSelectStart_FalseWhenDisconnected()
    {
        var (_, session, _, vm) = Create();
        Assert.False(vm.CanSelectStart);
        session.Dispose();
    }

    [Fact]
    public void CanSelectStart_FalseWhenRunning()
    {
        var (_, session, svc, vm) = Create();
        SeedSubmitFacts(session, "RUNNING", "Green", "Expert", "T1");
        svc.Refresh();
        Assert.False(vm.CanSelectStart);
        session.Dispose();
    }

    [Fact]
    public void CanSelectStart_FalseWhenConfigDatError()
    {
        var (_, session, svc, vm) = Create();
        SeedSubmitFacts(session, "DESELECTED", "Gray", "Expert", "T1",
            configDatError: true);
        svc.Refresh();
        Assert.False(vm.CanSelectStart);
        session.Dispose();
    }

    [Fact]
    public void CanSelectStart_TrueWhenDeselectedExpertT1()
    {
        var (_, session, svc, vm) = Create();
        SeedSubmitFacts(session, "DESELECTED", "Gray", "Expert", "T1");
        svc.Refresh();
        Assert.True(vm.CanSelectStart);
        session.Dispose();
    }

    [Fact]
    public void CanStop_TrueOnlyWhenRunning()
    {
        var (_, session, svc, vm) = Create();
        SeedSubmitFacts(session, "RUNNING", "Green", "Expert", "T1");
        svc.Refresh();
        Assert.True(vm.CanStop);
        session.Dispose();
    }

    [Fact]
    public void CanStop_FalseWhenStopped()
    {
        var (_, session, svc, vm) = Create();
        SeedSubmitFacts(session, "STOPPED", "Yellow", "Expert", "T1");
        svc.Refresh();
        Assert.False(vm.CanStop);
        session.Dispose();
    }

    [Fact]
    public void CanDeselect_TrueWhenNotDeselected()
    {
        var (_, session, svc, vm) = Create();
        SeedSubmitFacts(session, "RUNNING", "Green", "Expert", "T1");
        svc.Refresh();
        Assert.True(vm.CanDeselect);
        session.Dispose();
    }

    [Fact]
    public void CanDeselect_FalseWhenDeselected()
    {
        var (_, session, svc, vm) = Create();
        SeedSubmitFacts(session, "DESELECTED", "Gray", "Expert", "T1");
        svc.Refresh();
        Assert.False(vm.CanDeselect);
        session.Dispose();
    }

    [Fact]
    public void CanSelectStart_FalseWhenOperator()
    {
        var (_, session, svc, vm) = Create();
        SeedSubmitFacts(session, "DESELECTED", "Gray", "Operator", "T1");
        svc.Refresh();
        Assert.False(vm.CanSelectStart);
        session.Dispose();
    }

    [Fact]
    public void CanSelectStart_FalseWhenAut()
    {
        var (_, session, svc, vm) = Create();
        SeedSubmitFacts(session, "DESELECTED", "Gray", "Expert", "AUT");
        svc.Refresh();
        Assert.False(vm.CanSelectStart);
        session.Dispose();
    }

    [Fact]
    public async Task RefreshCommand_QueriesSyncAndRobStop_AndParsesIntConflicts()
    {
        var (ipc, session, svc, vm) = Create();
        SeedSubmitFacts(session, "DESELECTED", "Gray", "Expert", "T1");
        var ops = new List<string>();
        ipc.Setup(x => x.SendHmiRequestAsync(
            "HMI_SIM", It.IsAny<object>(), It.IsAny<CancellationToken>()))
            .ReturnsAsync((string _, object payload, CancellationToken _) =>
            {
                var el = JsonSerializer.SerializeToElement(payload);
                var op = el.GetProperty("op").GetString()!;
                ops.Add(op);
                if (op == "SUBMIT_MGR_SYNC")
                {
                    return new IpcMessage
                    {
                        Type = "HMI_SIM",
                        Payload = JsonSerializer.SerializeToElement(new
                        {
                            success = true, accepted = true,
                            submit_manager = new
                            {
                                state = "RUNNING", icon_color = "GREEN",
                                current_ip = 14, revision = "submgr-abc123",
                                pro_i_o = "/R1/SPS()",
                                sps_path = @"R1\System\SPS.SUB",
                                config_dat_error_deselected = false,
                                shared_output_conflicts = new[] { 12, 30 },
                                source = SubmitValidation.InjectUserSections(
                                    "$FLAG[1] = FALSE", "$OUT[30] = TRUE")
                            }
                        })
                    };
                }
                return new IpcMessage
                {
                    Type = "HMI_SIM",
                    Payload = JsonSerializer.SerializeToElement(new
                    {
                        success = true, accepted = true,
                        rob_stop = new
                        {
                            submit_active = true, submit_mode = "#RAMP_DOWN",
                            plc_active = false, plc_mode = "NONE"
                        }
                    })
                };
            });

        await vm.RefreshCommand.ExecuteAsync(null);
        Assert.Equal(["SUBMIT_MGR_SYNC", "ROB_STOP_READ"], ops);
        Assert.Equal(SubmitState.Running, svc.State);
        Assert.Equal(SubmitIconColor.Green, svc.IconColor);
        Assert.Equal(14, svc.CurrentIp);
        Assert.Equal(2, svc.SharedOutputConflicts.Count);
        Assert.Equal(30, svc.SharedOutputConflicts[1].Channel);
        Assert.True(svc.RobStop.SubmitLatched);
        Assert.Equal("#RAMP_DOWN", svc.RobStop.StopMode);
        Assert.Contains("$FLAG[1] = FALSE", vm.DraftUserInit);
        Assert.Contains("$OUT[30] = TRUE", vm.DraftUserPlc);
        session.Dispose();
    }

    [Fact]
    public async Task SaveSpsCommand_RejectsForbiddenMotionAndOvPro_WithZeroIpc()
    {
        var (ipc, session, svc, vm) = Create();
        SeedSubmitFacts(session, "DESELECTED", "Gray", "Expert", "T1");
        svc.Refresh();

        vm.DraftUserPlc = "PTP P1";
        await vm.SaveSpsCommand.ExecuteAsync(null);
        Assert.True(vm.HasFoldError);
        Assert.Contains("forbidden", vm.FoldError, StringComparison.OrdinalIgnoreCase);

        vm.DraftUserPlc = "$OV_PRO = 50";
        await vm.SaveSpsCommand.ExecuteAsync(null);
        Assert.True(vm.HasFoldError);
        Assert.Contains("$OV_PRO", vm.FoldError);

        ipc.Verify(x => x.SendHmiRequestAsync(
            It.IsAny<string>(), It.IsAny<object>(),
            It.IsAny<CancellationToken>()), Times.Never);

        vm.RevertFoldsCommand.Execute(null);
        Assert.False(vm.FoldDirty);
        Assert.False(vm.HasFoldError);
        session.Dispose();
    }

    [Fact]
    public async Task SaveSpsCommand_SendsExpectedRevisionOnValidFolds()
    {
        var (ipc, session, svc, vm) = Create();
        SeedSubmitFacts(session, "DESELECTED", "Gray", "Expert", "T1");
        svc.Refresh();

        string? sentRev = null;
        ipc.Setup(x => x.SendHmiRequestAsync(
            "HMI_SIM", It.IsAny<object>(), It.IsAny<CancellationToken>()))
            .ReturnsAsync((string _, object payload, CancellationToken _) =>
            {
                var el = JsonSerializer.SerializeToElement(payload);
                Assert.Equal("SUBMIT_MGR_SAVE_SPS", el.GetProperty("op").GetString());
                sentRev = el.GetProperty("expected_revision").GetString();
                var src = el.GetProperty("source").GetString()!;
                return new IpcMessage
                {
                    Type = "HMI_SIM",
                    Payload = JsonSerializer.SerializeToElement(new
                    {
                        success = true, accepted = true,
                        submit_manager = new
                        {
                            state = "DESELECTED", icon_color = "GRAY",
                            current_ip = 0, revision = "submgr-rev2",
                            source = src,
                            shared_output_conflicts = Array.Empty<int>()
                        }
                    })
                };
            });

        vm.DraftUserInit = "$FLAG[1] = FALSE";
        vm.DraftUserPlc = "$OUT[20] = $IN[20]";
        await vm.SaveSpsCommand.ExecuteAsync(null);
        Assert.Equal("1", sentRev);
        Assert.Equal("submgr-rev2", svc.Revision);
        Assert.False(vm.FoldDirty);
        session.Dispose();
    }

    private static void SeedSubmitFacts(
        HmiSessionContext session,
        string state, string iconColor,
        string role, string mode,
        bool configDatError = false)
    {
        if (!session.State.IsConnected)
            session.State.BeginConnection();
        var meta = new HmiMetadata
        {
            Schema = 1, SourceSession = "SIM",
            SourceSequence = 1, ContextRevision = 1,
            CapabilityRevision = 1, Quality = "VALID"
        };
        var facts = JsonSerializer.SerializeToElement(new
        {
            hmi_meta = meta, role, sim_mode = mode,
            execution_state = "IDLE", jog_moving = false,
            worker_active = false, virtual_enable = false,
            submit_manager = new
            {
                state, icon_color = iconColor, current_ip = 0,
                revision = "1",
                source = SubmitValidation.InjectUserSections("", ""),
                sps_path = @"R1\System\SPS.SUB", last_error = "",
                config_dat_error_deselected = configDatError,
                initialized = false,
                shared_output_conflicts = Array.Empty<int>()
            }
        });
        session.State.Accept("status", meta, facts, true);
        session.State.Accept("hmi", meta, facts);
    }
}
