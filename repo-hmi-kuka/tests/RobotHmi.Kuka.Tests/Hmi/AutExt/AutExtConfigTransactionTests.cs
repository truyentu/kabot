using System.IO;
using System.Text.Json;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.UI.Hmi.AutExt;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Shell;

namespace RobotController.Tests.Hmi.AutExt;

public class AutExtConfigTransactionTests
{
    [Fact]
    public void DisconnectedOpenPage_SendsZeroImplicitIpc_AndStagesDirtyLeaveGuardCleanly()
    {
        var ipc = new Mock<IIpcClientService>(MockBehavior.Strict);
        ipc.Setup(x => x.Dispose());
        var options = new HmiLaunchOptions(HmiMode.Approved, HmiBackendKind.CoreSim, Path.GetTempPath(), "a", "b");
        using var session = new HmiSessionContext(ipc.Object, options, a => a());
        using var shell = new HmiShellViewModel(session, options);

        Assert.True(shell.Router.Navigate(new HmiRouteContext("E06-AUTEXT-CONFIG-R01")));
        Assert.Equal("E06-AUTEXT-CONFIG-R01", shell.Screen);
        Assert.True(shell.ShowAutExtConfig);
        Assert.Equal(13, shell.AutExtConfig.InputRows.Count);

        // Stage invalid BCD length 6 -> red validation error & dirty leave prompt
        shell.AutExtConfig.StageFieldValue("pgno_type", "2");
        shell.AutExtConfig.StageFieldValue("pgno_length", "6");
        Assert.True(shell.AutExtConfig.IsDirty);
        Assert.True(shell.AutExtConfig.HasValidationError);
        Assert.False(shell.AutExtConfig.CanSave);

        // Navigation blocked by dirty-leave guard until Keep or Discard
        Assert.False(shell.Router.Navigate(new HmiRouteContext("E06-AUTEXT-MONITOR-R01")));
        Assert.True(shell.AutExtConfig.LeavePrompt);

        shell.AutExtConfig.KeepCommand.Execute(null);
        Assert.False(shell.AutExtConfig.LeavePrompt);
        Assert.Equal("E06-AUTEXT-CONFIG-R01", shell.Screen);

        Assert.False(shell.Router.Navigate(new HmiRouteContext("E06-AUTEXT-MONITOR-R01")));
        shell.AutExtConfig.DiscardCommand.Execute(null);
        Assert.False(shell.AutExtConfig.IsDirty);
        Assert.Equal("E06-AUTEXT-MONITOR-R01", shell.Screen);

        Assert.Empty(ipc.Invocations.Where(i =>
            !i.Method.IsSpecialName && i.Method.Name != nameof(IDisposable.Dispose)));
    }

    [Fact]
    public async Task ConnectedSavePolicy_SendsCorrelatedAutExtSaveAndPreservesMotionDispatchedFalse()
    {
        var ipc = new Mock<IIpcClientService>();
        ipc.SetupGet(x => x.IsConnected).Returns(true);
        var meta10 = new HmiMetadata
        {
            Schema = 1,
            SourceSession = "SIM-AE-S1",
            SourceSequence = 10,
            ContextRevision = 1,
            CapabilityRevision = 1,
            Quality = "VALID"
        };

        string currentRev = "autext-rev-0001";
        int moveEnableCh = 1025;
        bool saveObserved = false;
        long seq = 11;

        ipc.Setup(x => x.SendHmiRequestAsync("HMI_SIM", It.IsAny<object>(), It.IsAny<CancellationToken>()))
            .ReturnsAsync((string _, object raw, CancellationToken _) =>
            {
                var doc = JsonSerializer.SerializeToElement(raw);
                var op = doc.GetProperty("op").GetString();
                if (op == "SYNC")
                {
                    var syncJson = BuildMinimalHmiSyncJson("SIM-AE-S1", 1, ++seq);
                    return new IpcMessage { Type = "HMI_SIM", Payload = syncJson };
                }
                if (op == "AUT_EXT_SYNC")
                {
                    var pol = (AutExtPolicyRecord.Default with { MoveEnableInput = moveEnableCh }).ToDictionary();
                    return new IpcMessage
                    {
                        Type = "HMI_SIM",
                        Payload = JsonSerializer.SerializeToElement(new
                        {
                            success = true,
                            accepted = true,
                            revision = currentRev,
                            motion_dispatched = false,
                            policy = pol,
                            handshake = new { peri_rdy = false, stopmess = true, motion_dispatched = false },
                            err_file = Array.Empty<object>()
                        })
                    };
                }
                if (op == "AUT_EXT_SAVE")
                {
                    Assert.Equal("autext-rev-0001", doc.GetProperty("expected_revision").GetString());
                    moveEnableCh = doc.GetProperty("policy").GetProperty("move_enable_input").GetInt32();
                    currentRev = "autext-rev-0002";
                    saveObserved = true;
                    return new IpcMessage
                    {
                        Type = "HMI_SIM",
                        Payload = JsonSerializer.SerializeToElement(new
                        {
                            success = true,
                            accepted = true,
                            revision = currentRev,
                            motion_dispatched = false
                        })
                    };
                }
                throw new InvalidOperationException("Unexpected op: " + op);
            });

        var options = new HmiLaunchOptions(HmiMode.Approved, HmiBackendKind.CoreSim, Path.GetTempPath(), "tcp://127.0.0.1:5555", "tcp://127.0.0.1:5556");
        using var session = new HmiSessionContext(ipc.Object, options, a => a());
        session.State.BeginConnection();
        Assert.True(session.State.Accept("status", meta10, JsonSerializer.SerializeToElement(new { ok = true }), true));
        await session.Runtime.SyncAsync();
        Assert.True(session.Runtime.Fresh);

        using var service = new AutExtRuntimeService(session);
        using var vm = new AutExtConfigViewModel(session, service);
        await vm.SyncCommand.ExecuteAsync(null);
        Assert.Equal("autext-rev-0001", service.Revision);
        Assert.True(vm.Move1025Blocked);

        vm.StageFieldValue("move_enable_input", "46");
        Assert.False(vm.Move1025Blocked);
        Assert.True(vm.CanSave);

        await vm.SaveConfigCommand.ExecuteAsync(null);
        Assert.True(saveObserved);
        Assert.False(vm.IsDirty);
        Assert.Equal("autext-rev-0002", service.Revision);
        Assert.Equal(46, service.ConfirmedPolicy.MoveEnableInput);
        Assert.False(service.MotionDispatched);
    }

    internal static JsonElement BuildMinimalHmiSyncJson(
        string sessionId,
        long ctxRev,
        long seq,
        string role = "Expert",
        string simMode = "T1",
        string execState = "IDLE",
        bool virtualEnable = false) =>
        JsonSerializer.SerializeToElement(new
        {
            success = true,
            hmi_api = 1,
            hmi_meta = new HmiMetadata
            {
                Schema = 1,
                SourceSession = sessionId,
                SourceSequence = seq,
                ContextRevision = ctxRev,
                CapabilityRevision = 1,
                Quality = "VALID"
            },
            driver_name = "FirmwareSimulator",
            role,
            sim_mode = simMode,
            execution_state = execState,
            virtual_enable = virtualEnable,
            run_token = "",
            hold_token = "",
            jog_error = "",
            phase = "NONE",
            active_tool_id = "tool_default",
            active_base_id = "world",
            model_id = "ma2010",
            sample_frame = "TCP_IN_BASE",
            loaded_usable = false,
            jog_moving = false,
            worker_active = false,
            pose_valid = true,
            stop_fence = 0UL,
            jog_fence = 0UL,
            current_line = 0UL,
            loaded = (object?)null,
            joints = new double[8],
            tcp_in_base = new double[6],
            tools = new[] { new { id = "tool_default", name = "Default Tool" } },
            bases = new[] { new { id = "world", name = "World" } },
            workspace = RobotController.Tests.Hmi.Workspace.WorkspaceTestData.Json
        });
}
