using System.IO;
using System.Text.Json;
using Moq;
using RobotController.Common.Messages;
using RobotController.Common.Services;
using RobotController.Tests.Hmi.AutExt;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.Programs;

namespace RobotController.Tests.Hmi.Programs;

public class BackwardBstepExecutionTests
{
    private static (HmiSessionContext Session, Mock<IIpcClientService> Ipc) CreateSeededSession(
        string mode = "T1",
        bool virtualEnable = true)
    {
        var ipc = new Mock<IIpcClientService>();
        ipc.SetupGet(x => x.IsConnected).Returns(true);
        var options = new HmiLaunchOptions(
            HmiMode.Approved,
            HmiBackendKind.CoreSim,
            Path.Combine(Path.GetTempPath(), "bstep-" + Guid.NewGuid().ToString("N")),
            "a",
            "b");
        var session = new HmiSessionContext(ipc.Object, options, a => a());
        session.State.BeginConnection();
        var statusMeta = new HmiMetadata
        {
            Schema = 1,
            SourceSession = "SIM-BSTEP-S1",
            SourceSequence = 1,
            ContextRevision = 1,
            CapabilityRevision = 1,
            Quality = "VALID"
        };
        Assert.True(session.State.Accept("status", statusMeta, JsonSerializer.SerializeToElement(new { ok = true }), true));
        var hmiJson = AutExtConfigTransactionTests.BuildMinimalHmiSyncJson(
            "SIM-BSTEP-S1", 1, 2, "Expert", mode, "PAUSED", virtualEnable);
        var hmiMeta = JsonSerializer.Deserialize<HmiMetadata>(hmiJson.GetProperty("hmi_meta").GetRawText())!;
        Assert.True(session.State.Accept("hmi", hmiMeta, hmiJson));
        return (session, ipc);
    }

    [Fact]
    public async Task DeadmanLease250ms_RequiresT1AndVirtualEnable_AndStopsOnExpiryOrRelease()
    {
        var (autSession, autIpc) = CreateSeededSession(mode: "AUT", virtualEnable: true);
        using (autSession)
        {
            var ctrlAut = new ProgramBackwardHoldController(autSession.Runtime, autIpc.Object);
            Assert.False(await ctrlAut.BeginHoldAsync(true, 30, false, true, 3));
            Assert.False(ctrlAut.IsHeld);
        }

        var (t1Session, t1Ipc) = CreateSeededSession(mode: "T1", virtualEnable: true);
        using (t1Session)
        {
            bool stopSent = false;
            t1Ipc.Setup(x => x.SendHmiRequestAsync("HMI_SIM", It.IsAny<object>(), It.IsAny<CancellationToken>()))
                .ReturnsAsync((string _, object raw, CancellationToken _) =>
                {
                    var el = JsonSerializer.SerializeToElement(raw);
                    if (el.GetProperty("op").GetString() == "STOP") stopSent = true;
                    return new IpcMessage
                    {
                        Type = "HMI_SIM",
                        Payload = JsonSerializer.SerializeToElement(new { success = true, accepted = true })
                    };
                });

            var ctrl = new ProgramBackwardHoldController(t1Session.Runtime, t1Ipc.Object);
            Assert.True(await ctrl.BeginHoldAsync(true, 30, false, true, 3));
            Assert.True(ctrl.IsHeld);
            Assert.Equal(250, ctrl.LeaseRemainingMs);

            // Release-to-stop required before next press
            Assert.False(await ctrl.BeginHoldAsync(true, 30, false, true, 3));
            Assert.True(ctrl.RenewLease());
            Assert.Equal(250, ctrl.LeaseRemainingMs);

            // Lease expiry immediately drops hold and dispatches STOP
            await ctrl.ExpireLeaseAsync();
            Assert.False(ctrl.IsHeld);
            Assert.Equal(0, ctrl.LeaseRemainingMs);
            Assert.True(stopSent);

            await ctrl.ReleaseHoldAsync();
            Assert.False(ctrl.NeedsRelease);
        }
    }

    [Fact]
    public async Task ProgramWorkspaceBackward_MotionOnlyTraceLocksRunModeEnforcesBcoAndPtpRelForwardGuard()
    {
        var (session, ipc) = CreateSeededSession(mode: "T1", virtualEnable: true);
        using (session)
        {
            int backwardCalls = 0;
            long seq = 10;
            ipc.Setup(x => x.BackwardStepAsync(It.IsAny<CancellationToken>()))
                .ReturnsAsync(() =>
                {
                    backwardCalls++;
                    return new BackwardStepResponse { Success = true, State = "PAUSED", CurrentLine = 0 };
                });
            ipc.Setup(x => x.SendHmiRequestAsync("HMI_SIM", It.IsAny<object>(), It.IsAny<CancellationToken>()))
                .ReturnsAsync((string _, object raw, CancellationToken _) =>
                {
                    var el = JsonSerializer.SerializeToElement(raw);
                    if (el.GetProperty("op").GetString() == "SYNC")
                    {
                        var stMeta = new HmiMetadata
                        {
                            Schema = 1,
                            SourceSession = "SIM-BSTEP-S1",
                            SourceSequence = ++seq,
                            ContextRevision = 1,
                            CapabilityRevision = 1,
                            Quality = "VALID"
                        };
                        session.State.Accept("status", stMeta, JsonSerializer.SerializeToElement(new { ok = true }), true);
                        var syncPayload = AutExtConfigTransactionTests.BuildMinimalHmiSyncJson(
                            "SIM-BSTEP-S1", 1, ++seq, "Expert", "T1", "PAUSED", true);
                        return new IpcMessage { Type = "HMI_SIM", Payload = syncPayload };
                    }
                    return new IpcMessage { Type = "HMI_SIM", Payload = JsonSerializer.SerializeToElement(new { success = true, accepted = true }) };
                });

            var ws = Path.Combine(Path.GetTempPath(), "bstep-vm-" + Guid.NewGuid().ToString("N"));
            using var vm = new ProgramWorkspaceViewModel(ws, session.Runtime, null, ipc.Object);

            const string krl =
                "DEF DEMO()\n" +
                "$OUT[12] = TRUE\n" +
                "COUNTER = 5\n" +
                "PTP P5\n" +
                "SCIRC P6, P7\n" +
                "PTP_REL {X 25}\n" +
                "END\n";

            vm.SeedBackwardTraceFromSource(krl);
            // Motion-only filter excludes $OUT[12] and COUNTER = 5!
            Assert.Equal(3, vm.BackwardTrace.Count);
            Assert.Equal("PTP", vm.BackwardTrace[0].MotionKind);
            Assert.Equal("SCIRC", vm.BackwardTrace[1].MotionKind);
            Assert.Equal("PTP_REL", vm.BackwardTrace[2].MotionKind);

            // Off-path BCO first press reaches path without popping trace or calling BackwardStepAsync
            vm.BackwardOffPathBcoPending = true;
            await vm.StepBackwardAsync();
            Assert.True(vm.IsBackwardModeActive);
            Assert.Equal("#BSTEP", vm.RunModeText);
            Assert.False(vm.SetRunModeCommand.CanExecute("#GO"));
            Assert.True(vm.BackwardBcoCompletedBanner);
            Assert.Equal(3, vm.BackwardTrace.Count);
            Assert.Equal(0, backwardCalls);

            // Next press steps back over line 6 (PTP_REL) -> calls BackwardStepAsync, sets red BWD_REACHED
            await vm.StepBackwardAsync();
            Assert.Equal(1, backwardCalls);
            Assert.Equal(2, vm.BackwardTrace.Count);
            Assert.Equal(6, vm.ExecutionMonitorLine);
            Assert.Equal("BWD_REACHED", vm.ExecutionPhaseCode);

            // §8.12.2.4 guard blocks switching backwards -> forwards on PTP_REL (line 6)!
            await vm.SwitchBackwardToForwardAsync();
            Assert.True(vm.IsBackwardModeActive);
            Assert.Contains("8.12.2.4", vm.Notice);

            // Step back again onto SCIRC (line 5) -> BWD_AUX_REACHED (Fig. 8-10) & complete coords allow forward switch!
            await vm.StepBackwardAsync();
            Assert.Equal(2, backwardCalls);
            Assert.Equal(5, vm.ExecutionMonitorLine);
            Assert.Equal("BWD_AUX_REACHED", vm.ExecutionPhaseCode);

            await vm.SwitchBackwardToForwardAsync();
            Assert.False(vm.IsBackwardModeActive);

            // Silent trace clear on LINE_EDIT / RESET
            vm.ClearBackwardTraceSilently("RESET");
            Assert.Empty(vm.BackwardTrace);
            Assert.Equal("RESET", vm.LastSilentClearReason);
        }
    }
}
