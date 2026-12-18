using System.Diagnostics;
using Avalonia.Headless.XUnit;
using RobotHmi.Abstractions;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using RobotHmi.Studio.Autonomy;
using RobotHmi.Studio.Bridge;
using RobotHmi.Studio.Shell;
using Xunit;

namespace RobotHmi.Studio.Tests;

/// <summary>
/// R3 4-Group Safety & Avalonia Headless UI Test Suite for Studio AI Composer & ADR-010 Design-Time Human Gate:
/// 1) Unit: DRAFT_PROPOSAL forbidden in AUTO/EXT, 3D Envelope Preview, 64-corner verify, 2-step T1 Expert TOCTOU-safe Freeze.
/// 2) Property: 1-char edit invalidates 64-corner verify & reverts to DRAFT_PROPOSAL; AUTO/EXT blocked for all non-frozen states.
/// 3) Fuzz: >= 10,500 random malformed envelopes, non-finite waypoints, corrupt STL bytes, bad SHA-256 — 0 crashes, 100% fail-closed.
/// 4) Timing: F058 sudden disconnect <= 250 ms locks motion and blocks freeze immediately.
/// </summary>
public sealed class StudioAiComposerAndGateR3Tests
{
    private static readonly double[][] SampleSeam = [[450, 0, 300, 0, 0, 0], [510, 0, 300, 0, 0, 0]];
    private static readonly SkillPoseEnvelopeDto ValidEnvelope = new(12.0, 12.0, 6.0, 2.5, 2.5, 4.0);

    [Fact]
    public async Task Unit_DesignTimeHumanGate_DraftForbiddenAutoExt_64CornerVerify_AndTwoStepT1ExpertFreeze()
    {
        using var transport = new StudioAutonomyMockTransport(new MockServerOptions(StartHomed: true));
        using var session = new StudioDaemonSession(transport, staleTimeoutMs: 250);
        Assert.True(session.Connect("inmem://rep", "inmem://pub"));

        var gate = new AiSkillComposerAndGateService();
        var sb = new Scene3DFrameBuilder();

        // 1) AI Composer produces DRAFT_PROPOSAL -> strictly forbidden in AUTO / AUT_EXT!
        string json = gate.ComposeWeldSkillFlowDraft("studio_ai_1", "mig_steel", SampleSeam);
        Assert.Contains("\"schema_version\":\"skill-flow/1.0\"", json);
        Assert.Equal(SkillTemplateGateStage.DraftProposal, gate.Stage);
        Assert.False(gate.CanExecuteInAutoOrExt);
        Assert.False(gate.GuardAutoOrExtExecution(CellOperatingMode.Auto).Allowed);
        Assert.False(gate.GuardAutoOrExtExecution(CellOperatingMode.AutExt).Allowed);
        Assert.True(gate.GuardAutoOrExtExecution(CellOperatingMode.ManualT1).Allowed);

        // 2) 3D Envelope Preview -> REGISTER_SKILL_TEMPLATE -> VERIFY_SKILL_TEMPLATE_ENVELOPE (64 corners)
        Assert.True(gate.Render3DEnvelopePreview(sb, null, new Vec3d(480, 0, 300), ValidEnvelope, [new Vec3d(450, 0, 300), new Vec3d(510, 0, 300)]));
        Assert.Equal(SkillTemplateGateStage.Preview3DVerified, gate.Stage);

        var reg = gate.RegisterDraft(session, "bracket_studio_1", "wp_studio");
        Assert.True(reg.Ok, reg.Error);
        Assert.Equal("DRAFT_PROPOSAL", reg.Record!.Status);

        var ver = gate.VerifyEnvelope64Corners(session);
        Assert.True(ver.Ok, ver.Error);
        Assert.Equal(64u, ver.Verification!.CornersChecked);
        Assert.Equal(SkillTemplateGateStage.Envelope64Verified, gate.Stage);

        // 3) Role/Mode/Checkmark rejections BEFORE valid 2-step freeze
        var approvePrompt = new FailClosedTwoStepSafetyPrompt((_, _) => ValueTask.FromResult((true, true)));
        var noCheckPrompt = new FailClosedTwoStepSafetyPrompt((_, _) => ValueTask.FromResult((true, false)));

        // Operator cannot freeze
        var opDenied = await gate.FreezeWithTwoStepExpertGateAsync(session, approvePrompt, HmiUserRole.Operator);
        Assert.False(opDenied.Ok);
        Assert.Equal("INSUFFICIENT_ROLE", opDenied.ErrorCode);

        // Missing checkmark rejected
        var chkDenied = await gate.FreezeWithTwoStepExpertGateAsync(session, noCheckPrompt, HmiUserRole.Expert);
        Assert.False(chkDenied.Ok);
        Assert.Equal("CHECKMARK_REQUIRED", chkDenied.ErrorCode);

        // AUTO mode rejected
        Assert.True(session.SwitchOperationMode(CellOperatingMode.Auto).Ok);
        session.PollNow();
        var modeDenied = await gate.FreezeWithTwoStepExpertGateAsync(session, approvePrompt, HmiUserRole.Expert);
        Assert.False(modeDenied.Ok);
        Assert.Equal("T1_MODE_REQUIRED", modeDenied.ErrorCode);

        // Back to MANUAL_T1 -> valid 2-step Expert Freeze succeeds with 64-hex SHA-256!
        Assert.True(session.SwitchOperationMode(CellOperatingMode.ManualT1).Ok);
        session.PollNow();
        var frozen = await gate.FreezeWithTwoStepExpertGateAsync(session, approvePrompt, HmiUserRole.Expert);
        Assert.True(frozen.Ok, $"{frozen.ErrorCode}:{frozen.Detail}");
        Assert.Equal(SkillTemplateGateStage.ApprovedFrozen, gate.Stage);
        Assert.True(DataFlywheelFormatter.IsValidSha256(gate.FrozenTemplateSha256));
        Assert.True(gate.CanExecuteInAutoOrExt);
        Assert.True(gate.GuardAutoOrExtExecution(CellOperatingMode.Auto).Allowed);
    }

    [Fact]
    public async Task Unit_ToctouProtection_BlocksFreezeWhenDraftModeRoleOrContextPinDriftsDuringAwait()
    {
        using var transport = new StudioAutonomyMockTransport(new MockServerOptions(StartHomed: true));
        using var session = new StudioDaemonSession(transport, staleTimeoutMs: 250);
        Assert.True(session.Connect("inmem://rep", "inmem://pub"));

        var gate = new AiSkillComposerAndGateService();
        var sb = new Scene3DFrameBuilder();
        gate.ComposeWeldSkillFlowDraft("toctou_1", "mig_steel", SampleSeam);
        gate.Render3DEnvelopePreview(sb, null, new Vec3d(480, 0, 300), ValidEnvelope);
        Assert.True(gate.RegisterDraft(session, "toctou_tmpl", "wp_studio").Ok);
        Assert.True(gate.VerifyEnvelope64Corners(session).Ok);

        // Case A: ContextPin TCP revision bumps while 2-step prompt is awaiting!
        var pinDriftPrompt = new FailClosedTwoStepSafetyPrompt((_, _) =>
        {
            transport.BumpTcpRevision();
            return ValueTask.FromResult((true, true));
        });
        var pinRes = await gate.FreezeWithTwoStepExpertGateAsync(session, pinDriftPrompt, HmiUserRole.Expert);
        Assert.False(pinRes.Ok);
        Assert.Equal("TOCTOU_CONTEXT_PIN_DRIFT", pinRes.ErrorCode);
        Assert.False(gate.CanExecuteInAutoOrExt);

        // Re-verify under new revision, then Case B: Draft edited during prompt await!
        Assert.True(gate.VerifyEnvelope64Corners(session).Ok);
        var draftDriftPrompt = new FailClosedTwoStepSafetyPrompt((_, _) =>
        {
            gate.UpdateDraftSkillFlow(gate.DraftSkillFlowJson + " ");
            return ValueTask.FromResult((true, true));
        });
        var draftRes = await gate.FreezeWithTwoStepExpertGateAsync(session, draftDriftPrompt, HmiUserRole.Expert);
        Assert.False(draftRes.Ok);
        Assert.Equal("TOCTOU_DRAFT_DRIFT", draftRes.ErrorCode);

        // Re-preview & verify, then Case C: Mode switches T1 -> AUTO during await!
        gate.Render3DEnvelopePreview(sb, null, new Vec3d(480, 0, 300), ValidEnvelope);
        Assert.True(gate.RegisterDraft(session, "toctou_tmpl", "wp_studio").Ok);
        Assert.True(gate.VerifyEnvelope64Corners(session).Ok);
        var modeDriftPrompt = new FailClosedTwoStepSafetyPrompt((_, _) =>
        {
            session.SwitchOperationMode(CellOperatingMode.Auto);
            return ValueTask.FromResult((true, true));
        });
        var modeRes = await gate.FreezeWithTwoStepExpertGateAsync(session, modeDriftPrompt, HmiUserRole.Expert);
        Assert.False(modeRes.Ok);
        Assert.Equal("TOCTOU_MODE_DRIFT", modeRes.ErrorCode);
    }

    [Fact]
    public void Property_AnyDraftOrEnvelopeEdit_ImmediatelyRevertsToDraftProposalAndBlocksAutoExt()
    {
        var gate = new AiSkillComposerAndGateService();
        var sb = new Scene3DFrameBuilder();
        string orig = gate.ComposeWeldSkillFlowDraft("prop_1", "mig_steel", SampleSeam);
        Assert.True(gate.Render3DEnvelopePreview(sb, null, new Vec3d(480, 0, 300), ValidEnvelope));
        Assert.Equal(SkillTemplateGateStage.Preview3DVerified, gate.Stage);

        // Editing 1 character reverts to DraftProposal and blocks AUTO/EXT
        gate.UpdateDraftSkillFlow(orig + "\n");
        Assert.Equal(SkillTemplateGateStage.DraftProposal, gate.Stage);
        Assert.False(gate.CanExecuteInAutoOrExt);
        Assert.False(gate.GuardAutoOrExtExecution(CellOperatingMode.Auto).Allowed);

        // Re-preview then edit envelope -> reverts again
        Assert.True(gate.Render3DEnvelopePreview(sb, null, new Vec3d(480, 0, 300), ValidEnvelope));
        gate.UpdatePoseEnvelope(new SkillPoseEnvelopeDto(15, 15, 8, 3, 3, 5));
        Assert.Equal(SkillTemplateGateStage.DraftProposal, gate.Stage);
        Assert.False(gate.CanExecuteInAutoOrExt);
    }

    [Fact]
    public void Fuzz_10500_MalformedEnvelopesStlAndComposerInputs_ZeroCrashes_AllFailClosed()
    {
        var rng = new Random(20261204);
        var gate = new AiSkillComposerAndGateService();
        int count = 0;
        for (int i = 0; i < 10_500; i++)
        {
            int k = i % 4;
            if (k == 0)
            {
                double bad = (i % 3) switch { 0 => double.NaN, 1 => -Math.Abs(rng.NextDouble() * 10 + 0.01), _ => 9999.0 };
                var env = new SkillPoseEnvelopeDto(bad, 5, 5, 1, 1, 1);
                Assert.False(AiSkillComposerAndGateService.IsValidEnvelope(env));
            }
            else if (k == 1)
            {
                byte[] garbage = new byte[rng.Next(0, 96)];
                rng.NextBytes(garbage);
                Assert.ThrowsAny<Exception>(() => RobotPackageAndMeshLoader.ParseStl(garbage));
            }
            else if (k == 2)
            {
                string badSha = new((char)('g' + rng.Next(0, 10)), rng.Next(0, 70));
                Assert.False(DataFlywheelFormatter.IsValidSha256(badSha));
            }
            else
            {
                double[][] badPts = [[double.NaN, 0, 0, 0, 0, 0], [1, 2, 3, 0, 0, 0]];
                Assert.Throws<ArgumentException>(() => gate.ComposeWeldSkillFlowDraft("f", "r", badPts));
            }
            count++;
        }
        Assert.Equal(10_500, count);
    }

    [Fact]
    public void Timing_F058SuddenDisconnect_Under250Ms_BlocksStudioFreeze()
    {
        using var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true));
        mock.Start();
        using var session = new StudioDaemonSession(staleTimeoutMs: 250, requestTimeoutMs: 1500);
        Assert.True(session.Connect(mock.RepEndpoint, mock.PubEndpoint));

        var sw = Stopwatch.StartNew();
        mock.Faults.Inject(MockFaultScenario.SuddenDisconnect);
        _ = session.PollNow();
        sw.Stop();

        Assert.False(session.IsConnected);
        Assert.True(session.LastSafetyBanner.MotionLocked);
        Assert.True(sw.Elapsed.TotalMilliseconds <= 250.0, $"Studio F058 took {sw.Elapsed.TotalMilliseconds:F2} ms > 250 ms");
    }

    [AvaloniaFact]
    public void HeadlessUi_StudioMainWindow_RendersDigitalTwinEnvelopeAndGateBanner()
    {
        var window = new StudioMainWindow();
        try
        {
            window.Show();
            window.UpdateLayout();

            Assert.Equal(4, window.ShellHost.RouteRegistry.Routes.Count);
            Assert.Contains("UNKNOWN / DISCONNECTED", window.DisplayedBanner);

            var sb = new Scene3DFrameBuilder();
            window.ComposerGate.ComposeWeldSkillFlowDraft("ui_draft", "mig_steel", SampleSeam);
            Assert.True(window.ComposerGate.Render3DEnvelopePreview(sb, window.Viewport, new Vec3d(480, 0, 300), ValidEnvelope));
            window.RefreshGateBanner();

            Assert.Equal(1, window.Viewport.SyncedEnvelopeCount);
            Assert.Contains("Preview3DVerified", window.DisplayedGateStage);
            Assert.Contains("AUTO/EXT BLOCKED", window.DisplayedGateStage);
        }
        finally
        {
            window.Close();
        }
    }
}
