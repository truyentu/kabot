using System.Diagnostics;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using Avalonia.Headless.XUnit;
using Avalonia.Threading;
using RobotHmi.Abstractions;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using RobotHmi.Studio.Autonomy;
using RobotHmi.Studio.Bridge;
using RobotHmi.Studio.Flywheel;
using RobotHmi.Studio.Olp;
using RobotHmi.Studio.Replay;
using RobotHmi.Studio.Shell;
using RobotHmi.Scene3D.Avalonia;
using Xunit;

namespace RobotHmi.Studio.Tests;

/// <summary>
/// Adversarial regression tests targeting real safety, TOCTOU, F058, fail-open, and replay bugs
/// discovered during independent review of Batch B25 repo-hmi-studio.
/// </summary>
public sealed class StudioAdversarialReviewRegressionTests
{
    private static readonly double[][] SampleSeam = [[450, 0, 300, 0, 0, 0], [510, 0, 300, 0, 0, 0]];

    [Fact]
    public void StudioDaemonSession_TypedRpcs_FailClosedOnSocketDrop_AndNeverFailOpenOnWave7Error()
    {
        using var transport = new FaultingStudioTransport();
        using var session = new StudioDaemonSession(transport, staleTimeoutMs: 250);
        Assert.True(session.Connect("mock://rep", "mock://pub"));

        // 1) Long Wave8 logbook (>240 chars) + Wave7 INTERNAL_ERROR MUST fail-closed (NOT drop Wave7 safety checks!)
        transport.LongWave8Logbook = true;
        transport.FailWave7InternalError = true;
        var staleSnap = session.PollNow();
        Assert.NotEqual(ConnectionFreshnessState.ConnectedFresh, staleSnap.Freshness);
        Assert.True(session.LastSafetyBanner.MotionLocked);

        // Recover Wave7 -> now long Wave8 logbook recovers safely WITH Wave7 intact
        transport.FailWave7InternalError = false;
        var okSnap = session.PollNow();
        Assert.Equal(ConnectionFreshnessState.ConnectedFresh, okSnap.Freshness);
        Assert.NotNull(okSnap.Wave7);
        Assert.NotNull(okSnap.Wave8);

        // 2) Socket drop during typed RPC (GetModelRegistry / FreezeSkillTemplate / etc.) MUST NOT throw unhandled IOException
        // and MUST lock SafetyBannerGuard to UnknownDisconnected!
        transport.ThrowOnNextTypedRpc = true;
        var reg = session.GetModelRegistry();
        Assert.Null(reg);
        Assert.False(session.IsConnected);
        Assert.Equal(SafetyBannerState.UnknownDisconnected, session.LastSafetyBanner.State);
        Assert.True(session.LastSafetyBanner.MotionLocked);
    }

    [Fact]
    public async Task AiComposerGate_BlocksVerifyWhenPreviewedEnvelopeDiffersFromRegistered_AndRequiresNonNullContextPin()
    {
        using var transport = new StudioAutonomyMockTransport(new MockServerOptions(StartHomed: true));
        using var session = new StudioDaemonSession(transport, staleTimeoutMs: 250);
        Assert.True(session.Connect("mock://rep", "mock://pub"));

        var gate = new AiSkillComposerAndGateService();
        var sb = new Scene3DFrameBuilder();
        var smallEnv = new SkillPoseEnvelopeDto(2, 2, 2, 1, 1, 1);
        var hugeEnv = new SkillPoseEnvelopeDto(80, 80, 40, 15, 15, 20);

        gate.ComposeWeldSkillFlowDraft("reg_mismatch_1", "mig_steel", SampleSeam);
        gate.UpdatePoseEnvelope(smallEnv);
        Assert.True(gate.RegisterDraft(session, "tmpl_mismatch", "wp_studio").Ok);

        // Operator previews a DIFFERENT huge envelope without re-registering it on the daemon!
        Assert.True(gate.Render3DEnvelopePreview(sb, null, new Vec3d(480, 0, 300), hugeEnv));

        // VerifyEnvelope64Corners MUST REJECT because the daemon only has smallEnv registered, NOT hugeEnv!
        var ver = gate.VerifyEnvelope64Corners(session);
        Assert.False(ver.Ok, "FAIL-OPEN BUG: VerifyEnvelope64Corners verified stale daemon smallEnv while client held hugeEnv!");

        // Also test composer rejects bad programId / excessive travel speed (> 1e6)
        Assert.Throws<ArgumentException>(() => gate.ComposeWeldSkillFlowDraft("../escape", "mig_steel", SampleSeam));
        Assert.Throws<ArgumentException>(() => gate.ComposeWeldSkillFlowDraft("ok_id", "mig_steel", SampleSeam, travelSpeedMmS: 2_000_000.0));

        // Also test concurrent draft modification in-flight during FreezeSkillTemplate RPC does NOT mark modified draft frozen
        gate.ComposeWeldSkillFlowDraft("inflight_1", "mig_steel", SampleSeam);
        Assert.True(gate.Render3DEnvelopePreview(sb, null, new Vec3d(480, 0, 300), smallEnv));
        Assert.True(gate.RegisterDraft(session, "tmpl_inflight", "wp_studio").Ok);
        Assert.True(gate.VerifyEnvelope64Corners(session).Ok);

        using var racingTransport = new RacingFreezeTransport(gate);
        using var racingSession = new StudioDaemonSession(racingTransport, staleTimeoutMs: 250);
        Assert.True(racingSession.Connect("mock://rep", "mock://pub"));
        Assert.True(gate.RegisterDraft(racingSession, "tmpl_inflight", "wp_studio").Ok);
        Assert.True(gate.VerifyEnvelope64Corners(racingSession).Ok);

        var approve = new FailClosedTwoStepSafetyPrompt((_, _) => ValueTask.FromResult((true, true)));
        var res = await gate.FreezeWithTwoStepExpertGateAsync(racingSession, approve, HmiUserRole.Expert);
        Assert.False(res.Ok, "FAIL-OPEN BUG: In-flight draft modification during FREEZE RPC was still marked ApprovedFrozen!");
        Assert.False(gate.CanExecuteInAutoOrExt);
    }

    [Fact]
    public async Task FlywheelCanaryController_PostAwaitPollsLiveDaemon_BlocksPromoteWhenDaemonLeftT1()
    {
        using var transport = new StudioAutonomyMockTransport(new MockServerOptions(StartHomed: true));
        using var session = new StudioDaemonSession(transport, staleTimeoutMs: 250);
        Assert.True(session.Connect("mock://rep", "mock://pub"));
        _ = session.PollNow();

        var ctrl = new FlywheelCanaryController();
        string manSha = Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes("m2"))).ToLowerInvariant();
        string valSha = Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes("v2"))).ToLowerInvariant();
        Assert.True(ctrl.RegisterCanaryWithDefaultShadow(session, CellOperatingMode.ManualT1, HmiUserRole.Expert, true,
            "ransac_fillet_v1", "0.2.0", manSha, valSha, true, 0.12, 0.02).Ok);

        // During step-2 await, daemon switches from T1 to AUTO while caller's liveModeProvider is stale ManualT1!
        var prom = await ctrl.PromoteCanaryWithTwoStepGateAsync(
            session, CellOperatingMode.ManualT1, () => CellOperatingMode.ManualT1, () => HmiUserRole.Expert,
            () =>
            {
                session.SwitchOperationMode(CellOperatingMode.Auto);
                return Task.FromResult(true);
            });
        Assert.False(prom.Ok, "TOCTOU BUG: Promote succeeded even though real daemon switched to AUTO during dialog await!");
    }

    [Fact]
    public void SessionReplayEngine_RejectsCorruptD1Fields_HandlesDuplicateTimestamps_AndChecksMaxSkew()
    {
        string root = Path.Combine(Path.GetTempPath(), $"studio_replay_adv_{Guid.NewGuid():N}");
        Directory.CreateDirectory(root);
        try
        {
            const ulong t0 = 10_000_000_000UL;
            // 1) Duplicate timestamps on D7: SeekToTimestampNs(t0) MUST return the LAST event at t0 (not the first!)
            string dupDir = Path.Combine(root, "dup");
            Directory.CreateDirectory(dupDir);
            File.WriteAllLines(Path.Combine(dupDir, "joint_states.jsonl"),
            [
                MakeD1Line(t0, 1, 6, 0, 0),
                MakeD1Line(t0 + 10_000_000UL, 2, 6, 0, 0) // 10 ms gap!
            ], Encoding.UTF8);
            File.WriteAllLines(Path.Combine(dupDir, "weld_process.jsonl"),
            [
                new JsonObject { ["ts_ns"] = t0 + 5_000_000UL, ["state"] = "WELDING", ["fault_code"] = "NONE", ["arc_on"] = true, ["gas_valve_on"] = true, ["weave_active"] = false, ["dry_run"] = false }.ToJsonString()
            ], Encoding.UTF8);
            File.WriteAllLines(Path.Combine(dupDir, "operator_events.jsonl"),
            [
                new JsonObject { ["ts_ns"] = t0, ["event"] = "first_at_t0" }.ToJsonString(),
                new JsonObject { ["ts_ns"] = t0, ["event"] = "second_at_t0" }.ToJsonString()
            ], Encoding.UTF8);

            var engine = new SessionReplayEngine();
            Assert.True(engine.LoadSession(dupDir, null, root).Ok);
            var fr = engine.SeekToTimestampNs(t0);
            Assert.NotNull(fr);
            Assert.Equal("second_at_t0", fr!.D7?.Event);
            // D3 is 5 ms away from nearest D1 sample -> MaxEventSkewNs = 5_000_000 ns -> Within1MsSync MUST be false!
            Assert.False(fr.Within1MsSync, $"Expected Within1MsSync=false when MaxEventSkewNs={fr.MaxEventSkewNs} ns >= 1 ms");

            // 2) Corrupt D1 safety_verdict=99 or active_joints=-1 MUST fail closed (NOT silently default to 0/6!)
            string badVerdictDir = Path.Combine(root, "bad_verdict");
            Directory.CreateDirectory(badVerdictDir);
            File.WriteAllLines(Path.Combine(badVerdictDir, "joint_states.jsonl"), [MakeD1Line(t0, 1, 6, 0, 99)], Encoding.UTF8);
            Assert.False(engine.LoadSession(badVerdictDir, null, root).Ok);

            string badDofDir = Path.Combine(root, "bad_dof");
            Directory.CreateDirectory(badDofDir);
            File.WriteAllLines(Path.Combine(badDofDir, "joint_states.jsonl"), [MakeD1Line(t0, 1, -1, 0, 0)], Encoding.UTF8);
            Assert.False(engine.LoadSession(badDofDir, null, root).Ok);
        }
        finally { try { Directory.Delete(root, recursive: true); } catch { } }
    }

    [Fact]
    public void CadToSeamOlpWorkflow_HandlesMalformedSeamPayloadWithoutThrowing_AndOlpRpcsRejectNaN()
    {
        using var transport = new MalformedCadTransport();
        using var session = new StudioDaemonSession(transport, staleTimeoutMs: 250);
        Assert.True(session.Connect("mock://rep", "mock://pub"));

        var olp = new CadToSeamOlpWorkflow();
        var res = olp.ExtractAndDisplaySeams(session, "wp_cad");
        Assert.False(res.Ok);

        // NaN parameters must return fail-closed StudioCommandResult instead of throwing ArgumentException
        Assert.False(session.ExtractCadWeldSeams("wp_cad", cadScale: double.NaN).Ok);
        Assert.False(session.PlanMultiSeamWeldJob("job_1", travelSpeedMmS: double.NaN).Ok);
        Assert.False(session.OptimizeRtcpWeldJob("job_1", [[0, 0, 0], [10, 0, 0]], [0, 0, 1], travelSpeedMmS: double.NaN).Ok);
    }

    [Fact]
    public async Task StudioDaemonSession_Autonomous25HzPump_StaysFreshOver400ms_LocksF058Under250ms_AndHandlesMalformedExceptionsAndReconnect()
    {
        // 1) Autonomous 25 Hz background pump (NO manual PollNow!) stays ConnectedFresh > 400 ms and locks F058 <= 250 ms
        using (var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true, EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30)))
        {
            mock.Start();
            using var session = new StudioDaemonSession(staleTimeoutMs: 250, requestTimeoutMs: 1500);
            int telemetryEvents = 0;
            session.TelemetryUpdated += (_, _) => Interlocked.Increment(ref telemetryEvents);
            Assert.True(session.Connect(mock.RepEndpoint, mock.PubEndpoint));

            await Task.Delay(420);
            Assert.True(session.IsConnected, $"Studio autonomous pump false-stale! Banner={session.LastSafetyBanner}");
            Assert.Equal(SafetyBannerState.SafeReady, session.LastSafetyBanner.State);
            Assert.True(Volatile.Read(ref telemetryEvents) >= 1);

            var sw = Stopwatch.StartNew();
            mock.Faults.Inject(MockFaultScenario.SuddenDisconnect);
            while (sw.ElapsedMilliseconds < 400 && session.LastSafetyBanner.State != SafetyBannerState.UnknownDisconnected)
                await Task.Delay(10);
            sw.Stop();
            Assert.Equal(SafetyBannerState.UnknownDisconnected, session.LastSafetyBanner.State);
            Assert.True(session.LastSafetyBanner.MotionLocked);
            Assert.True(sw.Elapsed.TotalMilliseconds <= 250.0, $"Studio autonomous F058 took {sw.Elapsed.TotalMilliseconds:F2} ms > 250 ms");
        }

        // 2) Stale pump reconnect race: rapid Disconnect -> Connect cycles never tear down new session
        using (var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true, EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 25)))
        {
            mock.Start();
            using var session = new StudioDaemonSession(staleTimeoutMs: 250, requestTimeoutMs: 1500);
            for (int i = 0; i < 6; i++)
            {
                Assert.True(session.Connect(mock.RepEndpoint, mock.PubEndpoint));
                await Task.Delay(45);
                session.Disconnect();
                Assert.True(session.Connect(mock.RepEndpoint, mock.PubEndpoint));
                await Task.Delay(110);
                Assert.True(session.IsConnected, $"Studio reconnect cycle {i} torn down by stale pump!");
            }
        }

        // 3) InvalidDataException & JsonException in SendCommand and ExecuteTypedIoSafe fail-closed without escaping
        foreach (var exFactory in new Func<Exception>[]
        {
            () => new InvalidDataException("corrupt_wire_frame"),
            () => new JsonException("corrupt_json_payload")
        })
        {
            using (var tr = new WireExceptionTransport { RawException = exFactory })
            using (var sess = new StudioDaemonSession(tr, staleTimeoutMs: 250))
            {
                Assert.True(sess.Connect("mock://rep", "mock://pub"));
                var r = sess.SendCommand("GET_DATAPLANE_STATE");
                Assert.False(r.Ok);
                Assert.Equal("DISCONNECTED", r.ErrorCode);
                Assert.Equal(SafetyBannerState.UnknownDisconnected, sess.LastSafetyBanner.State);
            }
            using (var tr = new WireExceptionTransport { TypedException = exFactory })
            using (var sess = new StudioDaemonSession(tr, staleTimeoutMs: 250))
            {
                Assert.True(sess.Connect("mock://rep", "mock://pub"));
                Assert.Null(sess.GetModelRegistry());
                Assert.False(sess.IsConnected);
                Assert.Equal(SafetyBannerState.UnknownDisconnected, sess.LastSafetyBanner.State);
            }
        }
    }

    [Fact]
    public async Task AiComposerGate_ReRegisterDemotesAndClearsFrozen_AndBlocksDaemonTemplateDriftPreAndPostFreeze()
    {
        using var transport = new MutatingTemplateTransport();
        using var session = new StudioDaemonSession(transport, staleTimeoutMs: 250);
        Assert.True(session.Connect("mock://rep", "mock://pub"));

        var gate = new AiSkillComposerAndGateService();
        var sb = new Scene3DFrameBuilder();
        var env = new SkillPoseEnvelopeDto(8, 8, 4, 2, 2, 3);
        var approve = new FailClosedTwoStepSafetyPrompt((_, _) => ValueTask.FromResult((true, true)));

        // Full valid flow -> ApprovedFrozen
        gate.ComposeWeldSkillFlowDraft("gate_r2_1", "mig_steel", SampleSeam);
        Assert.True(gate.Render3DEnvelopePreview(sb, null, new Vec3d(480, 0, 300), env));
        Assert.True(gate.RegisterDraft(session, "tmpl_a", "wp_studio").Ok);
        Assert.True(gate.VerifyEnvelope64Corners(session).Ok);
        var frz1 = await gate.FreezeWithTwoStepExpertGateAsync(session, approve, HmiUserRole.Expert);
        Assert.True(frz1.Ok, $"{frz1.ErrorCode}:{frz1.Detail}");
        Assert.True(gate.CanExecuteInAutoOrExt);

        // 1) Re-registering same draft under a NEW templateId on same frame MUST clear FrozenTemplateSha256 and demote to Preview3DVerified!
        Assert.True(gate.RegisterDraft(session, "tmpl_b", "wp_studio").Ok);
        Assert.Equal("", gate.FrozenTemplateSha256);
        Assert.False(gate.CanExecuteInAutoOrExt);
        Assert.Equal(SkillTemplateGateStage.Preview3DVerified, gate.Stage);

        // 2) Re-registering under a DIFFERENT workpieceFrameId MUST demote all the way to DraftProposal!
        Assert.True(gate.RegisterDraft(session, "tmpl_c", "wp_other").Ok);
        Assert.Equal("", gate.FrozenTemplateSha256);
        Assert.Equal(SkillTemplateGateStage.DraftProposal, gate.Stage);
        Assert.False(gate.VerifyEnvelope64Corners(session).Ok);

        // 3) Pre-freeze TOCTOU: daemon template record mutates (e.g. canonical SHA / saved_revision changes) while step-2 prompt awaits -> TOCTOU_TEMPLATE_DRIFT!
        Assert.True(gate.Render3DEnvelopePreview(sb, null, new Vec3d(480, 0, 300), env));
        Assert.True(gate.RegisterDraft(session, "tmpl_drift", "wp_other").Ok);
        Assert.True(gate.VerifyEnvelope64Corners(session).Ok);
        var mutatePrompt = new FailClosedTwoStepSafetyPrompt((_, _) =>
        {
            transport.MutateTemplateOnDaemon("tmpl_drift");
            return ValueTask.FromResult((true, true));
        });
        var driftRes = await gate.FreezeWithTwoStepExpertGateAsync(session, mutatePrompt, HmiUserRole.Expert);
        Assert.False(driftRes.Ok);
        Assert.Equal("TOCTOU_TEMPLATE_DRIFT", driftRes.ErrorCode);
        Assert.False(gate.CanExecuteInAutoOrExt);

        // 4) Post-freeze integrity check: daemon returns frozen record with wrong canonical SHA / revision -> FREEZE_SKILL_TEMPLATE_REJECTED!
        Assert.True(gate.RegisterDraft(session, "tmpl_badfrz", "wp_other").Ok);
        Assert.True(gate.VerifyEnvelope64Corners(session).Ok);
        transport.TamperFrozenResponse = true;
        var badFrz = await gate.FreezeWithTwoStepExpertGateAsync(session, approve, HmiUserRole.Expert);
        Assert.False(badFrz.Ok);
        Assert.Equal("FREEZE_SKILL_TEMPLATE_REJECTED", badFrz.ErrorCode);
        Assert.False(gate.CanExecuteInAutoOrExt);
    }

    [Fact]
    public void SessionReplayEngine_HardenedTryArr11_OptFin_NoFutureArc_AllStreamSkews_AndJunctionPathCheck()
    {
        string root = Path.Combine(Path.GetTempPath(), $"studio_replay_r2_{Guid.NewGuid():N}");
        Directory.CreateDirectory(root);
        string? junctionPath = null;
        try
        {
            const ulong t0 = 20_000_000_000UL;
            var engine = new SessionReplayEngine();

            // 1) Corrupt "q11": "bad" MUST fail closed (no silent fallback to "q"!)
            string dCorruptQ11 = Path.Combine(root, "corrupt_q11"); Directory.CreateDirectory(dCorruptQ11);
            var badQ11Obj = JsonNode.Parse(MakeD1Line(t0, 1, 6, 0, 0))!.AsObject();
            badQ11Obj["q11"] = "corrupt_string";
            File.WriteAllLines(Path.Combine(dCorruptQ11, "joint_states.jsonl"), [badQ11Obj.ToJsonString()], Encoding.UTF8);
            Assert.False(engine.LoadSession(dCorruptQ11, null, root).Ok);

            // 2) active_joints=9 with only 6-elem "q" (no "q11") MUST fail closed (never fabricate 0.0!)
            string dShortQ = Path.Combine(root, "short_q"); Directory.CreateDirectory(dShortQ);
            var shortObj = JsonNode.Parse(MakeD1Line(t0, 1, 9, 0, 0))!.AsObject();
            shortObj.Remove("q11"); shortObj.Remove("qd11"); shortObj.Remove("cmd_q11");
            File.WriteAllLines(Path.Combine(dShortQ, "joint_states.jsonl"), [shortObj.ToJsonString()], Encoding.UTF8);
            Assert.False(engine.LoadSession(dShortQ, null, root).Ok);

            // 3) active_joints=4 with 6-elem "q" having non-zero slot 4 MUST fail closed (zero-tail enforced for 6-elem too!)
            string dTail6 = Path.Combine(root, "tail_6"); Directory.CreateDirectory(dTail6);
            var tailObj = new JsonObject
            {
                ["ts_ns"] = t0, ["seq"] = 1UL, ["active_joints"] = 4, ["joint_kind_mask11"] = 0,
                ["q"] = new JsonArray(0.1, 0.2, 0.3, 0.4, 0.5, 0.0),
                ["qd"] = new JsonArray(0, 0, 0, 0, 0, 0),
                ["cmd_q"] = new JsonArray(0.1, 0.2, 0.3, 0.4, 0.0, 0.0)
            };
            File.WriteAllLines(Path.Combine(dTail6, "joint_states.jsonl"), [tailObj.ToJsonString()], Encoding.UTF8);
            Assert.False(engine.LoadSession(dTail6, null, root).Ok);

            // 4) OptFin rejects object/array in D9 numeric field (does NOT silently become 0.0!)
            string dBadOptFin = Path.Combine(root, "bad_optfin"); Directory.CreateDirectory(dBadOptFin);
            File.WriteAllLines(Path.Combine(dBadOptFin, "joint_states.jsonl"), [MakeD1Line(t0, 1, 6, 0, 0)], Encoding.UTF8);
            File.WriteAllLines(Path.Combine(dBadOptFin, "ai_predictions.jsonl"),
                [new JsonObject { ["ts_ns"] = t0, ["delta_mm"] = new JsonObject { ["nested"] = 1 } }.ToJsonString()], Encoding.UTF8);
            Assert.False(engine.LoadSession(dBadOptFin, null, root).Ok);

            // 5) Future-arc D3 is NOT leaked when seeking before first D3; D9 skew >= 1 ms sets Within1MsSync=false!
            string dStreams = Path.Combine(root, "streams"); Directory.CreateDirectory(dStreams);
            var d1Rows = new List<string>();
            for (int i = 0; i < 20; i++) d1Rows.Add(MakeD1Line(t0 + (ulong)i * 500_000UL, (ulong)(i + 1), 6, 0, 0));
            d1Rows.Add(MakeD1Line(t0 + 20_000_000UL, 21, 6, 0, 0)); // 10.5 ms gap after sample 19
            File.WriteAllLines(Path.Combine(dStreams, "joint_states.jsonl"), d1Rows, Encoding.UTF8);
            File.WriteAllLines(Path.Combine(dStreams, "weld_process.jsonl"),
                [new JsonObject { ["ts_ns"] = t0 + 5_000_000UL, ["state"] = "WELDING", ["fault_code"] = "NONE", ["arc_on"] = true, ["gas_valve_on"] = true, ["weave_active"] = false, ["dry_run"] = false }.ToJsonString()], Encoding.UTF8);
            File.WriteAllLines(Path.Combine(dStreams, "ai_predictions.jsonl"),
                [new JsonObject { ["ts_ns"] = t0 + 14_000_000UL, ["role"] = "shadow_canary", ["delta_mm"] = 0.1, ["delta_deg"] = 0.1, ["canary_latency_ms"] = 5.0 }.ToJsonString()], Encoding.UTF8);
            Assert.True(engine.LoadSession(dStreams, null, root).Ok);
            var beforeWeld = engine.SeekToTimestampNs(t0);
            Assert.NotNull(beforeWeld);
            Assert.Null(beforeWeld!.D3); // Must NOT leak future ArcOn=true!
            Assert.True(beforeWeld.Within1MsSync);
            var duringWeld = engine.SeekToTimestampNs(t0 + 5_000_000UL);
            Assert.True(duringWeld!.D3?.ArcOn ?? false);
            var afterSkewedD9 = engine.SeekToTimestampNs(t0 + 20_000_000UL);
            Assert.NotNull(afterSkewedD9!.D9);
            Assert.True(afterSkewedD9.MaxEventSkewNs >= SessionReplayEngine.MaxSyncSkewNs);
            Assert.False(afterSkewedD9.Within1MsSync);

            // 6) Intermediate Windows directory junction inside allowedRoot escaping outside MUST be rejected (PATH_DENIED)!
            if (OperatingSystem.IsWindows())
            {
                string outsideDir = Path.Combine(Path.GetTempPath(), $"studio_replay_outside_{Guid.NewGuid():N}");
                string outsideSub = Path.Combine(outsideDir, "inner");
                Directory.CreateDirectory(outsideSub);
                File.WriteAllLines(Path.Combine(outsideSub, "joint_states.jsonl"), [MakeD1Line(t0, 1, 6, 0, 0)], Encoding.UTF8);
                junctionPath = Path.Combine(root, "junc_escape");
                try
                {
                    using var p = Process.Start(new ProcessStartInfo("cmd.exe", $"/c mklink /J \"{junctionPath}\" \"{outsideDir}\"")
                    { UseShellExecute = false, CreateNoWindow = true });
                    p?.WaitForExit(3000);
                    if (Directory.Exists(junctionPath))
                    {
                        var esc = engine.LoadSession(Path.Combine(junctionPath, "inner"), null, root);
                        Assert.False(esc.Ok, "Intermediate junction escape was NOT rejected!");
                        Assert.Equal("PATH_DENIED", esc.ErrorCode);
                    }
                }
                finally
                {
                    if (junctionPath is not null && Directory.Exists(junctionPath)) { try { Directory.Delete(junctionPath, false); } catch { } }
                    try { Directory.Delete(outsideDir, true); } catch { }
                }
            }
        }
        finally { try { Directory.Delete(root, recursive: true); } catch { } }
    }

    [AvaloniaFact]
    public async Task StudioMinorFixes_FailClosedRole_NoStlDoubleTranslation_ClearSeams_AndPanelMarshaling()
    {
        // 1) StudioShellHost defaults fail-closed to Operator and blocks Expert routes until elevated
        var host = new StudioShellHost();
        Assert.Equal(HmiUserRole.Operator, host.CurrentRole);
        Assert.False(host.NavigateTo("studio/ai-composer"));
        Assert.False(host.NavigateTo("studio/flywheel-canary"));
        Assert.True(host.NavigateTo("studio/replay-d1-d10"));
        host.SetRole(HmiUserRole.Expert);
        Assert.True(host.NavigateTo("studio/ai-composer"));

        // 2) CadToSeamOlpWorkflow: .stl uses Identity WorldTransform (no double translation) & re-extract clears old seams!
        string dir = Path.Combine(Path.GetTempPath(), $"studio_stl_r2_{Guid.NewGuid():N}");
        Directory.CreateDirectory(dir);
        try
        {
            File.WriteAllText(Path.Combine(dir, "part.stl"),
                "solid p\nfacet normal 0 0 1\nouter loop\nvertex 100 50 10\nvertex 200 50 10\nvertex 100 150 10\nendloop\nendfacet\nendsolid p\n",
                Encoding.ASCII);
            var sb = new Scene3DFrameBuilder();
            using var vp = new AvaloniaScene3DViewportControl();
            var olp = new CadToSeamOlpWorkflow(sb, vp);
            olp.LoadWorkpieceStl(dir, "part.stl", "part_mesh");
            var snap = sb.BuildDiffSnapshot(99, 1000);
            var cadNode = Assert.Single(snap.Nodes, n => n.NodeId == "cad:workpiece");
            Assert.True(cadNode.WorldTransform.P.ApproxEquals(Vec3d.Zero, 1e-6), $"Expected Identity WorldTransform (no double-translation), got {cadNode.WorldTransform.P}");

            using var seamTr = new TwoPassCadSeamTransport();
            using var sess = new StudioDaemonSession(seamTr, staleTimeoutMs: 250);
            Assert.True(sess.Connect("mock://rep", "mock://pub"));
            Assert.True(olp.ExtractAndDisplaySeams(sess, "wp_1").Ok);
            Assert.Equal(2, vp.SyncedSeamCount);
            seamTr.SecondPass = true;
            Assert.True(olp.ExtractAndDisplaySeams(sess, "wp_1").Ok);
            Assert.Equal(1, vp.SyncedSeamCount); // Old 2 seams cleared cleanly!
        }
        finally { try { Directory.Delete(dir, true); } catch { } }

        // 3) SessionReplayPanel clears stale text on failed LoadSession & marshals off-UI-thread calls safely
        var replayPanel = new SessionReplayPanel();
        var flyPanel = new FlywheelCanaryPanel();
        string tmpDir = Path.Combine(Path.GetTempPath(), $"studio_panel_r2_{Guid.NewGuid():N}");
        Directory.CreateDirectory(tmpDir);
        try
        {
            File.WriteAllLines(Path.Combine(tmpDir, "joint_states.jsonl"), [MakeD1Line(1_000_000_000UL, 1, 6, 0, 0)], Encoding.UTF8);
            Assert.True(replayPanel.LoadSession(tmpDir, null, tmpDir).Ok);
            Assert.Contains("Q11:", replayPanel.DisplayedJointReadout);
            Assert.False(replayPanel.LoadSession(Path.Combine(tmpDir, "missing"), null, tmpDir).Ok);
            Assert.Equal("11-Axis Q: —", replayPanel.DisplayedJointReadout);
            Assert.Equal("D3/D7/D8/D9/D10: —", replayPanel.DisplayedStreamSummary);

            await Task.Run(() => flyPanel.RefreshView(isConnected: false));
            Dispatcher.UIThread.RunJobs();
            Assert.Contains("UNKNOWN", flyPanel.DisplayedDataPlaneBadge);
        }
        finally { try { Directory.Delete(tmpDir, true); } catch { } }
    }

    [Fact]
    public void StudioHardening_VerifyChecksPayloadPinAndRecordStatus_ReplayRejectsCorruptD3D9AndAds_DisposeSafe()
    {
        // 1) VerifyEnvelope64Corners MUST reject when daemon ContextPin reports PayloadVerified == false or status == INVALIDATED_DRIFT
        using (var tr = new PinStatusTamperTransport { ForcePayloadUnverified = true })
        using (var sess = new StudioDaemonSession(tr, staleTimeoutMs: 250))
        {
            Assert.True(sess.Connect("mock://rep", "mock://pub"));
            var gate = new AiSkillComposerAndGateService();
            var sb = new Scene3DFrameBuilder();
            var env = new SkillPoseEnvelopeDto(8, 8, 4, 2, 2, 3);
            gate.ComposeWeldSkillFlowDraft("pin_check_1", "mig_steel", SampleSeam);
            Assert.True(gate.Render3DEnvelopePreview(sb, null, new Vec3d(480, 0, 300), env));
            Assert.True(gate.RegisterDraft(sess, "tmpl_pin_1", "wp_studio").Ok);
            var ver = gate.VerifyEnvelope64Corners(sess);
            Assert.False(ver.Ok);
            Assert.Equal("CONTEXT_PIN_OR_TEMPLATE_MISMATCH", ver.Error);
        }

        // 2) Replay rejects corrupt D3 non-object "requested", corrupt D9 non-bool "budget_exceeded", and resolves relative path under allowedRoot
        string root = Path.Combine(Path.GetTempPath(), $"studio_replay_r3_{Guid.NewGuid():N}");
        string relSub = Path.Combine(root, "rel_sess");
        Directory.CreateDirectory(relSub);
        try
        {
            const ulong t0 = 30_000_000_000UL;
            var engine = new SessionReplayEngine();
            File.WriteAllLines(Path.Combine(relSub, "joint_states.jsonl"), [MakeD1Line(t0, 1, 6, 0, 0)], Encoding.UTF8);
            Assert.True(engine.LoadSession("rel_sess", null, root).Ok);

            // Corrupt D3 requested
            string dBadD3 = Path.Combine(root, "bad_d3"); Directory.CreateDirectory(dBadD3);
            File.WriteAllLines(Path.Combine(dBadD3, "joint_states.jsonl"), [MakeD1Line(t0, 1, 6, 0, 0)], Encoding.UTF8);
            File.WriteAllLines(Path.Combine(dBadD3, "weld_process.jsonl"),
                [new JsonObject { ["ts_ns"] = t0, ["state"] = "IDLE", ["fault_code"] = "NONE", ["arc_on"] = false, ["gas_valve_on"] = false, ["weave_active"] = false, ["dry_run"] = false, ["requested"] = "corrupt" }.ToJsonString()], Encoding.UTF8);
            Assert.False(engine.LoadSession(dBadD3, null, root).Ok);

            // Corrupt D9 budget_exceeded
            string dBadD9 = Path.Combine(root, "bad_d9"); Directory.CreateDirectory(dBadD9);
            File.WriteAllLines(Path.Combine(dBadD9, "joint_states.jsonl"), [MakeD1Line(t0, 1, 6, 0, 0)], Encoding.UTF8);
            File.WriteAllLines(Path.Combine(dBadD9, "ai_predictions.jsonl"),
                [new JsonObject { ["ts_ns"] = t0, ["budget_exceeded"] = "yes" }.ToJsonString()], Encoding.UTF8);
            Assert.False(engine.LoadSession(dBadD9, null, root).Ok);

            // NTFS ADS colon rejected even when allowedRoot == null
            Assert.False(engine.LoadSession(relSub + ":ads", null, null).Ok);

            // External perception-process D9_perc shadow canary row (async worker outside controller RT loop)
            // loads & aggregates cleanly without falsely poisoning controller D1..D10 < 1ms sync (matches dataset_builder.py)
            string dSessExt = Path.Combine(root, "sess_ext"); Directory.CreateDirectory(dSessExt);
            string dPercExt = Path.Combine(root, "perc_ext"); Directory.CreateDirectory(dPercExt);
            File.WriteAllLines(Path.Combine(dSessExt, "joint_states.jsonl"),
                [MakeD1Line(t0, 1, 6, 0, 0), MakeD1Line(t0 + 10_000_000UL, 2, 6, 0, 0)], Encoding.UTF8);
            File.WriteAllLines(Path.Combine(dPercExt, "ai_predictions.jsonl"),
                [new JsonObject { ["ts_ns"] = t0 + 3_000_000UL, ["role"] = "shadow_canary", ["delta_mm"] = 0.15, ["delta_deg"] = 0.08, ["canary_latency_ms"] = 12.0, ["canary_status"] = "OK" }.ToJsonString()], Encoding.UTF8);
            var extLoad = engine.LoadSession(dSessExt, dPercExt, root);
            Assert.True(extLoad.Ok);
            Assert.Equal(1, engine.ComputeShadowCanaryDivergence().ShadowCanaryCount);
            var extFrame = engine.SeekToTimestampNs(t0 + 10_000_000UL);
            Assert.NotNull(extFrame?.D9);
            Assert.True(extFrame!.Within1MsSync);
        }
        finally { try { Directory.Delete(root, true); } catch { } }

        // 3) Dispose() followed by Disconnect() suppresses events cleanly without throwing
        using (var tr = new StudioAutonomyMockTransport(new MockServerOptions(StartHomed: true)))
        {
            var sess = new StudioDaemonSession(tr, staleTimeoutMs: 250);
            Assert.True(sess.Connect("mock://rep", "mock://pub"));
            int evCount = 0;
            sess.Dispose();
            sess.SafetyBannerChanged += (_, _) => Interlocked.Increment(ref evCount);
            sess.Disconnect();
            Assert.Equal(0, evCount);
        }
    }

    [Fact]
    public async Task StudioRound2Hardening_DelayedPollNowNeverResurrectsSafeReady_VerifyMismatchClearsState_AndEnvelopeBoundsMatchCpp()
    {
        // 1) R2-MAJOR-3 + R2-MINOR-2: Deterministic disconnect during PollNow suppresses stale TelemetryUpdated & SafeReady resurrection
        using (var tr = new StudioAutonomyMockTransport(new MockServerOptions(StartHomed: true)))
        using (var sess = new StudioDaemonSession(tr, staleTimeoutMs: 250))
        {
            Assert.True(sess.Connect("mock://rep", "mock://pub"));
            bool disconnected = false;
            int staleTelemetry = 0;
            sess.SafetyBannerChanged += (_, ev) =>
            {
                if (!disconnected && ev.State == SafetyBannerState.SafeReady)
                {
                    disconnected = true;
                    sess.Disconnect();
                }
            };
            sess.TelemetryUpdated += (_, snap) =>
            {
                if (disconnected && snap.Freshness == ConnectionFreshnessState.ConnectedFresh)
                    Interlocked.Increment(ref staleTelemetry);
            };
            _ = sess.PollNow();
            Assert.True(disconnected);
            Assert.Equal(0, Volatile.Read(ref staleTelemetry));
            Assert.Equal(SafetyBannerState.UnknownDisconnected, sess.LastSafetyBanner.State);
        }

        // Concurrent PollNow() + SetWindowFocus() vs Disconnect() (25 iterations) -> final state & last banner MUST be UnknownDisconnected
        for (int iter = 0; iter < 25; iter++)
        {
            using var tr = new StudioAutonomyMockTransport(new MockServerOptions(StartHomed: true));
            using var sess = new StudioDaemonSession(tr, staleTimeoutMs: 250);
            Assert.True(sess.Connect("mock://rep", "mock://pub"));
            SafetyBannerState lastState = SafetyBannerState.SafeReady;
            int freshAfterDisconnectDone = 0;
            int discDone = 0;
            sess.SafetyBannerChanged += (_, ev) => lastState = ev.State;
            sess.TelemetryUpdated += (_, snap) =>
            {
                if (Volatile.Read(ref discDone) != 0 && snap.Freshness == ConnectionFreshnessState.ConnectedFresh)
                    Interlocked.Increment(ref freshAfterDisconnectDone);
            };

            using var gate = new ManualResetEventSlim(false);
            var tPoll = Task.Run(() => { gate.Wait(); _ = sess.PollNow(); });
            var tFocus = Task.Run(() => { gate.Wait(); sess.SetWindowFocus(true); });
            var tDisc = Task.Run(() => { gate.Wait(); sess.Disconnect(); Volatile.Write(ref discDone, 1); });
            gate.Set();
            await Task.WhenAll(tPoll, tFocus, tDisc);

            Assert.False(sess.IsConnected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, sess.LastSafetyBanner.State);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, lastState);
            Assert.Equal(0, Volatile.Read(ref freshAfterDisconnectDone));
        }

        // 2) R2-MINOR-3: IsValidEnvelope enforces C++ ApprovedSkillTemplateRegistry limits (<= 150 mm / <= 30 deg)
        Assert.True(AiSkillComposerAndGateService.IsValidEnvelope(new SkillPoseEnvelopeDto(150.0, 150.0, 150.0, 30.0, 30.0, 30.0)));
        Assert.False(AiSkillComposerAndGateService.IsValidEnvelope(new SkillPoseEnvelopeDto(150.1, 10.0, 10.0, 5.0, 5.0, 5.0)));
        Assert.False(AiSkillComposerAndGateService.IsValidEnvelope(new SkillPoseEnvelopeDto(10.0, 10.0, 10.0, 30.1, 5.0, 5.0)));

        // 3) R2-MINOR-3: CONTEXT_PIN_OR_TEMPLATE_MISMATCH during re-verify clears previously verified state and demotes to DraftProposal
        using (var tr = new PinStatusTamperTransport())
        using (var sess = new StudioDaemonSession(tr, staleTimeoutMs: 250))
        {
            Assert.True(sess.Connect("mock://rep", "mock://pub"));
            var gate = new AiSkillComposerAndGateService();
            var sb = new Scene3DFrameBuilder();
            var env = new SkillPoseEnvelopeDto(8, 8, 4, 2, 2, 3);
            gate.ComposeWeldSkillFlowDraft("reverify_clear", "mig_steel", SampleSeam);
            Assert.True(gate.Render3DEnvelopePreview(sb, null, new Vec3d(480, 0, 300), env));
            Assert.True(gate.RegisterDraft(sess, "tmpl_reverify", "wp_studio").Ok);
            Assert.True(gate.VerifyEnvelope64Corners(sess).Ok);
            Assert.Equal(SkillTemplateGateStage.Envelope64Verified, gate.Stage);

            tr.ForcePayloadUnverified = true;
            var failVer = gate.VerifyEnvelope64Corners(sess);
            Assert.False(failVer.Ok);
            Assert.Equal("CONTEXT_PIN_OR_TEMPLATE_MISMATCH", failVer.Error);
            Assert.Equal(SkillTemplateGateStage.DraftProposal, gate.Stage);
            Assert.Null(gate.LastVerification);

            var approve = new FailClosedTwoStepSafetyPrompt((_, _) => ValueTask.FromResult((true, true)));
            var frz = await gate.FreezeWithTwoStepExpertGateAsync(sess, approve, HmiUserRole.Expert);
            Assert.False(frz.Ok);
            Assert.Equal("ENVELOPE_64_VERIFICATION_REQUIRED", frz.ErrorCode);
        }

        // 4) R2-MINOR-1: If transport disconnects immediately after GET_WAVE8_CELL_OPS_STATE returns, PollNow() returns Freshness == Disconnected
        using (var tr = new DropAfterWave8Transport())
        using (var sess = new StudioDaemonSession(tr, staleTimeoutMs: 250))
        {
            Assert.True(sess.Connect("mock://rep", "mock://pub"));
            tr.DropAfterNextWave8 = true;
            var snap = sess.PollNow();
            Assert.Equal(ConnectionFreshnessState.Disconnected, snap.Freshness);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, sess.LastSafetyBanner.State);
            Assert.False(sess.IsConnected);
        }

        // 5) Deterministic event linearization: Disconnect() during in-flight PollNow() callback linearizes UnknownDisconnected LAST and suppresses stale TelemetryUpdated
        using (var tr = new StudioAutonomyMockTransport(new MockServerOptions(StartHomed: true)))
        using (var sess = new StudioDaemonSession(tr, staleTimeoutMs: 250))
        {
            Assert.True(sess.Connect("mock://rep", "mock://pub"));
            using var inBanner = new ManualResetEventSlim(false);
            using var releaseBanner = new ManualResetEventSlim(false);
            int entered = 0, staleTel = 0;
            var observed = new List<SafetyBannerState>();
            sess.SafetyBannerChanged += (_, ev) =>
            {
                lock (observed) observed.Add(ev.State);
                if (ev.State == SafetyBannerState.SafeReady && Interlocked.Exchange(ref entered, 1) == 0)
                {
                    inBanner.Set();
                    releaseBanner.Wait(1500);
                }
            };
            sess.TelemetryUpdated += (_, snap) =>
            {
                if (snap.Freshness == ConnectionFreshnessState.ConnectedFresh && Volatile.Read(ref entered) != 0)
                    Interlocked.Increment(ref staleTel);
            };

            var tPoll = Task.Run(() => _ = sess.PollNow());
            Assert.True(inBanner.Wait(2000));
            var tDisc = Task.Run(() => sess.Disconnect());
            var waitDisc = Stopwatch.StartNew();
            while (sess.LastSafetyBanner.State != SafetyBannerState.UnknownDisconnected && waitDisc.ElapsedMilliseconds < 2000) await Task.Delay(5);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, sess.LastSafetyBanner.State);
            releaseBanner.Set();
            await Task.WhenAll(tPoll, tDisc);

            Assert.False(sess.IsConnected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, sess.LastSafetyBanner.State);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, observed[^1]);
            Assert.Equal(0, Volatile.Read(ref staleTel));
        }

        // 6) Corrupt frame exceptions in PollNow() and SubPumpLoop TryPollEvent fail closed without escaping
        using (var tr = new PollFaultTransport { ThrowOnStatus = true })
        using (var sess = new StudioDaemonSession(tr, staleTimeoutMs: 250))
        {
            Assert.True(sess.Connect("mock://rep", "mock://pub"));
            tr.ArmThrow = true;
            var snap = sess.PollNow();
            Assert.Equal(ConnectionFreshnessState.Disconnected, snap.Freshness);
            Assert.False(sess.IsConnected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, sess.LastSafetyBanner.State);
        }
        using (var tr = new PollFaultTransport { ThrowOnPubEvent = true })
        using (var sess = new StudioDaemonSession(tr, staleTimeoutMs: 250))
        {
            Assert.True(sess.Connect("mock://rep", "mock://pub"));
            tr.ArmThrow = true;
            var sw = Stopwatch.StartNew();
            while (sw.ElapsedMilliseconds < 400 && sess.LastSafetyBanner.State != SafetyBannerState.UnknownDisconnected)
                await Task.Delay(10);
            Assert.False(sess.IsConnected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, sess.LastSafetyBanner.State);
            Assert.True(sw.Elapsed.TotalMilliseconds <= 250.0, $"SubPumpLoop PUB exception lockout took {sw.Elapsed.TotalMilliseconds:F2} ms > 250 ms");
        }
    }

    [Fact]
    public async Task StudioSinglePassPoll_Uses6RpcsOnLongWave8Logbook_FailsClosedOnCorruptWave78_AndSilentHangLocksUnder250Ms()
    {
        // 1) Long Wave8 logbook (> 240 chars, B25-DEBT-01) completes in a single 6-RPC pass (NEVER 12 RPCs!)
        using (var tr = new CountingWave8FaultTransport { CustomWave8LogbookMsg = new string('a', 260) })
        using (var sess = new StudioDaemonSession(tr, staleTimeoutMs: 250))
        {
            Assert.True(sess.Connect("mock://rep", "mock://pub"));
            tr.ResetCounts();
            var snap = sess.PollNow();
            Assert.Equal(ConnectionFreshnessState.ConnectedFresh, snap.Freshness);
            Assert.NotNull(snap.Wave7);
            Assert.NotNull(snap.Wave8);
            Assert.Equal(260, snap.Wave8!.LastLogbookMessage.Length);
            Assert.Equal(6, tr.RequestCount);

            // 2) Corrupt Wave8 variants MUST fail-closed (Status cleared, IsConnected == false, MotionLocked == true, SendCommand blocked!)
            foreach (var (badMsg, corruptConf) in new (string?, bool)[]
            {
                (new string('a', 250) + "\n" + new string('b', 10), false), // non-printable control char
                (new string('a', 1025), false),                             // exceeds 1024-char cap
                (new string('a', 260), true)                                // valid long msg + corrupt bead_confidence
            })
            {
                tr.CustomWave8LogbookMsg = badMsg;
                tr.CorruptWave8BeadConfidence = corruptConf;
                var badSnap = sess.PollNow();
                Assert.Equal(ConnectionFreshnessState.StaleTelemetry, badSnap.Freshness);
                Assert.Null(badSnap.Status);
                Assert.False(sess.IsConnected);
                Assert.True(sess.LastSafetyBanner.MotionLocked);
                var cmd = sess.SwitchOperationMode(CellOperatingMode.Auto);
                Assert.False(cmd.Ok);
            }

            // 3) Wave7 INTERNAL_ERROR with long Wave8 logbook fails closed without retrying or exposing partial Status
            tr.CustomWave8LogbookMsg = new string('a', 260);
            tr.CorruptWave8BeadConfidence = false;
            tr.FailWave7InternalError = true;
            tr.ResetCounts();
            var w7Bad = sess.PollNow();
            Assert.Equal(ConnectionFreshnessState.StaleTelemetry, w7Bad.Freshness);
            Assert.Null(w7Bad.Status);
            Assert.False(sess.IsConnected);
            Assert.True(sess.LastSafetyBanner.MotionLocked);
            Assert.Equal(5, tr.RequestCount); // 4 base + 1 Wave7 (short-circuited before Wave8)
            tr.ResetCounts();
            Assert.False(sess.SwitchOperationMode(CellOperatingMode.Auto).Ok);
            Assert.Equal(5, tr.RequestCount); // EnsureFresh does NOT retry Wave7 protocol error!

            // 4) Transient >staleTimeoutMs poll recovers on EnsureFresh re-poll; persistent >staleTimeoutMs still fails closed!
            tr.FailWave7InternalError = false;
            using (var slowTr = new CountingWave8FaultTransport { CustomWave8LogbookMsg = new string('a', 260) })
            using (var slowSess = new StudioDaemonSession(slowTr, staleTimeoutMs: 120))
            {
                Assert.True(slowSess.Connect("mock://rep", "mock://pub"));
                // Force initial stale state by delaying one PollNow past 120ms, then arm 1-shot slow Wave7 -> EnsureFresh retries once & recovers
                slowTr.RemainingWave7Delays = 1;
                slowTr.Wave7DelayMs = 135;
                Assert.Equal(ConnectionFreshnessState.StaleTelemetry, slowSess.PollNow().Freshness);
                Assert.False(slowSess.IsConnected);

                slowTr.RemainingWave7Delays = 1;
                slowTr.Wave7DelayMs = 135;
                Assert.True(slowSess.SwitchOperationMode(CellOperatingMode.Auto).Ok);
                Assert.True(slowSess.IsConnected);

                // Persistent >120ms delay on BOTH EnsureFresh attempts MUST still fail closed!
                slowTr.RemainingWave7Delays = 10;
                slowTr.Wave7DelayMs = 135;
                Assert.Equal(ConnectionFreshnessState.StaleTelemetry, slowSess.PollNow().Freshness);
                Assert.False(slowSess.SwitchOperationMode(CellOperatingMode.ManualT1).Ok);
                Assert.False(slowSess.IsConnected);
                slowTr.RemainingWave7Delays = 0;
            }

            // 5) Idempotent PollNow() after Disconnect() emits 0 duplicate SafetyBannerChanged events
            sess.Disconnect();
            int dupEvents = 0;
            sess.SafetyBannerChanged += (_, _) => Interlocked.Increment(ref dupEvents);
            var afterDisc = sess.PollNow();
            Assert.Equal(ConnectionFreshnessState.Disconnected, afterDisc.Freshness);
            Assert.Equal(0, Volatile.Read(ref dupEvents));
        }

        // 6) Real TCP silent hang (socket stays open, StaleDelayMs=1000) MUST still lock F058 <= 250 ms via BOTH PollNow() and autonomous SubPumpLoop!
        using (var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true, EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30)))
        {
            mock.Start();
            using var sess = new StudioDaemonSession(staleTimeoutMs: 250, requestTimeoutMs: 1500);
            Assert.True(sess.Connect(mock.RepEndpoint, mock.PubEndpoint));
            var sw = Stopwatch.StartNew();
            mock.Faults.Inject(MockFaultScenario.StaleTelemetry, staleDelayMs: 1000);
            var snap = sess.PollNow();
            sw.Stop();
            Assert.Equal(ConnectionFreshnessState.Disconnected, snap.Freshness);
            Assert.False(sess.IsConnected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, sess.LastSafetyBanner.State);
            Assert.True(sess.LastSafetyBanner.MotionLocked);
            Assert.True(sw.Elapsed.TotalMilliseconds <= 250.0, $"PollNow silent-hang F058 took {sw.Elapsed.TotalMilliseconds:F2} ms > 250 ms");
        }
        using (var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true, EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30)))
        {
            mock.Start();
            using var sess = new StudioDaemonSession(staleTimeoutMs: 250, requestTimeoutMs: 1500);
            Assert.True(sess.Connect(mock.RepEndpoint, mock.PubEndpoint));
            var sw = Stopwatch.StartNew();
            mock.Faults.Inject(MockFaultScenario.StaleTelemetry, staleDelayMs: 1000);
            while (sw.ElapsedMilliseconds < 400 && sess.LastSafetyBanner.State != SafetyBannerState.UnknownDisconnected)
                await Task.Delay(5);
            sw.Stop();
            Assert.False(sess.IsConnected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, sess.LastSafetyBanner.State);
            Assert.True(sess.LastSafetyBanner.MotionLocked);
            Assert.True(sw.Elapsed.TotalMilliseconds <= 250.0, $"Autonomous SubPump silent-hang F058 took {sw.Elapsed.TotalMilliseconds:F2} ms > 250 ms");
        }
    }

    [Fact]
    public async Task StudioSharedDeadline_NoLockInversionDuringLongTcpRpc_AndOobDropCommandFailClosed()
    {
        // 1) Shared deadline across ALL 6 RPCs: 4x85ms degraded base RPCs (340ms+ without shared deadline) MUST abort <= 2 RPCs & <= 250 ms!
        using (var tr = new SharedDeadlineFaultTransport())
        using (var sess = new StudioDaemonSession(tr, staleTimeoutMs: 250))
        {
            Assert.True(sess.Connect("mock://rep", "mock://pub"));
            tr.ResetBaseCount();
            tr.PerBaseRpcDelayMs = 85;
            var sw = Stopwatch.StartNew();
            var snap = sess.PollNow();
            sw.Stop();
            Assert.Equal(ConnectionFreshnessState.StaleTelemetry, snap.Freshness);
            Assert.False(sess.IsConnected);
            Assert.True(sess.LastSafetyBanner.MotionLocked);
            Assert.True(tr.BaseRpcCount <= 2, $"Expected shared deadline to abort after <=2 slow base RPCs, executed {tr.BaseRpcCount}");
            Assert.True(sw.Elapsed.TotalMilliseconds <= 250.0, $"Degraded base RPC poll exceeded 250 ms: {sw.Elapsed.TotalMilliseconds:F2} ms");
        }

        // 2) Shared deadline on mid-poll silent hang: 50ms GET_STATUS + silent hang on GET_IO_STATE MUST deduct elapsed time
        //    from the shared poll budget (never grant a fresh 140ms+ timeout!) and lock UnknownDisconnected <= 250 ms
        using (var tr = new SharedDeadlineFaultTransport())
        using (var sess = new StudioDaemonSession(tr, staleTimeoutMs: 250))
        {
            Assert.True(sess.Connect("mock://rep", "mock://pub"));
            tr.PerBaseRpcDelayMs = 50;
            tr.HangOnRpc = "GET_IO_STATE";
            tr.HangDelayMs = 1000;
            var sw = Stopwatch.StartNew();
            var snap = sess.PollNow();
            sw.Stop();
            Assert.Equal(ConnectionFreshnessState.Disconnected, snap.Freshness);
            Assert.False(sess.IsConnected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, sess.LastSafetyBanner.State);
            Assert.True(sess.LastSafetyBanner.MotionLocked);
            Assert.True(tr.LastHangRpcTimeoutMs is > 0 and <= 115, $"Expected shared-deadline reduced timeout on GET_IO_STATE, got {tr.LastHangRpcTimeoutMs} ms");
            Assert.True(sw.Elapsed.TotalMilliseconds <= 250.0, $"Mid-poll silent hang exceeded 250 ms: {sw.Elapsed.TotalMilliseconds:F2} ms");
        }

        // 3) Real TCP long in-flight RPC (900ms): UI getters/SetWindowFocus MUST NOT block on ZmtpReqClient._sync,
        //    AND autonomous SubPumpLoop MUST lock motion to StaleTelemetry well before the 900ms RPC completes!
        using (var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true, EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30)))
        {
            mock.Start();
            using var sess = new StudioDaemonSession(staleTimeoutMs: 250, requestTimeoutMs: 3000);
            Assert.True(sess.Connect(mock.RepEndpoint, mock.PubEndpoint));
            mock.Faults.Inject(MockFaultScenario.StaleTelemetry, staleDelayMs: 900);
            var rpcSw = Stopwatch.StartNew();
            var cmdTask = Task.Run(() => sess.SendCommand("GET_DATAPLANE_STATE", null, timeoutMs: 2500));

            await Task.Delay(80);
            var uiSw = Stopwatch.StartNew();
            sess.SetWindowFocus(false);
            _ = sess.IsConnected;
            _ = sess.LastSnapshot;
            _ = sess.BackendDisplayBadge;
            uiSw.Stop();
            Assert.True(uiSw.Elapsed.TotalMilliseconds < 100.0, $"UI calls blocked on in-flight TCP RPC for {uiSw.Elapsed.TotalMilliseconds:F2} ms");

            while (rpcSw.ElapsedMilliseconds < 500 && !sess.LastSafetyBanner.MotionLocked)
                await Task.Delay(5);
            Assert.True(sess.LastSafetyBanner.MotionLocked, $"SubPumpLoop failed to lock motion during 900ms TCP RPC! Banner={sess.LastSafetyBanner}");
            Assert.Equal(SafetyBannerState.StaleTelemetry, sess.LastSafetyBanner.State);
            Assert.False(sess.IsConnected);

            mock.Faults.Clear();
            var cmdRes = await cmdTask;
            Assert.True(cmdRes.Ok, $"{cmdRes.ErrorCode}:{cmdRes.Detail}");
            var recovered = sess.PollNow();
            Assert.Equal(ConnectionFreshnessState.ConnectedFresh, recovered.Freshness);
            Assert.True(sess.IsConnected);
        }

        // 4) Out-of-band transport drop detected by SendCommand & ExecuteTypedIoSafe MUST immediately lock UnknownDisconnected and emit banner event
        using (var tr = new SharedDeadlineFaultTransport())
        using (var sess = new StudioDaemonSession(tr, staleTimeoutMs: 250))
        {
            Assert.True(sess.Connect("mock://rep", "mock://pub"));
            int discEvents = 0;
            sess.SafetyBannerChanged += (_, ev) => { if (ev.State == SafetyBannerState.UnknownDisconnected) Interlocked.Increment(ref discEvents); };
            tr.Disconnect();
            var cmd = sess.SendCommand("GET_DATAPLANE_STATE");
            Assert.False(cmd.Ok);
            Assert.Equal("DISCONNECTED", cmd.ErrorCode);
            Assert.False(sess.IsConnected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, sess.LastSafetyBanner.State);
            Assert.True(sess.LastSafetyBanner.MotionLocked);
            Assert.Equal(StudioDaemonSession.BadgeDisconnected, sess.BackendDisplayBadge);
            Assert.True(Volatile.Read(ref discEvents) >= 1);
        }
        using (var tr = new SharedDeadlineFaultTransport())
        using (var sess = new StudioDaemonSession(tr, staleTimeoutMs: 250))
        {
            Assert.True(sess.Connect("mock://rep", "mock://pub"));
            tr.Disconnect();
            Assert.Null(sess.GetModelRegistry());
            Assert.False(sess.IsConnected);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, sess.LastSafetyBanner.State);
            Assert.True(sess.LastSafetyBanner.MotionLocked);
        }
    }

    private sealed class SharedDeadlineFaultTransport : ISchemaNegotiableIpcTransport
    {
        private readonly StudioAutonomyMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        private int _baseRpcCount, _targetThreadId = Environment.CurrentManagedThreadId;
        public int PerBaseRpcDelayMs { get; set; }
        public string? HangOnRpc { get; set; }
        public int HangDelayMs { get; set; } = 1000;
        public int LastHangRpcTimeoutMs { get; private set; }
        public int BaseRpcCount => Volatile.Read(ref _baseRpcCount);
        public void ResetBaseCount() { Volatile.Write(ref _targetThreadId, Environment.CurrentManagedThreadId); Interlocked.Exchange(ref _baseRpcCount, 0); }
        public bool IsConnected => _inner.IsConnected;
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public void Connect(string rep, string pub, int timeoutMs = 2000) => _inner.Connect(rep, pub, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);
        public void Dispose() => _inner.Dispose();
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? payload = null, int timeoutMs = 1500)
        {
            if (Environment.CurrentManagedThreadId == Volatile.Read(ref _targetThreadId) &&
                type is "GET_STATUS" or "GET_IO_STATE" or "GET_JOINT_POSITIONS" or "GET_WELD_STATE")
                Interlocked.Increment(ref _baseRpcCount);
            if (HangOnRpc == type)
            {
                LastHangRpcTimeoutMs = timeoutMs;
                Thread.Sleep(Math.Min(HangDelayMs, timeoutMs));
                if (HangDelayMs >= timeoutMs)
                {
                    _inner.Disconnect();
                    throw new TimeoutException($"Simulated RPC timeout ({timeoutMs}ms) on {type}");
                }
            }
            else if (PerBaseRpcDelayMs > 0 && type is "GET_STATUS" or "GET_IO_STATE" or "GET_JOINT_POSITIONS" or "GET_WELD_STATE")
            {
                Thread.Sleep(PerBaseRpcDelayMs);
            }
            return _inner.SendRequest(type, cid, payload, timeoutMs);
        }
    }

    private sealed class CountingWave8FaultTransport : ISchemaNegotiableIpcTransport
    {
        private readonly StudioAutonomyMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        private int _reqCount, _targetThreadId = Environment.CurrentManagedThreadId;
        public string? CustomWave8LogbookMsg { get; set; }
        public bool CorruptWave8BeadConfidence { get; set; }
        public bool FailWave7InternalError { get; set; }
        public int Wave7DelayMs { get; set; }
        public int RemainingWave7Delays;
        public int RequestCount => Volatile.Read(ref _reqCount);
        public void ResetCounts() { Volatile.Write(ref _targetThreadId, Environment.CurrentManagedThreadId); Interlocked.Exchange(ref _reqCount, 0); }
        public bool IsConnected => _inner.IsConnected;
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public void Connect(string rep, string pub, int timeoutMs = 2000) => _inner.Connect(rep, pub, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);
        public void Dispose() => _inner.Dispose();
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? payload = null, int timeoutMs = 1500)
        {
            if (Environment.CurrentManagedThreadId == Volatile.Read(ref _targetThreadId))
                Interlocked.Increment(ref _reqCount);
            if (type == "GET_WAVE7_CELL_SPLINE_STATE" && Wave7DelayMs > 0 && Interlocked.Decrement(ref RemainingWave7Delays) >= 0)
                Thread.Sleep(Wave7DelayMs);
            if (FailWave7InternalError && type == "GET_WAVE7_CELL_SPLINE_STATE")
                return new(SchemaVersion, "ERROR", cid, 9999, new JsonObject { ["ok"] = false, ["error_code"] = "INTERNAL_ERROR", ["detail"] = "wave7_err" });
            var env = _inner.SendRequest(type, cid, payload, timeoutMs);
            if (type == "GET_WAVE8_CELL_OPS_STATE" && env.IsOk && (CustomWave8LogbookMsg is not null || CorruptWave8BeadConfidence))
            {
                var pl = (JsonObject)env.Payload.DeepClone();
                if (CustomWave8LogbookMsg is not null) pl["last_logbook_message"] = CustomWave8LogbookMsg;
                if (CorruptWave8BeadConfidence) pl["bead_confidence"] = 2.5;
                return env with { Payload = pl };
            }
            return env;
        }
    }

    private sealed class PollFaultTransport : ISchemaNegotiableIpcTransport
    {
        private readonly StudioAutonomyMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        public bool ThrowOnStatus { get; set; }
        public bool ThrowOnPubEvent { get; set; }
        public volatile bool ArmThrow;
        public bool IsConnected => _inner.IsConnected;
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public void Connect(string rep, string pub, int timeoutMs = 2000) => _inner.Connect(rep, pub, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public void Dispose() => _inner.Dispose();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0)
        {
            if (ArmThrow && ThrowOnPubEvent) throw new InvalidDataException("corrupt_pub_frame");
            return _inner.TryPollEvent(out envelope, timeoutMs);
        }
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? payload = null, int timeoutMs = 1500)
        {
            if (ArmThrow && ThrowOnStatus && type == "GET_STATUS") throw new InvalidDataException("corrupt_status_frame");
            return _inner.SendRequest(type, cid, payload, timeoutMs);
        }
    }

    private sealed class DropAfterWave8Transport : ISchemaNegotiableIpcTransport
    {
        private readonly StudioAutonomyMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        public bool DropAfterNextWave8 { get; set; }
        public bool IsConnected => _inner.IsConnected;
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public void Connect(string rep, string pub, int timeoutMs = 2000) => _inner.Connect(rep, pub, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);
        public void Dispose() => _inner.Dispose();
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? payload = null, int timeoutMs = 1500)
        {
            var env = _inner.SendRequest(type, cid, payload, timeoutMs);
            if (DropAfterNextWave8 && type == "GET_WAVE8_CELL_OPS_STATE")
            {
                DropAfterNextWave8 = false;
                _inner.Disconnect();
            }
            return env;
        }
    }

    private sealed class PinStatusTamperTransport : ISchemaNegotiableIpcTransport
    {
        private readonly StudioAutonomyMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        public bool ForcePayloadUnverified { get; set; }
        public bool IsConnected => _inner.IsConnected;
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public void Connect(string rep, string pub, int timeoutMs = 2000) => _inner.Connect(rep, pub, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);
        public void Dispose() => _inner.Dispose();
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? payload = null, int timeoutMs = 1500)
        {
            var env = _inner.SendRequest(type, cid, payload, timeoutMs);
            if (ForcePayloadUnverified && type == "GET_SKILL_TEMPLATE_STATE" && env.IsOk && env.Payload["context_pin"] is JsonObject)
            {
                var pl = (JsonObject)env.Payload.DeepClone();
                pl["context_pin"]!["payload_verified"] = false;
                return env with { Payload = pl };
            }
            return env;
        }
    }

    private sealed class WireExceptionTransport : ISchemaNegotiableIpcTransport
    {
        private readonly StudioAutonomyMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        public Func<Exception>? RawException { get; set; }
        public Func<Exception>? TypedException { get; set; }
        public bool IsConnected => _inner.IsConnected;
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public void Connect(string rep, string pub, int timeoutMs = 2000) => _inner.Connect(rep, pub, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);
        public void Dispose() => _inner.Dispose();
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? payload = null, int timeoutMs = 1500)
        {
            if (RawException is not null && type == "GET_DATAPLANE_STATE") throw RawException();
            if (TypedException is not null && type == "GET_MODEL_REGISTRY") throw TypedException();
            return _inner.SendRequest(type, cid, payload, timeoutMs);
        }
    }

    private sealed class MutatingTemplateTransport : ISchemaNegotiableIpcTransport
    {
        private readonly StudioAutonomyMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        public bool TamperFrozenResponse { get; set; }
        public bool IsConnected => _inner.IsConnected;
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public void Connect(string rep, string pub, int timeoutMs = 2000) => _inner.Connect(rep, pub, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);
        public void Dispose() => _inner.Dispose();
        public void MutateTemplateOnDaemon(string tid) =>
            _inner.SendRequest("REGISTER_SKILL_TEMPLATE", "mut", new JsonObject
            {
                ["template_id"] = tid, ["workpiece_frame_id"] = "wp_other",
                ["skill_flow_json"] = """{"schema_version":"skill-flow/1.0","nodes":[{"type":"wait_sec","node_id":"w","wait_sec":0.5}]}""",
                ["allowed_pose_envelope"] = new JsonObject { ["dx_max_mm"] = 8.0, ["dy_max_mm"] = 8.0, ["dz_max_mm"] = 4.0, ["droll_max_deg"] = 2.0, ["dpitch_max_deg"] = 2.0, ["dyaw_max_deg"] = 3.0 }
            });
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? payload = null, int timeoutMs = 1500)
        {
            var env = _inner.SendRequest(type, cid, payload, timeoutMs);
            if (TamperFrozenResponse && type == "FREEZE_SKILL_TEMPLATE" && env.IsOk && env.Payload["template"] is JsonObject t)
            {
                var pl = (JsonObject)env.Payload.DeepClone();
                pl["template"]!["skill_flow_canonical_sha256"] = new string('f', 64);
                return env with { Payload = pl };
            }
            return env;
        }
    }

    private sealed class TwoPassCadSeamTransport : ISchemaNegotiableIpcTransport
    {
        private readonly StudioAutonomyMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        public bool SecondPass { get; set; }
        public bool IsConnected => _inner.IsConnected;
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public void Connect(string rep, string pub, int timeoutMs = 2000) => _inner.Connect(rep, pub, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);
        public void Dispose() => _inner.Dispose();
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? payload = null, int timeoutMs = 1500)
        {
            if (type == "EXTRACT_CAD_WELD_SEAMS")
            {
                var seams = new JsonArray();
                if (!SecondPass)
                {
                    seams.Add(MakeSeam("s1", 0)); seams.Add(MakeSeam("s2", 40));
                }
                else seams.Add(MakeSeam("s3", 80));
                return new(SchemaVersion, "CAD_SEAM_PROPOSALS", cid, 5000, new JsonObject
                {
                    ["ok"] = true, ["proposal_id"] = SecondPass ? "p2" : "p1", ["assembly_id"] = "asm",
                    ["total_candidates"] = seams.Count, ["accessible_count"] = seams.Count, ["occluded_count"] = 0, ["seams"] = seams
                });
            }
            return _inner.SendRequest(type, cid, payload, timeoutMs);
        }
        private static JsonObject MakeSeam(string id, double y) => new()
        {
            ["seam_id"] = id, ["joint_kind"] = "FILLET", ["length_mm"] = 50.0, ["spatial_openness_deg"] = 90.0,
            ["is_accessible"] = true, ["confidence"] = 0.95,
            ["points_wp_mm"] = new JsonArray(new JsonArray(0, y, 0), new JsonArray(50, y, 0)),
            ["surface_normal_wp"] = new JsonArray(0, 0, 1)
        };
    }

    private static string MakeD1Line(ulong ts, ulong seq, int act, ushort mask, int verdict) =>
        new JsonObject
        {
            ["schema_version"] = "joint-state-d1/0.1", ["ts_ns"] = ts, ["seq"] = seq,
            ["active_joints"] = act, ["joint_kind_mask11"] = mask,
            ["q"] = new JsonArray(0, 0, 0, 0, 0, 0), ["qd"] = new JsonArray(0, 0, 0, 0, 0, 0), ["cmd_q"] = new JsonArray(0, 0, 0, 0, 0, 0),
            ["q11"] = new JsonArray(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0), ["qd11"] = new JsonArray(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0), ["cmd_q11"] = new JsonArray(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0),
            ["safety_verdict"] = verdict, ["violation_code"] = 0
        }.ToJsonString();

    private sealed class FaultingStudioTransport : ISchemaNegotiableIpcTransport
    {
        private readonly StudioAutonomyMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        public bool LongWave8Logbook { get; set; }
        public bool FailWave7InternalError { get; set; }
        public bool ThrowOnNextTypedRpc { get; set; }
        public bool IsConnected => _inner.IsConnected;
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public void Connect(string rep, string pub, int timeoutMs = 2000) => _inner.Connect(rep, pub, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);
        public void Dispose() => _inner.Dispose();
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? payload = null, int timeoutMs = 1500)
        {
            if (ThrowOnNextTypedRpc && type == "GET_MODEL_REGISTRY")
            {
                ThrowOnNextTypedRpc = false;
                _inner.Disconnect();
                throw new IOException("simulated_disconnect_during_typed_rpc");
            }
            if (FailWave7InternalError && type == "GET_WAVE7_CELL_SPLINE_STATE")
                return new(SchemaVersion, "ERROR", cid, 9999, new JsonObject { ["ok"] = false, ["error_code"] = "INTERNAL_ERROR", ["detail"] = "wave7_corrupt" });
            var env = _inner.SendRequest(type, cid, payload, timeoutMs);
            if (LongWave8Logbook && type == "GET_WAVE8_CELL_OPS_STATE" && env.IsOk)
            {
                var pl = (JsonObject)env.Payload.DeepClone();
                pl["last_logbook_message"] = new string('x', 260);
                return env with { Payload = pl };
            }
            return env;
        }
    }

    private sealed class RacingFreezeTransport(AiSkillComposerAndGateService gate) : ISchemaNegotiableIpcTransport
    {
        private readonly StudioAutonomyMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        public bool IsConnected => _inner.IsConnected;
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public void Connect(string rep, string pub, int timeoutMs = 2000) => _inner.Connect(rep, pub, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);
        public void Dispose() => _inner.Dispose();
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? payload = null, int timeoutMs = 1500)
        {
            if (type == "FREEZE_SKILL_TEMPLATE")
                gate.UpdateDraftSkillFlow(gate.DraftSkillFlowJson + " "); // Concurrent edit arrives while FREEZE RPC is in flight!
            return _inner.SendRequest(type, cid, payload, timeoutMs);
        }
    }

    private sealed class MalformedCadTransport : ISchemaNegotiableIpcTransport
    {
        private readonly StudioAutonomyMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        public bool IsConnected => _inner.IsConnected;
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public void Connect(string rep, string pub, int timeoutMs = 2000) => _inner.Connect(rep, pub, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);
        public void Dispose() => _inner.Dispose();
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? payload = null, int timeoutMs = 1500)
        {
            if (type == "EXTRACT_CAD_WELD_SEAMS")
            {
                return new(SchemaVersion, "CAD_SEAM_PROPOSALS", cid, 5000, new JsonObject
                {
                    ["ok"] = true, ["proposal_id"] = "p1", ["total_candidates"] = "not_an_int",
                    ["seams"] = new JsonArray(new JsonObject { ["seam_id"] = "s1", ["points_wp_mm"] = new JsonArray(new JsonArray("nan", 0, 0), new JsonArray(1, 2, 3)) })
                });
            }
            return _inner.SendRequest(type, cid, payload, timeoutMs);
        }
    }
}
