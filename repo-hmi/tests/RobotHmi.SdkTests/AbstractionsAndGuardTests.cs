using System.Diagnostics;
using System.Runtime.CompilerServices;
using RobotHmi.Abstractions;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotHmi.SdkTests;

internal static class AbstractionsAndGuardTests
{
    private static void Check(bool cond, [CallerArgumentExpression(nameof(cond))] string msg = "")
    { if (!cond) throw new InvalidOperationException("ABSTRACTIONS TEST FAILED: " + msg); }

    public static void RunAll()
    {
        TestRoleMappingAndRouteRegistry();
        TestFailClosedTwoStepSafetyPrompt();
        TestTechPackShellAndViewportAdapter();
        TestSafetyBannerGuardF058();
        Console.WriteLine("[B23-U4] Abstractions & SafetyBannerGuard tests PASSED");
    }

    private static void TestRoleMappingAndRouteRegistry()
    {
        Check(HmiUserRoleMapper.ToWireString(HmiUserRole.Operator) == "OPERATOR");
        Check(HmiUserRoleMapper.ToWireString(HmiUserRole.Expert) == "EXPERT");
        Check(HmiUserRoleMapper.ToWireString(HmiUserRole.SafetyAdmin) == "ADMIN");
        Check(HmiUserRoleMapper.ToWire(HmiUserRole.SafetyAdmin) == HmiUserRoleWire.SafetyAdmin);
        Check(HmiUserRoleMapper.FromWire(HmiUserRoleWire.SafetyAdmin) == HmiUserRole.SafetyAdmin);
        Check(HmiUserRoleMapper.TryParseWireString("ADMIN", out var r) && r == HmiUserRole.SafetyAdmin);
        Check(!HmiUserRoleMapper.TryParseWireString("ROOT", out _));

        var reg = new InMemoryShellRouteRegistry();
        reg.RegisterRoute(new ShellRouteDescriptor("tech.weld", "Weld Setup", "Welding", HmiUserRole.Expert, RequiresT1Mode: true));
        Check(reg.Routes.Count == 1 && reg.TryGetRoute("tech.weld", out var found) && found!.RequiresT1Mode);
        bool dupThrew = false;
        try { reg.RegisterRoute(new ShellRouteDescriptor("tech.weld", "Dup", "Welding", HmiUserRole.Operator)); }
        catch (InvalidOperationException) { dupThrew = true; }
        Check(dupThrew, "Duplicate route must fail");
        bool badRoleThrew = false;
        try { reg.RegisterRoute(new ShellRouteDescriptor("tech.badrole", "Bad", "Welding", (HmiUserRole)99)); }
        catch (ArgumentOutOfRangeException) { badRoleThrew = true; }
        Check(badRoleThrew, "RegisterRoute must reject undefined HmiUserRole");
    }

    private static void TestFailClosedTwoStepSafetyPrompt()
    {
        var req = new TwoStepSafetyPromptRequest("ack_bead", "Ack Bead Defect", "Confirm physical rework inspection", HmiUserRole.Expert, RequireT1Mode: true, RequireOperatorCheckmark: true);

        // No handler -> fail-closed
        var noHandler = new FailClosedTwoStepSafetyPrompt();
        var r0 = noHandler.RequestConfirmationAsync(req, CellOperatingMode.ManualT1, HmiUserRole.Expert).AsTask().GetAwaiter().GetResult();
        Check(!r0.Approved && r0.Reason == "NO_CONFIRMATION_HANDLER");

        // Insufficient role -> fail-closed
        var okPrompt = new FailClosedTwoStepSafetyPrompt((_, _) => ValueTask.FromResult((true, true)));
        var rRole = okPrompt.RequestConfirmationAsync(req, CellOperatingMode.ManualT1, HmiUserRole.Operator).AsTask().GetAwaiter().GetResult();
        Check(!rRole.Approved && rRole.Reason == "INSUFFICIENT_ROLE");

        // Non-T1 mode -> fail-closed
        var rMode = okPrompt.RequestConfirmationAsync(req, CellOperatingMode.Auto, HmiUserRole.Expert).AsTask().GetAwaiter().GetResult();
        Check(!rMode.Approved && rMode.Reason == "T1_MODE_REQUIRED");

        // Missing explicit checkmark -> fail-closed
        var noCheck = new FailClosedTwoStepSafetyPrompt((_, _) => ValueTask.FromResult((true, false)));
        var rChk = noCheck.RequestConfirmationAsync(req, CellOperatingMode.ManualT1, HmiUserRole.Expert).AsTask().GetAwaiter().GetResult();
        Check(!rChk.Approved && rChk.Reason == "CHECKMARK_REQUIRED");

        // Valid T1 + Expert + Approved + Checkmark -> approved
        var rOk = okPrompt.RequestConfirmationAsync(req, CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin).AsTask().GetAwaiter().GetResult();
        Check(rOk.Approved && rOk.OperatorConfirmedCheckmark && rOk.Reason == "APPROVED");

        // Regression U4-2: Invalid enum cast (HmiUserRole)99 must NOT bypass RBAC; handler cancellation must fail-closed
        var rCast = okPrompt.RequestConfirmationAsync(req, CellOperatingMode.ManualT1, (HmiUserRole)99).AsTask().GetAwaiter().GetResult();
        Check(!rCast.Approved && rCast.Reason == "INVALID_ROLE_OR_MODE", $"Enum cast (HmiUserRole)99 bypassed RBAC: {rCast}");
        var cancelPrompt = new FailClosedTwoStepSafetyPrompt((_, _) => throw new OperationCanceledException());
        var rCan = cancelPrompt.RequestConfirmationAsync(req, CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin).AsTask().GetAwaiter().GetResult();
        Check(!rCan.Approved && rCan.Reason == "CANCELLED");
        // MINOR: handler ignores ct and returns (true, true) after ct was cancelled during await -> MUST fail-closed CANCELLED
        using var ctsPost = new CancellationTokenSource();
        var lateCancelPrompt = new FailClosedTwoStepSafetyPrompt((_, _) => { ctsPost.Cancel(); return ValueTask.FromResult((true, true)); });
        var rLateCan = lateCancelPrompt.RequestConfirmationAsync(req, CellOperatingMode.ManualT1, HmiUserRole.SafetyAdmin, ctsPost.Token).AsTask().GetAwaiter().GetResult();
        Check(!rLateCan.Approved && rLateCan.Reason == "CANCELLED", $"Post-await cancellation must fail-closed: {rLateCan}");
        bool badTriThrew = false;
        try { _ = new ScenePickEventArgs("n1", ScenePickKind.Entity, Vec3d.Zero, new Vec3d(0, 0, 1), triangleIndex: -2); }
        catch (ArgumentOutOfRangeException) { badTriThrew = true; }
        Check(badTriThrew, "ScenePickEventArgs must reject triangleIndex < -1");
    }

    private static void TestTechPackShellAndViewportAdapter()
    {
        var host = new TestShellHost();
        var pack = new TestWeldTechPack();
        host.RegisterTechPack(pack, ["ipc/1.1", "weld.catalog"]);
        Check(host.LoadedTechPacks.Count == 1 && host.NavigateTo("weld.recipes"));

        var builder = new Scene3DFrameBuilder();
        var status = new StatusSnapshotDto(true, true, 1.0, "IDLE", "MANUAL_T1", "EMPTY", "", 0, 0, 0, 0);
        var snap = new TelemetrySnapshotV11(IpcCodec.SchemaV11, 1, 1, 1000, ConnectionFreshnessState.ConnectedFresh, CellOperatingMode.ManualT1, status, null, null, null, null, null, null, null, false);
        pack.OnTelemetryTick(in snap, builder);
        var graph = builder.BuildDiffSnapshot(1, 1000);
        var vp = new TestViewportAdapter();
        vp.SyncSceneGraph(in graph);
        vp.SetHighlightSpan(new SourceSpanDto(1u, 10u, 1, SourceDialectKind.SkillFlowJson, 0, "node_weld_1"));
        ScenePickEventArgs? picked = null;
        vp.EntityPicked += (_, e) => picked = e;
        vp.RaisePick(new ScenePickEventArgs("seam:s1", ScenePickKind.WeldSeam, new Vec3d(10, 20, 30), new Vec3d(0, 0, 1), 0, "node_weld_1"));
        Check(vp.SyncedFrames == 1 && vp.HighlightedNode == "node_weld_1" && picked is { NodeId: "seam:s1", PickKind: ScenePickKind.WeldSeam });
    }

    private static void TestSafetyBannerGuardF058()
    {
        using var srv = new ZmtpMockServer(new MockServerOptions(StartHomed: true));
        srv.Start();
        using var cli = new ZmtpIpcV11Client(staleTimeoutMs: 250);
        Check(cli.Connect(srv.RepEndpoint, srv.PubEndpoint, 2000, IpcCodec.SchemaV11).NegotiatedVersion == "ipc/1.1");

        var guard = new SafetyBannerGuard(250);
        var snapOk = cli.PollTelemetrySnapshot();
        var evOk = guard.Evaluate(cli.Freshness, in snapOk, isJogging: true, windowHasFocus: true, deadmanHeld: true);
        Check(evOk.State == SafetyBannerState.SafeReady && !evOk.MotionLocked && !evOk.MustSendJogStop);

        // Focus loss while jogging must invoke JOG_STOP immediately AND lock motion
        int jogStops = 0;
        var evFocus = guard.Evaluate(cli.Freshness, in snapOk, isJogging: true, windowHasFocus: false, deadmanHeld: true, () => { jogStops++; cli.SendJogStop(); });
        Check(evFocus.MustSendJogStop && evFocus.MotionLocked && jogStops == 1, $"Focus loss must lock motion: {evFocus}");

        // Regression U4-1 (F058): Missing IoState / !IoState.Configured must NEVER show SafeReady; invalid enum casts fail-closed
        var snapNoIo = snapOk with { IoState = null };
        var evNoIo = guard.Evaluate(ConnectionFreshnessState.ConnectedFresh, in snapNoIo, isJogging: false, windowHasFocus: true, deadmanHeld: true);
        Check(evNoIo.State == SafetyBannerState.StaleTelemetry && evNoIo.MotionLocked && evNoIo.Reason == "MISSING_IO_STATE", $"Null IoState returned false-safe: {evNoIo}");
        var snapIoUncfg = snapOk with { IoState = snapOk.IoState! with { Configured = false } };
        var evIoUncfg = guard.Evaluate(ConnectionFreshnessState.ConnectedFresh, in snapIoUncfg, isJogging: false, windowHasFocus: true, deadmanHeld: true);
        Check(evIoUncfg.State == SafetyBannerState.StaleTelemetry && evIoUncfg.MotionLocked && evIoUncfg.Reason == "IO_UNCONFIGURED");

        // CODE MAJOR-1: Invalid enum freshness (99) MUST fail-closed UnknownDisconnected, NEVER SafeReady
        var evBadEnum1 = guard.Evaluate((ConnectionFreshnessState)99, in snapOk, isJogging: false, windowHasFocus: true, deadmanHeld: true);
        Check(evBadEnum1.State == SafetyBannerState.UnknownDisconnected && evBadEnum1.MotionLocked, $"Invalid freshness enum fail-open: {evBadEnum1}");
        var snapBadEnum = snapOk with { Freshness = (ConnectionFreshnessState)99 };
        var evBadEnum2 = guard.Evaluate(ConnectionFreshnessState.ConnectedFresh, in snapBadEnum, isJogging: false, windowHasFocus: true, deadmanHeld: true);
        Check(evBadEnum2.State == SafetyBannerState.UnknownDisconnected && evBadEnum2.MotionLocked, $"Invalid snapshot freshness enum fail-open: {evBadEnum2}");

        // CODE MAJOR-1: All safety-lock flags in TelemetrySnapshotV11 must return FaultOrEstop + MotionLocked
        var snapFull = cli.PollTelemetrySnapshot(includeWave78: true);
        Check(snapFull.Wave7 is not null && snapFull.Wave8 is not null && snapFull.BurstStatus is not null);
        var faultSnapshots = new (string Label, TelemetrySnapshotV11 Snap)[]
        {
            ("DriveFaultPinActive", snapFull with { IoState = snapFull.IoState! with { DriveFaultActive = false, DriveFaultLatched = false, DriveFaultPinActive = true } }),
            ("SafetyVerdict=REJECT", snapFull with { IoState = snapFull.IoState! with { SafetyVerdict = "REJECT" } }),
            ("SafetyVerdict=UNKNOWN", snapFull with { IoState = snapFull.IoState! with { SafetyVerdict = "UNKNOWN" } }),
            ("BurstStatus.FAULTED", snapFull with { BurstStatus = snapFull.BurstStatus! with { OrchestratorState = "FAULTED" } }),
            ("WeldState.FAULT_LATCHED", snapFull with { WeldState = snapFull.WeldState! with { WeldState = "FAULT_LATCHED" } }),
            ("BurstWeldState.FAULT_LATCHED", snapFull with { BurstWeldState = new BurstWeldStateDto(true, true, "r1", "FAULT_LATCHED", "ARC_LOSS", false, false, false, false, true, false, "j1", 5000, 20, 160, 12) }),
            ("Wave7.PayloadCorrupt", snapFull with { Wave7 = snapFull.Wave7! with { PayloadCorrupt = true } }),
            ("Wave7.!PayloadGateOk", snapFull with { Wave7 = snapFull.Wave7! with { PayloadGateOk = false } }),
            ("Wave7.!UserSafClosed", snapFull with { Wave7 = snapFull.Wave7! with { UserSafClosed = false } }),
            ("Wave8.LogbookCorrupt", snapFull with { Wave8 = snapFull.Wave8! with { LogbookCorrupt = true } }),
            ("Wave8.RobStopLatched", snapFull with { Wave8 = snapFull.Wave8! with { RobStopLatched = true } }),
            ("Wave8.SubmitHasConflict", snapFull with { Wave8 = snapFull.Wave8! with { SubmitHasConflict = true } }),
            ("Wave8.BeadRejectLatched", snapFull with { Wave8 = snapFull.Wave8! with { BeadRejectLatched = true } }),
            ("Wave8.Cia402NotOpEnabled", snapFull with { Wave8 = snapFull.Wave8! with { Cia402Armed = true, Cia402OperationEnabled = false } })
        };
        foreach (var (lbl, fs) in faultSnapshots)
        {
            var evF = guard.Evaluate(ConnectionFreshnessState.ConnectedFresh, in fs, isJogging: false, windowHasFocus: true, deadmanHeld: true);
            Check(evF.State == SafetyBannerState.FaultOrEstop && evF.MotionLocked, $"Fault flag '{lbl}' did not lock motion: {evF}");
        }

        // CODE BLOCKER-2: SuddenDisconnect with REAL () => cli.SendJogStop() AND throwing callback must update LastEvaluation BEFORE invoking & never throw
        var sw = Stopwatch.StartNew();
        srv.Faults.Inject(MockFaultScenario.SuddenDisconnect);
        var snapLost = cli.PollTelemetrySnapshot();
        var evLost = guard.Evaluate(cli.Freshness, in snapLost, isJogging: true, windowHasFocus: true, deadmanHeld: true, () => { jogStops++; cli.SendJogStop(); });
        sw.Stop();
        Check(evLost.State == SafetyBannerState.UnknownDisconnected && evLost.MotionLocked && evLost.MustSendJogStop &&
              guard.LastEvaluation == evLost && jogStops == 2 && sw.ElapsedMilliseconds <= SafetyBannerGuard.MaxDisconnectReactionMs,
              $"F058 disconnect guard took {sw.ElapsedMilliseconds}ms");

        // Throwing dispatchJogStop in Evaluate & EvaluateDisconnectEvent must still update LastEvaluation first and never crash
        _ = guard.Evaluate(ConnectionFreshnessState.ConnectedFresh, in snapFull, isJogging: false, windowHasFocus: true, deadmanHeld: true);
        Check(guard.LastEvaluation.State == SafetyBannerState.SafeReady);
        SafetyBannerEvaluation? seenInsideCb = null;
        var evThrow1 = guard.Evaluate(ConnectionFreshnessState.Disconnected, in snapLost, isJogging: true, windowHasFocus: true, deadmanHeld: true,
            () => { seenInsideCb = guard.LastEvaluation; throw new IOException("wire dead"); });
        Check(evThrow1.State == SafetyBannerState.UnknownDisconnected && evThrow1.MotionLocked &&
              seenInsideCb is { State: SafetyBannerState.UnknownDisconnected, MotionLocked: true } && guard.LastEvaluation == evThrow1);
        _ = guard.Evaluate(ConnectionFreshnessState.ConnectedFresh, in snapFull, isJogging: false, windowHasFocus: true, deadmanHeld: true);
        SafetyBannerEvaluation? seenInsideCb2 = null;
        var evThrow2 = guard.EvaluateDisconnectEvent(wasJogging: true,
            () => { seenInsideCb2 = guard.LastEvaluation; throw new IOException("wire dead"); });
        Check(evThrow2.State == SafetyBannerState.UnknownDisconnected && evThrow2.MotionLocked &&
              seenInsideCb2 is { State: SafetyBannerState.UnknownDisconnected, MotionLocked: true } && guard.LastEvaluation == evThrow2);

        // MINOR-1 & MINOR-2: StaleTelemetry snapshot with null Status reports TELEMETRY_STALE; invalid ScenePickKind throws
        var staleSnap = snapFull with { Freshness = ConnectionFreshnessState.StaleTelemetry, Status = null, IoState = null };
        var evStale = guard.Evaluate(ConnectionFreshnessState.StaleTelemetry, in staleSnap, isJogging: false, windowHasFocus: true, deadmanHeld: true);
        Check(evStale.State == SafetyBannerState.StaleTelemetry && evStale.MotionLocked && evStale.Reason == "TELEMETRY_STALE",
            $"Expected TELEMETRY_STALE reason, got {evStale.Reason}");
        bool badPickThrew = false;
        try { _ = new ScenePickEventArgs("n1", (ScenePickKind)99, Vec3d.Zero, new Vec3d(0, 0, 1)); } catch (ArgumentOutOfRangeException) { badPickThrew = true; }
        Check(badPickThrew, "Invalid ScenePickKind must throw ArgumentOutOfRangeException");
    }

    private sealed class TestShellHost : IShellHost
    {
        private readonly List<TechPackDescriptor> _packs = [];
        public IShellRouteRegistry RouteRegistry { get; } = new InMemoryShellRouteRegistry();
        public ITwoStepSafetyPrompt SafetyPrompt { get; } = new FailClosedTwoStepSafetyPrompt((_, _) => ValueTask.FromResult((true, true)));
        public HmiUserRole CurrentRole => HmiUserRole.Expert;
        public CellOperatingMode CurrentMode => CellOperatingMode.ManualT1;
        public ConnectionFreshnessState ConnectionFreshness => ConnectionFreshnessState.ConnectedFresh;
        public IReadOnlyList<TechPackDescriptor> LoadedTechPacks => _packs;
        public void RegisterTechPack(ITechPack pack, IReadOnlyCollection<string>? caps = null)
        {
            if (caps is not null && pack.Descriptor.RequiredIpcCapabilities.Any(c => !caps.Contains(c)))
                throw new InvalidOperationException("Missing required IPC capability.");
            pack.RegisterRoutes(RouteRegistry); _packs.Add(pack.Descriptor);
        }
        public bool NavigateTo(string routeId) => RouteRegistry.TryGetRoute(routeId, out var r) && CurrentRole >= r!.MinRole;
    }

    private sealed class TestWeldTechPack : ITechPack
    {
        public TechPackDescriptor Descriptor => new("tech.weld", "Welding", "0.1.0", ["ipc/1.1"], HmiUserRole.Expert);
        public void RegisterRoutes(IShellRouteRegistry routes) => routes.RegisterRoute(new("weld.recipes", "Recipes", "Weld", HmiUserRole.Expert));
        public void OnTelemetryTick(in TelemetrySnapshotV11 snapshot, Scene3DFrameBuilder sceneOverlay)
            => sceneOverlay.AddWeldSeamTrail(new("s1", "base", [new Vec3d(0, 0, 0), new Vec3d(100, 0, 0)], snapshot.Freshness == ConnectionFreshnessState.ConnectedFresh, "node_weld_1"));
        public ValueTask OnEmergencyOrModeChangeAsync(CellOperatingMode newMode, CancellationToken ct) => ValueTask.CompletedTask;
    }

    private sealed class TestViewportAdapter : IScene3DViewportAdapter
    {
        public int SyncedFrames; public string? HighlightedNode;
        public event EventHandler<ScenePickEventArgs>? EntityPicked;
        public void SyncSceneGraph(in ImmutableSceneGraphSnapshot graph) => SyncedFrames++;
        public void SetHighlightSpan(in SourceSpanDto activeSpan) => HighlightedNode = activeSpan.NodeId;
        public void RaisePick(ScenePickEventArgs args) => EntityPicked?.Invoke(this, args);
    }
}
