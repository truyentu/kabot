using System.IO;
using System.Runtime.ExceptionServices;
using System.Text.Json.Nodes;
using System.Windows.Media.Media3D;
using System.Windows.Threading;
using RobotController.UI.Hmi.Bridge;
using RobotController.UI.Hmi.Diagnostics;
using RobotController.UI.Hmi.Foundation;
using RobotController.UI.Hmi.RuntimeDiag;
using RobotController.UI.Hmi.Service;
using RobotController.UI.Hmi.Shell;
using RobotController.UI.Hmi.TechPacks;
using RobotController.UI.Hmi.Viewport3D;
using RobotController.UI.Hmi.Welding;
using RobotHmi.Abstractions;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

namespace RobotController.Tests.Hmi.TechPacks;

public sealed class Kuka3DAndTechPacksTests
{
    private static void RunSta(Action action)
    {
        Exception? failure = null;
        var thread = new Thread(() =>
        {
            try { action(); }
            catch (Exception ex) { failure = ex; }
            finally { Dispatcher.CurrentDispatcher.InvokeShutdown(); }
        });
        thread.SetApartmentState(ApartmentState.STA);
        thread.Start();
        Assert.True(thread.Join(TimeSpan.FromSeconds(25)), "STA test thread timed out.");
        if (failure is not null) ExceptionDispatchInfo.Capture(failure).Throw();
    }

    private static RobotKinematicsModel3D BuildSyntheticNdofModel(string name, int armDof, int trackDof, int posDof)
    {
        var joints = new List<JointSpec3D>();
        for (int i = 0; i < armDof; i++)
        {
            bool prismatic = name.Contains("gantry", StringComparison.OrdinalIgnoreCase) && i < 3;
            joints.Add(new JointSpec3D(
                $"J{i + 1}",
                prismatic ? JointMotionKind.Prismatic : JointMotionKind.Revolute,
                ExternalAxisRole.Arm,
                0.0,
                prismatic ? -1.0 : -Math.PI,
                prismatic ? 1.0 : Math.PI,
                null,
                new UrdfJointParams(new Vec3d(i * 100.0, 0, 200.0), Vec3d.Zero, new Vec3d(0, 0, 1), 1.0)));
        }
        for (int t = 0; t < trackDof; t++)
        {
            joints.Add(new JointSpec3D(
                $"E{t + 1}",
                JointMotionKind.Prismatic,
                ExternalAxisRole.Track,
                0.0, -2.0, 2.0, null,
                new UrdfJointParams(new Vec3d(0, 0, 0), Vec3d.Zero, new Vec3d(1, 0, 0), 1.0)));
        }
        for (int p = 0; p < posDof; p++)
        {
            joints.Add(new JointSpec3D(
                $"E{trackDof + p + 1}",
                JointMotionKind.Revolute,
                ExternalAxisRole.Positioner,
                0.0, -Math.PI, Math.PI, null,
                new UrdfJointParams(new Vec3d(0, 0, 100.0), Vec3d.Zero, new Vec3d(0, 1, 0), 1.0)));
        }
        var posCfg = posDof > 0
            ? new PositionerConfig3D(true, new Vec3d(800, 0, 0), Vec3d.Zero, new Vec3d(0, 0, 50), Vec3d.Zero, RigidTransform3d.Identity)
            : PositionerConfig3D.Empty;
        return new RobotKinematicsModel3D(
            name, KinematicsConventionKind.UrdfNdof, armDof, trackDof + posDof, trackDof,
            new Vec3d(0, 0, 80), Vec3d.Zero, new Vec3d(0, 0, 120), Vec3d.Zero, posCfg, joints);
    }

    private static TelemetrySnapshotV11 MakeFreshSnapshot(
        CellOperatingMode mode,
        int activeJoints,
        double[] qSi,
        ushort mask11,
        bool isHomed = true,
        bool arcOn = false,
        bool beadRejectLatched = false,
        SourceSpanDto? activeSpan = null,
        HmiUserRoleWire role = HmiUserRoleWire.Expert)
    {
        var status = new StatusSnapshotDto(true, isHomed, 1.0, "IDLE", IpcCodec.ToWireString(mode), "IDLE", "", 0, 0, 0, 0);
        var burst = new BurstStatusExtensionDto(
            activeSpan ?? SourceSpanDto.Empty, "HIDDEN", "IDLE", "GO", true, false, false, false, false, false, false, false, "", role);
        var io = new IoStateSnapshotDto(true, isHomed, false, false, false, 10UL, "ACCEPT", 0);
        var jp = new JointPositionsDto(
            [.. qSi.Take(Math.Min(6, qSi.Length))],
            new double[Math.Min(6, qSi.Length)],
            "torch_1", "world", [500, 0, 600], [0, 0, 0],
            activeJoints, activeJoints, mask11, qSi, new double[qSi.Length]);
        var weld = new WeldStateSnapshotDto(
            true, true, "r1", "IDLE", "", "NONE", 0, 0,
            arcOn, arcOn, false, true, false, false, true, "job1", "", 1000UL,
            6000, 21, 180, 12, 6000, 21, 180);
        var w8 = new Wave8CellOpsStateDto(
            true, true, true, false, 0, 0, 0, 0, 0, 1, "", "",
            "IDLE", 0, false, "NONE", false, 0, 0, 0,
            false, "SWITCHED_ON", 0, 0, false, false,
            "windows", false, false, true, 1, 100, 1000, 2000,
            beadRejectLatched, beadRejectLatched ? "proposal" : "none", beadRejectLatched,
            beadRejectLatched ? "bp_1" : "", "seam_1", "wp_1",
            beadRejectLatched ? "REJECT_DEFECT" : "NONE", false, beadRejectLatched ? "UNDERCUT" : "NONE",
            0, 0, 0.95, "", "MACHINE_TEND_PICK_PLACE", "IDLE", false, false, 0, 0);
        return new TelemetrySnapshotV11(
            IpcCodec.SchemaV11, 1UL, 1UL, 1000L, ConnectionFreshnessState.ConnectedFresh,
            mode, status, burst, io, jp, weld, null, null, w8, false);
    }

    [Fact]
    public void ToWpfMatrix3D_MatchesRigidTransform3d_Exactly()
    {
        var tf = RigidTransform3d.FromXyzRpy(new Vec3d(125.5, -42.25, 310.0), new Vec3d(0.3, -0.5, 1.1));
        var p = new Vec3d(12.0, -34.5, 56.25);
        var expected = tf.TransformPoint(p);
        var wpfMat = HelixScene3DViewportAdapter.ToWpfMatrix3D(in tf);
        var actual = wpfMat.Transform(new Point3D(p.X, p.Y, p.Z));

        Assert.InRange(Math.Abs(actual.X - expected.X), 0.0, 1e-9);
        Assert.InRange(Math.Abs(actual.Y - expected.Y), 0.0, 1e-9);
        Assert.InRange(Math.Abs(actual.Z - expected.Z), 0.0, 1e-9);
    }

    [Fact]
    public void HelixScene3DViewportAdapter_RendersNdof4To9_ObbsSeamsEnvelopes_HighlightAndPick()
    {
        RunSta(() =>
        {
            var adapter = new HelixScene3DViewportAdapter();
            var builder = new Scene3DFrameBuilder();

            // Verify 4-DOF SCARA, 5-DOF Gantry, 7R Cobot, and 9-DOF Workcell (6R + Track + 2R Positioner)
            var configs = new[]
            {
                ("scara_4dof", 4, 0, 0),
                ("gantry_5dof", 5, 0, 0),
                ("cobot_7r", 7, 0, 0),
                ("workcell_9dof", 6, 1, 2)
            };

            foreach (var (name, arm, trk, pos) in configs)
            {
                var model = BuildSyntheticNdofModel(name, arm, trk, pos);
                var q = new double[arm + trk + pos];
                q[0] = 0.25;
                var fk = NdofKinematics3D.ComputeFk(model, q);
                builder.ClearOverlays();
                builder.SetRobotState(model, fk);

                var zoneObb = SceneObbParser.BuildWorkspaceZoneObb(
                    1, "INSIDE_STOP", new Vec3d(600, 0, 300), Vec3d.Zero, new Vec3d(-100, -100, -100), new Vec3d(100, 100, 100), isViolation: true);
                string worldJson = """
                {
                  "schema_version":"world-snapshot/0.1",
                  "ts_ns":1000000,
                  "scene_revision":7,
                  "units":{"length":"mm","angle":"rad"},
                  "frames":[],
                  "obstacles":[
                    {"obstacle_id":"fixture_1","frame_id":"base","kind":"fixture","center_mm":[400,200,150],"half_extents_mm":[80,60,40],"quat_wxyz":[1,0,0,0]}
                  ]
                }
                """;
                var worldObbs = SceneObbParser.ParseWorldSnapshotObbsFromJson(worldJson, out ulong rev);
                Assert.Equal(7UL, rev);
                builder.AddObb(zoneObb);
                builder.AddObbs(worldObbs);
                builder.AddWeldSeamTrail(new WeldSeamTrail3D(
                    "seam_a", "base", [new Vec3d(300, 0, 200), new Vec3d(450, 0, 200)], ArcActive: true, SourceSpanNodeId: "krl_line_12"));
                builder.AddAllowedPoseEnvelope(new AllowedPoseEnvelopeDto(
                    "env_1", "base", new Vec3d(400, 0, 250), new Vec3d(25, 25, 15), Mat3d.Identity, new Vec3d(0.05, 0.05, 0.1)));

                var snap = builder.BuildDiffSnapshot(rev, 1234L);
                adapter.SyncSceneGraph(in snap);

                int expectedRobotNodes = arm + trk + pos + 2 + (pos > 0 ? 1 : 0); // joints + flange + tcp + optional workpiece
                Assert.Equal(expectedRobotNodes + 4, adapter.RenderedNodeCount); // + 2 obbs + 1 seam + 1 envelope
                Assert.Equal(2, adapter.SyncedObbCount);
                Assert.Equal(1, adapter.SyncedSeamCount);
                Assert.Equal(1, adapter.SyncedEnvelopeCount);
            }

            // Highlight span sync & EntityPicked event
            var span = new SourceSpanDto(1, 12, 1, SourceDialectKind.KrlSrc, SourceSpanDto.FlagInsideSeam, "krl_line_12");
            adapter.SetHighlightSpan(in span);
            Assert.Contains("seam:seam_a", adapter.HighlightedNodeIds);

            ScenePickEventArgs? picked = null;
            adapter.EntityPicked += (_, args) => picked = args;
            Assert.True(adapter.DispatchPickForNode("seam:seam_a", new Vec3d(350, 0, 200), new Vec3d(0, 0, 1), 0));
            Assert.NotNull(picked);
            Assert.Equal(ScenePickKind.WeldSeam, picked!.PickKind);
            Assert.Equal("krl_line_12", picked.SourceSpan?.NodeId);

            // Fail-closed reject non-finite or unknown node picks
            Assert.False(adapter.DispatchPickForNode("seam:seam_a", new Vec3d(double.NaN, 0, 0), new Vec3d(0, 0, 1)));
            Assert.False(adapter.DispatchPickForNode("missing_node", new Vec3d(0, 0, 0), new Vec3d(0, 0, 1)));
        });
    }

    [Fact]
    public async Task KukaShellHost_AndThreeTechPacks_EnforceCapabilitiesRbacT1PromptAndSingleShotRework()
    {
        bool approvePrompt = false;
        bool checkPrompt = false;
        var prompt = new FailClosedTwoStepSafetyPrompt((req, ct) => ValueTask.FromResult((approvePrompt, checkPrompt)));
        var host = new KukaShellHost(safetyPrompt: prompt);

        var vision = new Vision6DTechPack();
        var cad = new CadMultiSeamTechPack();
        var bead = new BeadQaTechPack();

        // Fail-closed: missing capabilities rejected
        Assert.Throws<InvalidOperationException>(() => host.RegisterTechPack(vision, ["LOCATE_WORKPIECE_6D"]));

        // Register all 3 TechPacks with negotiated capabilities
        host.RegisterTechPack(vision, KukaShellHost.DefaultIpcV11Capabilities);
        host.RegisterTechPack(cad, KukaShellHost.DefaultIpcV11Capabilities);
        host.RegisterTechPack(bead, KukaShellHost.DefaultIpcV11Capabilities);
        Assert.Equal(3, host.LoadedTechPacks.Count);
        Assert.Equal(6, host.RouteRegistry.Routes.Count);

        // Duplicate pack rejected
        Assert.Throws<InvalidOperationException>(() => host.RegisterTechPack(new Vision6DTechPack(), KukaShellHost.DefaultIpcV11Capabilities));

        // Disconnected: T1-required route blocked fail-closed
        Assert.False(host.NavigateTo(Vision6DTechPack.RouteEnvelope));

        // Fresh T1 tick + Expert role -> T1 routes unlocked
        var model6 = BuildSyntheticNdofModel("kr6", 6, 0, 0);
        vision.UpdateLocatedPose(new AllowedPoseEnvelopeDto("env_v6d", "base", new Vec3d(400, 0, 300), new Vec3d(20, 20, 10), Mat3d.Identity, new Vec3d(0.05, 0.05, 0.05)));
        cad.SetExtractedSeams([new WeldSeamTrail3D("s1", "base", [new Vec3d(300, 0, 200), new Vec3d(360, 0, 200)], false, "node_s1")]);
        var t1Snap = MakeFreshSnapshot(CellOperatingMode.ManualT1, 6, new double[6], 0, isHomed: true, role: HmiUserRoleWire.Expert);
        var graph = await host.ProcessTelemetryTickAsync(t1Snap, model6);
        Assert.Equal(SafetyBannerState.SafeReady, host.LastSafetyBanner.State);
        Assert.Single(graph.PoseEnvelopes);
        Assert.Single(graph.WeldSeamTrails);
        Assert.True(host.NavigateTo(Vision6DTechPack.RouteEnvelope));

        // Operator role blocked from Expert route
        host.SetRole(HmiUserRole.Operator);
        Assert.False(host.NavigateTo(Vision6DTechPack.RouteEnvelope));
        host.SetRole(HmiUserRole.Expert);

        // Bead QA single-shot rework cap (<= 1 pass)
        Assert.True(bead.CanRequestSingleShotRework);
        Assert.True(bead.TryConsumeSingleShotRework());
        Assert.Equal(1, bead.ReworkPassesUsed);
        Assert.False(bead.CanRequestSingleShotRework);
        Assert.False(bead.TryConsumeSingleShotRework()); // 2nd pass strictly forbidden!

        // Two-step T1 prompt checks with InMemoryMockTransport
        using var tr = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var client = new ZmtpIpcV11Client(tr, staleTimeoutMs: 250);
        client.Connect("inmem://rep", "inmem://pub", 1000, IpcCodec.SchemaV11);

        // Prompt denied without checkmark
        approvePrompt = true; checkPrompt = false;
        var freezeNoCheck = await vision.FreezeTemplateWithTwoStepPromptAsync(host, client, "tpl_1");
        Assert.False(freezeNoCheck.Ok);
        Assert.Equal("CHECKMARK_REQUIRED", freezeNoCheck.Reason);

        var cadNoCheck = await cad.ApprovePlanWithTwoStepPromptAsync(host, client, "job_ms1");
        Assert.False(cadNoCheck.Ok);
        Assert.Equal("CHECKMARK_REQUIRED", cadNoCheck.Reason);

        // Mode switch to AUTO blocks T1-required prompts fail-closed and clears Vision6D proposal
        var autoSnap = MakeFreshSnapshot(CellOperatingMode.Auto, 6, new double[6], 0, isHomed: true, role: HmiUserRoleWire.Expert);
        await host.ProcessTelemetryTickAsync(autoSnap, model6);
        Assert.False(vision.HasActiveProposal);
        Assert.False(bead.CanRequestSingleShotRework);
        vision.UpdateLocatedPose(new AllowedPoseEnvelopeDto("env_v6d_2", "base", new Vec3d(400, 0, 300), new Vec3d(20, 20, 10), Mat3d.Identity, new Vec3d(0.05, 0.05, 0.05)));
        approvePrompt = true; checkPrompt = true;
        var freezeAuto = await vision.FreezeTemplateWithTwoStepPromptAsync(host, client, "tpl_1");
        Assert.False(freezeAuto.Ok);
        Assert.Equal("T1_MODE_REQUIRED", freezeAuto.Reason);

        bead.LatchDefectReject();
        var beadAuto = await bead.AckBeadRejectWithTwoStepPromptAsync(host, client);
        Assert.False(beadAuto.Ok);
        Assert.Equal("T1_MODE_REQUIRED", beadAuto.Reason);

        // E-stop in T1 must keep BeadQaTechPack CanRequestSingleShotRework=false and clear Vision6D proposal
        var estopIo = new IoStateSnapshotDto(true, true, true, false, false, 11UL, "REJECT", 1);
        var estopSnap = t1Snap with { IoState = estopIo };
        await host.ProcessTelemetryTickAsync(estopSnap, model6);
        Assert.False(bead.CanRequestSingleShotRework);
        Assert.False(vision.HasActiveProposal);

        // F058 Disconnect clears overlays AND robot:* nodes and locks motion
        var discSnap = t1Snap with { Freshness = ConnectionFreshnessState.Disconnected };
        var discGraph = await host.ProcessTelemetryTickAsync(discSnap, model6);
        Assert.Equal(SafetyBannerState.UnknownDisconnected, host.LastSafetyBanner.State);
        Assert.True(host.LastSafetyBanner.MotionLocked);
        Assert.Empty(discGraph.PoseEnvelopes);
        Assert.Empty(discGraph.WeldSeamTrails);
        Assert.DoesNotContain(discGraph.Nodes, n => n.NodeId.StartsWith("robot:", StringComparison.Ordinal));
        Assert.False(bead.CanRequestSingleShotRework);
        Assert.Null(host.ActiveRouteId);
    }

    [Fact]
    public async Task R3Fix2_SingleFrame3DPickAndHighlight_TechPackHappyPathAndToctou_AndShellViewModelParity()
    {
        // 1) Single-frame & transform-changed Pick/Highlight regression (Spec BLOCKER-3 / Code MAJOR-2)
        RunSta(() =>
        {
            using var adapter = new HelixScene3DViewportAdapter();
            var builder = new Scene3DFrameBuilder();
            var model = BuildSyntheticNdofModel("kr6", 6, 0, 0);
            var fk1 = NdofKinematics3D.ComputeFk(model, new double[6]);
            builder.SetRobotState(model, fk1);
            builder.AddWeldSeamTrail(new WeldSeamTrail3D("s_single", "base", [new Vec3d(200, 0, 100), new Vec3d(300, 0, 100)], false, "span_1"));
            var snap1 = builder.BuildDiffSnapshot(1, 100);
            adapter.SyncSceneGraph(in snap1);

            var span = new SourceSpanDto(1, 5, 1, SourceDialectKind.KrlSrc, SourceSpanDto.FlagInsideSeam, "span_1");
            adapter.SetHighlightSpan(in span);
            Assert.Contains("seam:s_single", adapter.HighlightedNodeIds);
            Assert.True(adapter.DispatchPickForNode("seam:s_single", new Vec3d(250, 0, 100), new Vec3d(0, 0, 1)));
            Assert.True(adapter.DispatchPickForNode("robot:tcp", new Vec3d(100, 0, 100), new Vec3d(0, 0, 1)));

            // Move joint 0 -> ChangedNodeIds updates robot:tcp in-place and must stay pickable
            var fk2 = NdofKinematics3D.ComputeFk(model, [0.4, 0, 0, 0, 0, 0]);
            builder.SetRobotState(model, fk2);
            var snap2 = builder.BuildDiffSnapshot(2, 200);
            adapter.SyncSceneGraph(in snap2);
            Assert.True(adapter.DispatchPickForNode("robot:tcp", new Vec3d(120, 10, 100), new Vec3d(0, 0, 1)));
        });

        // 2) TechPack TOCTOU & unlatched bead-ack guards + SmartHMI ViewModel parity (AxisRows, Identity, Service, PRO_IP, CAS)
        var tcsPrompt = new TaskCompletionSource<(bool, bool)>();
        var toctouHost = new KukaShellHost(safetyPrompt: new FailClosedTwoStepSafetyPrompt((_, _) => new ValueTask<(bool, bool)>(tcsPrompt.Task)));
        var v6d = new Vision6DTechPack();
        var bead = new BeadQaTechPack();
        toctouHost.RegisterTechPack(v6d, KukaShellHost.DefaultIpcV11Capabilities);
        toctouHost.RegisterTechPack(bead, KukaShellHost.DefaultIpcV11Capabilities);
        var freshT1 = MakeFreshSnapshot(CellOperatingMode.ManualT1, 6, new double[6], 0, role: HmiUserRoleWire.Expert);
        await toctouHost.ProcessTelemetryTickAsync(freshT1);
        v6d.UpdateLocatedPose(new AllowedPoseEnvelopeDto("env_t", "base", new Vec3d(400, 0, 300), new Vec3d(20, 20, 10), Mat3d.Identity, new Vec3d(0.05, 0.05, 0.05)));

        using var tr = new InMemoryMockTransport(new MockServerOptions(StartHomed: true, ActiveJoints: 5, ArmDof: 5, JointKindMask11: 0b00111));
        using var ipc = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250);
        Assert.True(await ipc.ConnectAsync("inmem://rep", "inmem://pub"));
        Assert.NotNull(await ipc.GetStatusAsync());

        // Start prompt in T1, then switch mode to AUTO before prompt resolves -> TOCTOU rejected
        var freezeTask = v6d.FreezeTemplateWithTwoStepPromptAsync(toctouHost, ipc.Client, "tpl_toctou").AsTask();
        await toctouHost.ProcessTelemetryTickAsync(MakeFreshSnapshot(CellOperatingMode.Auto, 6, new double[6], 0, role: HmiUserRoleWire.Expert));
        tcsPrompt.SetResult((true, true));
        var freezeRes = await freezeTask;
        Assert.False(freezeRes.Ok);
        Assert.Equal("CONTEXT_CHANGED_AFTER_PROMPT", freezeRes.Reason);

        // Unlatched bead ack rejected (cannot reset single-shot rework budget without defect latch)
        var unlatchedAck = await bead.AckBeadRejectWithTwoStepPromptAsync(toctouHost, ipc.Client);
        Assert.False(unlatchedAck.Ok);
        Assert.Equal("NO_BEAD_REJECT_LATCHED", unlatchedAck.Reason);

        // SmartHMI Shell + Service + Monitor + Translator parity (5-DOF Gantry PPPRR -> mm/deg/"—", [SIM], PRO_IP_READ, INTERRUPTS_READ, CAS reject)
        string ws = Path.Combine(Path.GetTempPath(), $"kuka_parity_{Guid.NewGuid():N}");
        Directory.CreateDirectory(ws);
        var opts = new HmiLaunchOptions(HmiMode.Approved, HmiBackendKind.CoreSim, ws, "inmem://rep", "inmem://pub");
        using var session = new HmiSessionContext(ipc, opts, a => a());
        await session.ConnectAsync();
        await session.Runtime.SyncAsync();
        using var shell = new HmiShellViewModel(session, opts);
        Assert.Equal("[SIM]", shell.Identity);
        Assert.Equal("A1 [mm]", shell.AxisRows[0][0]);
        Assert.Equal("A4 [deg]", shell.AxisRows[3][0]);
        Assert.Equal("—", shell.AxisRows[5][1]); // Slot 6 unconfigured on 5-DOF Gantry -> "—"
        Assert.Equal("—", shell.AxisRows[7][1]);

        // Translator schema aliases & strict CAS validation
        var proIp = await ipc.SendHmiRequestAsync("HMI_SIM", new { op = "PRO_IP_READ" });
        Assert.True(proIp!.Payload.GetProperty("success").GetBoolean());
        Assert.True(proIp.Payload.TryGetProperty("pro_ip", out _));
        var ints = await ipc.SendHmiRequestAsync("HMI_SIM", new { op = "INTERRUPTS_READ" });
        Assert.True(ints!.Payload.GetProperty("success").GetBoolean());
        Assert.True(ints.Payload.TryGetProperty("interrupts", out _));
        var sub = await ipc.SendHmiRequestAsync("HMI_SIM", new { op = "SUBMIT_MGR_SYNC" });
        Assert.True(sub!.Payload.TryGetProperty("state", out _) && sub.Payload.TryGetProperty("rob_stop", out _));
        // Invalid CAS revision type must fail closed (no silent omission!)
        var badCas = await ipc.SendHmiRequestAsync("HMI_SIM", new { op = "WELD_RECIPE_UPSERT", slot = 1, expected_revision = -1 });
        Assert.False(badCas!.Payload.GetProperty("success").GetBoolean());
        // Path traversal backup_id rejected fail-closed
        var badBk = await ipc.SendHmiRequestAsync("HMI_SIM", new { op = "BACKUP_CREATE", backup_id = "../escape" });
        Assert.False(badBk!.Payload.GetProperty("success").GetBoolean());
        // ServiceWorkspaceViewModel recognizes SimulatedDrive (not locked to FirmwareSimulator)
        using var svcVm = new ServiceWorkspaceViewModel(session);
        Assert.DoesNotContain("FirmwareSimulator", svcVm.Notice ?? "");
        // CiA-402 without hardware_validated=true MUST stay [UNVALIDATED — CiA-402], only [HW — CiA-402] when hardware_validated=true
        Assert.Equal("[UNVALIDATED — CiA-402]", KukaBackendAndAxisProjection.FormatBackendBadge(KukaBackendAndAxisProjection.ResolveBackendKind("CiA402Drive"), hardwareValidated: false));
        Assert.Equal("[HW — CiA-402]", KukaBackendAndAxisProjection.FormatBackendBadge(KukaBackendAndAxisProjection.ResolveBackendKind("CiA402Drive"), hardwareValidated: true));
    }

    private static Task RunStaAsync(Func<Task> action)
    {
        var tcs = new TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously);
        var thread = new Thread(() =>
        {
            Exception? captured = null;
            try
            {
                var disp = Dispatcher.CurrentDispatcher;
                SynchronizationContext.SetSynchronizationContext(new DispatcherSynchronizationContext(disp));
                var frame = new DispatcherFrame();
                _ = RunBodyAsync();
                if (frame.Continue) Dispatcher.PushFrame(frame);
                disp.InvokeShutdown();

                async Task RunBodyAsync()
                {
                    try { await action(); }
                    catch (Exception ex) { captured = ex; }
                    finally { frame.Continue = false; }
                }
            }
            catch (Exception ex) { captured ??= ex; }
            finally
            {
                if (captured is not null) tcs.TrySetException(captured);
                else tcs.TrySetResult();
            }
        })
        { IsBackground = true };
        thread.SetApartmentState(ApartmentState.STA);
        thread.Start();
        return tcs.Task;
    }

    [Fact]
    public Task HmiShellViewModel_WiresTechPackHostWithThreeCommercialPacks()
    {
        return RunStaAsync(async () =>
        {
            string ws = Path.Combine(Path.GetTempPath(), $"kuka_shell_tp_{Guid.NewGuid():N}");
            Directory.CreateDirectory(ws);
            // B24-DEBT-03 #3 closed: disconnected shell stays fail-closed (0 TechPacks until HELLO negotiates capabilities).
            using (var offlineIpc = new DisconnectedBootstrapIpcClient())
            {
                var optsOff = new HmiLaunchOptions(HmiMode.Approved, HmiBackendKind.CoreSim, ws, "tcp://127.0.0.1:5555", "tcp://127.0.0.1:5556");
                using var offSession = new HmiSessionContext(offlineIpc, optsOff, a => a());
                using var offVm = new HmiShellViewModel(offSession, optsOff);
                Assert.Empty(offVm.TechPackHost.LoadedTechPacks);
            }

            // Connected ipc/1.2 controller advertising full capabilities dynamically loads all 3 commercial TechPacks.
            using var tr = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
            using var adapter = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250);
            var opts = new HmiLaunchOptions(HmiMode.Approved, HmiBackendKind.CoreSim, ws, "inmem://rep", "inmem://pub");
            using var session = new HmiSessionContext(adapter, opts, a => a());
            using var vm = new HmiShellViewModel(session, opts);
            Assert.Empty(vm.TechPackHost.LoadedTechPacks);
            await session.ConnectAsync();
            Assert.Equal(3, vm.TechPackHost.LoadedTechPacks.Count);
            Assert.Contains(vm.TechPackHost.LoadedTechPacks, p => p.PackId == "kuka.techpack.vision6d");
            Assert.Contains(vm.TechPackHost.LoadedTechPacks, p => p.PackId == "kuka.techpack.cad-multiseam");
            Assert.Contains(vm.TechPackHost.LoadedTechPacks, p => p.PackId == "kuka.techpack.bead-qa");
            session.Disconnect();
            Assert.Empty(vm.TechPackHost.LoadedTechPacks);
        });
    }

    private sealed class TechPackHappyPathStubTransport : ISchemaNegotiableIpcTransport
    {
        public List<(string Type, string PayloadJson)> SentRequests { get; } = [];
        public bool IsConnected { get; private set; }
        public string SchemaVersion { get; set; } = IpcCodec.SchemaV11;
        public void Connect(string reqEndpoint, string subEndpoint, int timeoutMs = 2000) => IsConnected = true;
        public void Disconnect() => IsConnected = false;
        public void Dispose() => Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) { envelope = null; return false; }

        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 1500)
        {
            var pl = payload ?? new JsonObject();
            SentRequests.Add((type, pl.ToJsonString()));
            if (type == "HELLO")
                return new IpcEnvelopeDto(IpcCodec.SchemaV11, "HELLO_ACK", correlationId, 1000L, new JsonObject
                {
                    ["ok"] = true, ["negotiated_version"] = IpcCodec.SchemaV11, ["server_max_version"] = IpcCodec.SchemaV11,
                    ["client_version"] = IpcCodec.SchemaV11, ["supported_schemas"] = new JsonArray(IpcCodec.SchemaV10, IpcCodec.SchemaV11)
                });
            if (type == "FREEZE_SKILL_TEMPLATE")
            {
                string sha = new('1', 64);
                var tpl = new JsonObject
                {
                    ["schema"] = "skill-template/1.0", ["template_id"] = pl["template_id"]?.GetValue<string>() ?? "tpl_1",
                    ["status"] = "APPROVED_FROZEN", ["saved_revision"] = 2UL, ["approved_ts_ms"] = 123456L,
                    ["template_sha256"] = sha, ["skill_flow_canonical_sha256"] = sha, ["workpiece_frame_id"] = "wp_1",
                    ["approved_perception_model_hashes"] = new JsonArray(sha),
                    ["allowed_pose_envelope"] = new JsonObject { ["dx_max_mm"] = 15.0, ["dy_max_mm"] = 15.0, ["dz_max_mm"] = 10.0, ["droll_max_deg"] = 2.0, ["dpitch_max_deg"] = 2.0, ["dyaw_max_deg"] = 2.0 }
                };
                return new IpcEnvelopeDto(IpcCodec.SchemaV11, "SKILL_TEMPLATE_FROZEN", correlationId, 1001L, new JsonObject { ["ok"] = true, ["template"] = tpl });
            }
            if (type == "PLAN_MULTI_SEAM_WELD_JOB")
                return new IpcEnvelopeDto(IpcCodec.SchemaV11, "MULTI_SEAM_WELD_JOB_PLANNED", correlationId, 1002L, new JsonObject { ["ok"] = true, ["job_id"] = pl["job_id"]?.GetValue<string>() ?? "" });
            if (type == "ACK_AUTONOMY_BEAD_REJECT")
                return new IpcEnvelopeDto(IpcCodec.SchemaV11, "AUTONOMY_BEAD_REJECT_ACKED", correlationId, 1003L, new JsonObject { ["ok"] = true });
            return new IpcEnvelopeDto(IpcCodec.SchemaV11, "ERROR", correlationId, 1004L, new JsonObject { ["ok"] = false, ["error_code"] = "UNSUPPORTED_COMMAND" });
        }
    }

    [Fact]
    public async Task ThreeTechPacks_ApprovedTwoStepPrompt_HappyPathSendsVerifiedWirePayloadsAndResetsBeadLatch()
    {
        var prompt = new FailClosedTwoStepSafetyPrompt((_, _) => ValueTask.FromResult((true, true)));
        var host = new KukaShellHost(safetyPrompt: prompt);
        var vision = new Vision6DTechPack();
        var cad = new CadMultiSeamTechPack();
        var bead = new BeadQaTechPack();
        host.RegisterTechPack(vision, KukaShellHost.DefaultIpcV11Capabilities);
        host.RegisterTechPack(cad, KukaShellHost.DefaultIpcV11Capabilities);
        host.RegisterTechPack(bead, KukaShellHost.DefaultIpcV11Capabilities);

        var t1Snap = MakeFreshSnapshot(CellOperatingMode.ManualT1, 6, new double[6], 0, isHomed: true, role: HmiUserRoleWire.Expert);
        await host.ProcessTelemetryTickAsync(t1Snap);
        vision.UpdateLocatedPose(new AllowedPoseEnvelopeDto("env_hp", "wp_1", new Vec3d(400, 0, 300), new Vec3d(15, 15, 10), Mat3d.Identity, new Vec3d(0.03, 0.03, 0.03)));
        cad.SetExtractedSeams([new WeldSeamTrail3D("s_hp", "wp_1", [new Vec3d(300, 0, 200), new Vec3d(380, 0, 200)], false, "n_hp")]);

        using var stub = new TechPackHappyPathStubTransport();
        using var client = new ZmtpIpcV11Client(stub, staleTimeoutMs: 250);
        var hello = client.Connect("stub://rep", "stub://pub", 1000, IpcCodec.SchemaV11);
        Assert.Equal(IpcCodec.SchemaV11, hello.NegotiatedVersion);

        // 1) Vision6D happy-path FreezeTemplateWithTwoStepPromptAsync
        var frozen = await vision.FreezeTemplateWithTwoStepPromptAsync(host, client, "tpl_happy_1");
        Assert.True(frozen.Ok, frozen.Reason);
        Assert.Equal("FROZEN", frozen.Reason);
        Assert.NotNull(frozen.Record);
        Assert.Equal("APPROVED_FROZEN", frozen.Record!.Status);
        Assert.Contains(stub.SentRequests, r => r.Type == "FREEZE_SKILL_TEMPLATE" && r.PayloadJson.Contains("\"preview_3d_confirmed\":true") && r.PayloadJson.Contains("\"operator_freeze_confirmed\":true"));

        // 2) CadMultiSeam happy-path ApprovePlanWithTwoStepPromptAsync
        var planned = await cad.ApprovePlanWithTwoStepPromptAsync(host, client, "job_happy_1");
        Assert.True(planned.Ok, planned.Reason);
        Assert.Equal("PLANNED", planned.Reason);
        Assert.Contains(stub.SentRequests, r => r.Type == "PLAN_MULTI_SEAM_WELD_JOB" && r.PayloadJson.Contains("\"job_id\":\"job_happy_1\"") && r.PayloadJson.Contains("\"strategy\":\"HELD_KARP\""));

        // 3) BeadQA consume 1 rework pass, latch defect, then happy-path AckBeadRejectWithTwoStepPromptAsync clears latch & resets pass counter
        Assert.True(bead.TryConsumeSingleShotRework());
        Assert.Equal(1, bead.ReworkPassesUsed);
        Assert.False(bead.CanRequestSingleShotRework);
        bead.LatchDefectReject();
        var acked = await bead.AckBeadRejectWithTwoStepPromptAsync(host, client);
        Assert.True(acked.Ok, acked.Reason);
        Assert.Equal("ACKED", acked.Reason);
        Assert.False(bead.BeadRejectLatched);
        Assert.Equal(0, bead.ReworkPassesUsed);
        Assert.True(bead.CanRequestSingleShotRework);
        Assert.Contains(stub.SentRequests, r => r.Type == "ACK_AUTONOMY_BEAD_REJECT" && r.PayloadJson.Contains("\"visual_inspection_confirmed\":true") && r.PayloadJson.Contains("\"operator_reset_confirmed\":true"));
    }

    private sealed class DiagOverlayTransport : ISchemaNegotiableIpcTransport
    {
        private readonly InMemoryMockTransport _inner = new(new MockServerOptions(StartHomed: true));
        public bool IsConnected => _inner.IsConnected;
        public string SchemaVersion { get => _inner.SchemaVersion; set => _inner.SchemaVersion = value; }
        public void Connect(string reqEndpoint, string subEndpoint, int timeoutMs = 2000) => _inner.Connect(reqEndpoint, subEndpoint, timeoutMs);
        public void Disconnect() => _inner.Disconnect();
        public void Dispose() => _inner.Dispose();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => _inner.TryPollEvent(out envelope, timeoutMs);

        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 1500)
        {
            if (type == "GET_CALLER_STACK")
            {
                var f1 = new JsonObject
                {
                    ["routine_name"] = "MAIN_WELD", ["block_pc"] = 2U, ["decl_depth"] = 0U, ["is_isr"] = false, ["interrupted_burst"] = false,
                    ["span"] = new JsonObject { ["module_id"] = 1U, ["line_no"] = 12U, ["col_no"] = 1U, ["dialect"] = "KRL_SRC", ["flags"] = 0U, ["node_id"] = "n12" }
                };
                var f2 = new JsonObject
                {
                    ["routine_name"] = "TORCH_ISR", ["block_pc"] = 4U, ["decl_depth"] = 1U, ["is_isr"] = true, ["interrupted_burst"] = true,
                    ["span"] = new JsonObject { ["module_id"] = 2U, ["line_no"] = 27U, ["col_no"] = 1U, ["dialect"] = "KRL_SRC", ["flags"] = 0U, ["node_id"] = "n27" }
                };
                return new IpcEnvelopeDto(IpcCodec.SchemaV11, "CALLER_STACK", correlationId, 2001L, new JsonObject
                {
                    ["ok"] = true, ["program_id"] = "krl_main", ["orchestrator_state"] = "PAUSED", ["pc"] = 12U, ["frames"] = new JsonArray(f1, f2)
                });
            }
            if (type == "GET_INTERRUPT_TABLE")
            {
                var e1 = new JsonObject
                {
                    ["priority"] = 10, ["in_pin"] = 3, ["edge_val"] = true, ["armed"] = true, ["last_pin_level"] = false, ["decl_depth"] = 0U,
                    ["isr_subroutine"] = "TORCH_ISR",
                    ["decl_span"] = new JsonObject { ["module_id"] = 1U, ["line_no"] = 5U, ["col_no"] = 1U, ["dialect"] = "KRL_SRC", ["flags"] = 0U, ["node_id"] = "i1" }
                };
                var e2 = new JsonObject
                {
                    ["priority"] = 20, ["in_pin"] = 7, ["edge_val"] = false, ["armed"] = false, ["last_pin_level"] = false, ["decl_depth"] = 0U,
                    ["isr_subroutine"] = "GAS_ISR",
                    ["decl_span"] = new JsonObject { ["module_id"] = 1U, ["line_no"] = 6U, ["col_no"] = 1U, ["dialect"] = "KRL_SRC", ["flags"] = 0U, ["node_id"] = "i2" }
                };
                return new IpcEnvelopeDto(IpcCodec.SchemaV11, "INTERRUPT_TABLE", correlationId, 2002L, new JsonObject
                {
                    ["ok"] = true, ["entries"] = new JsonArray(e1, e2)
                });
            }
            return _inner.SendRequest(type, correlationId, payload, timeoutMs);
        }
    }

    [Fact]
    public async Task R3Fix3_BstepFocusDeadmanGuards_WeaveRunModeCallerStackInterruptsViewModelParity()
    {
        using var tr = new DiagOverlayTransport();
        using var adapter = new GenericDaemonIpcAdapter(tr, staleTimeoutMs: 250);
        string ws = Path.Combine(Path.GetTempPath(), $"kuka_fix3_{Guid.NewGuid():N}");
        Directory.CreateDirectory(ws);
        var opts = new HmiLaunchOptions(HmiMode.Approved, HmiBackendKind.CoreSim, ws, "inmem://rep", "inmem://pub");
        using var session = new HmiSessionContext(adapter, opts, a => a());
        await session.ConnectAsync();
        await session.Runtime.SyncAsync();

        // 1) MAJOR-R2-1: #BSTEP must reject when DeadmanHeld==false OR WindowHasFocus==false (both BWD_STEP & BackwardStepAsync)
        Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "PROG_CREATE", program_id = "p_fix3", name = "PFix3" }))!.Payload.GetProperty("success").GetBoolean());
        Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "SELECT_BCO", program_id = "p_fix3", bco_confirmed = true }))!.Payload.GetProperty("bco_complete").GetBoolean());
        Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "WELD_SET_DRY_RUN", dry_run = true }))!.Payload.GetProperty("dry_run").GetBoolean());
        Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "RUN" }))!.Payload.GetProperty("success").GetBoolean());
        Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "PAUSE" }))!.Payload.GetProperty("success").GetBoolean());
        Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "BACKWARD_WARNING_ACK", operator_confirmed = true }))!.Payload.GetProperty("success").GetBoolean());

        var bwdNoDeadman = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "BWD_STEP", lease_ms = 200UL, speed_mm_s = 50.0 });
        Assert.False(bwdNoDeadman!.Payload.GetProperty("success").GetBoolean());
        Assert.Equal("ENABLE_OR_FOCUS_REQUIRED", bwdNoDeadman.Payload.GetProperty("error").GetString());
        var bstepDirectNoDeadman = await adapter.BackwardStepAsync();
        Assert.False(bstepDirectNoDeadman!.Success);
        Assert.Equal("ENABLE_OR_FOCUS_REQUIRED", bstepDirectNoDeadman.Error);

        adapter.SetWindowFocus(false);
        var bstepNoFocus = await adapter.BackwardStepAsync();
        Assert.False(bstepNoFocus!.Success);
        Assert.Equal("ENABLE_OR_FOCUS_REQUIRED", bstepNoFocus.Error);

        adapter.SetWindowFocus(true);
        Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "ENABLE", enabled = true }))!.Payload.GetProperty("success").GetBoolean());
        var bstepDirectOk = await adapter.BackwardStepAsync();
        Assert.True(bstepDirectOk!.Success, bstepDirectOk.Error);
        Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "ENABLE", enabled = false }))!.Payload.GetProperty("success").GetBoolean());
        Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "STOP" }))!.Payload.GetProperty("success").GetBoolean());
        await session.Runtime.SyncAsync();

        // 2) MAJOR-R2-2 item 1: WELD_WEAVE_UPSERT & DELETE with exact WeldCoreSimClient.ToWeavePayload schema
        var weaveRec = new WeaveSlotRecord(2, "Zigzag2", 1, PendelWeaveType.Zigzag, true, 2.5, 1.8, 1, 0, 0, 0, 0);
        var weaveUp = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "WELD_WEAVE_UPSERT", weave = WeldCoreSimClient.ToWeavePayload(weaveRec) });
        Assert.True(weaveUp!.Payload.GetProperty("success").GetBoolean(), weaveUp.Payload.ToString());
        Assert.Equal(2, weaveUp.Payload.GetProperty("slot").GetInt32());
        Assert.Equal(1, weaveUp.Payload.GetProperty("weave_type").GetInt32());
        var weaveDel = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "WELD_WEAVE_DELETE", weave_id = 2 });
        Assert.True(weaveDel!.Payload.GetProperty("success").GetBoolean(), weaveDel.Payload.ToString());

        // 3) MAJOR-R2-2 item 2: ProgramWorkspaceViewModel RUNMODE (#MSTEP <-> #GO) with exact readback match
        using var shell = new HmiShellViewModel(session, opts);
        Assert.Equal("#GO", shell.Programs.RunModeText);
        await shell.Programs.SetRunModeCommand.ExecuteAsync("#MSTEP");
        Assert.Equal("#MSTEP", shell.Programs.RunModeText);
        await shell.Programs.SetRunModeCommand.ExecuteAsync("#GO");
        Assert.Equal("#GO", shell.Programs.RunModeText);

        // 4) MAJOR-R2-2 items 3 & 4: CallerStackViewModel (PRO_IP_READ) & InterruptMonitorViewModel (INTERRUPTS_READ)
        Assert.True((await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "USER_SWITCH", role = "EXPERT", passcode = "kuka_expert" }))!.Payload.GetProperty("success").GetBoolean());
        await session.Runtime.SyncAsync();
        using var stackVm = new CallerStackViewModel(session);
        await stackVm.RefreshCommand.ExecuteAsync(null);
        Assert.Equal(2, stackVm.Frames.Count);
        Assert.Equal(12, stackVm.Frames[0].Sno);
        Assert.Equal("krl_main", stackVm.Frames[0].CalledFrom);
        Assert.Equal("ISR", stackVm.Frames[1].Interrupt);
        Assert.Equal("TORCH_ISR:27", stackVm.Frames[1].SourceLine);

        using var intVm = new InterruptMonitorViewModel(session);
        await intVm.RefreshCommand.ExecuteAsync(null);
        Assert.Equal(2, intVm.Rows.Count);
        Assert.Equal("ENABLED", intVm.Rows[0].Status);
        Assert.Equal(10, intVm.Rows[0].Prio);
        Assert.Equal("$IN[3]", intVm.Rows[0].Expr);
        Assert.Equal("OFF", intVm.Rows[1].Status);
        Assert.Equal("Pool: 1/16 active · 2/32 declared", intVm.PoolSummary);

        // 5) Code MINOR-3: MODEL path separator rejection & atomic CONTEXT validation
        var badModel = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "MODEL", model_id = "sub/escape" });
        Assert.False(badModel!.Payload.GetProperty("success").GetBoolean());
        Assert.Equal("INVALID_MODEL_ID", badModel.Payload.GetProperty("error").GetString());
        var badCtx = await adapter.SendHmiRequestAsync("HMI_SIM", new { op = "CONTEXT", sim_mode = "AUT", role = "HACKER" });
        Assert.False(badCtx!.Payload.GetProperty("success").GetBoolean());
        Assert.Equal("INVALID_ROLE", badCtx.Payload.GetProperty("error").GetString());
        await session.Runtime.SyncAsync();
        Assert.Equal("T1", session.Runtime.Facts!.Value.GetProperty("sim_mode").GetString());
    }
}
