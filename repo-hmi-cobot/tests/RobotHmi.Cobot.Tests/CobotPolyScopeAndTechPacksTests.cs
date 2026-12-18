using Avalonia;
using Avalonia.Headless;
using Avalonia.Headless.XUnit;
using Avalonia.Input;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.PolyScope;
using RobotHmi.Cobot.Shell;
using RobotHmi.Cobot.TechPacks;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using Xunit;

namespace RobotHmi.Cobot.Tests;

public sealed class CobotPolyScopeAndTechPacksTests
{
    [Fact]
    public void SkillFlowTree_DragDrop_CyclePrevention_Schema10RoundTrip_AndValidation()
    {
        var tree = new SkillFlowTreeModel { ProgramId = "cobot_weld_01", ModuleName = "COBOT_WELD" };
        Assert.True(tree.InsertNode(new SkillFlowTreeNode { NodeId = "n_home", Kind = SkillFlowNodeKind.MoveJ, TargetQDeg = [0, -20, 35, 0, 45, 0] }));
        Assert.True(tree.InsertNode(new SkillFlowTreeNode { NodeId = "n_arc_s", Kind = SkillFlowNodeKind.ArcStart, RecipeId = "mig_steel" }));
        Assert.True(tree.InsertNode(new SkillFlowTreeNode { NodeId = "n_seam", Kind = SkillFlowNodeKind.MoveL, TargetXyzRpyMmRad = [500, 0, 300, 0, 0, 0], SpeedMmS = 80.0 }));
        Assert.True(tree.InsertNode(new SkillFlowTreeNode { NodeId = "n_arc_e", Kind = SkillFlowNodeKind.ArcEnd }));

        // Drag-and-drop reorder inside root
        Assert.True(tree.InsertNode(new SkillFlowTreeNode { NodeId = "n_if", Kind = SkillFlowNodeKind.IfCondition, ConditionInPin = 1, ConditionExpectedVal = true }));
        Assert.True(tree.InsertNode(new SkillFlowTreeNode { NodeId = "n_grip", Kind = SkillFlowNodeKind.GripperAction, IoPin = 2, IoValue = true }, parentNodeId: "n_if"));
        Assert.True(tree.InsertNode(new SkillFlowTreeNode { NodeId = "n_sub_if", Kind = SkillFlowNodeKind.IfCondition, ConditionInPin = 2, ConditionExpectedVal = true }, parentNodeId: "n_if"));

        // Moving parent into its own descendant MUST fail closed (cycle prevention)
        Assert.False(tree.MoveNode("n_if", "n_sub_if", 0));
        Assert.False(tree.MoveNode("n_if", "n_if", 0));

        // Moving n_grip to root index 0 succeeds
        Assert.True(tree.MoveNode("n_grip", null, 0));
        Assert.Equal("n_grip", tree.RootNodes[0].NodeId);

        // Serialize to skill-flow/1.0 JSON and round-trip deserialize
        string json = tree.SerializeToSkillFlowJson();
        Assert.Contains("\"schema_version\":\"skill-flow/1.0\"", json);
        Assert.Contains("\"type\":\"set_out\"", json);
        Assert.Contains("\"type\":\"arc_start\"", json);
        Assert.Contains("\"type\":\"arc_end\"", json);
        var roundTrip = SkillFlowTreeModel.DeserializeFromSkillFlowJson(json);
        Assert.Equal(tree.ProgramId, roundTrip.ProgramId);
        Assert.Equal(tree.RootNodes.Count, roundTrip.RootNodes.Count);

        // Active SourceSpan.node_id highlights exact node in tree
        Assert.True(roundTrip.ApplyActiveSpan(new SourceSpanDto(0, 3, 1, SourceDialectKind.SkillFlowJson, SourceSpanDto.FlagInsideSeam, "n_seam")));
        Assert.True(roundTrip.FindNode("n_seam")!.IsExecutingHighlighted);
        Assert.False(roundTrip.FindNode("n_home")!.IsExecutingHighlighted);

        // Unclosed arc_start must fail validation
        var badArc = new SkillFlowTreeModel();
        badArc.InsertNode(new SkillFlowTreeNode { NodeId = "only_start", Kind = SkillFlowNodeKind.ArcStart });
        var (ok, code, _) = badArc.Validate();
        Assert.False(ok);
        Assert.Equal("UNCLOSED_SEAM", code);

        // Unbounded while (max_loop_iterations == 0) must fail validation
        var badWhile = new SkillFlowTreeModel();
        badWhile.InsertNode(new SkillFlowTreeNode { NodeId = "w0", Kind = SkillFlowNodeKind.WhileBounded, MaxLoopIterations = 0 });
        Assert.False(badWhile.Validate().Valid);
    }

    [AvaloniaFact]
    public async Task DynamicTechPacks_PopulatePolyScopePalette_RenderOverlays_AndTouchDeadmanCutsJog()
    {
        using var transport = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        using var daemon = new CobotDaemonClient(transport, staleTimeoutMs: 250);
        Assert.True(daemon.Connect("inmem://rep", "inmem://pub"));

        var window = new OmniCoreMainWindow();
        try
        {
            var loader = new DynamicCobotTechPackLoader();
            var packs = loader.LoadStandardCobotTechPacks(window.ShellHost, CobotShellHost.DefaultIpcV11Capabilities);
            Assert.Equal(3, packs.Count);
            Assert.Equal(3, window.ShellHost.LoadedTechPacks.Count);
            Assert.True(loader.AllPaletteBlocks.Count >= 6);

            var weldingPack = Assert.IsType<CobotWeldingTechPack>(packs[0]);
            var tendPack = Assert.IsType<CobotMachineTendingTechPack>(packs[1]);
            var visionPack = Assert.IsType<CobotVision6DTechPack>(packs[2]);

            weldingPack.SetPreviewSeam(new WeldSeamTrail3D("cobot_seam_1", "base", [new Vec3d(350, 0, 250), new Vec3d(450, 0, 250)], false, "sf_weld"));
            tendPack.SetFixtureOverlay(new SceneObb3D("e7_fixture", "WorldObstacle", "fixture", new Vec3d(400, 150, 100), new Vec3d(60, 60, 40), Mat3d.Identity, false));
            visionPack.SetPoseEnvelope(new AllowedPoseEnvelopeDto("cobot_env", "workpiece", new Vec3d(400, 0, 250), new Vec3d(15, 15, 8), Mat3d.Identity, new Vec3d(0.05, 0.05, 0.05)));

            var panel = new PolyScopeWorkspacePanel(daemonClient: daemon, techPackBlocks: loader.AllPaletteBlocks);
            window.SetWorkspaceContent(panel);
            window.Show();
            window.UpdateLayout();

            Assert.Equal(loader.AllPaletteBlocks.Count, panel.PaletteButtonCount);
            Assert.True(panel.TouchDeadmanButton.Bounds.Width >= CobotShellHost.MinTouchTargetPx, $"Width={panel.TouchDeadmanButton.Bounds.Width}");
            Assert.True(panel.TouchDeadmanButton.Bounds.Height >= CobotShellHost.MinTouchTargetPx, $"Height={panel.TouchDeadmanButton.Bounds.Height}");

            // Process live snapshot -> overlays appear in viewport
            var snap = daemon.PollNow();
            Assert.True(snap.Freshness == ConnectionFreshnessState.ConnectedFresh, $"Freshness={snap.Freshness} banner={daemon.LastSafetyBanner}");
            var graph = await window.ShellHost.ProcessTelemetryTickAsync(snap);
            Assert.Single(graph.WeldSeamTrails);
            Assert.Single(graph.Obbs);
            Assert.Single(graph.PoseEnvelopes);
            panel.ApplyTelemetrySnapshot(in snap);

            // Refresh live snapshot after Avalonia headless cold-JIT before pressing touch deadman
            _ = daemon.PollNow();
            // Press and release touch deadman button in Avalonia Headless UI -> jog starts & cuts with JOG_STOP!
            var center = panel.TouchDeadmanButton.TranslatePoint(new Point(panel.TouchDeadmanButton.Bounds.Width / 2, panel.TouchDeadmanButton.Bounds.Height / 2), window)!.Value;
            window.MouseDown(center, MouseButton.Left);
            Assert.True(daemon.TouchDeadmanHeld, $"TouchDeadmanHeld=false after MouseDown at {center}, btnBounds={panel.TouchDeadmanButton.Bounds}");
            Assert.True(daemon.TryBeginMixedJointJog(0, 5.0, 0.05), $"TryBeginMixedJointJog failed: focus={daemon.WindowHasFocus}, held={daemon.TouchDeadmanHeld}, locked={daemon.LastSafetyBanner.MotionLocked}, reason={daemon.LastSafetyBanner.Reason}");
            Assert.True(daemon.IsJogOrBstepActive, "IsJogOrBstepActive=false");

            long stopsBefore = daemon.JogStopDispatchedCount;
            window.MouseUp(center, MouseButton.Left);
            Assert.False(daemon.TouchDeadmanHeld);
            Assert.False(daemon.IsJogOrBstepActive);
            Assert.True(daemon.JogStopDispatchedCount > stopsBefore, $"JogStopDispatchedCount did not increment: {daemon.JogStopDispatchedCount} <= {stopsBefore}");
        }
        finally
        {
            window.Close();
        }
    }
}
