using Avalonia.Headless.XUnit;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Shell;
using RobotHmi.Cobot.Viewport3D;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using Xunit;

namespace RobotHmi.Cobot.Tests;

public sealed class CobotShellAndViewportTests
{
    private const string SampleCobot7rYaml = """
        name: cobot_7r_test
        family: cobot_7r
        kinematics:
          convention: urdf_ndof
          tcp_xyz_mm: [0, 0, 120]
          tcp_rpy_deg: [0, 0, 0]
          joints:
            - name: j1
              type: revolute
              origin_xyz_mm: [0, 0, 200]
              origin_rpy_deg: [0, 0, 0]
              axis: [0, 0, 1]
              limits: {q_min_deg: -180, q_max_deg: 180}
            - name: j2
              type: revolute
              origin_xyz_mm: [0, 0, 150]
              origin_rpy_deg: [0, 0, 0]
              axis: [0, 1, 0]
              limits: {q_min_deg: -120, q_max_deg: 120}
            - name: j3
              type: revolute
              origin_xyz_mm: [0, 0, 350]
              origin_rpy_deg: [0, 0, 0]
              axis: [0, 0, 1]
              limits: {q_min_deg: -180, q_max_deg: 180}
            - name: j4
              type: revolute
              origin_xyz_mm: [0, 0, 350]
              origin_rpy_deg: [0, 0, 0]
              axis: [0, 1, 0]
              limits: {q_min_deg: -145, q_max_deg: 145}
            - name: j5
              type: revolute
              origin_xyz_mm: [0, 0, 250]
              origin_rpy_deg: [0, 0, 0]
              axis: [0, 0, 1]
              limits: {q_min_deg: -180, q_max_deg: 180}
            - name: j6
              type: revolute
              origin_xyz_mm: [0, 0, 100]
              origin_rpy_deg: [0, 0, 0]
              axis: [0, 1, 0]
              limits: {q_min_deg: -120, q_max_deg: 120}
            - name: j7
              type: revolute
              origin_xyz_mm: [0, 0, 80]
              origin_rpy_deg: [0, 0, 0]
              axis: [0, 0, 1]
              limits: {q_min_deg: -360, q_max_deg: 360}
        """;

    [AvaloniaFact]
    public void OmniCoreWindow_LauncherTiles_Meet56PxGloveHitTarget_AndRespectRoleAndModeGates()
    {
        var window = new OmniCoreMainWindow();
        try
        {
            window.Show();
            window.UpdateLayout();

            Assert.Equal(6, window.LauncherButtons.Count);
            foreach (var (routeId, btn) in window.LauncherButtons)
            {
                Assert.True(btn.MinWidth >= CobotShellHost.MinTouchTargetPx, $"Tile {routeId} MinWidth < 56");
                Assert.True(btn.MinHeight >= CobotShellHost.MinTouchTargetPx, $"Tile {routeId} MinHeight < 56");
                Assert.True(btn.Bounds.Width >= CobotShellHost.MinTouchTargetPx, $"Tile {routeId} Bounds.Width={btn.Bounds.Width} < 56");
                Assert.True(btn.Bounds.Height >= CobotShellHost.MinTouchTargetPx, $"Tile {routeId} Bounds.Height={btn.Bounds.Height} < 56");
            }

            // Initial F058 fail-closed banner must lock motion
            Assert.Equal(SafetyBannerState.UnknownDisconnected, window.ShellHost.LastSafetyBanner.State);
            Assert.True(window.ShellHost.LastSafetyBanner.MotionLocked);
            Assert.Equal(CobotShellHost.BadgeDisconnected, window.DisplayedBackendBadge);

            // Operator can navigate to Operator routes, but NOT Expert-only route
            Assert.True(window.ShellHost.NavigateTo("cobot/weld-assistant"));
            Assert.Equal("cobot/weld-assistant", window.ShellHost.ActiveRouteId);
            Assert.False(window.ShellHost.NavigateTo("cobot/frames-zones"));

            window.ShellHost.SetUserRole(HmiUserRole.Expert);
            Assert.True(window.ShellHost.NavigateTo("cobot/frames-zones"));
            Assert.Equal("cobot/frames-zones", window.ShellHost.ActiveRouteId);
        }
        finally
        {
            window.Close();
        }
    }

    [AvaloniaFact]
    public async Task CobotShellHost_StickyCia402Badge_F058Disconnect_ClearsSceneAndLocksMotion()
    {
        using var transport = new InMemoryMockTransport(new MockServerOptions(ActiveJoints: 7, ArmDof: 7));
        using var client = new ZmtpIpcV11Client(transport, staleTimeoutMs: 250);
        client.Connect("inmem://rep", "inmem://pub");

        var window = new OmniCoreMainWindow();
        try
        {
            window.Show();
            var model = RobotPackageAndMeshLoader.ParseRobotYaml(SampleCobot7rYaml);
            var snap = client.PollTelemetrySnapshot(250, includeWave78: true);

            var graph = await window.ShellHost.ProcessTelemetryTickAsync(snap, model);
            Assert.Equal(SafetyBannerState.SafeReady, window.ShellHost.LastSafetyBanner.State);
            Assert.False(window.ShellHost.LastSafetyBanner.MotionLocked);
            Assert.Equal(CobotShellHost.BadgeSim, window.ShellHost.BackendDisplayBadge);
            Assert.True(window.Viewport.RenderedNodeCount >= 9); // 7 joints + flange + tcp
            Assert.Equal(graph.Nodes.Count, window.Viewport.RenderedNodeCount);

            // Decoupled backend honesty (KABOT-IPC-CAPS-U4B D1-A): CiA-402 sim supervision alone keeps [SIM]
            var ciaW8 = snap.Wave8! with { Cia402Armed = true, Cia402OperationEnabled = true };
            var simCiaSnap = snap with { Wave8 = ciaW8 };
            await window.ShellHost.ProcessTelemetryTickAsync(simCiaSnap, model);
            Assert.Equal(CobotShellHost.BadgeSim, window.ShellHost.BackendDisplayBadge);

            // Explicit ETHERCAT_CIA402 identity on STATUS gates [UNVALIDATED — CiA-402] vs [HW — CiA-402]
            var unvalHwSnap = simCiaSnap with
            {
                Status = snap.Status! with
                {
                    BackendKind = ControllerCapabilityConstants.BackendEtherCatCia402,
                    DriverFamily = ControllerCapabilityConstants.DriverEtherCatCia402,
                    ExecutionModel = ControllerCapabilityConstants.ExecutionCyclicSetpoint,
                    HardwareValidated = false
                }
            };
            await window.ShellHost.ProcessTelemetryTickAsync(unvalHwSnap, model);
            Assert.Equal(CobotShellHost.BadgeUnvalidatedCia402, window.ShellHost.BackendDisplayBadge);

            var validatedHwSnap = unvalHwSnap with { Status = unvalHwSnap.Status! with { HardwareValidated = true } };
            await window.ShellHost.ProcessTelemetryTickAsync(validatedHwSnap, model);
            Assert.Equal(CobotShellHost.BadgeHwCia402, window.ShellHost.BackendDisplayBadge);

            // F058 sudden disconnect clears scene & locks motion & dispatches jog stop
            bool jogStopCalled = false;
            var discEval = window.ShellHost.NotifyDisconnect(wasJogging: true, () => jogStopCalled = true);
            Assert.Equal(SafetyBannerState.UnknownDisconnected, discEval.State);
            Assert.True(discEval.MotionLocked);
            Assert.True(jogStopCalled);
            Assert.Equal(0, window.Viewport.RenderedNodeCount);
            Assert.Equal(CobotShellHost.BadgeDisconnected, window.ShellHost.BackendDisplayBadge);
        }
        finally
        {
            window.Close();
        }
    }

    [AvaloniaFact]
    public void AvaloniaOpenGlViewportAdapter_SyncsHighlightAndRaisesEntityPicked()
    {
        using var vp = new AvaloniaOpenGlViewportAdapter
        {
            CameraTargetMm = new System.Numerics.Vector3(300f, 0f, 200f),
            DistanceMm = 1200f,
            YawRad = 0.0f,
            PitchRad = 0.25f
        };
        var builder = new Scene3DFrameBuilder();
        builder.AddWeldSeamTrail(new WeldSeamTrail3D("seam_cobot_1", "base",
            [new Vec3d(250, -50, 200), new Vec3d(350, 50, 200)], ArcActive: false, SourceSpanNodeId: "sf_weld_1"));
        builder.AddAllowedPoseEnvelope(new AllowedPoseEnvelopeDto("env_1", "base",
            new Vec3d(300, 0, 200), new Vec3d(80, 80, 80), Mat3d.Identity, new Vec3d(0.05, 0.05, 0.05)));
        var snap = builder.BuildDiffSnapshot(1, 1000);
        vp.SyncSceneGraph(in snap);

        Assert.Equal(2, vp.RenderedNodeCount);
        Assert.Equal(1, vp.SyncedSeamCount);
        Assert.Equal(1, vp.SyncedEnvelopeCount);

        vp.SetHighlightSpan(new SourceSpanDto(0, 1, 1, SourceDialectKind.SkillFlowJson, SourceSpanDto.FlagInsideSeam, "sf_weld_1"));
        Assert.Contains("seam:seam_cobot_1", vp.HighlightedNodeIds);

        ScenePickEventArgs? picked = null;
        vp.EntityPicked += (_, args) => picked = args;
        var res = vp.PickAtScreenPoint(320, 240, 640, 480);
        Assert.NotNull(res);
        Assert.Same(res, picked);
        Assert.True(res!.WorldPointMm.IsFinite);
        Assert.True(res.WorldNormal.IsFinite);
    }

    [Fact]
    public void CobotShellHost_RejectsTechPackMissingRequiredIpcCapabilities()
    {
        var host = new CobotShellHost();
        var dummy = new DummyPack("pack.test.cap", ["ipc/1.1", "nonexistent_capability"]);
        Assert.Throws<InvalidOperationException>(() => host.RegisterTechPack(dummy, CobotShellHost.DefaultIpcV11Capabilities));
        Assert.Empty(host.LoadedTechPacks);
    }

    private sealed class DummyPack(string id, IReadOnlyList<string> caps) : ITechPack
    {
        public TechPackDescriptor Descriptor { get; } = new(id, "Dummy", "0.1.0", caps, HmiUserRole.Operator);
        public void RegisterRoutes(IShellRouteRegistry routes) => routes.RegisterRoute(new ShellRouteDescriptor("cobot/dummy", "Dummy", "TechPack", HmiUserRole.Operator));
        public void OnTelemetryTick(in TelemetrySnapshotV11 snapshot, Scene3DFrameBuilder sceneOverlay) { }
        public ValueTask OnEmergencyOrModeChangeAsync(CellOperatingMode newMode, CancellationToken ct) => ValueTask.CompletedTask;
    }
}
