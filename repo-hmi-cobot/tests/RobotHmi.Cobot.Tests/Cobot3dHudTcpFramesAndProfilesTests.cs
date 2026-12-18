using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Headless.XUnit;
using Avalonia.Input;
using Avalonia.Interactivity;
using Avalonia.Threading;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Apps;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.DesignSystem;
using RobotHmi.Cobot.Move;
using RobotHmi.Cobot.PolyScope;
using RobotHmi.Cobot.Shell;
using RobotHmi.Cobot.Viewport3D;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using Xunit;

namespace RobotHmi.Cobot.Tests;

/// <summary>
/// CI-U7 R2 Golden &amp; Regression Suite (M4-01..M4-07, G-POS-05/08, G-NEG-01/06, >= 10,500 Fuzz, B23-DEBT-01).
/// </summary>
public sealed class Cobot3dHudTcpFramesAndProfilesTests
{
    private sealed class WireSpyTransport(InMemoryMockTransport inner) : ISchemaNegotiableIpcTransport
    {
        private readonly object _gate = new();
        private readonly List<(string Type, JsonObject? Payload)> _sent = [];
        public Func<string, JsonObject?, IpcEnvelopeDto?>? BeforeSend { get; set; }
        private static readonly HashSet<string> PollRpcTypes = new(StringComparer.Ordinal)
        {
            "GET_STATUS", "GET_IO_STATE", "GET_JOINT_POSITIONS", "GET_BURST_STATUS",
            "GET_WELD_STATE", "GET_WAVE7_CELL_SPLINE_STATE", "GET_WAVE8_LOGBOOK_STATE"
        };
        public IReadOnlyList<(string Type, JsonObject? Payload)> SnapshotRequests() { lock (_gate) return [.. _sent]; }
        public IReadOnlyList<(string Type, JsonObject? Payload)> SnapshotNonPollRequests() { lock (_gate) return [.. _sent.Where(r => !PollRpcTypes.Contains(r.Type))]; }
        public void ClearRequests() { lock (_gate) _sent.Clear(); }
        public bool IsConnected => inner.IsConnected;
        public string SchemaVersion { get => inner.SchemaVersion; set => inner.SchemaVersion = value; }
        public void Connect(string repEndpoint, string pubEndpoint, int timeoutMs = 2000) => inner.Connect(repEndpoint, pubEndpoint, timeoutMs);
        public void Disconnect() => inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => inner.TryPollEvent(out envelope, timeoutMs);
        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 1500)
        {
            var copy = payload is null ? null : JsonNode.Parse(payload.ToJsonString()) as JsonObject;
            lock (_gate) _sent.Add((type, copy));
            if (BeforeSend is not null && BeforeSend(type, payload) is { } synthetic) return synthetic;
            return inner.SendRequest(type, correlationId, payload, timeoutMs);
        }
        public void Dispose() => inner.Dispose();
    }

    private static readonly InMemoryMockTransport SchemaSeed = CreateSchemaSeed();
    private static InMemoryMockTransport CreateSchemaSeed() { var t = new InMemoryMockTransport(); t.Connect("inproc://seed-rep", "inproc://seed-pub"); return t; }

    private static JsonObject SeedPayload(string cmd, Action<JsonObject>? patch = null)
    {
        var p = JsonNode.Parse(SchemaSeed.SendRequest(cmd, "seed").Payload.ToJsonString())!.AsObject();
        p["ok"] = true;
        patch?.Invoke(p);
        return p;
    }

    private static IpcEnvelopeDto OkReply(string type, JsonObject payload)
    {
        payload["ok"] = true;
        return new(IpcCodec.SchemaV11, type + "_ACK", "corr", DateTimeOffset.UtcNow.ToUnixTimeMilliseconds(), payload);
    }

    private static IpcEnvelopeDto ErrReply(string code, string detail = "") =>
        new(IpcCodec.SchemaV11, "ERROR", "corr", DateTimeOffset.UtcNow.ToUnixTimeMilliseconds(),
            new JsonObject { ["error_code"] = code, ["detail"] = detail });

    private static void Click(Button b) => b.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));
    private static void FlushUi() => Dispatcher.UIThread.RunJobs();
    private static SafetyBannerEvaluation SafeEval() => new(SafetyBannerState.SafeReady, "SAFE READY", false, false, "SAFE_READY");
    private static SafetyBannerEvaluation StaleEval() => new(SafetyBannerState.StaleTelemetry, SafetyBannerGuard.StaleTelemetryBanner, true, true, "STALE");
    private static SafetyBannerEvaluation OffEval() => new(SafetyBannerState.UnknownDisconnected, SafetyBannerGuard.UnknownDisconnectedBanner, true, false, "DISCONNECTED");

    private static Wave7CellSplineStateDto MakeWave7(
        string tcpId = "torch_01",
        double massKg = 4.5,
        double velScale = 1.0,
        double accelScale = 1.0,
        bool staged = true,
        bool verified = true,
        bool gateOk = true,
        bool corrupt = false,
        string status = "OK")
    {
        var json = SeedPayload("GET_WAVE7_CELL_SPLINE_STATE", p =>
        {
            p["configured"] = true; p["active_tcp_id"] = tcpId; p["payload_mass_kg"] = massKg;
            p["payload_velocity_scale"] = velScale; p["payload_accel_jerk_scale"] = accelScale;
            p["payload_staged"] = staged; p["payload_verified"] = verified; p["payload_gate_ok"] = gateOk;
            p["payload_corrupt"] = corrupt; p["payload_status"] = status;
        });
        return IpcCodec.TryReadWave7CellSplineState(json) ?? throw new InvalidOperationException("Wave7 test payload failed schema validation.");
    }

    private static TelemetrySnapshotV11 MakeSnap(
        int activeJoints = 6,
        int armDof = 6,
        ushort mask = 0,
        double[]? q11 = null,
        double[]? tcpXyzMm = null,
        double[]? tcpRpyRad = null,
        string tcpId = "torch_01",
        string frameId = "workpiece",
        CellOperatingMode mode = CellOperatingMode.ManualT1,
        string runnerState = "IDLE",
        Wave7CellSplineStateDto? wave7 = null,
        ConnectionFreshnessState freshness = ConnectionFreshnessState.ConnectedFresh)
    {
        double[] q = q11 ?? new double[11];
        double[] q6 = new double[6];
        Array.Copy(q, q6, Math.Min(6, q.Length));
        var jp = new JointPositionsDto(
            QRad: q6, QdRadS: new double[6], TcpId: tcpId, FrameId: frameId,
            TcpXyzMm: tcpXyzMm ?? [420.5, -85.0, 310.2],
            TcpRpyRad: tcpRpyRad ?? [HmiUnits.DegToRad(15.0), HmiUnits.DegToRad(90.0), HmiUnits.DegToRad(-30.0)],
            ActiveJoints: activeJoints, ArmDof: armDof, JointKindMask11: mask, Q11: q);
        var st = new StatusSnapshotDto(true, true, 0.25, runnerState, IpcCodec.ToWireString(mode), "IDLE", "", 0, 0, 0, 0);
        var io = new IoStateSnapshotDto(true, true, false, false, true, 1, "ACCEPT", 0, false, false);
        var bs = new BurstStatusExtensionDto(SourceSpanDto.Empty, "READY_AT_LINE", "IDLE", "GO", true, false, false, true, false, false, false, false, "", HmiUserRoleWire.Expert);
        var ws = new WeldStateSnapshotDto(true, true, "mig_1", "IDLE", "", "NONE", 0, 10, false, false, false, true, false, false, false, "", "", 0, 0, 0, 0, 0, 0, 0, 0);
        var w7 = wave7 ?? MakeWave7(tcpId: tcpId);
        return new TelemetrySnapshotV11(IpcCodec.SchemaV11, 1, 10, 1000, freshness, mode, st, bs, io, jp, ws, null, w7, null, false);
    }

    private static OmniCoreMainWindow CreateStandaloneShell()
    {
        var win = new OmniCoreMainWindow();
        win.ShellHost.SetUserRole(HmiUserRole.Expert);
        win.SyncNavAccessGates();
        win.Show();
        FlushUi();
        return win;
    }

    private static (OmniCoreMainWindow Win, CobotDaemonClient Client, WireSpyTransport Spy) CreateConnectedShell()
    {
        var spy = new WireSpyTransport(new InMemoryMockTransport(new MockServerOptions(StartHomed: true)));
        var client = new CobotDaemonClient(spy, staleTimeoutMs: 250);
        Assert.True(client.Connect("inproc://rep", "inproc://pub"));
        Assert.True(client.SwitchUserRole(HmiUserRole.Expert, "kuka_expert").Ok);
        spy.ClearRequests();
        var win = new OmniCoreMainWindow(daemonClient: client);
        win.ShellHost.SetUserRole(HmiUserRole.Expert);
        win.SyncNavAccessGates();
        win.Show();
        FlushUi();
        return (win, client, spy);
    }

    [AvaloniaFact]
    public void M4_01_CameraPresetsZoomOrbitDragVsClickPick_And_GhostLayerIsolation()
    {
        var win = CreateStandaloneShell();
        try
        {
            var stage = win.ViewportStage;
            var vp = win.Viewport;
            Assert.Equal(8, stage.CameraButtons.Count);
            foreach (var b in stage.CameraButtons.Values)
                Assert.True(b.MinWidth >= 48 && b.MinHeight >= 48, $"Camera button {b.Name} touch target < 48px");
            Assert.False(vp.GhostPreviewVisible);

            // Seed live OBB + seam + envelope nodes
            var sb = new Scene3DFrameBuilder();
            sb.AddObb(new SceneObb3D("zone_1", "WorkspaceZone", "fence", new Vec3d(200, 0, 300), new Vec3d(120, 120, 120), Mat3d.Identity, false));
            sb.AddWeldSeamTrail(new WeldSeamTrail3D("seam_1", "base", [new Vec3d(100, 0, 200), new Vec3d(300, 0, 200)], false, "n_weld"));
            sb.AddAllowedPoseEnvelope(new AllowedPoseEnvelopeDto("env_1", "base", new Vec3d(200, 0, 300), new Vec3d(60, 60, 60), Mat3d.Identity, new Vec3d(0.05, 0.05, 0.05)));
            vp.SyncSceneGraph(sb.BuildDiffSnapshot(1, 100));
            int liveNodesBefore = vp.RenderedNodeCount;
            Assert.Equal(3, liveNodesBefore);

            // Camera presets & zoom clamp
            Click(stage.CameraButtons["Top"]);
            Assert.Equal(1.50f, vp.PitchRad, 3);
            Click(stage.CameraButtons["Front"]);
            Assert.Equal(0.05f, vp.PitchRad, 3);
            Click(stage.CameraButtons["FitAll"]);
            Assert.InRange(vp.DistanceMm, 500f, 15000f);
            float dBefore = vp.DistanceMm;
            Click(stage.CameraButtons["ZoomIn"]);
            Assert.True(vp.DistanceMm < dBefore);
            vp.ZoomBy(0.001f);
            Assert.Equal(200f, vp.DistanceMm);
            vp.ZoomBy(9999f);
            Assert.Equal(20000f, vp.DistanceMm);
            vp.ZoomBy(float.NaN);
            Assert.Equal(20000f, vp.DistanceMm);
            Click(stage.CameraButtons["Reset"]);
            Assert.Equal(2400f, vp.DistanceMm);

            // Pointer drag (>4px) orbits without firing EntityPicked; ray pick preserves EntityPicked
            win.SelectMainTab(PolyScopeMainTab.Viewport3D);
            FlushUi();
            int pickCount = 0;
            vp.EntityPicked += (_, _) => pickCount++;
            float yaw0 = vp.YawRad;
            var ptr = new Pointer(11, PointerType.Mouse, true);
            var ppDown = new PointerPointProperties(RawInputModifiers.LeftMouseButton, PointerUpdateKind.LeftButtonPressed);
            var ppMove = new PointerPointProperties(RawInputModifiers.LeftMouseButton, PointerUpdateKind.Other);
            var ppUp = new PointerPointProperties(RawInputModifiers.None, PointerUpdateKind.LeftButtonReleased);
            vp.RaiseEvent(new PointerPressedEventArgs(vp, ptr, vp, new Point(100, 100), 1, ppDown, KeyModifiers.None));
            vp.RaiseEvent(new PointerEventArgs(InputElement.PointerMovedEvent, vp, ptr, vp, new Point(160, 125), 2, ppMove, KeyModifiers.None));
            vp.RaiseEvent(new PointerReleasedEventArgs(vp, ptr, vp, new Point(160, 125), 3, ppUp, KeyModifiers.None, MouseButton.Left));
            Assert.NotEqual(yaw0, vp.YawRad);
            Assert.Equal(0, pickCount);

            vp.ApplyViewPreset(ViewportPreset.Iso);
            vp.CameraTargetMm = new System.Numerics.Vector3(200, 0, 300);
            var hit = vp.PickAtScreenPoint(320, 240, 640, 480);
            Assert.NotNull(hit);
            Assert.True(pickCount >= 1);

            // Dedicated Ghost Preview handoff via CI-U6 MoveSidebar.JointsControl without clobbering live scene (CI-U6-DEBT-01)
            var snap = MakeSnap();
            win.MoveSidebar.ApplyLiveState(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap);
            Assert.True(win.MoveSidebar.JointsControl.PreviewJointTargetDisplayValue(0, 25.0));
            Assert.True(vp.GhostNodeCount >= 8);
            Assert.True(vp.GhostPreviewVisible);
            Assert.Equal(liveNodesBefore, vp.RenderedNodeCount);
            Click(stage.CameraButtons["Preview"]);
            Assert.False(vp.GhostPreviewVisible);
            Click(stage.CameraButtons["Preview"]);
            Assert.True(vp.GhostPreviewVisible);
            win.MoveSidebar.JointsControl.ClearGhostPreview();
            Assert.Equal(0, vp.GhostNodeCount);
            Assert.Equal(liveNodesBefore, vp.RenderedNodeCount);
        }
        finally { win.Close(); }
    }

    [AvaloniaFact]
    public void M4_02_3dLiveHud_FiveMorphologies_3To11Dof_And_ClickNavigation()
    {
        var win = CreateStandaloneShell();
        try
        {
            var stage = win.ViewportStage;
            var cases = new (int Act, int Arm, ushort Mask, string ExpectedLastUnit)[]
            {
                (4, 4, 0x0008, "mm"),   // 4-DOF SCARA (J4 prismatic)
                (5, 5, 0x0007, "deg"),  // 5-DOF PPPRR (J1..J3 prismatic mm, J4..J5 revolute deg)
                (6, 6, 0x0000, "deg"),  // 6-DOF arm
                (7, 7, 0x0000, "deg"),  // 7-DOF redundant arm
                (9, 6, 0x0040, "deg")   // 9-DOF (6R arm + 1P rail E1 + 2R pos E2/E3)
            };

            foreach (var c in cases)
            {
                var q11 = new double[11];
                for (int i = 0; i < c.Act; i++)
                {
                    bool isPris = ((c.Mask >> i) & 1) != 0;
                    q11[i] = isPris ? 0.45 : HmiUnits.DegToRad(10.0 * (i + 1));
                }
                var snap = MakeSnap(activeJoints: c.Act, armDof: c.Arm, mask: c.Mask, q11: q11, tcpId: "mig_torch", frameId: "wp_jig_A");
                stage.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap);

                Assert.False(stage.IsStaleOverlayVisible);
                Assert.Contains($"{c.Act} DOF", stage.DisplayedHudStatus);
                Assert.Contains("mig_torch", stage.DisplayedTcpText);
                Assert.Contains("wp_jig_A", stage.DisplayedFrameText);
                Assert.Contains("420.5", stage.DisplayedCartText);
                Assert.Contains("90.00", stage.DisplayedCartText);
                Assert.Equal(c.Act, stage.JointHudButtons.Count);
                Assert.All(stage.JointHudButtons, b => Assert.True(b.MinHeight >= 44));
                Assert.Contains(c.ExpectedLastUnit, stage.JointHudButtons[^1].Content?.ToString() ?? "");
                if (c.Act == 5 && c.Mask == 0x0007)
                {
                    Assert.Contains("mm", stage.JointHudButtons[0].Content?.ToString() ?? "");
                    Assert.Contains("mm", stage.JointHudButtons[2].Content?.ToString() ?? "");
                    Assert.Contains("deg", stage.JointHudButtons[3].Content?.ToString() ?? "");
                }
                if (c.Act == 9)
                {
                    Assert.Contains("E1", stage.JointHudButtons[6].Content?.ToString() ?? "");
                    Assert.Contains("mm", stage.JointHudButtons[6].Content?.ToString() ?? "");
                    Assert.Contains("E3", stage.JointHudButtons[8].Content?.ToString() ?? "");
                }
            }

            // Click HUD navigation shortcuts + external axis tap switches Arm-only filter -> All
            Click(stage.ActiveTcpCardButton);
            Assert.Equal("cobot/end-effectors", win.ShellHost.ActiveRouteId);
            Click(stage.ActiveFrameCardButton);
            Assert.Equal("cobot/frames-zones", win.ShellHost.ActiveRouteId);
            win.MoveSidebar.JointsControl.SetFilter(MechanicalUnitFilter.Arm);
            Click(stage.JointHudButtons[6]);
            Assert.Equal(MultitaskSidebarTab.Move, win.ActiveSidebarTab);
            Assert.Equal(MoveSubTab.Joints, win.MoveSidebar.ActiveSubTab);
            Assert.Equal(MechanicalUnitFilter.All, win.MoveSidebar.JointsControl.ActiveFilter);
        }
        finally { win.Close(); }
    }

    [AvaloniaFact]
    public void M4_03_LayerToggles_ObbZonesFromJson_And_ViolationBanner()
    {
        var win = CreateStandaloneShell();
        try
        {
            var stage = win.ViewportStage;
            var vp = win.Viewport;
            Assert.Equal(4, stage.LayerChips.Count);
            Assert.All(stage.LayerChips.Values, b => Assert.True(b.MinHeight >= 44));

            var snap = MakeSnap();
            stage.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap);

            var sb = new Scene3DFrameBuilder();
            sb.AddWeldSeamTrail(new WeldSeamTrail3D("s1", "base", [new Vec3d(0, 0, 0), new Vec3d(100, 0, 0)], false, "n1"));
            sb.AddAllowedPoseEnvelope(new AllowedPoseEnvelopeDto("env1", "base", new Vec3d(200, 0, 300), new Vec3d(50, 50, 50), Mat3d.Identity, new Vec3d(0.05, 0.05, 0.05)));
            vp.SyncSceneGraph(sb.BuildDiffSnapshot(1, 100));
            int beforeCount = vp.RenderedNodeCount;

            string zonesJson = """
            {"cartesian_zones":[
              {"id":1,"mode":"INSIDE_STOP","origin_xyz_mm":[200,0,300],"origin_rpy_rad":[0,0,0],"min_xyz_mm":[-120,-120,-120],"max_xyz_mm":[120,120,120]},
              {"id":2,"mode":"INSIDE_STOP","origin_xyz_mm":[600,0,100],"origin_rpy_rad":[0,0,0],"min_xyz_mm":[-150,-150,-50],"max_xyz_mm":[150,150,50]}
            ]}
            """;
            Assert.True(stage.SyncWorkspaceZonesFromJson(zonesJson, violatedZoneId: 2));
            Assert.Equal(beforeCount + 2, vp.RenderedNodeCount);
            Assert.True(vp.SyncedObbCount >= 2);

            // Live connected SyncSceneGraph tick preserves WorkspaceZone overlays; real ShellHost disconnect/stale BuildDiffSnapshot(0,0) (FrameSequence>=1, SceneRevision==0, TimestampMs==0) clears them
            var emptyLiveTick = new ImmutableSceneGraphSnapshot(3, 300, 3, [], [], [], [], [], []);
            vp.SyncSceneGraph(in emptyLiveTick);
            Assert.Equal(2, vp.RenderedNodeCount);
            Assert.Equal(2, vp.SyncedObbCount);
            var builderEmpty = new Scene3DFrameBuilder();
            var realDisconnectDiff = builderEmpty.BuildDiffSnapshot(0, 0);
            Assert.True(realDisconnectDiff.FrameSequence >= 1 && realDisconnectDiff.SceneRevision == 0 && realDisconnectDiff.TimestampMs == 0);
            vp.SyncSceneGraph(in realDisconnectDiff);
            Assert.Equal(0, vp.RenderedNodeCount);
            Assert.Equal(0, vp.SyncedObbCount);
            Assert.True(stage.SyncWorkspaceZonesFromJson(zonesJson, violatedZoneId: 2));
            win.ShellHost.NotifyDisconnect(false);
            Assert.Equal(0, vp.RenderedNodeCount);
            Assert.Equal(0, vp.SyncedObbCount);
            Assert.True(stage.SyncWorkspaceZonesFromJson(zonesJson, violatedZoneId: 2));
            win.ShellHost.NotifyStaleTelemetry(false);
            Assert.Equal(0, vp.RenderedNodeCount);
            Assert.Equal(0, vp.SyncedObbCount);
            stage.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap);
            Assert.True(stage.SyncWorkspaceZonesFromJson(zonesJson, violatedZoneId: 2));

            // Toggle Zones OFF -> zone OBB no longer pickable
            vp.ApplyViewPreset(ViewportPreset.Iso);
            vp.CameraTargetMm = new System.Numerics.Vector3(600, 0, 100);
            Assert.NotNull(vp.PickAtScreenPoint(320, 240, 640, 480));
            Click(stage.LayerChips["Zones"]);
            Assert.False(vp.ShowZones);
            Assert.Null(vp.PickAtScreenPoint(320, 240, 640, 480));
            Click(stage.LayerChips["Seams"]);
            Assert.False(vp.ShowSeams);
            Click(stage.LayerChips["Envelope"]);
            Assert.False(vp.ShowEnvelope);
            Click(stage.LayerChips["Collision"]);
            Assert.False(vp.ShowCollision);

            // Violation banner from Zone + Collision DTOs
            var zDto = IpcCodec.TryReadMultiSeamCadZoneState(SeedPayload("GET_MULTISEAM_CAD_ZONE_STATE", p =>
            {
                p["configured"] = true; p["last_zone_verdict"] = "CARTESIAN_ZONE_VIOLATION"; p["last_violated_zone_id"] = 2; p["zone_corrupt"] = false; p["zone_revision"] = 7;
            })) ?? throw new InvalidOperationException("Zone DTO schema failed.");
            var w6Dto = IpcCodec.TryReadWorkcell6dState(SeedPayload("GET_WORKCELL_6D_STATE", p =>
            {
                p["configured"] = true; p["last_collision_verdict"] = "OBB_COLLISION"; p["last_colliding_id"] = "fixture_clamp_3";
            })) ?? throw new InvalidOperationException("Workcell6d DTO schema failed.");
            stage.ApplyZoneAndCollisionState(zDto, null, w6Dto, null);
            Assert.True(stage.IsViolationBannerVisible);
            Assert.Contains("#2", stage.DisplayedViolationText);
            Assert.Contains("fixture_clamp_3", stage.DisplayedViolationText);

            var zClear = zDto with { LastZoneVerdict = "CLEAR", LastViolatedZoneId = 0 };
            stage.ApplyZoneAndCollisionState(zClear, null, null, null);
            Assert.False(stage.IsViolationBannerVisible);
        }
        finally { win.Close(); }
    }

    [AvaloniaFact]
    public void G_NEG_01_DisconnectStaleAndCorruptTelemetry_FailClosed_3dHudAndViews()
    {
        var (win, client, _) = CreateConnectedShell();
        try
        {
            var stage = win.ViewportStage;
            var snap = MakeSnap();
            stage.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap);
            Assert.False(stage.IsStaleOverlayVisible);

            // Stale telemetry (>250ms) fails closed immediately
            var staleSnap = MakeSnap(freshness: ConnectionFreshnessState.StaleTelemetry);
            stage.ApplyLive(StaleEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in staleSnap);
            Assert.True(stage.IsStaleOverlayVisible);
            Assert.Equal("TELEMETRY UNKNOWN / STALE", stage.DisplayedHudStatus);
            Assert.Equal("Active TCP: —", stage.DisplayedTcpText);
            Assert.Equal("Active Frame: —", stage.DisplayedFrameText);
            Assert.Contains("—", stage.DisplayedCartText);
            Assert.All(stage.JointHudButtons, b => Assert.Equal("—", b.Content?.ToString()));
            Assert.Equal(0, win.Viewport.GhostNodeCount);
            Assert.False(stage.EndEffectorsView.ActionButtons["save"].IsEnabled);
            Assert.False(stage.EndEffectorsView.ActionButtons["pl"].IsEnabled);
            Assert.False(stage.FramesView.ActionButtons["st"].IsEnabled);
            Assert.Contains("UNKNOWN", stage.EndEffectorsView.DisplayedPayloadBanner);

            // M2-DEBT-02 non-zero tail violation on 6-DOF must fail closed on HUD
            var badTail = new double[11];
            badTail[8] = 0.77;
            var corruptSnap = MakeSnap(activeJoints: 6, armDof: 6, q11: badTail);
            stage.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in corruptSnap);
            Assert.Equal("TELEMETRY UNKNOWN / STALE", stage.DisplayedHudStatus);
            Assert.Equal("Active TCP: —", stage.DisplayedTcpText);

            // Disconnect fails closed
            stage.ApplyLive(OffEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, false, default);
            Assert.True(stage.IsStaleOverlayVisible);
            Assert.False(stage.IsViolationBannerVisible);
        }
        finally { win.Close(); client.Dispose(); }
    }

    [AvaloniaFact]
    public void M4_04_EndEffectors_ToolCrudFlangeProtection_4PtAndAbcWizards_And_Drift()
    {
        var (win, client, spy) = CreateConnectedShell();
        try
        {
            var ee = win.ViewportStage.EndEffectorsView;
            ulong rev = 10, toolRev = 3;
            int tcpPts = 0;
            bool tcpActive = false;
            bool denyCertified = false;
            var mockTools = new Dictionary<string, JsonObject>(StringComparer.OrdinalIgnoreCase)
            {
                ["flange"] = new JsonObject { ["tcp_id"] = "flange", ["tcp_xyz_mm"] = new JsonArray(0, 0, 0), ["tcp_rpy_rad"] = new JsonArray(0, 0, 0) },
                ["torch_cert"] = new JsonObject { ["tcp_id"] = "torch_cert", ["tcp_xyz_mm"] = new JsonArray(10, -5, 145), ["tcp_rpy_rad"] = new JsonArray(0, 0.5, 0) }
            };

            spy.BeforeSend = (type, payload) =>
            {
                if (type == "GET_TOOL_LIST")
                {
                    var arr = new JsonArray();
                    foreach (var t in mockTools.Values) arr.Add(t.DeepClone());
                    return OkReply(type, new JsonObject { ["active_tcp_id"] = "torch_cert", ["revision"] = toolRev, ["tools"] = arr });
                }
                if (type == "GET_CALIBRATION_STATE")
                    return OkReply(type, SeedPayload("GET_CALIBRATION_STATE", p =>
                    {
                        p["tcp_active"] = tcpActive; p["tcp_points_recorded"] = tcpPts; p["tcp_points_required"] = 4;
                        p["last_tcp_rms_mm"] = 0.214; p["frame_revision"] = rev;
                    }));
                if (type == "UPSERT_TOOL" && denyCertified) return ErrReply("cannot_overwrite_certified_active_tcp", "Certified");
                if (type == "UPSERT_TOOL")
                {
                    if (payload?["tcp_id"]?.GetValue<string>() is { Length: > 0 } tid) mockTools[tid] = payload.DeepClone().AsObject();
                    toolRev++;
                    return OkReply(type, new JsonObject { ["ok"] = true });
                }
                if (type == "SELECT_ACTIVE_TOOL") return OkReply(type, new JsonObject { ["ok"] = true });
                if (type == "START_TCP_CALIBRATION") { tcpActive = true; tcpPts = 0; return OkReply(type, new JsonObject { ["ok"] = true }); }
                if (type == "RECORD_CALIBRATION_POINT") { tcpPts++; return OkReply(type, new JsonObject { ["ok"] = true }); }
                if (type == "FINISH_CALIBRATION") { tcpActive = false; toolRev++; return OkReply(type, new JsonObject { ["ok"] = true }); }
                if (type == "CALIBRATE_TCP_ORIENTATION_ABC") { toolRev++; return OkReply(type, new JsonObject { ["ok"] = true }); }
                return null;
            };

            var snap = MakeSnap(tcpId: "torch_cert");
            win.ViewportStage.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap);
            Assert.True(ee.RefreshFromDaemon());
            Assert.Equal("torch_cert", ee.ActiveTcpId);
            Assert.Equal("torch_cert", ee.SelectedToolId);

            // Built-in flange is read-only protected (0 RPC sent)
            Assert.True(ee.SelectTool("flange"));
            spy.ClearRequests();
            Assert.False(ee.SaveSelectedTool());
            Assert.Equal("PROTECTED_FLANGE_TOOL", ee.LastErrorCode);
            Assert.False(ee.StartTcp4PtWizard());
            Assert.Equal("PROTECTED_FLANGE_TOOL", ee.LastErrorCode);
            Assert.Empty(spy.SnapshotNonPollRequests());

            // UP-11 Keypad rejects cross-unit
            var kpBad = new TouchNumericKeypadDialog("X", "deg", 10, -2000, 2000);
            kpBad.SetRawInput("25");
            Assert.True(kpBad.TryConfirmAndClose());
            Assert.False(ee.CommitKeypadResult("tcp_x", kpBad));

            // Add custom tool, edit fields, Save -> UPSERT_TOOL with rad conversion
            Assert.True(ee.AddNewToolDraft("mig_new"));
            Assert.True(ee.SetTcpNumericField("tcp_z", 185.5));
            Assert.True(ee.SetTcpNumericField("tcp_ry", 45.0));
            spy.ClearRequests();
            Assert.True(ee.SaveSelectedTool());
            var upsert = spy.SnapshotRequests().First(r => r.Type == "UPSERT_TOOL");
            Assert.Equal("mig_new", upsert.Payload!["tcp_id"]!.GetValue<string>());
            Assert.Equal(185.5, upsert.Payload["tcp_xyz_mm"]![2]!.GetValue<double>(), 3);
            Assert.Equal(HmiUnits.DegToRad(45.0), upsert.Payload["tcp_rpy_rad"]![1]!.GetValue<double>(), 5);

            // Certified overwrite denial preserves ActiveTcpId
            denyCertified = true;
            Assert.False(ee.SaveSelectedTool());
            Assert.Equal("cannot_overwrite_certified_active_tcp", ee.LastErrorCode);
            Assert.Equal("torch_cert", ee.ActiveTcpId);
            denyCertified = false;

            // Wizard guards: WIZARD_INACTIVE when inactive, duplicate draft rejection, SelectedToolId preserved on refresh
            Assert.False(ee.RecordTcpPoint([0, 0, 0, 0, 0, 0]));
            Assert.Equal("WIZARD_INACTIVE", ee.LastErrorCode);
            Assert.False(ee.SolveAbcOrientation());
            Assert.Equal("WIZARD_INACTIVE", ee.LastErrorCode);
            Assert.False(ee.AddNewToolDraft("mig_new"));
            Assert.Equal("DUPLICATE_TOOL_ID", ee.LastErrorCode);
            Assert.True(ee.RefreshFromDaemon());
            Assert.Equal("mig_new", ee.SelectedToolId);

            // 4-Pt TCP Position Wizard + auto-open Move sidebar + ADR-010 tool_revision drift banner (frame_revision unchanged!)
            Assert.True(ee.StartTcp4PtWizard(1.0));
            Assert.Equal("TCP_4PT", ee.ActiveWizardKind);
            Assert.False(ee.ToolListBox.IsEnabled);
            Assert.False(ee.ToolIdBox.IsEnabled);
            Assert.Equal(MultitaskSidebarTab.Move, win.ActiveSidebarTab);
            for (int i = 0; i < 4; i++) Assert.True(ee.RecordTcpPoint([0.1 * i, -0.2, 0.3, 0, 0.5, 0]));

            // Dropping out of T1 mid-wizard triggers calibration_requires_manual_t1
            var autoSnap = MakeSnap(mode: CellOperatingMode.Auto);
            win.ViewportStage.ApplyLive(SafeEval(), CellOperatingMode.Auto, HmiUserRole.Expert, true, in autoSnap);
            Assert.Equal("calibration_requires_manual_t1", ee.LastErrorCode);
            Assert.False(ee.FinishTcpWizard());

            // Back to ManualT1 -> Finish succeeds and GET_TOOL_LIST.revision bump triggers ADR-010 drift banner
            ulong prevToolRev = ee.TcpRevision;
            win.ViewportStage.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap);
            Assert.True(ee.FinishTcpWizard());
            Assert.False(ee.IsWizardActive);
            Assert.True(ee.TcpRevision > prevToolRev);
            Assert.True(ee.IsDriftWarningVisible);

            // ABC Orientation Wizard locks target id even if ToolIdBox.Text is tampered to "flange", and rejects flange on StartAbcWizard
            Assert.True(ee.SelectTool("flange"));
            Assert.False(ee.StartAbcWizard());
            Assert.Equal("PROTECTED_FLANGE_TOOL", ee.LastErrorCode);
            Assert.True(ee.SelectTool("mig_new"));
            Assert.True(ee.StartAbcWizard());
            Assert.False(ee.ToolIdBox.IsEnabled);
            ee.ToolIdBox.Text = "flange";
            Assert.True(ee.CaptureAbcPose(0, [0, -30, 60, 0, 45, 0]));
            Assert.True(ee.CaptureAbcPose(1, [10, -30, 60, 0, 45, 0]));
            Assert.True(ee.CaptureAbcPose(2, [0, -25, 65, 5, 45, 0]));
            spy.ClearRequests();
            Assert.True(ee.SolveAbcOrientation());
            var abc = spy.SnapshotRequests().First(r => r.Type == "CALIBRATE_TCP_ORIENTATION_ABC");
            Assert.Equal("mig_new", abc.Payload!["tcp_id"]!.GetValue<string>());
            Assert.Equal(HmiUnits.DegToRad(10.0), abc.Payload["q_negx_rad"]![0]!.GetValue<double>(), 5);
        }
        finally { win.Close(); client.Dispose(); }
    }

    [AvaloniaFact]
    public void M4_05_PayloadCoGInertia_ValidAndNegativeGates_And_NoGap14Stub()
    {
        var (win, client, spy) = CreateConnectedShell();
        try
        {
            var stage = win.ViewportStage;
            var ee = stage.EndEffectorsView;
            Assert.DoesNotContain(ee.ActionButtons.Keys, k => k.Contains("auto", StringComparison.OrdinalIgnoreCase) || k.Contains("est", StringComparison.OrdinalIgnoreCase));

            spy.BeforeSend = (type, _) => type == "CONFIGURE_TOOL_PAYLOAD" ? OkReply(type, new JsonObject { ["ok"] = true }) : null;

            var snap = MakeSnap();
            stage.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap);
            Assert.Contains("OK", ee.DisplayedPayloadBanner);

            // G-NEG-06: triangle inequality violation (10, 1, 1) -> 0 RPC sent
            spy.ClearRequests();
            Assert.True(ee.SetPayloadNumericField("pl_jx", 10.0));
            Assert.True(ee.SetPayloadNumericField("pl_jy", 1.0));
            Assert.True(ee.SetPayloadNumericField("pl_jz", 1.0));
            Assert.False(ee.ApplyPayload());
            Assert.Equal("INVALID_INERTIA_TRIANGLE", ee.LastErrorCode);
            Assert.Empty(spy.SnapshotNonPollRequests());

            // G-NEG-06: mass=0 with non-zero inertia -> 0 RPC sent
            Assert.True(ee.SetPayloadNumericField("pl_mass", 0.0));
            Assert.True(ee.SetPayloadNumericField("pl_jx", 0.2));
            Assert.True(ee.SetPayloadNumericField("pl_jy", 0.2));
            Assert.True(ee.SetPayloadNumericField("pl_jz", 0.2));
            Assert.False(ee.ApplyPayload());
            Assert.Equal("INVALID_ZERO_MASS_INERTIA", ee.LastErrorCode);
            Assert.Empty(spy.SnapshotNonPollRequests());

            // Valid payload sends CONFIGURE_TOOL_PAYLOAD and updates 3D HUD CoG
            Assert.True(ee.SetPayloadNumericField("pl_mass", 4.5));
            Assert.True(ee.SetPayloadNumericField("pl_cog_x", 5.0));
            Assert.True(ee.SetPayloadNumericField("pl_cog_y", -2.5));
            Assert.True(ee.SetPayloadNumericField("pl_cog_z", 85.0));
            Assert.True(ee.SetPayloadNumericField("pl_jx", 0.05));
            Assert.True(ee.SetPayloadNumericField("pl_jy", 0.05));
            Assert.True(ee.SetPayloadNumericField("pl_jz", 0.03));
            Assert.True(ee.ApplyPayload());
            var rpc = spy.SnapshotRequests().First(r => r.Type == "CONFIGURE_TOOL_PAYLOAD");
            Assert.Equal(4.5, rpc.Payload!["mass_kg"]!.GetValue<double>(), 3);
            Assert.Equal(85.0, rpc.Payload["cog_xyz_mm"]![2]!.GetValue<double>(), 3);
            Assert.Contains("(5.0,-2.5,85.0)", stage.DisplayedCogText);

            // DERATED / BLOCKED (real SafetyBannerGuard.Evaluate recovery deadlock fix!) / CORRUPT banners
            var derSnap = MakeSnap(wave7: MakeWave7(massKg: 6.0, velScale: 0.65, accelScale: 0.70, staged: true, verified: true, gateOk: true, corrupt: false, status: "OK"));
            stage.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in derSnap);
            Assert.Contains("DERATED", ee.DisplayedPayloadBanner);
            Assert.Contains("DERATED", stage.DisplayedPayloadText);

            // BLOCKER-1 regression: real SafetyBannerGuard.Evaluate sets MotionLocked=true, Reason="PAYLOAD_GATE_BLOCKED" -> CONFIGURE_TOOL_PAYLOAD MUST remain enabled & succeed!
            var guard = new SafetyBannerGuard();
            var blkSnap = MakeSnap(wave7: MakeWave7(massKg: 15.0, velScale: 0.0, accelScale: 0.0, staged: true, verified: false, gateOk: false, corrupt: false, status: "PAYLOAD_OVERLOAD"));
            var realBlkEval = guard.Evaluate(ConnectionFreshnessState.ConnectedFresh, in blkSnap, isJogging: false, windowHasFocus: true, deadmanHeld: false);
            Assert.True(realBlkEval.MotionLocked);
            Assert.Equal("PAYLOAD_GATE_BLOCKED", realBlkEval.Reason);
            stage.ApplyLive(realBlkEval, CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in blkSnap);
            Assert.Contains("BLOCKED", ee.DisplayedPayloadBanner);
            Assert.Contains("PAYLOAD_OVERLOAD", ee.DisplayedPayloadBanner);
            Assert.True(ee.ActionButtons["pl"].IsEnabled);
            Assert.True(ee.NumericFieldButtons["pl_mass"].IsEnabled);
            Assert.True(ee.LoadVerifiedCheckBox.IsEnabled);
            Assert.False(ee.ActionButtons["save"].IsEnabled);
            spy.ClearRequests();
            Assert.True(ee.ApplyPayload());
            Assert.Contains(spy.SnapshotRequests(), r => r.Type == "CONFIGURE_TOOL_PAYLOAD");

            // Hardware E-stop / fault / CORRUPT_REGISTRY MUST stay fail-closed even for payload recovery
            var estopEval = new SafetyBannerEvaluation(SafetyBannerState.FaultOrEstop, "E-STOP", true, false, "ESTOP_ACTIVE");
            stage.ApplyLive(estopEval, CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in blkSnap);
            Assert.False(ee.ActionButtons["pl"].IsEnabled);
            spy.ClearRequests();
            Assert.False(ee.ApplyPayload());
            Assert.Empty(spy.SnapshotNonPollRequests());

            var corSnap = MakeSnap(wave7: MakeWave7(massKg: 4.5, velScale: 1.0, accelScale: 1.0, staged: false, verified: false, gateOk: false, corrupt: true, status: "CORRUPT_REGISTRY"));
            stage.ApplyLive(guard.Evaluate(ConnectionFreshnessState.ConnectedFresh, in corSnap, isJogging: false, windowHasFocus: true, deadmanHeld: false), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in corSnap);
            Assert.Contains("CORRUPT_REGISTRY", ee.DisplayedPayloadBanner);
            Assert.False(ee.ActionButtons["pl"].IsEnabled);
            Assert.False(ee.NumericFieldButtons["pl_mass"].IsEnabled);
            Assert.False(ee.ApplyPayload());
        }
        finally { win.Close(); client.Dispose(); }
    }

    [AvaloniaFact]
    public void M4_06_FramesTree_FourCalibWizards_RigidMatrixSo3_And_Drift()
    {
        var (win, client, spy) = CreateConnectedShell();
        try
        {
            var fv = win.ViewportStage.FramesView;
            ulong fRev = 4, cRev = 2;
            int bPts = 0, pPts = 0;

            spy.BeforeSend = (type, _) =>
            {
                if (type == "GET_CALIBRATION_STATE")
                    return OkReply(type, SeedPayload("GET_CALIBRATION_STATE", p =>
                    {
                        p["base_active"] = bPts > 0 && bPts < 3; p["base_points_recorded"] = bPts; p["base_frame_id"] = "wp_custom"; p["frame_revision"] = fRev;
                        p["frames"] = new JsonArray(new JsonObject
                        {
                            ["frame_id"] = "wp_custom",
                            ["transform_parent_to_frame"] = new JsonArray(0, -1, 0, 120, 1, 0, 0, -40, 0, 0, 1, 80, 0, 0, 0, 1)
                        });
                    }));
                if (type == "GET_WORKCELL_6D_STATE")
                    return OkReply(type, SeedPayload("GET_WORKCELL_6D_STATE", p => { p["configured"] = true; p["workpiece_frame_id"] = "wp_custom"; p["last_base4_valid"] = true; p["last_base4_frame_id"] = "wp_custom"; p["last_base4_rms_mm"] = 0.123; }));
                if (type == "GET_EXTERNAL_AXES")
                    return OkReply(type, SeedPayload("GET_EXTERNAL_AXES", p => { p["configured"] = true; p["calib_phase"] = "POSITIONER_BASE"; p["points_recorded"] = pPts; p["points_required"] = 3; p["verified"] = true; p["max_verify_deviation_mm"] = 0.09; p["calib_revision"] = cRev; }));
                if (type == "START_BASE_CALIBRATION") { bPts = 0; return OkReply(type, new JsonObject { ["ok"] = true }); }
                if (type == "RECORD_BASE_POINT") { bPts++; return OkReply(type, new JsonObject { ["ok"] = true }); }
                if (type == "FINISH_BASE_CALIBRATION" || type == "CALIBRATE_BASE_INDIRECT_4PT") { fRev++; return OkReply(type, new JsonObject { ["ok"] = true }); }
                if (type == "CALIBRATE_EXTERNAL_ROOT_4PIN") { cRev++; return OkReply(type, new JsonObject { ["ok"] = true }); }
                if (type == "START_POSITIONER_CALIB") { pPts = 0; return OkReply(type, new JsonObject { ["ok"] = true }); }
                if (type == "RECORD_POSITIONER_POINT") { pPts++; return OkReply(type, new JsonObject { ["ok"] = true }); }
                if (type == "FINISH_POSITIONER_CALIB") { cRev++; return OkReply(type, new JsonObject { ["ok"] = true }); }
                return null;
            };

            var snap = MakeSnap();
            win.ViewportStage.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap);
            Assert.True(fv.RefreshFromDaemon());
            Assert.True(fv.SelectFrame("wp_custom"));
            Assert.Contains("SO(3) 4x4: OK", fv.DisplayedMatrixSummary);
            Assert.Contains("(120.0,-40.0,80.0)mm", fv.DisplayedMatrixSummary);
            Assert.Contains("90.0", fv.DisplayedMatrixSummary);

            foreach (var bad in new[] { "world", "base", "flange", "tcp", "posroot", "", "bad/id" })
                Assert.False(FramesCalibrationView.IsSafeCustomFrameId(bad));
            Assert.True(FramesCalibrationView.IsSafeCustomFrameId("wp_table_1"));

            // 1) Base3Pt Wizard + RetryLastPoint restarts START_BASE_CALIBRATION + auto-open Move sidebar + ADR-010 drift banner
            Assert.True(fv.CreateCustomFrameDraft("wp_table_1"));
            fv.SelectWizard("Base3Pt");
            Assert.True(fv.StartWizard());
            Assert.Equal(MultitaskSidebarTab.Move, win.ActiveSidebarTab);
            Assert.True(fv.RecordWizardPoint([0, 50, 20]));
            spy.ClearRequests();
            Assert.True(fv.RetryLastPoint());
            Assert.Contains(spy.SnapshotRequests(), r => r.Type == "START_BASE_CALIBRATION");
            for (int i = 0; i < 3; i++) Assert.True(fv.RecordWizardPoint([100.0 * i, 50.0, 20.0]));
            Assert.True(fv.FinishWizard());
            Assert.True(fv.IsDriftWarningVisible);

            // 2) Base4Pt Indirect Wizard with RetryLastPoint
            fv.SelectWizard("Base4Pt");
            Assert.True(fv.StartWizard());
            for (int i = 0; i < 4; i++)
            {
                Assert.True(fv.SetCadPointMm(100 * i, 20 * i, 0));
                Assert.True(fv.RecordWizardPoint([300 + 100 * i, 20 * i, 150]));
            }
            Assert.Equal(4, fv.PointsRecorded);
            Assert.True(fv.RetryLastPoint());
            Assert.Equal(3, fv.PointsRecorded);
            Assert.True(fv.SetCadPointMm(300, 60, 0));
            Assert.True(fv.RecordWizardPoint([600, 60, 150]));
            spy.ClearRequests();
            Assert.True(fv.FinishWizard());
            Assert.Contains(spy.SnapshotRequests(), r => r.Type == "CALIBRATE_BASE_INDIRECT_4PT");

            // 3) Ext4Pin Wizard: 6-DOF with extDeg==null fails closed (no [0,0] fabrication); 9-DOF (6R+1P+2R) extracts rotary E2/E3 live & sends max_error_mm!
            fv.SelectWizard("Ext4Pin");
            Assert.True(fv.StartWizard());
            Assert.False(fv.RecordWizardPoint([500, 0, 200], null));
            Assert.Equal("TELEMETRY_INVALID", fv.LastErrorCode);
            for (int i = 0; i < 4; i++)
            {
                var q9 = new double[11];
                q9[6] = 0.55; // prismatic rail E1 (skipped!)
                q9[7] = HmiUnits.DegToRad(15.0 * i);
                q9[8] = HmiUnits.DegToRad(-10.0 * i);
                var snap9 = MakeSnap(activeJoints: 9, armDof: 6, mask: 0x0040, q11: q9, tcpXyzMm: [500 + 10 * i, 0, 200]);
                win.ViewportStage.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap9);
                Assert.True(fv.RecordWizardPoint());
            }
            spy.ClearRequests();
            Assert.True(fv.FinishWizard());
            var pin = spy.SnapshotRequests().First(r => r.Type == "CALIBRATE_EXTERNAL_ROOT_4PIN");
            Assert.Equal(HmiUnits.DegToRad(15.0), pin.Payload!["ext_samples_rad"]![1]![0]!.GetValue<double>(), 5);
            Assert.Equal(HmiUnits.DegToRad(-10.0), pin.Payload["ext_samples_rad"]![1]![1]!.GetValue<double>(), 5);
            Assert.Equal(3.0, pin.Payload["max_error_mm"]!.GetValue<double>(), 5);
            Assert.Null(pin.Payload["max_err_mm"]);

            // 4) Pos3Phase Wizard: rejects malformed ptBaseMm/extDeg, RetryLastPoint restarts START_POSITIONER_CALIB
            fv.SelectWizard("Pos3Phase");
            Assert.True(fv.StartWizard());
            spy.ClearRequests();
            Assert.False(fv.RecordWizardPoint([double.NaN, 0, 0], [10, 0]));
            Assert.Equal("INVALID_PAYLOAD", fv.LastErrorCode);
            Assert.False(fv.RecordWizardPoint([400, 0, 150], [999, 0]));
            Assert.Equal("INVALID_PAYLOAD", fv.LastErrorCode);
            Assert.Empty(spy.SnapshotNonPollRequests());
            Assert.True(fv.RetryLastPoint());
            Assert.Contains(spy.SnapshotRequests(), r => r.Type == "START_POSITIONER_CALIB");
            for (int i = 0; i < 3; i++) Assert.True(fv.RecordWizardPoint([400, 0, 150 + 20 * i], [10.0 * i, 0]));
            spy.ClearRequests();
            Assert.True(fv.FinishWizard());
            Assert.Contains(spy.SnapshotRequests(), r => r.Type == "FINISH_POSITIONER_CALIB");

            // SO(3) Rigid 4x4 matrix validation including gimbal-lock pitch = +90 deg
            double[] gimbalLock = [0, 0, 1, 10, 0, 1, 0, 20, -1, 0, 0, 30, 0, 0, 0, 1];
            Assert.True(fv.ValidateAndDisplayRigidMatrix(gimbalLock));
            Assert.True(fv.IsRigidMatrixValid);
            Assert.DoesNotContain("NaN", fv.DisplayedMatrixSummary);
            double[] validId = [1, 0, 0, 250, 0, 1, 0, -50, 0, 0, 1, 100, 0, 0, 0, 1];
            Assert.True(fv.ValidateAndDisplayRigidMatrix(validId));
            Assert.True(fv.IsRigidMatrixValid);
            double[] nonOrtho = [2, 0, 0, 250, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
            Assert.False(fv.ValidateAndDisplayRigidMatrix(nonOrtho));
            Assert.False(fv.IsRigidMatrixValid);
            double[] reflDetNeg = [-1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
            Assert.False(fv.ValidateAndDisplayRigidMatrix(reflDetNeg));
        }
        finally { win.Close(); client.Dispose(); }
    }

    [AvaloniaFact]
    public void M4_07_MotionProfiles_DefaultsCrudKeypadAffectedUndoAndSafeDelete()
    {
        var win = CreateStandaloneShell();
        try
        {
            var mp = win.ViewportStage.MotionProfilesView;
            var snap = MakeSnap();
            win.ViewportStage.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in snap);

            Assert.Equal(3, mp.Profiles.Count);
            Assert.Contains(mp.Profiles, p => p.Name == "Joint_Safe");
            Assert.Contains(mp.Profiles, p => p.Name == "Linear_Approach");
            Assert.Contains(mp.Profiles, p => p.Name == "Process_Weld");

            mp.SetGroupFilter(MotionProfileGroup.Process);
            Assert.Equal(MotionProfileGroup.Process, mp.ActiveGroupFilter);
            mp.SetGroupFilter(null);

            Assert.True(mp.AddProfile("Fast_Weld", MotionProfileGroup.Linear));
            Assert.False(mp.AddProfile("Fast_Weld"));
            Assert.Equal("DUPLICATE_PROFILE_NAME", mp.LastErrorCode);
            Assert.False(mp.SaveProfile("   "));
            Assert.Equal("EMPTY_PROFILE_NAME", mp.LastErrorCode);
            Assert.True(mp.DuplicateSelectedProfile());
            Assert.Equal(5, mp.Profiles.Count);

            // UP-11 Keypad validation + >250 mm/s limit warning
            Assert.True(mp.SelectProfile("Fast_Weld"));
            var kpWrongUnit = new TouchNumericKeypadDialog("Speed", "deg", 300, 0.1, 1500);
            Assert.True(kpWrongUnit.TryConfirmAndClose());
            Assert.False(mp.CommitKeypadResult("speed_mm_s", kpWrongUnit));
            Assert.False(mp.SetNumericField("vel_scale", 1.5));
            Assert.Equal("INVALID_VEL_SCALE", mp.LastErrorCode);
            Assert.True(mp.SetNumericField("vel_scale", 0.55));
            Assert.True(mp.SetNumericField("speed_mm_s", 320.0));
            Assert.True(mp.SetNumericField("c_dis_mm", 8.0));
            Assert.Contains("250 mm/s", mp.DisplayedLimitWarning);
            Assert.True(mp.SaveProfile());

            // Seed 2 motion nodes in SkillFlow tree, assign profile, verify preview & Undo-able Apply
            var panel = win.PolyScopePanel;
            panel.TreeModel.RootNodes.Clear();
            var n1 = new SkillFlowTreeNode { NodeId = "n_j1", Kind = SkillFlowNodeKind.MoveJ, VelScale = 0.2, SpeedMmS = 80, CDisMm = 0, TargetQDeg = [0, -30, 60, 0, 45, 0] };
            var n2 = new SkillFlowTreeNode { NodeId = "n_l1", Kind = SkillFlowNodeKind.MoveL, VelScale = 0.2, SpeedMmS = 80, CDisMm = 2, TargetXyzRpyMmRad = [400, 0, 250, 0, 1.57, 0] };
            panel.TreeModel.RootNodes.Add(n1);
            panel.TreeModel.RootNodes.Add(n2);
            panel.EditorEngine.SelectedNodeId = "n_j1";
            Assert.True(mp.AssignSelectedNodeToCurrentProfile());
            panel.EditorEngine.SelectedNodeId = "n_l1";
            Assert.True(mp.AssignSelectedNodeToCurrentProfile());
            Assert.Equal(2, mp.AffectedNodeCount);
            Assert.Equal(320.0, n2.SpeedMmS, 3);

            // Modify profile -> Apply to affected nodes -> Undo rolls back last node
            Assert.True(mp.SetNumericField("speed_mm_s", 180.0));
            Assert.True(mp.SetNumericField("c_dis_mm", 4.0));
            Assert.True(mp.ApplySelectedProfileToAffectedNodes());
            Assert.Equal(180.0, n1.SpeedMmS, 3);
            Assert.Equal(180.0, n2.SpeedMmS, 3);
            Assert.Equal(4.0, n2.CDisMm, 3);
            Assert.True(panel.EditorEngine.Undo());
            Assert.Equal(320.0, panel.TreeModel.RootNodes[1].SpeedMmS, 3);

            // Safe Delete downgrades inheriting nodes to Local Override keeping exact numeric values & compiling cleanly
            Assert.True(mp.DeleteSelectedProfile());
            Assert.Null(mp.GetProfileNameForNode("n_j1"));
            Assert.Null(mp.GetProfileNameForNode("n_l1"));
            Assert.Equal(180.0, panel.TreeModel.RootNodes[0].SpeedMmS, 3);
            var (valid, errCode, detail) = panel.TreeModel.Validate();
            Assert.True(valid, $"{errCode}: {detail}");
            Assert.Contains("skill-flow/1.0", panel.TreeModel.SerializeToSkillFlowJson());

            // Read-only lock in Auto mode or Operator role
            mp.ApplyLiveState(CellOperatingMode.Auto, HmiUserRole.Expert, false);
            Assert.False(mp.AddProfile("Blocked_Auto"));
            Assert.Equal("EDIT_LOCKED", mp.LastErrorCode);
            mp.ApplyLiveState(CellOperatingMode.ManualT1, HmiUserRole.Operator, false);
            Assert.False(mp.AddProfile("Blocked_Op"));
        }
        finally { win.Close(); }
    }

    [AvaloniaFact]
    public void Fuzz_10500_PayloadRigidZonesAndViewportExtremeHalfExtents_NeverThrows()
    {
        var rng = new Random(20261205);
        double[] specials = [double.NaN, double.PositiveInfinity, double.NegativeInfinity, -1e9, -1e-6, 0.0, 1e-13, 0.05, 4.5, 500.0, 20000.0, 1e300, double.MaxValue];
        double RandVal() => rng.Next(4) == 0 ? specials[rng.Next(specials.Length)] : (rng.NextDouble() * 400.0 - 50.0);

        // 1) 3,500 payload fuzz cases
        for (int i = 0; i < 3500; i++)
        {
            double m = RandVal();
            double[] cog = [RandVal(), RandVal(), RandVal()];
            double[] j = [RandVal(), RandVal(), RandVal()];
            bool ok = EndEffectorsTcpPayloadView.ValidatePayloadClient("tcp_f", m, cog, j, null, null, null, out var code, out _);
            if (!ok) Assert.False(string.IsNullOrEmpty(code));
            if (ok)
            {
                Assert.True(double.IsFinite(m) && m >= 0);
                Assert.True(j[0] + j[1] + 1e-12 >= j[2] && j[1] + j[2] + 1e-12 >= j[0] && j[2] + j[0] + 1e-12 >= j[1]);
                if (m == 0) Assert.All(j, v => Assert.True(v <= 1e-12));
            }
        }

        // 2) 2,500 rigid matrix & frame ID fuzz cases
        for (int i = 0; i < 2500; i++)
        {
            var mat = new double[i % 7 == 0 ? 12 : 16];
            for (int k = 0; k < mat.Length; k++) mat[k] = RandVal();
            _ = Workcell6dSupervisionFormatter.IsValidRigid16(mat);
            _ = FramesCalibrationView.IsSafeCustomFrameId(i % 3 == 0 ? "base" : $"id_{rng.Next()}_{(char)(rng.Next(32, 126))}");
        }

        // 3) 2,000 workspace zone JSON fuzz cases + 2,500 viewport extreme HalfExtents (B23-DEBT-01)
        var vp = new AvaloniaOpenGlViewportAdapter();
        var stage = new Viewport3DHudOverlay(vp);
        try
        {
            string[] badJsons = ["", "{", "[]", "{\"cartesian_zones\":null}",
                "{\"cartesian_zones\":[{\"id\":1,\"mode\":\"INSIDE_STOP\",\"origin_xyz_mm\":[1e300,0,0],\"origin_rpy_rad\":[0,0,0],\"min_xyz_mm\":[-1e308,-1e308,-1e308],\"max_xyz_mm\":[1e308,1e308,1e308]}]}",
                "{\"cartesian_zones\":[{\"id\":2,\"mode\":\"INSIDE_STOP\",\"origin_xyz_mm\":[100,200,300],\"origin_rpy_rad\":[0,0,0],\"min_xyz_mm\":[-500000,-500000,-500000],\"max_xyz_mm\":[500000,500000,500000]}]}",
                "{\"cartesian_zones\":[{\"id\":3,\"mode\":\"INSIDE_STOP\",\"origin_xyz_mm\":[0,0,0],\"origin_rpy_rad\":[0,0,0],\"min_xyz_mm\":[10,10,10],\"max_xyz_mm\":[-10,-10,-10]}]}"];
            for (int i = 0; i < 2000; i++)
            {
                string j = i < badJsons.Length ? badJsons[i] : badJsons[rng.Next(badJsons.Length)];
                _ = stage.SyncWorkspaceZonesFromJson(j, rng.Next(0, 5));
            }

            // Degenerate rotation / NaN camera resilience (Code MAJOR-9)
            var badRotNode = new SceneNodeSnapshot("bad_rot", SceneNodeKind.Obstacle,
                new(new Mat3d(2, 0, 0, 0, 0, 0, 0, 0, 1), new Vec3d(100, 0, 200)), new Vec3d(50, 50, 50), null, "bad");
            var badRotSnap = new ImmutableSceneGraphSnapshot(999, 999, 999, [badRotNode], [], [], [], [], []);
            vp.SyncSceneGraph(in badRotSnap);
            Assert.Equal(0, vp.RenderedNodeCount);
            vp.YawRad = float.NaN; vp.PitchRad = float.PositiveInfinity; vp.DistanceMm = float.NaN;
            vp.CameraTargetMm = new System.Numerics.Vector3(float.NaN, 0, 0);
            Assert.Null(vp.PickAtScreenPoint(320, 240, 640, 480));
            vp.ApplyViewPreset(ViewportPreset.Iso);

            for (int i = 0; i < 2500; i++)
            {
                double hx = RandVal(), hy = RandVal(), hz = RandVal();
                var n = new SceneNodeSnapshot($"f_{i % 8}", SceneNodeKind.WorkspaceZone,
                    new(Mat3d.Identity, new Vec3d(double.IsFinite(hx) ? Math.Clamp(hx, -5000, 5000) : 0, 0, 300)),
                    new Vec3d(hx, hy, hz), null, "fuzz");
                var snap = new ImmutableSceneGraphSnapshot((ulong)i, i, (ulong)i, [n], [], [], [], [], []);
                vp.SyncSceneGraph(in snap);
                _ = vp.PickAtScreenPoint(RandVal(), RandVal(), 640, 480);
                if (i % 50 == 0)
                {
                    Assert.Null(vp.PickAtScreenPoint(1e300, double.MaxValue, 640, 480));
                    Assert.Null(vp.PickAtScreenPoint(320, 240, double.NaN, 1e300));
                    vp.ApplyViewPreset(ViewportPreset.FitAll);
                }
                Assert.True(float.IsFinite(vp.DistanceMm) && vp.DistanceMm is >= 200f and <= 20000f);
            }
        }
        finally { vp.Dispose(); }
    }

    [AvaloniaFact]
    public async Task Round2_Regressions_FailClosedDefaults_OffUiKeypad_ProgramReset_And_G_POS_08()
    {
        var (win, client, spy) = CreateConnectedShell();
        try
        {
            var stage = win.ViewportStage;
            var ee = stage.EndEffectorsView;
            var fv = stage.FramesView;
            var mp = stage.MotionProfilesView;

            // Code MAJOR-10: MotionProfiles starts fail-closed before ApplyLiveState (fresh disconnected shell)
            var freshWin = CreateStandaloneShell();
            try
            {
                Assert.False(freshWin.ViewportStage.MotionProfilesView.AddProfile("FailClosedBeforeLive"));
                Assert.Equal("EDIT_LOCKED", freshWin.ViewportStage.MotionProfilesView.LastErrorCode);
            }
            finally { freshWin.Close(); }

            // Code MAJOR-6: CloseActiveKeypad off-UI-thread marshals safely without throwing
            await Task.Run(() => { ee.CloseActiveKeypad(); fv.CloseActiveKeypad(); mp.CloseActiveKeypad(); });
            FlushUi();

            // Code MAJOR-4: stale clears CoG & disables numeric field buttons; TCP switch clears CoG
            spy.BeforeSend = (type, _) =>
            {
                if (type == "CONFIGURE_TOOL_PAYLOAD" || type == "START_TCP_CALIBRATION" || type == "RECORD_CALIBRATION_POINT"
                    || type == "FINISH_CALIBRATION" || type == "START_BASE_CALIBRATION" || type == "RECORD_BASE_POINT"
                    || type == "FINISH_BASE_CALIBRATION" || type == "UPSERT_TOOL")
                    return OkReply(type, new JsonObject { ["ok"] = true });
                if (type == "GET_TOOL_LIST") return OkReply(type, new JsonObject
                {
                    ["active_tcp_id"] = "torch_1",
                    ["revision"] = 5,
                    ["tools"] = new JsonArray(
                        new JsonObject { ["tcp_id"] = "torch_1", ["tcp_xyz_mm"] = new JsonArray(0, 0, 120), ["tcp_rpy_rad"] = new JsonArray(0, 0, 0) },
                        new JsonObject { ["tcp_id"] = "mig_g08", ["tcp_xyz_mm"] = new JsonArray(0, 0, 140), ["tcp_rpy_rad"] = new JsonArray(0, 0, 0) })
                });
                if (type == "GET_CALIBRATION_STATE") return OkReply(type, SeedPayload("GET_CALIBRATION_STATE", p => { p["frame_revision"] = 9; }));
                return null;
            };
            var live1 = MakeSnap(tcpId: "torch_1");
            stage.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in live1);
            Assert.True(ee.ApplyPayload());
            Assert.Contains("85.0", stage.DisplayedCogText);
            var live2 = MakeSnap(tcpId: "torch_2");
            stage.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in live2);
            Assert.Equal("CoG: —", stage.DisplayedCogText);
            stage.ApplyLive(StaleEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, MakeSnap(freshness: ConnectionFreshnessState.StaleTelemetry));
            Assert.False(ee.NumericFieldButtons["tcp_x"].IsEnabled);
            Assert.False(fv.CadPointButtons["cad_x"].IsEnabled);
            Assert.False(fv.PosPhaseComboBox.IsEnabled);

            // Code MAJOR-10: ProgramId change clears node-profile mapping; Apply rejects before saving when no affected nodes or editor locked
            stage.ApplyLive(SafeEval(), CellOperatingMode.ManualT1, HmiUserRole.Expert, true, in live1);
            var panel = win.PolyScopePanel;
            panel.TreeModel.ProgramId = "prog_A";
            panel.TreeModel.RootNodes.Clear();
            panel.TreeModel.RootNodes.Add(new SkillFlowTreeNode { NodeId = "m1", Kind = SkillFlowNodeKind.MoveL, VelScale = 0.2, SpeedMmS = 80, CDisMm = 2, TargetXyzRpyMmRad = [400, 0, 250, 0, 1.57, 0] });
            panel.EditorEngine.SelectedNodeId = "m1";
            Assert.True(mp.AssignSelectedNodeToCurrentProfile());
            Assert.Equal("Joint_Safe", mp.GetProfileNameForNode("m1"));
            panel.TreeModel.ProgramId = "prog_B";
            mp.RefreshAffectedPreview();
            Assert.Null(mp.GetProfileNameForNode("m1"));
            mp.ProfileNameBox.Text = "ShouldNotMutate";
            Assert.False(mp.ApplySelectedProfileToAffectedNodes());
            Assert.Equal("NO_AFFECTED_NODES", mp.LastErrorCode);
            Assert.Equal("Joint_Safe", mp.SelectedProfile!.Name);
            mp.ProfileNameBox.Text = "Joint_Safe";

            // CancelWizard during daemon-active 4-Pt stays cancelled across RefreshFromDaemon
            bool daemonTcpActive = true;
            var origBefore = spy.BeforeSend;
            spy.BeforeSend = (type, p) =>
            {
                if (type == "GET_CALIBRATION_STATE")
                    return OkReply(type, SeedPayload("GET_CALIBRATION_STATE", q => { q["tcp_active"] = daemonTcpActive; q["tcp_id"] = "mig_g08"; q["frame_revision"] = 9; }));
                return origBefore!(type, p);
            };
            Assert.True(ee.AddNewToolDraft("mig_g08"));
            Assert.True(ee.StartTcp4PtWizard());
            ee.CancelWizard();
            Assert.False(ee.IsWizardActive);
            Assert.True(ee.RefreshFromDaemon());
            Assert.False(ee.IsWizardActive);
            daemonTcpActive = false;
            spy.BeforeSend = origBefore;

            // G-POS-08 combined end-to-end flow: TCP 4-Pt + Payload + Base 3-Pt + MotionProfile Apply -> valid skill-flow/1.0 JSON
            Assert.True(ee.SelectTool("mig_g08"));
            Assert.True(ee.StartTcp4PtWizard());
            for (int i = 0; i < 4; i++) Assert.True(ee.RecordTcpPoint([0.1 * i, -0.2, 0.3, 0, 0.5, 0]));
            Assert.True(ee.FinishTcpWizard());
            Assert.True(ee.ApplyPayload());
            Assert.True(fv.CreateCustomFrameDraft("wp_g08"));
            fv.SelectWizard("Base3Pt");
            Assert.True(fv.StartWizard());
            for (int i = 0; i < 3; i++) Assert.True(fv.RecordWizardPoint([100.0 * i, 50.0, 20.0]));
            Assert.True(fv.FinishWizard());
            Assert.True(mp.AddProfile("G08_Weld", MotionProfileGroup.Process));
            Assert.True(mp.SetNumericField("speed_mm_s", 18.0));
            Assert.True(mp.SaveProfile());
            panel.EditorEngine.SelectedNodeId = "m1";
            Assert.True(mp.AssignSelectedNodeToCurrentProfile());
            Assert.Equal(18.0, panel.TreeModel.RootNodes[0].SpeedMmS, 3);
            var (okVal, ec, dt) = panel.TreeModel.Validate();
            Assert.True(okVal, $"{ec}: {dt}");
            Assert.Contains("skill-flow/1.0", panel.TreeModel.SerializeToSkillFlowJson());

            // Deleting all profiles clears ProfileNameBox.Text
            while (mp.Profiles.Count > 0) Assert.True(mp.DeleteSelectedProfile());
            Assert.Equal("", mp.ProfileNameBox.Text);
        }
        finally { win.Close(); client.Dispose(); }
    }
}
