using System.Diagnostics;
using System.Globalization;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Headless.XUnit;
using Avalonia.Input;
using Avalonia.Interactivity;
using Avalonia.Threading;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.DesignSystem;
using RobotHmi.Cobot.PolyScope;
using RobotHmi.Cobot.Shell;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using Xunit;

namespace RobotHmi.Cobot.Tests;

/// <summary>
/// CI-U5 R3 4-group &amp; Golden verification suite (M3-09, M3-10, Seam-Overlap Restart, MoveCirc/Slin/PtpSpline,
/// G-POS-02/03/04/07, G-NEG-01/02/07/09/11, CI-U4-DEBT-01 #4, 64-state Property, >=10,500 Fuzz, Real-TCP Timing).
/// </summary>
public sealed class CobotBurstPreflightAndBstepR3Tests
{
    private sealed class WireSpyTransport(InMemoryMockTransport inner) : IHmiIpcTransport
    {
        private readonly object _gate = new();
        private readonly List<(string Type, JsonObject? Payload, int TimeoutMs)> _sent = [];
        public Func<string, JsonObject?, IpcEnvelopeDto, IpcEnvelopeDto>? RewriteReply { get; set; }
        public IReadOnlyList<(string Type, JsonObject? Payload, int TimeoutMs)> SnapshotRequests() { lock (_gate) return [.. _sent]; }
        public int SentCount { get { lock (_gate) return _sent.Count; } }
        public bool IsConnected => inner.IsConnected;
        public void Connect(string repEndpoint, string pubEndpoint, int timeoutMs = 2000) => inner.Connect(repEndpoint, pubEndpoint, timeoutMs);
        public void Disconnect() => inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => inner.TryPollEvent(out envelope, timeoutMs);
        public IpcEnvelopeDto SendRequest(string type, string correlationId, JsonObject? payload = null, int timeoutMs = 1500)
        {
            var copy = payload is null ? null : JsonNode.Parse(payload.ToJsonString()) as JsonObject;
            lock (_gate) _sent.Add((type, copy, timeoutMs));
            var reply = inner.SendRequest(type, correlationId, payload, timeoutMs);
            return RewriteReply is not null ? RewriteReply(type, payload, reply) : reply;
        }
        public void Dispose() => inner.Dispose();
    }

    private sealed class SpyViewportAdapter : IScene3DViewportAdapter
    {
        public SourceSpanDto LastHighlightedSpan { get; private set; } = SourceSpanDto.Empty;
        public event EventHandler<ScenePickEventArgs>? EntityPicked;
        public void SyncSceneGraph(in ImmutableSceneGraphSnapshot graph) { }
        public void SetHighlightSpan(in SourceSpanDto activeSpan) => LastHighlightedSpan = activeSpan;
        public void RaisePick(string nodeId) => EntityPicked?.Invoke(this, new ScenePickEventArgs(
            "path_" + nodeId, default, Vec3d.Zero, Vec3d.Zero, 0, nodeId,
            new SourceSpanDto(0, 1, 1, SourceDialectKind.SkillFlowJson, 0, nodeId)));
    }

    private static void Click(Button b) => b.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));

    private static void PressButton(Button b)
    {
        var ptr = new Pointer(1, PointerType.Touch, true);
        var props = new PointerPointProperties(RawInputModifiers.LeftMouseButton, PointerUpdateKind.LeftButtonPressed);
        b.RaiseEvent(new PointerPressedEventArgs(b, ptr, b, new Point(10, 10), 1, props, KeyModifiers.None));
    }

    private static void ReleaseButton(Button b)
    {
        var ptr = new Pointer(1, PointerType.Touch, false);
        var props = new PointerPointProperties(RawInputModifiers.None, PointerUpdateKind.LeftButtonReleased);
        b.RaiseEvent(new PointerReleasedEventArgs(b, ptr, b, new Point(10, 10), 2, props, KeyModifiers.None, MouseButton.Left));
    }

    private static void LoseCapture(Button b)
    {
        var ptr = new Pointer(1, PointerType.Touch, false);
        b.RaiseEvent(new PointerCaptureLostEventArgs(b, ptr));
    }

    private static void ExitButton(Button b)
    {
        var ptr = new Pointer(1, PointerType.Touch, false);
        var props = new PointerPointProperties(RawInputModifiers.LeftMouseButton, PointerUpdateKind.Other);
        b.RaiseEvent(new PointerEventArgs(InputElement.PointerExitedEvent, b, ptr, b, new Point(-5, -5), 3, props, KeyModifiers.None));
    }

    private static void EnterKeypadValue(TouchNumericKeypadDialog kp, string chars)
    {
        kp.ApplyKey("CLEAR");
        foreach (char c in chars) kp.ApplyKey(c == '-' ? "+/-" : c.ToString());
        kp.TryConfirmAndClose();
    }

    private static TelemetrySnapshotV11 BuildSnap(
        CellOperatingMode mode = CellOperatingMode.ManualT1,
        string orchState = "PAUSED",
        bool bcoComplete = true,
        bool arcOn = false,
        bool arcCmd = false,
        bool includeWeld = true,
        bool pausedInSeam = false,
        bool weldIntAck = false,
        bool overlapReady = false,
        string arrowState = "READY_AT_LINE",
        string stepMode = "GO",
        SourceSpanDto? activeSpan = null,
        ConnectionFreshnessState freshness = ConnectionFreshnessState.ConnectedFresh)
    {
        var jp = new JointPositionsDto(
            QRad: [0.1, -0.5, 0.8, -1.2, -1.5, 0.2], QdRadS: new double[6], TcpId: "tcp_0", FrameId: "base",
            TcpXyzMm: [510.5, 22.0, 315.0], TcpRpyRad: [0.0, HmiUnits.DegToRad(90.0), HmiUnits.DegToRad(-30.0)],
            ActiveJoints: 6, ArmDof: 6, JointKindMask11: 0, Q11: null);
        var bs = new BurstStatusExtensionDto(
            ActiveSpan: activeSpan ?? SourceSpanDto.Empty, BstepArrowState: arrowState, OrchestratorState: orchState,
            StepMode: stepMode, BcoComplete: bcoComplete, ArcEnableCmd: arcCmd, PostflowGasActive: false,
            PowerSourceLockedOff: !arcOn, BurstDryRun: false, PausedInSeam: pausedInSeam,
            WeldInterruptAcked: weldIntAck, SeamOverlapRestartReady: overlapReady, BurstFaultCode: "", UserRole: HmiUserRoleWire.Expert);
        WeldStateSnapshotDto? ws = includeWeld ? new WeldStateSnapshotDto(
            true, true, "mig_1", arcOn ? "ARC_ON" : "IDLE", "", "NONE", 0, 10,
            arcCmd, arcOn, false, true, false, false, false, "", "", 0, 0, 0, 0, 0, 0, 0, 0) : null;
        return new TelemetrySnapshotV11(
            IpcCodec.SchemaV11, 1, 10, 1000, freshness, mode, null, bs, null, jp, ws, null, null, null, false);
    }

    private static void ElevateToExpert(OmniCoreMainWindow win, CobotDaemonClient dc)
    {
        Assert.True(dc.SwitchUserRole(HmiUserRole.Expert, "kuka_expert").Ok);
        win.ShellHost.SetUserRole(HmiUserRole.Expert);
        win.SyncNavAccessGates();
        _ = dc.PollNow();
        Dispatcher.UIThread.RunJobs();
    }

    [AvaloniaFact]
    public void G_POS_02_MoveCirc_Slin_PtpSpline_JsonParity_BadCircAux_Toolbox_Inspector_CaptureAndLocale()
    {
        // 1. Model JSON round-trip parity with SkillFlowFrontendCompiler ("circ", "slin", "ptp_spline", "aux_xyz_rpy_mm_rad", "use_rtcp", "ex_ax_ignore_mask")
        var m = new SkillFlowTreeModel { ProgramId = "circ_prog", ModuleName = "CIRC_MOD" };
        m.RootNodes.Add(new SkillFlowTreeNode
        {
            NodeId = "n_circ", Kind = SkillFlowNodeKind.MoveCirc, Label = "Weld Arc Curve",
            TargetXyzRpyMmRad = [500.5, 45.25, 320.0, 0.1, 0.2, 0.3],
            AuxXyzRpyMmRad = [475.25, 22.5, 340.75, 0.05, 0.15, 0.25],
            SpeedMmS = 75.0, VelScale = 0.3, CDisMm = 1.5, UseRtcp = true, ExAxIgnoreMask = (byte)0x3
        });
        m.RootNodes.Add(CommandsToolboxModal.CreateDefaultNode(SkillFlowNodeKind.MoveSlin, "n_slin", "SLIN"));
        m.RootNodes.Add(CommandsToolboxModal.CreateDefaultNode(SkillFlowNodeKind.MovePtpSpline, "n_ptps", "PTP Spline"));

        Assert.True(m.Validate().Valid);
        string json = m.SerializeToSkillFlowJson();
        Assert.Contains("\"type\":\"circ\"", json);
        Assert.Contains("\"aux_xyz_rpy_mm_rad\"", json);
        Assert.Contains("\"use_rtcp\":true", json);
        Assert.Contains("\"ex_ax_ignore_mask\":3", json);
        Assert.Contains("\"type\":\"slin\"", json);
        Assert.Contains("\"type\":\"ptp_spline\"", json);

        var rt = SkillFlowTreeModel.DeserializeFromSkillFlowJson(json);
        Assert.True(rt.Validate().Valid);
        Assert.Equal(3, rt.RootNodes.Count);
        Assert.Equal(SkillFlowNodeKind.MoveCirc, rt.RootNodes[0].Kind);
        Assert.NotNull(rt.RootNodes[0].AuxXyzRpyMmRad);
        Assert.Equal([475.25, 22.5, 340.75, 0.05, 0.15, 0.25], rt.RootNodes[0].AuxXyzRpyMmRad!);
        Assert.True(rt.RootNodes[0].UseRtcp);
        Assert.Equal((byte)0x3, rt.RootNodes[0].ExAxIgnoreMask);
        Assert.Equal(SkillFlowNodeKind.MoveSlin, rt.RootNodes[1].Kind);
        Assert.Equal(SkillFlowNodeKind.MovePtpSpline, rt.RootNodes[2].Kind);

        // 2. BAD_CIRC_AUX validation & deserialization fail-closed
        foreach (double[]? badAux in new double[]?[] { null, [1, 2, 3], [1, 2, 3, 4, 5, double.NaN], [1, 2, 3, 4, 5, double.PositiveInfinity], [1e7, 0, 0, 0, 0, 0] })
        {
            var bad = new SkillFlowTreeModel();
            bad.RootNodes.Add(new SkillFlowTreeNode
            {
                NodeId = "bad_c", Kind = SkillFlowNodeKind.MoveCirc,
                TargetXyzRpyMmRad = [500, 0, 320, 0, 0, 0], AuxXyzRpyMmRad = badAux
            });
            var (ok, code, _) = bad.Validate();
            Assert.False(ok);
            Assert.Equal("BAD_CIRC_AUX", code);

            var eng = new SkillFlowEditorEngine(bad);
            var rep = eng.ValidateDetailed();
            Assert.False(rep.Valid);
            Assert.Equal("BAD_CIRC_AUX", rep.FirstErrorCode);
        }
        var badCircEx = Assert.Throws<InvalidDataException>(() => SkillFlowTreeModel.DeserializeFromSkillFlowJson(
            "{\"schema_version\":\"skill-flow/1.0\",\"program_id\":\"p\",\"module_name\":\"M\",\"nodes\":[{\"node_id\":\"c1\",\"type\":\"circ\",\"target_xyz_rpy_mm_rad\":[1,2,3,0,0,0]}]}"));
        Assert.Contains("BAD_CIRC_AUX", badCircEx.Message);

        // 3. Toolbox exposes MoveC (Circ), SLIN, PTP Spline without stale CI-U5 deferral note, and formats with InvariantCulture under vi-VN
        var prevCulture = CultureInfo.CurrentCulture;
        try
        {
            CultureInfo.CurrentCulture = new CultureInfo("vi-VN");
            var tb = new CommandsToolboxModal();
            tb.SelectCategory("Move");
            Assert.Contains("MoveCirc", tb.CommandButtons.Keys);
            Assert.Contains("MoveSlin", tb.CommandButtons.Keys);
            Assert.Contains("MovePtpSpline", tb.CommandButtons.Keys);

            string summary = CommandsToolboxModal.FormatNodeSummary(rt.RootNodes[0]);
            Assert.Contains("Aux(475.2,22.5,340.8)", summary);
            Assert.Contains("75.0 mm/s", summary);
            Assert.DoesNotContain("475,2", summary);
            tb.Close();
        }
        finally { CultureInfo.CurrentCulture = prevCulture; }

        // 4. Inspector Aux TCP editing via HmiUnits, CaptureCurrentPose / CaptureAuxPose, and Undo/Redo deep-clone isolation
        var panel = new PolyScopeWorkspacePanel(rt);
        panel.ApplyTelemetrySnapshot(BuildSnap(orchState: "IDLE"));
        Dispatcher.UIThread.RunJobs();

        Assert.NotNull(panel.SelectDisplayRow(0)); // MoveCirc
        Assert.Contains("aux_0", panel.InspectorView.NumericFieldButtons.Keys);
        Assert.Contains("aux_3", panel.InspectorView.NumericFieldButtons.Keys);
        Assert.NotNull(panel.InspectorView.CapturePoseButton);
        Assert.NotNull(panel.InspectorView.CaptureAuxPoseButton);

        var kp = panel.InspectorView.CreateKeypadForField("aux_3");
        Assert.NotNull(kp);
        Assert.Equal("deg", kp!.UnitLabel);
        EnterKeypadValue(kp, "45");
        Assert.True(panel.InspectorView.CommitKeypadResult("aux_3", kp));
        Assert.Equal(HmiUnits.DegToRad(45.0), rt.RootNodes[0].AuxXyzRpyMmRad![3], 6);
        Assert.Equal(BurstCompileState.ModifiedRecompileRequired, panel.BurstBar.CompileState);

        // CaptureAuxPose & CaptureCurrentPose on MoveCirc, MoveSlin, MovePtpSpline
        Assert.True(panel.InspectorView.CaptureAuxPose());
        Assert.Equal(510.5, rt.RootNodes[0].AuxXyzRpyMmRad![0], 3);
        Assert.True(panel.InspectorView.CaptureCurrentPose());
        Assert.Equal(510.5, rt.RootNodes[0].TargetXyzRpyMmRad![0], 3);

        // Deep-clone Undo/Redo must not share AuxXyzRpyMmRad array reference
        double[] beforeUndoRef = rt.RootNodes[0].AuxXyzRpyMmRad!;
        Assert.True(panel.EditorEngine.Undo());
        Assert.True(panel.EditorEngine.Undo());
        Assert.NotSame(beforeUndoRef, rt.RootNodes[0].AuxXyzRpyMmRad);
        Assert.Equal(HmiUnits.DegToRad(45.0), rt.RootNodes[0].AuxXyzRpyMmRad![3], 6);
        Assert.True(panel.EditorEngine.Redo());
        panel.RefreshTreeDisplay();

        // MoveSlin & MovePtpSpline CaptureCurrentPose
        Assert.NotNull(panel.SelectDisplayRow(1)); // MoveSlin
        Assert.True(panel.InspectorView.CaptureCurrentPose());
        Assert.Equal(510.5, rt.RootNodes[1].TargetXyzRpyMmRad![0], 3);

        Assert.NotNull(panel.SelectDisplayRow(2)); // MovePtpSpline
        Assert.True(panel.InspectorView.CaptureCurrentPose());
        Assert.NotNull(rt.RootNodes[2].TargetQDeg);

        // MoveJRel / MoveLRel MUST still refuse CaptureCurrentPose
        panel.EditorEngine.InsertAfterSelected(CommandsToolboxModal.CreateDefaultNode(SkillFlowNodeKind.MoveLRel, "n_lrel"));
        panel.RefreshTreeDisplay();
        Assert.True(panel.SelectNodeById("n_lrel"));
        Assert.Null(panel.InspectorView.CapturePoseButton);
        Assert.False(panel.InspectorView.CaptureCurrentPose());
    }

    [AvaloniaFact]
    public void M3_09_G_POS_03_04_G_NEG_11_CompileBco_PreflightP1ToP6_JumpToNode_BlockSelect_StepMode_AndDebt04()
    {
        using var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        string? injectCompileErr = null, injectCompileDetail = null;
        using var spy = new WireSpyTransport(inner)
        {
            RewriteReply = (type, _, reply) =>
            {
                if (type == "COMPILE_BURST_PROGRAM" && injectCompileErr is not null)
                    return new IpcEnvelopeDto(IpcCodec.SchemaV11, "ERROR", reply.CorrelationId, reply.TsMs,
                        new JsonObject { ["ok"] = false, ["error_code"] = injectCompileErr, ["detail"] = injectCompileDetail ?? "" });
                return reply;
            }
        };
        using var daemon = new CobotDaemonClient(spy, staleTimeoutMs: 500);
        var win = new OmniCoreMainWindow(daemonClient: daemon);
        try
        {
            win.Show();
            Assert.True(daemon.Connect("inmem://rep", "inmem://pub"));
            ElevateToExpert(win, daemon);

            var ws = win.PolyScopePanel;
            var bar = ws.BurstBar;
            var diag = ws.DiagnosticsPanel;

            // Touch size contract M3-09
            Assert.True(bar.CompileBcoButton.MinWidth >= 156);
            Assert.True(bar.CompileBcoButton.MinHeight >= 48);
            Assert.True(bar.BlockSelectButton.MinWidth >= 120);
            Assert.True(bar.BlockSelectButton.MinHeight >= 48);

            // Local validation blocks EMPTY_NODES, UNCLOSED_SEAM, BAD_CIRC_AUX with ZERO compile/BCO RPCs
            static bool IsBurstCmd(string t) => t is "COMPILE_BURST_PROGRAM" or "SELECT_PROGRAM_BCO" or "BLOCK_SELECT_LINE" or "PREPARE_SEAM_OVERLAP_RESTART" or "WELD_ACK_INTERRUPT";
            int sentBefore = spy.SentCount;
            ws.ReplaceTreeContents(new SkillFlowTreeModel { ProgramId = "empty_p", ModuleName = "EMPTY" });
            Assert.False(bar.CompileAndSelectBco(true));
            Assert.Equal("EMPTY_NODES", bar.LastErrorCode);
            Assert.Equal(BurstCompileState.CompileError, bar.CompileState);
            Assert.DoesNotContain(spy.SnapshotRequests().Skip(sentBefore), r => IsBurstCmd(r.Type));

            var badSeam = new SkillFlowTreeModel { ProgramId = "seam_p", ModuleName = "SEAM" };
            badSeam.RootNodes.Add(new SkillFlowTreeNode { NodeId = "a1", Kind = SkillFlowNodeKind.ArcStart, RecipeId = "mig_1" });
            ws.ReplaceTreeContents(badSeam);
            Assert.False(bar.CompileAndSelectBco(true));
            Assert.Equal("UNCLOSED_SEAM", bar.LastErrorCode);
            Assert.DoesNotContain(spy.SnapshotRequests().Skip(sentBefore), r => IsBurstCmd(r.Type));

            var badCirc = new SkillFlowTreeModel { ProgramId = "circ_bad", ModuleName = "CBAD" };
            badCirc.RootNodes.Add(new SkillFlowTreeNode { NodeId = "c_bad", Kind = SkillFlowNodeKind.MoveCirc, TargetXyzRpyMmRad = [400, 0, 300, 0, 0, 0], AuxXyzRpyMmRad = null });
            ws.ReplaceTreeContents(badCirc);
            Assert.False(bar.CompileAndSelectBco(true));
            Assert.Equal("BAD_CIRC_AUX", bar.LastErrorCode);
            Assert.Equal("P1", diag.FailedStage);
            Assert.DoesNotContain(spy.SnapshotRequests().Skip(sentBefore), r => IsBurstCmd(r.Type));

            // Build valid program with suppressed node + suppressed container to verify 100% strip & active-line 1:1 mapping
            var prog = new SkillFlowTreeModel { ProgramId = "weld_u5", ModuleName = "WELD_U5" };
            prog.RootNodes.Add(CommandsToolboxModal.CreateDefaultNode(SkillFlowNodeKind.MoveJ, "n_active_1", "Approach"));
            prog.RootNodes.Add(CommandsToolboxModal.CreateDefaultNode(SkillFlowNodeKind.WaitSec, "n_sup_wait", "Suppressed Wait"));
            var supIf = new SkillFlowTreeNode { NodeId = "n_sup_if", Kind = SkillFlowNodeKind.IfCondition, ConditionInPin = 1 };
            supIf.Children.Add(CommandsToolboxModal.CreateDefaultNode(SkillFlowNodeKind.MoveL, "n_sup_child", "Suppressed Child"));
            prog.RootNodes.Add(supIf);
            prog.RootNodes.Add(CommandsToolboxModal.CreateDefaultNode(SkillFlowNodeKind.MoveCirc, "n_active_2", "Arc Curve"));
            prog.RootNodes.Add(CommandsToolboxModal.CreateDefaultNode(SkillFlowNodeKind.MoveSlin, "n_active_3", "SLIN Exit"));
            ws.ReplaceTreeContents(prog);

            Assert.True(ws.SelectNodeById("n_sup_wait"));
            Assert.True(ws.EditorEngine.ToggleSuppressSelected().Ok);
            Assert.True(ws.SelectNodeById("n_sup_if"));
            Assert.True(ws.EditorEngine.ToggleSuppressSelected().Ok);
            ws.RefreshTreeDisplay();

            // Active line numbers MUST skip suppressed nodes and their children (matches SkillFlowFrontendCompiler)
            Assert.Equal(1, ws.EditorEngine.GetCompileLineNumber("n_active_1"));
            Assert.Equal(0, ws.EditorEngine.GetCompileLineNumber("n_sup_wait"));
            Assert.Equal(0, ws.EditorEngine.GetCompileLineNumber("n_sup_if"));
            Assert.Equal(0, ws.EditorEngine.GetCompileLineNumber("n_sup_child"));
            Assert.Equal(2, ws.EditorEngine.GetCompileLineNumber("n_active_2"));
            Assert.Equal(3, ws.EditorEngine.GetCompileLineNumber("n_active_3"));
            Assert.Equal("n_active_2", ws.EditorEngine.FindNodeIdByLineNumber(2));

            // G-POS-03: Compile & BCO strips 100% suppressed nodes on wire and turns P1..P6 green
            int reqStart = spy.SentCount;
            Assert.True(bar.CompileAndSelectBco(true));
            var sentAfterCompile = spy.SnapshotRequests().Skip(reqStart).ToList();
            var compileReq = Assert.Single(sentAfterCompile, r => r.Type == "COMPILE_BURST_PROGRAM");
            string wireSf = compileReq.Payload?["skill_flow_json"]?.GetValue<string>() ?? "";
            Assert.Equal("SKILL_FLOW_JSON", compileReq.Payload?["dialect"]?.GetValue<string>());
            Assert.False(compileReq.Payload?["load_into_orchestrator"]?.GetValue<bool>());
            Assert.False(compileReq.Payload?["bco_confirmed"]?.GetValue<bool>());
            Assert.Contains("n_active_1", wireSf);
            Assert.Contains("n_active_2", wireSf);
            Assert.DoesNotContain("n_sup_wait", wireSf);
            Assert.DoesNotContain("n_sup_if", wireSf);
            Assert.DoesNotContain("n_sup_child", wireSf);
            Assert.Contains(sentAfterCompile, r => r.Type == "SELECT_PROGRAM_BCO" && r.Payload?["bco_confirmed"]?.GetValue<bool>() == true);

            Assert.Equal(BurstCompileState.CompiledOk, bar.CompileState);
            Assert.True(bar.CompiledBlockCount > 0);
            Assert.Equal(64, bar.CompiledSourceSha256.Length);
            Assert.Contains(bar.CompiledSourceSha256[..12], bar.DisplayedCompileMeta);
            Assert.Equal("BCO: YES", bar.DisplayedBcoBadge);
            Assert.Contains("PASS", diag.StatusSummary);
            Assert.Equal(6, diag.StageBadges.Count);

            // G-POS-03 + G-NEG-11: Preflight P1..P6 parsing (zero truncation) + click jumps to exact active node n_active_2 (L2)
            string longTail = new string('X', 180) + "_END_MARKER";
            (string stage, string code, string detail)[] cases =
            [
                ("P1", "PREFLIGHT_FAILED", $"IK_UNREACHABLE:2:pose_outside_reach_{longTail}"),
                ("P2", "PREFLIGHT_FAILED", "T1_TCP_SPEED_EXCEEDED:2:v_tcp=310mm/s_gt_250"),
                ("P3", "PREFLIGHT_FAILED", "OUT_CONFLICT:2:pin_4_owned_by_submit"),
                ("P4", "PREFLIGHT_FAILED", "COLLISION_CAPSULE:2:link3_vs_fixture"),
                ("P5", "PREFLIGHT_FAILED", "ZONE_VIOLATION:2:keepout_zone_2"),
                ("P6", "PREFLIGHT_FAILED", "SHIELD_REJECT:2:safety_envelope_breach"),
                ("COMPILE", "PREFLIGHT_FAILED", $"UNBOUNDED_LOOP:2:while_true_{longTail}")
            ];
            foreach (var (expStage, ec, det) in cases)
            {
                injectCompileErr = ec; injectCompileDetail = det;
                Assert.False(bar.CompileAndSelectBco(true));
                Assert.Equal(BurstCompileState.CompileError, bar.CompileState);
                Assert.Equal(expStage, diag.FailedStage);
                Assert.Single(diag.Diagnostics);
                Assert.Equal(2, diag.Diagnostics[0].LineNo);
                Assert.Equal("n_active_2", diag.Diagnostics[0].NodeId);
                if (det.Contains(longTail)) Assert.Contains(longTail, diag.Diagnostics[0].Message);

                Assert.True(ws.SelectNodeById("n_active_1"));
                Assert.Single(diag.DiagnosticButtons);
                Click(diag.DiagnosticButtons[0]);
                Assert.Equal("n_active_2", ws.EditorEngine.SelectedNodeId);
            }
            injectCompileErr = null; injectCompileDetail = null;

            // ISR diagnostic jump switches to ISR subroutine view
            Assert.True(ws.JumpToDiagnostic(new PreflightDiagnosticItem("COMPILE", "UNCLOSED_ISR_SEAM", 0, "isr_arc_fault", "isr:isr_arc_fault")));
            Assert.Equal("isr_arc_fault", ws.EditorEngine.ActiveIsrName);
            ws.EditorEngine.ActiveIsrName = null;
            ws.RefreshTreeDisplay();

            // Re-compile OK, then test G-POS-04 Block Select (2-step confirm, suppressed reject, modified reject)
            Assert.True(bar.CompileAndSelectBco(true));
            Assert.True(ws.SelectNodeById("n_sup_wait"));
            Assert.False(bar.RequestBlockSelect(false));
            Assert.Equal("SUPPRESSED_NODE", bar.LastErrorCode);

            Assert.True(ws.SelectNodeById("n_active_2"));
            int beforeBlk = spy.SentCount;
            Assert.False(bar.RequestBlockSelect(false)); // step 1 opens confirm banner, 0 BLOCK_SELECT_LINE RPCs
            Assert.True(bar.IsBlockSelectConfirmVisible);
            Assert.DoesNotContain(spy.SnapshotRequests().Skip(beforeBlk), r => r.Type == "BLOCK_SELECT_LINE");
            var confirmText = bar.ConfirmBlockSelectButton.Parent?.Parent is DockPanel dp
                ? dp.Children.OfType<TextBlock>().FirstOrDefault()?.Text ?? "" : "";
            Assert.Contains("BCO bắt buộc ở chế độ T1 trước khi chạy", confirmText);

            Assert.True(bar.RequestBlockSelect(true, bcoConfirmed: false));
            Assert.False(bar.IsBlockSelectConfirmVisible);
            var blkReq = Assert.Single(spy.SnapshotRequests().Skip(beforeBlk), r => r.Type == "BLOCK_SELECT_LINE");
            Assert.Equal(2UL, blkReq.Payload?["line_no"]?.GetValue<ulong>());
            Assert.False(bar.IsBcoComplete);
            Assert.Equal("BCO: REQUIRED", bar.DisplayedBcoBadge);

            // Editing marks ModifiedRecompileRequired and blocks Block Select
            bar.MarkModifiedRecompileRequired();
            Assert.Equal(BurstCompileState.ModifiedRecompileRequired, bar.CompileState);
            Assert.Contains("Modified (Recompile Required)", bar.DisplayedCompileStatus);
            Assert.False(bar.RequestBlockSelect(false));
            Assert.Equal("RECOMPILE_REQUIRED", bar.LastErrorCode);

            // G-POS-04 StepMode: T1 allows GO/MSTEP/ISTEP; AUTO allows GO and locks MSTEP/ISTEP
            Assert.True(bar.SetStepMode("MSTEP")); Assert.Equal("MSTEP", bar.ActiveStepMode);
            Assert.True(bar.SetStepMode("ISTEP")); Assert.Equal("ISTEP", bar.ActiveStepMode);
            Assert.True(bar.SetStepMode("GO")); Assert.Equal("GO", bar.ActiveStepMode);

            Assert.True(daemon.SwitchOperationMode(CellOperatingMode.Auto).Ok);
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.False(bar.StepMstepButton.IsEnabled);
            Assert.False(bar.StepIstepButton.IsEnabled);
            Assert.True(bar.StepGoButton.IsEnabled);
            Assert.False(bar.SetStepMode("MSTEP")); Assert.Equal("MODE_FORBIDDEN", bar.LastErrorCode);
            Assert.False(bar.SetStepMode("ISTEP")); Assert.Equal("MODE_FORBIDDEN", bar.LastErrorCode);
            Assert.True(bar.SetStepMode("GO"));
            Assert.False(bar.BlockSelectButton.IsEnabled);
            Assert.False(bar.RequestBlockSelect(false)); Assert.Equal("MODE_FORBIDDEN", bar.LastErrorCode);
        }
        finally { win.Close(); }

        // CI-U4-DEBT-01 item 4: live telemetry refresh with _noInsp=true & no row selected must NOT clear viewport highlight
        var spyVp = new SpyViewportAdapter();
        var host = new CobotShellHost();
        var debtModel = new SkillFlowTreeModel();
        debtModel.RootNodes.Add(CommandsToolboxModal.CreateDefaultNode(SkillFlowNodeKind.MoveJ, "n_debt_1"));
        var debtPanel = new PolyScopeWorkspacePanel(debtModel);
        debtPanel.BindShellContext(host, spyVp, null, null);
        var preservedSpan = new SourceSpanDto(0, 1, 1, SourceDialectKind.SkillFlowJson, 0, "n_debt_1");
        spyVp.SetHighlightSpan(preservedSpan);
        Assert.Null(debtPanel.EditorEngine.SelectedNodeId);
        debtPanel.ApplyTelemetrySnapshot(BuildSnap(activeSpan: preservedSpan));
        Dispatcher.UIThread.RunJobs();
        Assert.Equal("n_debt_1", spyVp.LastHighlightedSpan.NodeId);
        debtPanel.UnbindShellContext();
    }

    [AvaloniaFact]
    public async Task M3_10_G_POS_07_G_NEG_07_09_Bstep_Controls_Renewal_AtTraceStart_ForwardBco_SafetyGates_AndSeamOverlap()
    {
        using var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        bool forceDirectOverlapOk = false, forceOverlapSafetyFault = false;
        using var spy = new WireSpyTransport(inner)
        {
            RewriteReply = (type, _, reply) =>
            {
                if (type == "PREPARE_SEAM_OVERLAP_RESTART" && forceDirectOverlapOk)
                    return new IpcEnvelopeDto(IpcCodec.SchemaV11, "SEAM_OVERLAP_RESTART_PREPARED", reply.CorrelationId, reply.TsMs,
                        new JsonObject { ["ok"] = true, ["seam_overlap_restart_ready"] = true });
                if (type == "PREPARE_SEAM_OVERLAP_RESTART" && forceOverlapSafetyFault)
                    return new IpcEnvelopeDto(IpcCodec.SchemaV11, "ERROR", reply.CorrelationId, reply.TsMs,
                        new JsonObject { ["ok"] = false, ["error_code"] = "SAFETY_MOTION_LOCKED", ["detail"] = "estop" });
                return reply;
            }
        };
        using var daemon = new CobotDaemonClient(spy, staleTimeoutMs: 500);
        var win = new OmniCoreMainWindow(daemonClient: daemon);
        try
        {
            win.Show();
            Assert.True(daemon.Connect("inmem://rep", "inmem://pub"));
            ElevateToExpert(win, daemon);
            var ws = win.PolyScopePanel;
            var bar = ws.BurstBar;

            // M3-10 visual/ergonomic contract: 3 safety-orange buttons + speed button >= 52 px
            Assert.True(bar.AckBwdWarningButton.MinHeight >= 52);
            Assert.True(bar.HoldBstepButton.MinHeight >= 52);
            Assert.True(bar.SwitchForwardBcoButton.MinHeight >= 52);
            Assert.True(bar.BstepSpeedButton.MinHeight >= 52);

            // Speed keypad bounds + InvariantCulture under vi-VN
            var prevCulture = CultureInfo.CurrentCulture;
            try
            {
                CultureInfo.CurrentCulture = new CultureInfo("vi-VN");
                Assert.True(bar.SetBstepSpeedMmS(37.5));
                Assert.Equal("37.5 mm/s", bar.BstepSpeedButton.Content?.ToString());
                foreach (double bad in new[] { 0.0, -10.0, 250.1, double.NaN, double.PositiveInfinity, double.NegativeInfinity })
                    Assert.False(bar.SetBstepSpeedMmS(bad));
                Assert.Equal(37.5, bar.BstepSpeedMmS);
            }
            finally { CultureInfo.CurrentCulture = prevCulture; }

            // Seed program, compile+BCO, start burst, pause in seam -> 10 milestones & PausedInSeam=true & ArcOff
            var prog = new SkillFlowTreeModel { ProgramId = "bstep_p", ModuleName = "BSTEP" };
            prog.RootNodes.Add(CommandsToolboxModal.CreateDefaultNode(SkillFlowNodeKind.MoveJ, "n1"));
            prog.RootNodes.Add(CommandsToolboxModal.CreateDefaultNode(SkillFlowNodeKind.MoveL, "n2"));
            ws.ReplaceTreeContents(prog);
            Assert.True(bar.CompileAndSelectBco(true));

            // AT_TRACE_START test before START_JOB (milestone_count == 0) + explicit M3-10 warning before ack
            daemon.SetWindowFocus(true);
            daemon.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
            Assert.Contains("Lùi quỹ đạo không tự khôi phục I/O và luôn tắt hồ quang", bar.DisplayedTraceSummary);
            Assert.False(bar.BeginBstepHold()); // no warning ack yet
            Assert.Equal("WARNING_ACK_REQUIRED", bar.LastErrorCode);

            Assert.True(bar.AcknowledgeBackwardWarning());
            Assert.True(bar.IsWarningAcknowledged);
            Assert.True(bar.BeginBstepHold(200));
            Assert.False(bar.IsBstepHolding); // stopped cleanly on AT_TRACE_START
            Assert.Contains("AT_TRACE_START", bar.LastStatusMessage);
            Assert.True(bar.IsBcoRequiredForForward);

            // Switch -> Forward (BCO)
            Assert.True(bar.SwitchToForwardBco());
            Assert.False(bar.IsBcoRequiredForForward);
            Assert.True(bar.IsBcoComplete);

            // Start in AUTO (live weld forbidden in T1!) & Pause job -> switch back to T1 with PausedInSeam + 10 milestones
            Assert.True(daemon.SwitchOperationMode(CellOperatingMode.Auto).Ok);
            Assert.True(daemon.SendCommand("START_JOB", new JsonObject { ["job_id"] = "bstep_p" }).Ok);
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            // While AUTO + RUNNING_BURST + ArcOn, BSTEP MUST be rejected and trace refresh MUST NOT re-arm WarnAck!
            _ = bar.RefreshBackwardTraceState();
            Assert.False(bar.IsWarningAcknowledged);
            Assert.False(bar.BeginBstepHold(200));
            Assert.True(bar.LastErrorCode is "MODE_FORBIDDEN" or "ARC_ACTIVE_FORBIDS_BSTEP" or "BSTEP_ORCH_STATE_FORBIDDEN");

            Assert.True(daemon.SendCommand("PAUSE_JOB").Ok);
            Assert.True(daemon.SwitchOperationMode(CellOperatingMode.ManualT1).Ok);
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.True(bar.IsSeamOverlapVisible);

            // G-NEG-09: Seam-Overlap Restart UX 2-step enforcement
            int beforeOvl = spy.SentCount;
            Assert.False(bar.PrepareSeamOverlapRestart()); // out of order -> blocked locally
            Assert.Equal("WELD_INTERRUPT_ACK_REQUIRED", bar.LastErrorCode);
            Assert.DoesNotContain(spy.SnapshotRequests().Skip(beforeOvl), r => r.Type is "PREPARE_SEAM_OVERLAP_RESTART" or "WELD_ACK_INTERRUPT");

            Assert.True(bar.AcknowledgeWeldInterrupt());
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();

            // Safety error on PREPARE_SEAM_OVERLAP_RESTART MUST NOT fall back to WELD_ACK_INTERRUPT
            forceOverlapSafetyFault = true;
            int beforeFaultOvl = spy.SentCount;
            Assert.False(bar.PrepareSeamOverlapRestart());
            Assert.Equal("SAFETY_MOTION_LOCKED", bar.LastErrorCode);
            Assert.DoesNotContain(spy.SnapshotRequests().Skip(beforeFaultOvl), r => r.Type == "WELD_ACK_INTERRUPT");
            forceOverlapSafetyFault = false;

            // Fallback on UNSUPPORTED_COMMAND (MockServer) succeeds
            Assert.True(bar.PrepareSeamOverlapRestart());
            // Direct C++ daemon reply succeeds without fallback
            forceDirectOverlapOk = true;
            Assert.True(bar.PrepareSeamOverlapRestart());
            forceDirectOverlapOk = false;

            // G-POS-07: Active #BSTEP hold-to-run with < 150 ms lease renewal (>= 2 leases in 280 ms) & Forward BCO lock
            // After returning AUTO -> ManualT1, re-acknowledge backward warning deterministically (matches C++ NotifyOperationMode reset).
            Assert.True(bar.AcknowledgeBackwardWarning());
            Assert.True(bar.IsWarningAcknowledged);
            long leasesBefore = bar.BstepLeaseSentCount;
            long stopsBefore = daemon.JogStopDispatchedCount;
            PressButton(bar.HoldBstepButton);
            Assert.True(bar.IsBstepHolding, $"Hold failed: {bar.LastErrorCode} / {bar.LastStatusMessage}");
            await Task.Delay(300);
            long leasesAfter = bar.BstepLeaseSentCount;
            Assert.True(leasesAfter - leasesBefore >= 2, $"Expected >=2 BSTEP lease renewals in 300 ms, got {leasesAfter - leasesBefore}");
            ReleaseButton(bar.HoldBstepButton);
            Dispatcher.UIThread.RunJobs();
            Assert.False(bar.IsBstepHolding);
            Assert.True(daemon.JogStopDispatchedCount > stopsBefore);
            Assert.True(bar.IsBcoRequiredForForward);
            Assert.Equal("BCO: REQUIRED", bar.DisplayedBcoBadge);

            // G-NEG-07: Focus lost, deadman lost, invalid lease, AUTO mode, WeldState==null, forbidden orchestrator states
            daemon.SetWindowFocus(false);
            Assert.False(bar.BeginBstepHold(200)); Assert.Equal("ENABLE_OR_FOCUS_REQUIRED", bar.LastErrorCode);
            daemon.SetWindowFocus(true);
            daemon.SetTouchDeadmanPosition(DeadmanSwitchPosition.Released);
            Assert.False(bar.BeginBstepHold(200)); Assert.Equal("ENABLE_OR_FOCUS_REQUIRED", bar.LastErrorCode);
            daemon.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);

            Assert.False(bar.BeginBstepHold(0)); Assert.Equal("INVALID_PAYLOAD", bar.LastErrorCode);
            Assert.False(bar.BeginBstepHold(251)); Assert.Equal("INVALID_PAYLOAD", bar.LastErrorCode);

            // Fail-closed when WeldState == null or ArcOn == true
            var safeBan = new SafetyBannerEvaluation(SafetyBannerState.SafeReady, "", false, false, "OK");
            bar.ApplyLiveState(BuildSnap(includeWeld: false), safeBan, HmiUserRole.Expert);
            Assert.False(bar.BeginBstepHold(200)); Assert.Equal("ARC_ACTIVE_FORBIDS_BSTEP", bar.LastErrorCode);

            bar.ApplyLiveState(BuildSnap(arcOn: true), safeBan, HmiUserRole.Expert);
            Assert.False(bar.BeginBstepHold(200)); Assert.Equal("ARC_ACTIVE_FORBIDS_BSTEP", bar.LastErrorCode);

            foreach (string badOrch in new[] { "WAITING_IO", "FAULTED", "RUNNING_BURST", "ISR_BRAKING", "ISR_ACTIVE" })
            {
                bar.ApplyLiveState(BuildSnap(orchState: badOrch), safeBan, HmiUserRole.Expert);
                Assert.False(bar.BeginBstepHold(200));
                Assert.Equal("BSTEP_ORCH_STATE_FORBIDDEN", bar.LastErrorCode);
            }

            // AUTO mode forbids #BSTEP
            Assert.True(daemon.SwitchOperationMode(CellOperatingMode.Auto).Ok);
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.False(bar.BeginBstepHold(200)); Assert.Equal("MODE_FORBIDDEN", bar.LastErrorCode);

            // T2 / EXT forbid Seam-Overlap Restart; ArcOn / WeldState==null / SafetyLocked MUST also block overlap & ack
            bar.ApplyLiveState(BuildSnap(mode: CellOperatingMode.ManualT2, pausedInSeam: true, weldIntAck: true), safeBan, HmiUserRole.Expert);
            Assert.False(bar.PrepareSeamOverlapRestart()); Assert.Equal("MODE_FORBIDDEN", bar.LastErrorCode);
            bar.ApplyLiveState(BuildSnap(mode: CellOperatingMode.ManualT1, pausedInSeam: true, arcOn: true, weldIntAck: false), safeBan, HmiUserRole.Expert);
            Assert.False(bar.AckWeldInterruptButton.IsEnabled);
            Assert.False(bar.AcknowledgeWeldInterrupt()); Assert.Equal("ARC_ACTIVE_FORBIDS_OVERLAP", bar.LastErrorCode);
            bar.ApplyLiveState(BuildSnap(mode: CellOperatingMode.ManualT1, pausedInSeam: true, includeWeld: false, weldIntAck: true), safeBan, HmiUserRole.Expert);
            Assert.False(bar.PrepareSeamOverlapButton.IsEnabled);
            Assert.False(bar.PrepareSeamOverlapRestart()); Assert.Equal("ARC_ACTIVE_FORBIDS_OVERLAP", bar.LastErrorCode);
            bar.ApplyLiveState(BuildSnap(mode: CellOperatingMode.ManualT1, pausedInSeam: true, arcOn: false, weldIntAck: false), safeBan, HmiUserRole.Expert);
            Assert.True(bar.AckWeldInterruptButton.IsEnabled);
            bar.ApplySafetyBanner(new SafetyBannerEvaluation(SafetyBannerState.FaultOrEstop, "ESTOP", true, false, "ESTOP"));
            Dispatcher.UIThread.RunJobs();
            Assert.False(bar.AckWeldInterruptButton.IsEnabled);
            Assert.False(bar.PrepareSeamOverlapButton.IsEnabled);
        }
        finally { win.Close(); }
    }

    [Fact]
    public void R3_Property_EvaluateBstepSixGates_Exhaustive64StateTruthTable_AndOrchBoundsMatrix()
    {
        int permittedCount = 0;
        for (int mask = 0; mask < 64; mask++)
        {
            bool conn = (mask & 1) != 0;
            bool safe = (mask & 2) != 0;
            bool t1 = (mask & 4) != 0;
            bool dmFocus = (mask & 8) != 0;
            bool arcOff = (mask & 16) != 0;
            bool warnAck = (mask & 32) != 0;

            var eval = BurstExecutionAndBstepBar.EvaluateBstepSixGates(conn, safe, t1, dmFocus, arcOff, warnAck, "PAUSED", 200, 50.0);
            if (mask == 63)
            {
                Assert.True(eval.Permitted);
                Assert.Equal("OK", eval.RejectCode);
                permittedCount++;
            }
            else
            {
                Assert.False(eval.Permitted, $"Expected fail-closed rejection for mask={mask}");
                Assert.False(string.IsNullOrWhiteSpace(eval.RejectCode));
                Assert.NotEqual("OK", eval.RejectCode);
            }
        }
        Assert.Equal(1, permittedCount);

        foreach (string badOrch in new[] { "WAITING_IO", "FAULTED", "RUNNING_BURST", "ISR_BRAKING", "ISR_ACTIVE" })
        {
            var r = BurstExecutionAndBstepBar.EvaluateBstepSixGates(true, true, true, true, true, true, badOrch, 200, 50.0);
            Assert.False(r.Permitted);
            Assert.Equal("BSTEP_ORCH_STATE_FORBIDDEN", r.RejectCode);
        }
        foreach (string? okOrch in new string?[] { null, "", "PAUSED", "READY", "IDLE", "LOADED_BCO_REQUIRED" })
            Assert.True(BurstExecutionAndBstepBar.EvaluateBstepSixGates(true, true, true, true, true, true, okOrch, 200, 50.0).Permitted);

        foreach (uint badLease in new uint[] { 0, 251, 500, uint.MaxValue })
            Assert.Equal("INVALID_PAYLOAD", BurstExecutionAndBstepBar.EvaluateBstepSixGates(true, true, true, true, true, true, "PAUSED", badLease, 50.0).RejectCode);
        Assert.True(BurstExecutionAndBstepBar.EvaluateBstepSixGates(true, true, true, true, true, true, "PAUSED", 1, 0.001).Permitted);
        Assert.True(BurstExecutionAndBstepBar.EvaluateBstepSixGates(true, true, true, true, true, true, "PAUSED", 250, 250.0).Permitted);

        foreach (double badSpd in new[] { -5.0, 0.0, 250.0001, double.NaN, double.PositiveInfinity, double.NegativeInfinity })
            Assert.Equal("INVALID_PAYLOAD", BurstExecutionAndBstepBar.EvaluateBstepSixGates(true, true, true, true, true, true, "PAUSED", 200, badSpd).RejectCode);
    }

    [Fact]
    public void R3_Fuzz_12000Samples_DiagnosticsParser_BstepGates_AndMoveCircJson_ZeroUnhandledExceptions()
    {
        var rng = new Random(20260505);
        string[] validStages = ["P1", "P2", "P3", "P4", "P5", "P6", "COMPILE"];
        string[] corpus = ["", " ", ":", "::", "P1:3:ik_fail", "P7:9:bad", "WEAVE:-1:neg", "SHIELD:999999999999:ovf",
            "ZONE:4:a:b:c:d", "COLLISION:0:\x00\x01\x7Fctrl", new string('A', 2048) + ":5:" + new string('B', 2048)];

        // 4,000 samples: PreflightDiagnosticsPanel parser & stage classifier
        for (int i = 0; i < 4_000; i++)
        {
            string? ec = i < corpus.Length ? corpus[i] : RandAscii(rng, rng.Next(0, 48));
            string? dt = i < corpus.Length ? corpus[(i * 7) % corpus.Length] : RandAscii(rng, rng.Next(0, 128));
            bool ok = PreflightDiagnosticsPanel.TryParseDiagnosticDetail(ec, dt, out var item);
            Assert.Contains(item.Stage, validStages);
            Assert.Contains(PreflightDiagnosticsPanel.ClassifyPreflightStage(ec), validStages);
            if (ok)
            {
                Assert.DoesNotContain(item.Code, c => c < 0x20 || c == 0x7F);
                Assert.DoesNotContain(item.Message, c => c < 0x20 || c == 0x7F);
            }
        }

        // 4,000 samples: EvaluateBstepSixGates randomized bounds & flags
        string?[] orchs = [null, "", "PAUSED", "READY", "WAITING_IO", "FAULTED", "RUNNING_BURST", "ISR_BRAKING", "ISR_ACTIVE", "UNKNOWN_X"];
        for (int i = 0; i < 4_000; i++)
        {
            bool c = rng.Next(2) == 1, s = rng.Next(2) == 1, t = rng.Next(2) == 1, d = rng.Next(2) == 1, a = rng.Next(2) == 1, w = rng.Next(2) == 1;
            uint lms = rng.Next(5) == 0 ? (uint)rng.Next(251, 5000) : (uint)rng.Next(0, 260);
            double spd = (i % 17) switch { 0 => double.NaN, 1 => double.PositiveInfinity, 2 => double.NegativeInfinity, _ => rng.NextDouble() * 400.0 - 50.0 };
            string? o = orchs[rng.Next(orchs.Length)];
            var ev = BurstExecutionAndBstepBar.EvaluateBstepSixGates(c, s, t, d, a, w, o, lms, spd);
            bool expectedOk = c && s && t && d && a && w && lms is >= 1 and <= 250 && double.IsFinite(spd) && spd is > 0.0 and <= 250.0
                && !SkillFlowPreflightRules.IsForbiddenBstepOrchestratorState(o);
            Assert.Equal(expectedOk, ev.Permitted);
        }

        // 4,000 samples: MoveCirc / MoveSlin / MovePtpSpline deserialization fail-closed (valid schema_version + node_id)
        string[] kinds = ["circ", "slin", "ptp_spline"];
        int parsedOk = 0, rejected = 0;
        for (int i = 0; i < 4_000; i++)
        {
            string kind = kinds[i % 3];
            string auxFrag = (i % 8) switch
            {
                0 => "",
                1 => ",\"aux_xyz_rpy_mm_rad\":null",
                2 => ",\"aux_xyz_rpy_mm_rad\":[1,2,3]",
                3 => ",\"aux_xyz_rpy_mm_rad\":[1,2,3,4,5,\"bad\"]",
                4 => ",\"aux_xyz_rpy_mm_rad\":[1e9,0,0,0,0,0]",
                5 => ",\"aux_xyz_rpy_mm_rad\":[450,10,320,0,0,0],\"use_rtcp\":\"notbool\"",
                6 => ",\"aux_xyz_rpy_mm_rad\":[450,10,320,0,0,0],\"ex_ax_ignore_mask\":-1",
                _ => $",\"aux_xyz_rpy_mm_rad\":[{rng.Next(-500, 500)},{rng.Next(-500, 500)},{rng.Next(50, 500)},0,0,0],\"use_rtcp\":{(i % 2 == 0 ? "true" : "false")},\"ex_ax_ignore_mask\":{i % 16}"
            };
            string raw = $"{{\"schema_version\":\"skill-flow/1.0\",\"program_id\":\"f\",\"module_name\":\"F\",\"nodes\":[{{\"node_id\":\"n1\",\"type\":\"{kind}\",\"target_xyz_rpy_mm_rad\":[400,0,300,0,0,0]{auxFrag}}}]}}";
            try
            {
                var parsed = SkillFlowTreeModel.DeserializeFromSkillFlowJson(raw);
                Assert.True(parsed.Validate().Valid);
                parsedOk++;
            }
            catch (InvalidDataException) { rejected++; }
        }
        Assert.True(parsedOk > 500, $"Expected >500 valid parsed samples, got {parsedOk}");
        Assert.True(rejected > 2000, $"Expected >2000 fail-closed rejected samples, got {rejected}");
    }

    [AvaloniaFact]
    public async Task R3_Timing_G_NEG_01_02_RealTcpZmtpMockServer_BstepStopUnder50ms_AllTriggers_AndSuddenDisconnectUnder250ms()
    {
        using var mock = new ZmtpMockServer(new MockServerOptions(StartHomed: true, EnablePubHeartbeat: true, PubHeartbeatIntervalMs: 30));
        mock.Start();

        using var daemon = new CobotDaemonClient(staleTimeoutMs: 180, requestTimeoutMs: 1500);
        var win = new OmniCoreMainWindow(daemonClient: daemon);
        try
        {
            win.Show();
            Assert.True(daemon.Connect(mock.RepEndpoint, mock.PubEndpoint));
            ElevateToExpert(win, daemon);

            var ws = win.PolyScopePanel;
            var bar = ws.BurstBar;
            var prog = new SkillFlowTreeModel { ProgramId = "tcp_bstep", ModuleName = "TCP_BSTEP" };
            prog.RootNodes.Add(CommandsToolboxModal.CreateDefaultNode(SkillFlowNodeKind.MoveJ, "t1"));
            prog.RootNodes.Add(CommandsToolboxModal.CreateDefaultNode(SkillFlowNodeKind.MoveCirc, "t2"));
            ws.ReplaceTreeContents(prog);

            Assert.True(bar.CompileAndSelectBco(true));
            Assert.True(daemon.SwitchOperationMode(CellOperatingMode.Auto).Ok);
            Assert.True(daemon.SendCommand("START_JOB", new JsonObject { ["job_id"] = "tcp_bstep" }).Ok);
            Assert.True(daemon.SendCommand("PAUSE_JOB").Ok);
            Assert.True(daemon.SwitchOperationMode(CellOperatingMode.ManualT1).Ok);
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.True(bar.AcknowledgeBackwardWarning());

            void ArmAndStartHold()
            {
                daemon.SetWindowFocus(true);
                daemon.SetTouchDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
                _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
                PressButton(bar.HoldBstepButton);
                Assert.True(bar.IsBstepHolding, $"Failed to start BSTEP hold: {bar.LastErrorCode} / {bar.LastStatusMessage}");
            }

            async Task AssertStoppedUnder50msAndNoLeak(string triggerName, Action trigger)
            {
                long stopsBefore = daemon.JogStopDispatchedCount;
                var sw = Stopwatch.StartNew();
                trigger();
                sw.Stop();
                Assert.False(bar.IsBstepHolding, $"{triggerName}: IsBstepHolding remained true");
                Assert.False(daemon.IsJogOrBstepActive, $"{triggerName}: IsJogOrBstepActive remained true");
                Assert.True(daemon.JogStopDispatchedCount > stopsBefore, $"{triggerName}: JOG_STOP was not dispatched");
                Assert.True(sw.Elapsed.TotalMilliseconds < 50.0, $"{triggerName}: stop took {sw.Elapsed.TotalMilliseconds:F2} ms >= 50 ms");
                long leasesAtStop = bar.BstepLeaseSentCount;
                await Task.Delay(220);
                Assert.Equal(leasesAtStop, bar.BstepLeaseSentCount);
            }

            // Trigger 1: PointerReleased on HOLD #BSTEP
            ArmAndStartHold();
            await AssertStoppedUnder50msAndNoLeak("PointerReleased", () => ReleaseButton(bar.HoldBstepButton));

            // Trigger 2: PointerCaptureLost on HOLD #BSTEP
            ArmAndStartHold();
            await AssertStoppedUnder50msAndNoLeak("PointerCaptureLost", () => LoseCapture(bar.HoldBstepButton));

            // Trigger 2b: PointerExited on HOLD #BSTEP
            ArmAndStartHold();
            await AssertStoppedUnder50msAndNoLeak("PointerExited", () => ExitButton(bar.HoldBstepButton));

            // Trigger 3: Real Window.Deactivated event (fires both OmniCoreMainWindow + PolyScopeWorkspacePanel handlers)
            ArmAndStartHold();
            var onDeact = typeof(WindowBase).GetMethod("HandleDeactivated", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic);
            Assert.NotNull(onDeact);
            await AssertStoppedUnder50msAndNoLeak("WindowDeactivated", () => onDeact!.Invoke(win, null));

            // Trigger 4: TouchDeadman release
            ArmAndStartHold();
            await AssertStoppedUnder50msAndNoLeak("TouchDeadmanRelease", () => ReleaseButton(ws.TouchDeadmanButton));

            // Trigger 5: UnbindShellContext / detach
            ArmAndStartHold();
            await AssertStoppedUnder50msAndNoLeak("UnbindShellContext", () => ws.UnbindShellContext());

            // Re-bind for G-NEG-02 (<= 250 ms) SuddenDisconnect during active #BSTEP hold on REAL TCP ZmtpMockServer
            ws.BindShell(win, () => false, () => { });
            ArmAndStartHold();
            var swDisc = Stopwatch.StartNew();
            mock.Faults.Inject(MockFaultScenario.SuddenDisconnect);
            while (swDisc.ElapsedMilliseconds < 400 && (daemon.LastSafetyBanner.State != SafetyBannerState.UnknownDisconnected || bar.IsBstepHolding))
                await Task.Delay(5);
            swDisc.Stop();
            Dispatcher.UIThread.RunJobs();

            Assert.Equal(SafetyBannerState.UnknownDisconnected, daemon.LastSafetyBanner.State);
            Assert.True(daemon.LastSafetyBanner.MotionLocked);
            Assert.False(bar.IsBstepHolding);
            Assert.True(swDisc.Elapsed.TotalMilliseconds <= 250.0, $"G-NEG-02 real-TCP SuddenDisconnect took {swDisc.Elapsed.TotalMilliseconds:F2} ms > 250 ms");
            Assert.Contains("UNKNOWN / STALE", bar.DisplayedTraceSummary);
            Assert.False(bar.HoldBstepButton.IsEnabled);
            Assert.False(bar.CompileBcoButton.IsEnabled);
            Assert.Equal(0, win.Viewport.RenderedNodeCount);
        }
        finally { win.Close(); }
    }

    [AvaloniaFact]
    public async Task R3_AuditRegressions_ShaMismatch_CrossSessionReconnect_MergedBanner_DelayedPollTrcBg_AndZeroLineDiag()
    {
        // 1) Spec MINOR-2: code:0:message document-level diagnostics strip "0:" cleanly
        Assert.True(PreflightDiagnosticsPanel.TryParseDiagnosticDetail("PREFLIGHT_FAILED", "EMPTY_NODES:0:SkillFlow nodes array is empty", out var d0));
        Assert.Equal("EMPTY_NODES", d0.Code);
        Assert.Equal(0, d0.LineNo);
        Assert.Equal("SkillFlow nodes array is empty", d0.Message);

        using var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        bool tamperCompileSha = false;
        TaskCompletionSource? holdTraceGate = null;
        TaskCompletionSource? traceEntered = null;
        using var spy = new WireSpyTransport(inner)
        {
            RewriteReply = (type, _, reply) =>
            {
                if (type == "COMPILE_BURST_PROGRAM" && tamperCompileSha && reply.Payload is JsonObject p)
                {
                    var mod = JsonNode.Parse(p.ToJsonString())!.AsObject();
                    mod["source_sha256"] = new string('f', 64);
                    return reply with { Payload = mod };
                }
                if (type == "GET_BACKWARD_TRACE_STATE" && holdTraceGate is not null)
                {
                    traceEntered?.TrySetResult();
                    holdTraceGate.Task.Wait(2000);
                    if (reply.Payload is JsonObject tp)
                    {
                        var mod = JsonNode.Parse(tp.ToJsonString())!.AsObject();
                        mod["warning_acknowledged"] = true;
                        return reply with { Payload = mod };
                    }
                }
                return reply;
            }
        };
        using var daemon = new CobotDaemonClient(spy, staleTimeoutMs: 500);
        var win = new OmniCoreMainWindow(daemonClient: daemon);
        try
        {
            win.Show();
            Assert.True(daemon.Connect("inmem://rep", "inmem://pub"));
            ElevateToExpert(win, daemon);
            var ws = win.PolyScopePanel;
            var bar = ws.BurstBar;

            var prog = new SkillFlowTreeModel { ProgramId = "audit_u5", ModuleName = "AUDIT_U5" };
            prog.RootNodes.Add(CommandsToolboxModal.CreateDefaultNode(SkillFlowNodeKind.MoveJ, "a1"));
            prog.RootNodes.Add(CommandsToolboxModal.CreateDefaultNode(SkillFlowNodeKind.MoveCirc, "a2"));
            ws.ReplaceTreeContents(prog);

            // 2) Spec MINOR-3: Switching Main Program -> ISR while Uncompiled & unmodified keeps Uncompiled
            Assert.Equal(BurstCompileState.Uncompiled, bar.CompileState);
            Click(ws.StructureSidebarView.IsrButtons["isr_arc_fault"]);
            Assert.Equal(BurstCompileState.Uncompiled, bar.CompileState);
            Click(ws.StructureSidebarView.MainProgramButton);
            Assert.Equal(BurstCompileState.Uncompiled, bar.CompileState);

            // 3) Spec MAJOR-1 + Code MAJOR-4.3: Mismatched daemon source_sha256 rejects BEFORE SELECT_PROGRAM_BCO (0 BCO RPCs)
            tamperCompileSha = true;
            int beforeSha = spy.SentCount;
            Assert.False(bar.CompileAndSelectBco(true));
            Assert.Equal("SOURCE_SHA_MISMATCH", bar.LastErrorCode);
            Assert.Equal(BurstCompileState.CompileError, bar.CompileState);
            Assert.DoesNotContain(spy.SnapshotRequests().Skip(beforeSha), r => r.Type == "SELECT_PROGRAM_BCO");
            tamperCompileSha = false;

            // Compile cleanly, open Block Select confirm, then verify Code MINOR-4 (ISR hides confirm banner)
            Assert.True(bar.CompileAndSelectBco(true));
            Assert.Equal(BurstCompileState.CompiledOk, bar.CompileState);
            Assert.True(ws.SelectNodeById("a2"));
            Assert.False(bar.RequestBlockSelect(false));
            Assert.True(bar.IsBlockSelectConfirmVisible);
            Click(ws.StructureSidebarView.IsrButtons["isr_arc_fault"]);
            Assert.False(bar.IsBlockSelectConfirmVisible);
            Click(ws.StructureSidebarView.MainProgramButton);

            // 4) Code MAJOR-3: Delayed PollTrcBg carrying stale warning_acknowledged=true across T1 -> AUTO -> T1 is dropped by _tg!
            Assert.True(bar.AcknowledgeBackwardWarning());
            Assert.True(bar.IsWarningAcknowledged);
            Assert.True(daemon.SwitchOperationMode(CellOperatingMode.Auto).Ok);
            Assert.True(daemon.SendCommand("START_JOB", new JsonObject { ["job_id"] = "audit_u5" }).Ok);
            Assert.True(daemon.SendCommand("PAUSE_JOB").Ok);
            Assert.True(daemon.SwitchOperationMode(CellOperatingMode.ManualT1).Ok);
            // Trigger background PollTrcBg and hold it in-flight while cycling T1 -> AUTO -> T1 (increments _tg without blocking _ioLock)
            traceEntered = new TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously);
            holdTraceGate = new TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously);
            _ = daemon.PollNow();
            Dispatcher.UIThread.RunJobs();
            Assert.True(await Task.WhenAny(traceEntered.Task, Task.Delay(1000)) == traceEntered.Task);
            bar.SyncAccessGates(CellOperatingMode.Auto, HmiUserRole.Expert, false);
            bar.SyncAccessGates(CellOperatingMode.ManualT1, HmiUserRole.Expert, false);
            holdTraceGate.TrySetResult();
            await Task.Delay(80);
            Dispatcher.UIThread.RunJobs();
            holdTraceGate = null; traceEntered = null;
            Assert.False(bar.IsWarningAcknowledged);

            // 5) Code MAJOR-1 + MAJOR-2: Disconnect invalidates CompiledOk; late SafeReady banner cannot clear UnknownDisconnected;
            //    reconnect on new SessionEpoch keeps CompileState==Uncompiled and rejects Block Select until recompiled.
            Assert.True(daemon.SendCommand("STOP_JOB").Ok);
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.True(bar.CompileAndSelectBco(true));
            Assert.Equal(BurstCompileState.CompiledOk, bar.CompileState);
            daemon.Disconnect();
            Dispatcher.UIThread.RunJobs();
            // Late SafeReady banner arriving while _dc.LastSafetyBanner == UnknownDisconnected MUST still stay fail-closed!
            bar.ApplySafetyBanner(new SafetyBannerEvaluation(SafetyBannerState.SafeReady, "", false, false, "LATE"));
            Dispatcher.UIThread.RunJobs();
            Assert.Equal(BurstCompileState.Uncompiled, bar.CompileState);
            Assert.Equal("", bar.CompiledSourceSha256);
            Assert.Contains("UNKNOWN / STALE", bar.DisplayedTraceSummary);
            Assert.False(bar.BlockSelectButton.IsEnabled);

            Assert.True(daemon.Connect("inmem://rep", "inmem://pub"));
            ElevateToExpert(win, daemon);
            Assert.True(ws.SelectNodeById("a2"));
            Assert.Equal(BurstCompileState.Uncompiled, bar.CompileState);
            Assert.False(bar.BlockSelectButton.IsEnabled);
            Assert.False(bar.RequestBlockSelect(false));
            Assert.Equal("RECOMPILE_REQUIRED", bar.LastErrorCode);
        }
        finally { win.Close(); }
    }

    private static string RandAscii(Random rng, int len)
    {
        char[] c = new char[len];
        for (int i = 0; i < len; i++) c[i] = (char)rng.Next(0, 128);
        return new string(c);
    }
}
