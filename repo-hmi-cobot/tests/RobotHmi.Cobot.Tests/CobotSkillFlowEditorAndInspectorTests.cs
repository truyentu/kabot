using System.Globalization;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Headless.XUnit;
using Avalonia.Input;
using Avalonia.Interactivity;
using Avalonia.VisualTree;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.DesignSystem;
using RobotHmi.Cobot.PolyScope;
using RobotHmi.Cobot.Shell;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using Xunit;

namespace RobotHmi.Cobot.Tests;

/// <summary>
/// CI-U4 Golden &amp; regression test suite (M3-01..M3-08, G-POS-02, G-POS-03, G-POS-04, G-NEG-06, G-NEG-09, G-NEG-11, CI-U1-DEBT-01 #3).
/// </summary>
public sealed class CobotSkillFlowEditorAndInspectorTests
{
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

    private static SkillFlowTreeNode MakeMoveJ(string id, double speed = 120.0) => new()
    {
        NodeId = id, Kind = SkillFlowNodeKind.MoveJ, Label = "MoveJ",
        TargetQDeg = [0, -45, 75, -110, -90, 0], SpeedMmS = speed, VelScale = 0.25, CDisMm = 0.0
    };

    private static SkillFlowTreeNode MakeMoveL(string id, double x = 450.0, double speed = 80.0) => new()
    {
        NodeId = id, Kind = SkillFlowNodeKind.MoveL, Label = "MoveL",
        TargetXyzRpyMmRad = [x, 10, 320, 0, Math.PI / 2.0, 0], SpeedMmS = speed, VelScale = 0.25, CDisMm = 2.0
    };

    private static TelemetrySnapshotV11 BuildFreshSnap(
        double[]? q11 = null, int activeJoints = 6, ushort kindMask = 0,
        double[]? tcpXyz = null, double[]? tcpRpy = null, SourceSpanDto? activeSpan = null,
        CellOperatingMode mode = CellOperatingMode.ManualT1)
    {
        var jp = new JointPositionsDto(
            QRad: (q11 ?? [0.1, -0.5, 0.8, -1.2, -1.5, 0.2]).Take(6).ToArray(),
            QdRadS: new double[6],
            TcpId: "tcp_0",
            FrameId: "base",
            TcpXyzMm: tcpXyz ?? [420.5, -35.0, 280.2],
            TcpRpyRad: tcpRpy ?? [0.0, HmiUnits.DegToRad(90.0), HmiUnits.DegToRad(-45.0)],
            ActiveJoints: activeJoints,
            ArmDof: Math.Min(6, activeJoints),
            JointKindMask11: kindMask,
            Q11: q11);
        var bs = new BurstStatusExtensionDto(
            ActiveSpan: activeSpan ?? SourceSpanDto.Empty,
            BstepArrowState: "IDLE", OrchestratorState: "IDLE", StepMode: "CONT",
            BcoComplete: true, ArcEnableCmd: false, PostflowGasActive: false, PowerSourceLockedOff: false,
            BurstDryRun: false, PausedInSeam: false, WeldInterruptAcked: false, SeamOverlapRestartReady: false,
            BurstFaultCode: "", UserRole: HmiUserRoleWire.Expert);
        return new TelemetrySnapshotV11(
            SchemaVersion: "ipc/1.1", SessionEpoch: 1, MonotonicSeq: 1, TimestampMs: 1000,
            Freshness: ConnectionFreshnessState.ConnectedFresh, OperatingMode: mode,
            Status: null, BurstStatus: bs, IoState: null, JointPositions: jp,
            WeldState: null, BurstWeldState: null, Wave7: null, Wave8: null, IsBurstEvent: false);
    }

    private static void EnterKeypadValue(TouchNumericKeypadDialog kp, string chars)
    {
        kp.ApplyKey("CLEAR");
        foreach (char c in chars)
            kp.ApplyKey(c == '-' ? "+/-" : c.ToString());
        kp.TryConfirmAndClose();
    }

    [AvaloniaFact]
    public void TouchNumericKeypad_ApplyKeyNullOrEmpty_AndGNEG06_RejectsI18nCommaNaNInfinityAndFractionalInt()
    {
        var kp = new TouchNumericKeypadDialog("Speed", "mm/s", 100.0, 1.0, 1500.0);
        string before = kp.RawInput;

        // CI-U1-DEBT-01 item 3: null/empty key must be safe no-op without throwing
        kp.ApplyKey(null!);
        Assert.Equal(before, kp.RawInput);
        kp.ApplyKey("");
        Assert.Equal(before, kp.RawInput);

        // G-NEG-06: comma decimal, IME/non-numeric, NaN, Infinity, out-of-range
        foreach (string bad in new[] { "12,5", "abc", "NaN", "Infinity", "-5", "2000" })
        {
            kp.ApplyKey("CLEAR");
            kp.ApplyKey(bad);
            Assert.False(kp.TryConfirmAndClose(), $"Expected rejection for '{bad}'");
            Assert.Null(kp.ConfirmedValue);
            Assert.NotEmpty(kp.CurrentErrorMessage);
        }

        // Valid finite value within range commits cleanly
        EnterKeypadValue(kp, "125.5");
        Assert.Equal(125.5, kp.ConfirmedValue);

        // Integer field rejects fractional numeric input (INVALID_INTEGER)
        var panel = new PolyScopeWorkspacePanel();
        panel.EditorEngine.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "w_loop", Kind = SkillFlowNodeKind.WhileBounded, ConditionInPin = 1, MaxLoopIterations = 5 });
        panel.RefreshTreeDisplay();
        Assert.NotNull(panel.SelectDisplayRow(0));
        var intKp = panel.InspectorView.CreateKeypadForField("max_loop");
        Assert.NotNull(intKp);
        EnterKeypadValue(intKp!, "3.5");
        Assert.Equal(3.5, intKp.ConfirmedValue);
        Assert.False(panel.InspectorView.CommitKeypadResult("max_loop", intKp));
        Assert.Contains("INVALID_INTEGER", panel.InspectorView.LastErrorMessage);
        Assert.Equal(5u, panel.TreeModel.RootNodes[0].MaxLoopIterations);
    }

    [AvaloniaFact]
    public void M3_01_ProgramStructureSidebar_MainIsrReadOnly_UnclosedIsrSeam_MetadataSafeIdAndUndo()
    {
        var win = new OmniCoreMainWindow();
        try
        {
            win.ShellHost.SetUserRole(HmiUserRole.Expert);
            win.SyncNavAccessGates();
            win.PolyScopePanel.EditorEngine.InsertAfterSelected(MakeMoveJ("n_main_1"));
            win.PolyScopePanel.RefreshTreeDisplay();

            Assert.True(win.ToggleMultitaskTab(MultitaskSidebarTab.Structure));
            Assert.True(win.IsMultitaskOpen);
            Assert.Equal(MultitaskSidebarTab.Structure, win.ActiveSidebarTab);

            var sb = win.PolyScopePanel.StructureSidebarView;
            Assert.Contains("isr_arc_fault", sb.IsrButtons.Keys);
            Assert.DoesNotContain(sb.IsrButtons.Keys, k => k.Contains("URScript", StringComparison.OrdinalIgnoreCase));

            // Switch to read-only ISR view -> edits blocked with ISR_READ_ONLY
            Click(sb.IsrButtons["isr_arc_fault"]);
            Assert.Equal("isr_arc_fault", win.PolyScopePanel.EditorEngine.ActiveIsrName);
            Assert.False(win.PolyScopePanel.AddCommandButton.IsEnabled);
            Assert.False(sb.ApplyMetadataButton.IsEnabled);
            var (okIsr, codeIsr) = win.PolyScopePanel.EditorEngine.InsertAfterSelected(MakeMoveL("blocked_in_isr"));
            Assert.False(okIsr);
            Assert.Equal("ISR_READ_ONLY", codeIsr);

            // Inject unclosed ArcStart inside ISR -> UNCLOSED_ISR_SEAM blocks compile export!
            win.PolyScopePanel.EditorEngine.IsrSubroutines[0].Nodes.Add(new SkillFlowTreeNode { NodeId = "isr_arc_1", Kind = SkillFlowNodeKind.ArcStart, RecipeId = "mig_steel_default" });
            sb.RefreshFromEngine();
            var repUnclosed = win.PolyScopePanel.EditorEngine.ValidateDetailed();
            Assert.False(repUnclosed.Valid);
            Assert.True(repUnclosed.NodeErrors.ContainsKey("isr:isr_arc_fault"));
            Assert.False(win.PolyScopePanel.TryExportCompileSkillFlowJson(out _, out string expCode, out _));
            Assert.Equal("UNCLOSED_ISR_SEAM", expCode);

            // Close ISR seam -> export succeeds again
            win.PolyScopePanel.EditorEngine.IsrSubroutines[0].Nodes.Add(new SkillFlowTreeNode { NodeId = "isr_arc_2", Kind = SkillFlowNodeKind.ArcEnd });
            sb.RefreshFromEngine();
            Assert.True(win.PolyScopePanel.TryExportCompileSkillFlowJson(out _, out string okCode, out _));
            Assert.Equal("OK", okCode);

            // Switch back to Main Program
            Click(sb.MainProgramButton);
            Assert.Null(win.PolyScopePanel.EditorEngine.ActiveIsrName);
            Assert.True(win.PolyScopePanel.AddCommandButton.IsEnabled);
            Assert.True(sb.ApplyMetadataButton.IsEnabled);

            // Invalid metadata rejected via IsSafeId
            sb.ProgramIdBox.Text = "../bad prog!";
            sb.ModuleNameBox.Text = "VALID_MOD";
            Assert.False(sb.ApplyMetadataChanges());
            Assert.Contains("INVALID_PROGRAM_ID", sb.StatusMessage);

            sb.ProgramIdBox.Text = "weld_cell_09";
            sb.ModuleNameBox.Text = "bad mod!";
            Assert.False(sb.ApplyMetadataChanges());
            Assert.Contains("INVALID_MODULE_NAME", sb.StatusMessage);

            // Valid metadata applies, syncs HeaderBar, and is undoable
            string prevProg = win.PolyScopePanel.TreeModel.ProgramId;
            string prevMod = win.PolyScopePanel.TreeModel.ModuleName;
            sb.ProgramIdBox.Text = "weld_cell_09";
            sb.ModuleNameBox.Text = "CELL_MAIN";
            Assert.True(sb.ApplyMetadataChanges());
            Assert.Equal("weld_cell_09", win.PolyScopePanel.TreeModel.ProgramId);
            Assert.Equal("CELL_MAIN", win.PolyScopePanel.TreeModel.ModuleName);

            Assert.True(win.PolyScopePanel.EditorEngine.Undo());
            Assert.Equal(prevProg, win.PolyScopePanel.TreeModel.ProgramId);
            Assert.Equal(prevMod, win.PolyScopePanel.TreeModel.ModuleName);
        }
        finally { win.Close(); }
    }

    [AvaloniaFact]
    public void M3_02_GPOS03_PillRowTree_InsideSeam_ValidationBadge_AndTwoWay3DSync_ADR010()
    {
        var win = new OmniCoreMainWindow();
        try
        {
            win.ShellHost.SetUserRole(HmiUserRole.Expert);
            win.SyncNavAccessGates();
            var panel = win.PolyScopePanel;
            var eng = panel.EditorEngine;

            // Build seam with ArcStart -> MoveL -> ArcEnd
            eng.InsertAfterSelected(MakeMoveJ("n1_approach"));
            eng.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "n2_arc_s", Kind = SkillFlowNodeKind.ArcStart, RecipeId = "mig_steel_default" });
            eng.InsertAfterSelected(MakeMoveL("n3_weld_lin"));
            eng.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "n4_arc_e", Kind = SkillFlowNodeKind.ArcEnd });
            panel.RefreshTreeDisplay();

            Assert.Equal(4, panel.DisplayedRows.Count);
            Assert.False(panel.DisplayedRows[0].IsInsideSeam);
            Assert.True(panel.DisplayedRows[1].IsInsideSeam);
            Assert.True(panel.DisplayedRows[2].IsInsideSeam);
            Assert.True(panel.DisplayedRows[3].IsInsideSeam);
            Assert.Equal(0, panel.ValidationErrorCount);

            // Pill row min height >= 52 px (verified directly on rendered SkillFlowPillTree ItemsSource)
            win.Show();
            win.SelectMainTab(PolyScopeMainTab.Program);
            win.UpdateLayout();
            var treeLb = panel.GetVisualDescendants().OfType<ListBox>().First(lb => lb.Name == "SkillFlowPillTree");
            var pill = Assert.IsType<Border>(((System.Collections.IEnumerable)treeLb.ItemsSource!).Cast<object>().ElementAt(2));
            Assert.True(pill.MinHeight >= 52.0);

            // Selecting row 2 highlights corresponding SourceSpan in real OmniCoreMainWindow.Viewport with FlagInsideSeam
            Assert.NotNull(panel.SelectDisplayRow(2));
            Assert.Equal("n3_weld_lin", win.Viewport.ActiveHighlightSpan.NodeId);
            Assert.NotEqual(0, win.Viewport.ActiveHighlightSpan.Flags & SourceSpanDto.FlagInsideSeam);

            // Validation error badge sync on OmniCoreMainWindow.NavRails
            Assert.True(panel.SelectNodeById("n4_arc_e"));
            Click(panel.EditButtons["Suppress"]);
            Assert.True(panel.ValidationErrorCount >= 1);
            Assert.True(win.NavRails.ValidationErrorCount >= 1);

            // F058 fail-closed: stale telemetry clears active executing node & 3D highlight
            var freshActive = BuildFreshSnap(activeSpan: new SourceSpanDto(0, 3, 1, SourceDialectKind.SkillFlowJson, SourceSpanDto.FlagInsideSeam, "n3_weld_lin"));
            panel.ApplyTelemetrySnapshot(in freshActive);
            Assert.Equal("n3_weld_lin", panel.HighlightedNodeLabel);
            var stale = freshActive with { Freshness = ConnectionFreshnessState.StaleTelemetry };
            panel.ApplyTelemetrySnapshot(in stale);
            Assert.Equal("", panel.HighlightedNodeLabel);
            Assert.Equal("", win.Viewport.ActiveHighlightSpan.NodeId ?? "");

            // Two-way 3D EntityPicked sync + ADR-010 T1+Expert guard via SpyViewportAdapter
            var spyVp = new SpyViewportAdapter();
            var host = new CobotShellHost(spyVp);
            host.SetUserRole(HmiUserRole.Expert);
            var syncPanel = new PolyScopeWorkspacePanel();
            syncPanel.BindShellContext(host, spyVp, null, null);
            syncPanel.EditorEngine.InsertAfterSelected(MakeMoveJ("p_n1"));
            syncPanel.EditorEngine.InsertAfterSelected(MakeMoveL("p_n2"));
            syncPanel.RefreshTreeDisplay();

            // Tree -> 3D highlight
            Assert.NotNull(syncPanel.SelectDisplayRow(1));
            Assert.Equal("p_n2", spyVp.LastHighlightedSpan.NodeId);

            // 3D EntityPicked in T1 + Expert -> selects p_n1
            spyVp.RaisePick("p_n1");
            Assert.Equal("p_n1", syncPanel.EditorEngine.SelectedNodeId);
            Assert.Contains("p_n1", syncPanel.DisplayedInspectorText);

            // ADR-010: EntityPicked in AUTO mode must NOT change selection
            syncPanel.UpdateEditAccessGates(CellOperatingMode.Auto, HmiUserRole.Expert, false);
            spyVp.RaisePick("p_n2");
            Assert.Equal("p_n1", syncPanel.EditorEngine.SelectedNodeId);

            // ADR-010: EntityPicked in T1 + Operator must NOT change selection
            syncPanel.UpdateEditAccessGates(CellOperatingMode.ManualT1, HmiUserRole.Operator, false);
            spyVp.RaisePick("p_n2");
            Assert.Equal("p_n1", syncPanel.EditorEngine.SelectedNodeId);

            // ADR-010: EntityPicked while Running must NOT change selection
            syncPanel.UpdateEditAccessGates(CellOperatingMode.ManualT1, HmiUserRole.Expert, true);
            spyVp.RaisePick("p_n2");
            Assert.Equal("p_n1", syncPanel.EditorEngine.SelectedNodeId);
            syncPanel.UnbindShellContext();
        }
        finally { win.Close(); }
    }

    [AvaloniaFact]
    public void M3_03_GPOS04_EditStripLayout_UndoRedo50Depth_CutCopyPaste_CycleGuard_AndContainerConfirm()
    {
        var panel = new PolyScopeWorkspacePanel();
        var eng = panel.EditorEngine;

        // 9 right edit strip buttons >= 48x48 and protective >= 20px gap above Delete
        string[] keys = ["Up", "Down", "Undo", "Redo", "Suppress", "Copy", "Paste", "Cut", "Delete"];
        Assert.Equal(9, panel.EditButtons.Count);
        foreach (string k in keys)
        {
            Assert.True(panel.EditButtons.ContainsKey(k));
            Assert.True(panel.EditButtons[k].Width >= 48 && panel.EditButtons[k].Height >= 48);
        }
        Assert.True(panel.EditButtons["Delete"].Margin.Top >= 20);

        // Initial seed state
        Assert.True(eng.InsertAfterSelected(MakeMoveJ("base_1", 100.0)).Ok);
        Assert.True(eng.InsertAfterSelected(MakeMoveL("base_2", 400.0, 60.0)).Ok);
        eng.ResetForLoadedTree();
        panel.RefreshTreeDisplay();
        string origJson = panel.TreeModel.SerializeToSkillFlowJson();

        // Execute 10-step edit sequence (G-POS-04) and snapshot step 5
        Assert.True(panel.SelectNodeById("base_1"));
        Assert.True(eng.InsertAfterSelected(MakeMoveJ("step_1", 110.0)).Ok);     // 1
        Assert.True(eng.MoveSelected(1).Ok);                                      // 2
        Assert.True(eng.EditSelectedNode(n => n.SpeedMmS = 125.5).Ok);            // 3
        Assert.True(eng.ToggleSuppressSelected().Ok);                             // 4
        Assert.True(eng.ToggleSuppressSelected().Ok);                             // 5
        string step5Json = panel.TreeModel.SerializeToSkillFlowJson();
        Assert.True(eng.CopySelected().Ok);                                       // no undo push (clipboard only)
        Assert.True(eng.PasteAfterSelected().Ok);                                 // 6
        string pastedId = eng.SelectedNodeId!;
        Assert.NotEqual("step_1", pastedId);
        Assert.True(SkillFlowTreeModel.IsValidNodeId(pastedId));
        Assert.True(eng.EditSelectedNode(n => n.CDisMm = 4.5).Ok);                // 7
        Assert.True(eng.MoveSelected(-1).Ok);                                     // 8
        Assert.True(eng.CutSelected().Ok);                                        // 9
        Assert.True(eng.PasteAfterSelected().Ok);                                 // 10

        Assert.Equal(10, eng.UndoCount);
        // Undo 10 times -> exact restoration of original tree
        for (int i = 0; i < 10; i++) Assert.True(eng.Undo());
        Assert.False(eng.CanUndo);
        Assert.Equal(origJson, panel.TreeModel.SerializeToSkillFlowJson());

        // Redo 5 times -> exact reproduction of step 5
        for (int i = 0; i < 5; i++) Assert.True(eng.Redo());
        Assert.Equal(step5Json, panel.TreeModel.SerializeToSkillFlowJson());

        // Cut without Paste + Undo restores subtree cleanly
        Assert.True(eng.SelectNodeIdOrSet("step_1"));
        int beforeCut = panel.TreeModel.RootNodes.Count;
        Assert.True(eng.CutSelected().Ok);
        Assert.Equal(beforeCut - 1, panel.TreeModel.RootNodes.Count);
        Assert.True(eng.Undo());
        Assert.Equal(beforeCut, panel.TreeModel.RootNodes.Count);
        Assert.NotNull(panel.TreeModel.FindNode("step_1"));

        // 55 consecutive edits -> Undo depth capped strictly at 50
        for (int i = 1; i <= 55; i++)
            Assert.True(eng.EditSelectedNode(n => n.SpeedMmS = 50 + i).Ok);
        Assert.Equal(SkillFlowEditorEngine.MaxUndoDepth, eng.UndoCount);

        // Container delete confirmation + cycle-safe MoveNodeTo
        var outerIf = new SkillFlowTreeNode { NodeId = "if_outer", Kind = SkillFlowNodeKind.IfCondition, ConditionInPin = 1 };
        var innerIf = new SkillFlowTreeNode { NodeId = "if_inner", Kind = SkillFlowNodeKind.IfCondition, ConditionInPin = 2 };
        outerIf.Children.Add(innerIf);
        Assert.True(eng.InsertAfterSelected(outerIf).Ok);
        panel.RefreshTreeDisplay();

        // Cycle move (outer into inner) rejected
        var (mvOk, mvCode) = eng.MoveNodeTo("if_outer", "if_inner", 0);
        Assert.False(mvOk);
        Assert.Equal("MOVE_REJECTED", mvCode);

        // Unconfirmed container delete returns CONFIRM_REQUIRED and shows inline bar
        Assert.True(panel.SelectNodeById("if_outer"));
        var (delUnconf, delCode) = eng.DeleteSelected(confirmedForContainer: false);
        Assert.False(delUnconf);
        Assert.Equal("CONFIRM_REQUIRED", delCode);

        Click(panel.EditButtons["Delete"]);
        Assert.True(panel.IsDeleteConfirmVisible);
        Assert.NotNull(panel.TreeModel.FindNode("if_outer"));

        // Cancel aborts deletion
        Click(panel.CancelDeleteButton);
        Assert.False(panel.IsDeleteConfirmVisible);
        Assert.NotNull(panel.TreeModel.FindNode("if_outer"));

        // Confirm deletes container, and Undo brings it back
        Click(panel.EditButtons["Delete"]);
        Assert.True(panel.IsDeleteConfirmVisible);
        Click(panel.ConfirmDeleteButton);
        Assert.False(panel.IsDeleteConfirmVisible);
        Assert.Null(panel.TreeModel.FindNode("if_outer"));
        Assert.True(eng.Undo());
        Assert.NotNull(panel.TreeModel.FindNode("if_outer"));
    }

    [Fact]
    public void M3_03_SuppressSafetyInvariant_ExportStripsSuppressed_UnclosedSeam_EmptyNodes_AndSidecarFailClosed()
    {
        var eng = new SkillFlowEditorEngine();
        eng.InsertAfterSelected(MakeMoveJ("m_start"));
        eng.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "arc_s", Kind = SkillFlowNodeKind.ArcStart, RecipeId = "mig_steel_default" });
        eng.InsertAfterSelected(MakeMoveL("m_sup_target"));
        eng.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "arc_e", Kind = SkillFlowNodeKind.ArcEnd });

        // Suppress m_sup_target -> stripped 100% from compile JSON while preserved in display rows
        eng.SelectedNodeId = "m_sup_target";
        Assert.True(eng.ToggleSuppressSelected().Ok);
        Assert.True(eng.IsSuppressed("m_sup_target"));

        // Copy+Paste of a suppressed node preserves suppressed flag on the new pasted NodeId
        Assert.True(eng.CopySelected().Ok);
        Assert.True(eng.PasteAfterSelected().Ok);
        string pastedSupId = eng.SelectedNodeId!;
        Assert.NotEqual("m_sup_target", pastedSupId);
        Assert.True(eng.IsSuppressed(pastedSupId));
        Assert.True(eng.Undo()); // undo paste before testing sidecar & export
        Assert.False(eng.IsSuppressed(pastedSupId));

        var rows = eng.BuildDisplayRows(out var rep);
        Assert.True(rep.Valid);
        Assert.Contains(rows, r => r.Node.NodeId == "m_sup_target" && r.IsSuppressed);

        Assert.True(eng.TryExportCompileSkillFlowJson(out string json, out string okCode, out _));
        Assert.Equal("OK", okCode);
        Assert.DoesNotContain("m_sup_target", json);
        Assert.Contains("m_start", json);
        Assert.Contains("arc_s", json);
        Assert.Contains("arc_e", json);

        // Sidecar round-trip + fail-closed mismatch rejection
        const string sha = "abcdef0123456789abcdef0123456789abcdef0123456789abcdef0123456789";
        string sidecar = eng.SerializeSuppressedSidecarJson(sha);
        Assert.False(eng.TryRestoreSuppressedSidecarJson(sidecar, "wrong_prog", sha));
        Assert.False(eng.TryRestoreSuppressedSidecarJson(sidecar, eng.TreeModel.ProgramId, "deadbeef"));
        Assert.False(eng.TryRestoreSuppressedSidecarJson("{not json", eng.TreeModel.ProgramId, sha));
        Assert.True(eng.ToggleSuppressSelected().Ok); // unsuppress
        Assert.False(eng.IsSuppressed("m_sup_target"));
        Assert.True(eng.TryRestoreSuppressedSidecarJson(sidecar, eng.TreeModel.ProgramId, sha));
        Assert.True(eng.IsSuppressed("m_sup_target"));

        // Suppressing ArcEnd while ArcStart active -> UNCLOSED_SEAM blocks export!
        eng.SelectedNodeId = "arc_e";
        Assert.True(eng.ToggleSuppressSelected().Ok);
        Assert.False(eng.TryExportCompileSkillFlowJson(out _, out string seamCode, out _));
        Assert.Equal("UNCLOSED_SEAM", seamCode);

        // Suppressing ALL remaining active nodes -> EMPTY_NODES blocks export!
        eng.SelectedNodeId = "arc_s";
        Assert.True(eng.ToggleSuppressSelected().Ok);
        eng.SelectedNodeId = "m_start";
        Assert.True(eng.ToggleSuppressSelected().Ok);
        Assert.False(eng.TryExportCompileSkillFlowJson(out _, out string emptyCode, out _));
        Assert.Equal("EMPTY_NODES", emptyCode);
    }

    [AvaloniaFact]
    public void M3_04_GNEG11_CommandsToolboxModal_TechPackFiltering_AutoPairArcEnd_Depth32Lock_AndEsc()
    {
        // Without TechPacks: only core Move + Logic & I/O, 0 Welding/Tending/Vision, 0 stubs
        var coreOnly = new CommandsToolboxModal(loadedPackIds: []);
        Assert.Equal(6, coreOnly.CategoryButtons.Count);
        Assert.True(coreOnly.CloseButton.MinWidth >= 48 && coreOnly.CloseButton.MinHeight >= 48);
        Assert.DoesNotContain(coreOnly.AvailableEntries, e => e.RequiredPackId is not null);
        Assert.DoesNotContain(coreOnly.AvailableEntries, e => e.Title.Contains("Force", StringComparison.OrdinalIgnoreCase)
            || e.Title.Contains("Switch", StringComparison.OrdinalIgnoreCase)
            || e.Title.Contains("Script", StringComparison.OrdinalIgnoreCase));
        foreach (var tile in coreOnly.CommandButtons.Values)
            Assert.True(tile.MinWidth >= 112 && tile.MinHeight >= 88);

        // Escape cancels cleanly with null SelectedResult
        coreOnly.Show();
        coreOnly.RaiseEvent(new KeyEventArgs { RoutedEvent = InputElement.KeyDownEvent, Key = Key.Escape });
        Assert.Null(coreOnly.SelectedResult);

        // With all 3 standard TechPacks loaded
        string[] allPacks = ["pack.cobot.welding", "pack.cobot.machine_tending", "pack.cobot.vision6d"];
        var full = new CommandsToolboxModal(allPacks, allowNestingContainers: true);
        full.SelectCategory("Welding");
        Assert.Contains("ArcStart", full.CommandButtons.Keys);
        Assert.Contains("WeaveSet", full.CommandButtons.Keys);
        Assert.True(full.PairArcEndCheckBox.IsChecked == true);
        Assert.True(full.SelectCommandByKey("ArcStart"));
        Assert.NotNull(full.SelectedResult);
        Assert.True(full.SelectedResult!.PairWithArcEnd);

        // Apply paired ArcStart -> inserts both ArcStart + ArcEnd, single Undo removes both
        var panel = new PolyScopeWorkspacePanel();
        Assert.True(panel.ApplyToolboxSelection(full.SelectedResult));
        Assert.Equal(2, panel.TreeModel.RootNodes.Count);
        Assert.Equal(SkillFlowNodeKind.ArcStart, panel.TreeModel.RootNodes[0].Kind);
        Assert.Equal(SkillFlowNodeKind.ArcEnd, panel.TreeModel.RootNodes[1].Kind);
        Assert.True(panel.TryExportCompileSkillFlowJson(out _, out string pairOk, out _));
        Assert.Equal("OK", pairOk);
        Assert.True(panel.EditorEngine.Undo());
        Assert.Empty(panel.TreeModel.RootNodes);

        // Unchecked Auto-Pair inserts standalone ArcStart (triggers UNCLOSED_SEAM)
        var unpaired = new CommandsToolboxModal(allPacks, allowNestingContainers: true);
        unpaired.PairArcEndCheckBox.IsChecked = false;
        Assert.True(unpaired.SelectCommandByKey("ArcStart"));
        Assert.False(unpaired.SelectedResult!.PairWithArcEnd);
        Assert.True(panel.ApplyToolboxSelection(unpaired.SelectedResult));
        Assert.Single(panel.TreeModel.RootNodes);
        Assert.False(panel.TryExportCompileSkillFlowJson(out _, out string unclosed, out _));
        Assert.Equal("UNCLOSED_SEAM", unclosed);

        // G-NEG-11: Nesting depth 32 disables container insertion & rejects exceeding depth 32
        var deepEng = new SkillFlowEditorEngine();
        for (int depth = 0; depth < SkillFlowTreeModel.MaxNestingDepth; depth++)
        {
            var r = deepEng.InsertAfterSelected(new SkillFlowTreeNode { NodeId = $"if_d{depth}", Kind = SkillFlowNodeKind.IfCondition, ConditionInPin = 1 });
            Assert.True(r.Ok, $"Expected insert at depth {depth} to succeed, got {r.Code}");
        }
        Assert.False(deepEng.CanInsertContainerAtSelection());
        var lockedModal = new CommandsToolboxModal(allPacks, allowNestingContainers: deepEng.CanInsertContainerAtSelection());
        Assert.False(lockedModal.CommandButtons["IfCondition"].IsEnabled);
        Assert.False(lockedModal.CommandButtons["WhileBounded"].IsEnabled);
        Assert.False(lockedModal.SelectCommandByKey("IfCondition"));

        var (overOk, overCode) = deepEng.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "if_too_deep", Kind = SkillFlowNodeKind.IfCondition, ConditionInPin = 1 });
        Assert.False(overOk);
        Assert.Equal("MAX_NESTING_DEPTH", overCode);

        // Paste of a container at depth 32 also fails closed with MAX_NESTING_DEPTH
        Assert.True(deepEng.CopySelected().Ok);
        var (pasteOverOk, pasteOverCode) = deepEng.PasteAfterSelected();
        Assert.False(pasteOverOk);
        Assert.Equal("MAX_NESTING_DEPTH", pasteOverCode);
    }

    [AvaloniaFact]
    public void M3_05_06_07_08_GPOS02_CodelessInspector_All14Kinds_HmiUnits_CapturePose_IoBank_ElseBranch_AndRoundTrip()
    {
        var panel = new PolyScopeWorkspacePanel();
        var eng = panel.EditorEngine;
        var insp = panel.InspectorView;

        eng.InsertAfterSelected(MakeMoveJ("n01_mj"));
        eng.InsertAfterSelected(MakeMoveL("n02_ml"));
        eng.InsertAfterSelected(new SkillFlowTreeNode
        {
            NodeId = "n03_mjr", Kind = SkillFlowNodeKind.MoveJRel,
            TargetQRad = [0.1, 0, 0, 0, 0, 0, 0, 0, 0.25, 0, 0], SpeedMmS = 70, VelScale = 0.2
        });
        eng.InsertAfterSelected(new SkillFlowTreeNode
        {
            NodeId = "n04_mlr", Kind = SkillFlowNodeKind.MoveLRel,
            TargetXyzRpyMmRad = [0, 0, 25, 0, 0, 0], SpeedMmS = 50, VelScale = 0.15
        });
        eng.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "n05_wv", Kind = SkillFlowNodeKind.WeaveSet, WeavePattern = "TRIANGULAR", WeaveAmplitudeMm = 1.5, WeaveWavelengthMm = 8.0 });
        eng.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "n06_as", Kind = SkillFlowNodeKind.ArcStart, RecipeId = "mig_steel_default" });
        eng.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "n07_asw", Kind = SkillFlowNodeKind.ArcSwitch, RecipeId = "mig_fill_pass" });
        eng.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "n08_ae", Kind = SkillFlowNodeKind.ArcEnd });
        eng.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "n09_ws", Kind = SkillFlowNodeKind.WaitSec, WaitSec = 0.5 });
        eng.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "n10_wi", Kind = SkillFlowNodeKind.WaitInput, IoPin = 3, IoValue = true, TimeoutSec = 5.0 });
        eng.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "n11_ga", Kind = SkillFlowNodeKind.GripperAction, IoPin = 2, IoValue = true });
        eng.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "n12_v6", Kind = SkillFlowNodeKind.LocatePart6D, PerceptionOp = "LOCATE_6D", TargetId = "part_1", FrameId = "workpiece" });
        eng.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "n13_if", Kind = SkillFlowNodeKind.IfCondition, ConditionInPin = 4, ConditionExpectedVal = true });
        eng.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "n13_then", Kind = SkillFlowNodeKind.WaitSec, WaitSec = 0.1 });
        eng.SelectedNodeId = "n12_v6";
        eng.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "n14_wh", Kind = SkillFlowNodeKind.WhileBounded, ConditionInPin = 5, MaxLoopIterations = 10 });
        panel.RefreshTreeDisplay();

        // CaptureCurrentPose fails when stale or NaN
        Assert.True(panel.SelectNodeById("n01_mj"));
        Assert.False(insp.CaptureCurrentPose());
        var nanSnap = BuildFreshSnap(q11: [double.NaN, 0, 0, 0, 0, 0]);
        panel.ApplyTelemetrySnapshot(in nanSnap);
        Assert.False(insp.CaptureCurrentPose());

        // Fresh 6-axis capture into MoveJ (TargetQDeg)
        var fresh6 = BuildFreshSnap(q11: [HmiUnits.DegToRad(15), HmiUnits.DegToRad(-30), HmiUnits.DegToRad(60), 0, 0, 0], activeJoints: 6, kindMask: 0);
        panel.ApplyTelemetrySnapshot(in fresh6);
        Assert.True(insp.CaptureCurrentPose());
        Assert.InRange(panel.TreeModel.FindNode("n01_mj")!.TargetQDeg![0], 14.99, 15.01);

        // Cartesian MoveL: edit Speed via Keypad + RX via HmiUnits deg->rad + CaptureCurrentPose
        Assert.True(panel.SelectNodeById("n02_ml"));
        var spdKp = insp.CreateKeypadForField("speed")!;
        EnterKeypadValue(spdKp, "142.5");
        Assert.True(insp.CommitKeypadResult("speed", spdKp));
        Assert.Equal(142.5, panel.TreeModel.FindNode("n02_ml")!.SpeedMmS);

        var rxKp = insp.CreateKeypadForField("target_3")!;
        EnterKeypadValue(rxKp, "45");
        Assert.True(insp.CommitKeypadResult("target_3", rxKp));
        Assert.InRange(panel.TreeModel.FindNode("n02_ml")!.TargetXyzRpyMmRad![3], HmiUnits.DegToRad(45) - 1e-6, HmiUnits.DegToRad(45) + 1e-6);

        Assert.True(insp.CaptureCurrentPose());
        Assert.Equal(420.5, panel.TreeModel.FindNode("n02_ml")!.TargetXyzRpyMmRad![0]);

        // 11-DOF mixed TargetQRad (E3 linear bit 8 = 0x100 -> mm <-> m)
        var fresh11 = BuildFreshSnap(q11: [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0, 0, 0.35, 0, 0], activeJoints: 9, kindMask: 1 << 8);
        panel.ApplyTelemetrySnapshot(in fresh11);
        Assert.True(panel.SelectNodeById("n03_mjr"));
        var e3Kp = insp.CreateKeypadForField("target_8")!;
        EnterKeypadValue(e3Kp, "500"); // 500 mm -> 0.5 m
        Assert.True(insp.CommitKeypadResult("target_8", e3Kp));
        Assert.InRange(panel.TreeModel.FindNode("n03_mjr")!.TargetQRad![8], 0.4999, 0.5001);

        // WeaveSet: switch pattern to FIGURE8 + verify BAD_WEAVE validation on unknown pattern
        Assert.True(panel.SelectNodeById("n05_wv"));
        Assert.NotNull(insp.WeavePatternComboBox);
        insp.WeavePatternComboBox!.SelectedItem = "FIGURE8";
        Assert.Equal("FIGURE8", panel.TreeModel.FindNode("n05_wv")!.WeavePattern);
        panel.TreeModel.FindNode("n05_wv")!.WeavePattern = "INVALID_WEAVE";
        Assert.Equal("BAD_WEAVE", eng.ValidateDetailed().NodeErrors["n05_wv"].Code);
        panel.TreeModel.FindNode("n05_wv")!.WeavePattern = "FIGURE8";

        // ArcStart / ArcSwitch recipe catalog + MISSING_RECIPE amber check
        eng.SetKnownRecipeCatalog(["mig_steel_default", "mig_fill_pass"]);
        Assert.True(panel.SelectNodeById("n06_as"));
        Assert.NotNull(insp.RecipeComboBox);
        panel.TreeModel.FindNode("n06_as")!.RecipeId = "unknown_recipe_99";
        var missRep = eng.ValidateDetailed();
        Assert.False(missRep.Valid);
        Assert.Equal("MISSING_RECIPE", missRep.NodeErrors["n06_as"].Code);
        panel.TreeModel.FindNode("n06_as")!.RecipeId = "mig_steel_default";

        // WaitInput + live DigitalIoBankDto readout (cleared on stale)
        insp.UpdateDigitalIoBank(new DigitalIoBankDto(DigitalInMask64: 1UL << 2, DigitalOutMask64: 1UL << 1, RobotOutMask64: 0, SubmitOwnedOutMask64: 0, SubmitOutValuesMask64: 0, SubmitState: "RUNNING"));
        Assert.True(panel.SelectNodeById("n10_wi"));
        Assert.Contains("DI: HI", insp.NumericFieldButtons["io_pin"].Content?.ToString() ?? "");
        Assert.NotNull(insp.IoToggleButton);
        Assert.True(insp.IoToggleButton!.MinHeight >= 44);
        Click(insp.IoToggleButton);
        Assert.False(panel.TreeModel.FindNode("n10_wi")!.IoValue);

        // GripperAction DO toggle
        Assert.True(panel.SelectNodeById("n11_ga"));
        Assert.Contains("DO: HI", insp.NumericFieldButtons["io_pin"].Content?.ToString() ?? "");
        Click(insp.IoToggleButton!);
        Assert.False(panel.TreeModel.FindNode("n11_ga")!.IoValue);

        // LocatePart6D: invalid TargetId/FrameId rejected, valid applied
        Assert.True(panel.SelectNodeById("n12_v6"));
        insp.TargetIdBox!.Text = "bad target!";
        Assert.False(insp.ApplyVisionFields());
        Assert.Contains("INVALID_TARGET_ID", insp.LastErrorMessage);
        insp.TargetIdBox.Text = "bracket_A1";
        insp.FrameIdBox!.Text = "../bad_frame";
        Assert.False(insp.ApplyVisionFields());
        Assert.Contains("INVALID_FRAME_ID", insp.LastErrorMessage);
        insp.FrameIdBox.Text = "jig_frame_2";
        Assert.True(insp.ApplyVisionFields());
        Assert.Equal("bracket_A1", panel.TreeModel.FindNode("n12_v6")!.TargetId);
        Assert.Equal("jig_frame_2", panel.TreeModel.FindNode("n12_v6")!.FrameId);

        // IfCondition: Add command into Else branch
        Assert.True(panel.SelectNodeById("n13_if"));
        Assert.NotNull(insp.AddToElseButton);
        Assert.True(eng.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "n13_else", Kind = SkillFlowNodeKind.WaitSec, WaitSec = 0.3 }, intoElse: true).Ok);
        Assert.Single(panel.TreeModel.FindNode("n13_if")!.ElseChildren);

        // WhileBounded: MaxLoopIterations = 0 rejected (keypad + validator UNBOUNDED_WHILE), valid 25 commits
        Assert.True(panel.SelectNodeById("n14_wh"));
        var badLoopKp = insp.CreateKeypadForField("max_loop")!;
        EnterKeypadValue(badLoopKp, "0");
        Assert.Null(badLoopKp.ConfirmedValue);
        panel.TreeModel.FindNode("n14_wh")!.MaxLoopIterations = 0;
        Assert.Equal("UNBOUNDED_WHILE", eng.ValidateDetailed().NodeErrors["n14_wh"].Code);
        var loopKp = insp.CreateKeypadForField("max_loop")!;
        EnterKeypadValue(loopKp, "25");
        Assert.True(insp.CommitKeypadResult("max_loop", loopKp));
        Assert.Equal(25u, panel.TreeModel.FindNode("n14_wh")!.MaxLoopIterations);

        // Stale telemetry clears live DigitalIoBankDto readout back to DI: —
        var staleClear = fresh11 with { Freshness = ConnectionFreshnessState.StaleTelemetry };
        panel.ApplyTelemetrySnapshot(in staleClear);
        Assert.True(panel.SelectNodeById("n10_wi"));
        Assert.Contains("DI: —", insp.NumericFieldButtons["io_pin"].Content?.ToString() ?? "");

        // Lossless skill-flow/1.0 JSON export & deserialize round-trip across ALL 14 kinds (G-POS-02)
        Assert.True(panel.TryExportCompileSkillFlowJson(out string exported, out string expCode, out _));
        Assert.Equal("OK", expCode);
        var reloaded = SkillFlowTreeModel.DeserializeFromSkillFlowJson(exported);
        Assert.Equal(142.5, reloaded.FindNode("n02_ml")!.SpeedMmS);
        Assert.Equal("FIGURE8", reloaded.FindNode("n05_wv")!.WeavePattern);
        Assert.Equal("bracket_A1", reloaded.FindNode("n12_v6")!.TargetId);
        Assert.Equal("jig_frame_2", reloaded.FindNode("n12_v6")!.FrameId);
        Assert.Equal(25u, reloaded.FindNode("n14_wh")!.MaxLoopIterations);
        Assert.Single(reloaded.FindNode("n13_if")!.ElseChildren);
    }

    [AvaloniaFact]
    public void GNEG09_EditLocking_WhenAuto_Operator_OrRunning_AndToctouKeypadReject()
    {
        var panel = new PolyScopeWorkspacePanel();
        var eng = panel.EditorEngine;
        Assert.True(eng.InsertAfterSelected(MakeMoveJ("n1", 100.0)).Ok);
        Assert.True(eng.InsertAfterSelected(MakeMoveL("n2", 400.0)).Ok);
        Assert.True(eng.CopySelected().Ok);
        panel.RefreshTreeDisplay();
        Assert.True(panel.SelectNodeById("n1"));

        // Pre-confirm a keypad before access drops (TOCTOU test)
        var preKp = panel.InspectorView.CreateKeypadForField("speed")!;
        EnterKeypadValue(preKp, "222");

        (CellOperatingMode Mode, HmiUserRole Role, bool Running, string ExpectedCode)[] lockedCases =
        [
            (CellOperatingMode.Auto, HmiUserRole.Expert, false, "MODE_FORBIDDEN"),
            (CellOperatingMode.ManualT1, HmiUserRole.Operator, false, "INSUFFICIENT_ROLE"),
            (CellOperatingMode.ManualT1, HmiUserRole.Expert, true, "BUSY")
        ];

        foreach (var (mode, role, running, expectedCode) in lockedCases)
        {
            panel.UpdateEditAccessGates(mode, role, running);
            Assert.False(eng.CanEdit);
            Assert.False(panel.AddCommandButton.IsEnabled);
            foreach (var b in panel.EditButtons.Values) Assert.False(b.IsEnabled);
            Assert.False(panel.StructureSidebarView.ApplyMetadataButton.IsEnabled);

            Assert.Equal((false, expectedCode), eng.InsertAfterSelected(MakeMoveJ("x")));
            Assert.Equal((false, expectedCode), eng.MoveSelected(1));
            Assert.Equal((false, expectedCode), eng.ToggleSuppressSelected());
            Assert.Equal((false, expectedCode), eng.CopySelected());
            Assert.Equal((false, expectedCode), eng.CutSelected());
            Assert.Equal((false, expectedCode), eng.PasteAfterSelected());
            Assert.Equal((false, expectedCode), eng.DeleteSelected(true));
            Assert.Equal((false, expectedCode), eng.EditSelectedNode(n => n.SpeedMmS = 999));
            Assert.Equal((false, expectedCode), eng.UpdateProgramMetadata("p_locked", "M_LOCKED"));
            Assert.False(eng.Undo());
            Assert.False(eng.Redo());
            Assert.False(panel.InspectorView.CommitKeypadResult("speed", preKp));
            Assert.False(panel.InspectorView.CaptureCurrentPose());
            Assert.Equal(100.0, panel.TreeModel.FindNode("n1")!.SpeedMmS);
        }

        // Restoring T1 + Expert + Idle unlocks edits cleanly
        panel.UpdateEditAccessGates(CellOperatingMode.ManualT1, HmiUserRole.Expert, false);
        Assert.True(eng.CanEdit);
        Assert.True(panel.AddCommandButton.IsEnabled);
        Assert.True(panel.InspectorView.CommitKeypadResult("speed", preKp));
        Assert.Equal(222.0, panel.TreeModel.FindNode("n1")!.SpeedMmS);
    }

    [AvaloniaFact]
    public void Bugs1To8_AndEdgeCases_RegressionSuite()
    {
        // Bug #1: SystemManagerModal via OmniCoreMainWindow filters suppressed nodes & blocks UNCLOSED_SEAM
        using var mock = new RobotHmi.MockServer.ZmtpMockServer();
        mock.Start();
        using var dc = new CobotDaemonClient();
        Assert.True(dc.Connect(mock.RepEndpoint, mock.PubEndpoint));
        Assert.True(dc.SwitchUserRole(HmiUserRole.Expert, "kuka_expert").Ok);
        _ = dc.PollNow();
        var win = new OmniCoreMainWindow(daemonClient: dc, autoLoadStandardTechPacks: true);
        try
        {
            _ = dc.PollNow();
            Avalonia.Threading.Dispatcher.UIThread.RunJobs();
            win.ApplySafetyBanner(dc.LastSafetyBanner);
            win.SyncNavAccessGates();
            var p = win.PolyScopePanel;
            var e = p.EditorEngine;
            Assert.True(e.CanEdit, $"b1 CanEdit=false mode={e.CurrentMode} role={e.CurrentRole} run={e.IsRunning} dcMode={dc.LastSnapshot.OperatingMode} wire={dc.LastSnapshot.BurstStatus?.UserRole}");
            Assert.True(e.InsertAfterSelected(MakeMoveJ("b1_mj")).Ok, "b1_mj");
            Assert.True(e.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "b1_as", Kind = SkillFlowNodeKind.ArcStart, RecipeId = "mig_steel_default" }).Ok, "b1_as");
            Assert.True(e.InsertAfterSelected(MakeMoveL("b1_ml")).Ok, "b1_ml");
            Assert.True(e.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "b1_ae", Kind = SkillFlowNodeKind.ArcEnd }).Ok, "b1_ae");
            p.RefreshTreeDisplay();
            Assert.True(p.SelectNodeById("b1_ml"), "sel b1_ml");
            Assert.True(e.ToggleSuppressSelected().Ok, "sup b1_ml");
            var sysMgr = win.CreateSystemManagerModal();
            Assert.Contains("1 suppressed omitted", sysMgr.Title ?? "");
            string tmpExport = Path.Combine(Path.GetTempPath(), $"ci_u4_b1_{Guid.NewGuid():N}.json");
            try
            {
                Assert.True(sysMgr.ExportStudioJson(tmpExport), $"sysMgr export: {sysMgr.StatusMessage}");
                string exportedStudio = File.ReadAllText(tmpExport);
                Assert.DoesNotContain("b1_ml", exportedStudio);
                Assert.Contains("b1_mj", exportedStudio);
                Assert.True(p.TryExportCompileSkillFlowJson(out string compiledJson, out string cc, out string cd), $"compile export: {cc} {cd}");
                Assert.Equal("OK", cc);
                Assert.DoesNotContain("b1_ml", compiledJson);
                Assert.Contains("b1_mj", compiledJson);
                // Suppressing ArcEnd leaves an unclosed seam -> SystemManagerModal export MUST fail closed
                Assert.True(p.SelectNodeById("b1_ae"), "sel b1_ae");
                Assert.True(e.ToggleSuppressSelected().Ok, "sup b1_ae");
                Assert.False(sysMgr.ExportStudioJson(tmpExport), "sysMgr must block unclosed seam");
                Assert.True(e.ToggleSuppressSelected().Ok, "unsup b1_ae");
            }
            finally { if (File.Exists(tmpExport)) File.Delete(tmpExport); }

            // Wire-role downgrade from daemon via ApplySafetyBanner immediately locks PolyScopePanel edits
            Assert.True(dc.SwitchUserRole(HmiUserRole.Operator, "").Ok, "sw op");
            _ = dc.PollNow();
            Avalonia.Threading.Dispatcher.UIThread.RunJobs();
            win.ApplySafetyBanner(dc.LastSafetyBanner);
            Assert.False(e.CanEdit, $"downgrade failed role={e.CurrentRole} wire={dc.LastSnapshot.BurstStatus?.UserRole}");
            Assert.False(p.AddCommandButton.IsEnabled, "addBtn enabled after op");
            Assert.True(dc.SwitchUserRole(HmiUserRole.Expert, "kuka_expert").Ok, "sw exp");
            _ = dc.PollNow();
            Avalonia.Threading.Dispatcher.UIThread.RunJobs();
            win.ApplySafetyBanner(dc.LastSafetyBanner);
            Assert.True(e.CanEdit, $"upgrade failed role={e.CurrentRole} wire={dc.LastSnapshot.BurstStatus?.UserRole}");
        }
        finally { win.Close(); dc.Disconnect(); }

        // Bug #2: Suppressed container hides descendants & clears IsInsideSeam; asymmetric If/While & ISR UNCLOSED_ISR_SEAM
        var p2 = new PolyScopeWorkspacePanel();
        var e2 = p2.EditorEngine;
        var asymIf = new SkillFlowTreeNode { NodeId = "if_asym", Kind = SkillFlowNodeKind.IfCondition, ConditionInPin = 1, ConditionExpectedVal = true };
        asymIf.Children.Add(new SkillFlowTreeNode { NodeId = "if_as", Kind = SkillFlowNodeKind.ArcStart, RecipeId = "mig_steel_default" });
        asymIf.ElseChildren.Add(MakeMoveJ("if_else_sup"));
        Assert.True(e2.InsertAfterSelected(asymIf).Ok, "b2 ins asymIf");
        e2.SelectedNodeId = null;
        Assert.True(e2.InsertAfterSelected(MakeMoveJ("after_if")).Ok, "b2 ins after_if");
        p2.RefreshTreeDisplay();
        // Suppress Else child so Else has 0 active nodes -> asymmetric Then ArcStart must fail with UNCLOSED_SEAM
        Assert.True(p2.SelectNodeById("if_else_sup"), "b2 sel if_else_sup");
        Assert.True(e2.ToggleSuppressSelected().Ok, "b2 sup if_else_sup");
        Assert.Equal("UNCLOSED_SEAM", e2.ValidateDetailed().FirstErrorCode);
        Assert.False(p2.TryExportCompileSkillFlowJson(out _, out string expErr, out _));
        Assert.Equal("UNCLOSED_SEAM", expErr);
        // Suppress entire if_asym container -> descendant if_as inherits IsSuppressed=true and after_if has IsInsideSeam=false
        Assert.True(p2.SelectNodeById("if_asym"), "b2 sel if_asym");
        Assert.True(e2.ToggleSuppressSelected().Ok, "b2 sup if_asym");
        p2.RefreshTreeDisplay();
        var descRow = p2.DisplayedRows.Single(r => r.Node.NodeId == "if_as");
        var afterRow = p2.DisplayedRows.Single(r => r.Node.NodeId == "after_if");
        Assert.True(descRow.IsSuppressed, "b2 descRow.IsSuppressed");
        Assert.False(descRow.IsInsideSeam);
        Assert.False(afterRow.IsInsideSeam);
        Assert.True(e2.ValidateDetailed().Valid, $"b2 valid: {e2.ValidateDetailed().FirstErrorCode} {e2.ValidateDetailed().FirstErrorDetail}");
        // Asymmetric If inside ISR maps to UNCLOSED_ISR_SEAM
        var isrIf = new SkillFlowTreeNode { NodeId = "isr_if", Kind = SkillFlowNodeKind.IfCondition, ConditionInPin = 1 };
        isrIf.Children.Add(new SkillFlowTreeNode { NodeId = "isr_as", Kind = SkillFlowNodeKind.ArcStart, RecipeId = "mig_steel_default" });
        e2.IsrSubroutines[0].Nodes.Add(isrIf);
        Assert.Equal("UNCLOSED_ISR_SEAM", e2.ValidateDetailed().NodeErrors["isr:isr_arc_fault"].Code);
        e2.IsrSubroutines[0].Nodes.Clear();

        // Bug #3: Move Up/Down disabled at boundaries; _palettePanel disabled when read-only
        var p3 = new PolyScopeWorkspacePanel();
        Assert.True(p3.EditorEngine.InsertAfterSelected(MakeMoveJ("b3_a")).Ok, "b3_a");
        Assert.True(p3.EditorEngine.InsertAfterSelected(MakeMoveL("b3_b")).Ok, "b3_b");
        p3.RefreshTreeDisplay();
        Assert.True(p3.SelectNodeById("b3_a"), "sel b3_a");
        Assert.False(p3.EditButtons["Up"].IsEnabled);
        Assert.True(p3.EditButtons["Down"].IsEnabled, "b3 Down en");
        Assert.True(p3.SelectNodeById("b3_b"), "sel b3_b");
        Assert.True(p3.EditButtons["Up"].IsEnabled, "b3 Up en");
        Assert.False(p3.EditButtons["Down"].IsEnabled);

        // Bug #4 & #5: CaptureCurrentPose rejects MoveJRel/MoveLRel & bad zero-tail; normalizes 4-DOF SCARA; reactive unit refresh & live DI clear
        var p4 = new PolyScopeWorkspacePanel();
        var e4 = p4.EditorEngine;
        var insp4 = p4.InspectorView;
        Assert.True(e4.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "rel_j", Kind = SkillFlowNodeKind.MoveJRel, TargetQDeg = [0, 5, 0, 0, 0, 0] }).Ok, "b4 rel_j");
        Assert.True(e4.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "abs_j", Kind = SkillFlowNodeKind.MoveJ, TargetQRad = new double[11] }).Ok, "b4 abs_j");
        Assert.True(e4.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "wi_4", Kind = SkillFlowNodeKind.WaitInput, IoPin = 2, IoValue = true, TimeoutSec = 5.0 }).Ok, "b4 wi_4");
        p4.RefreshTreeDisplay();
        // MoveJRel must NOT expose CapturePoseButton and must return false
        Assert.True(p4.SelectNodeById("rel_j"), "sel rel_j");
        var scara4Snap = BuildFreshSnap(q11: [0.2, -0.3, 0.15, 0.4, 0, 0, 0, 0, 0, 0, 0], activeJoints: 4, kindMask: 0b0100);
        p4.ApplyTelemetrySnapshot(in scara4Snap);
        Assert.Null(insp4.CapturePoseButton);
        Assert.False(insp4.CaptureCurrentPose());
        // Bad zero-tail rejected fail-closed
        Assert.True(p4.SelectNodeById("abs_j"), "sel abs_j");
        var badTailSnap = BuildFreshSnap(q11: [0.1, 0, 0, 0, 0, 0, 0, 0.005, 0, 0, 0], activeJoints: 6, kindMask: 0);
        p4.ApplyTelemetrySnapshot(in badTailSnap);
        Assert.False(insp4.CaptureCurrentPose());
        // Valid 4-DOF SCARA (J3 prismatic) captured into double[11] zero-tail & reactive unit refresh updates target_2 to mm
        p4.ApplyTelemetrySnapshot(in scara4Snap);
        Assert.True(insp4.CaptureCurrentPose(), "b4 CaptureCurrentPose scara4");
        var capQ = p4.TreeModel.FindNode("abs_j")!.TargetQRad!;
        Assert.Equal(11, capQ.Length);
        Assert.Equal(0.15, capQ[2], 6);
        Assert.Equal(0.0, capQ[4], 6);
        Assert.Contains("mm", insp4.NumericFieldButtons["target_2"].Content?.ToString() ?? "");
        // Switch robot mask live while abs_j stays selected -> target_2 flips back to deg (reactive refresh!)
        var rev6Snap = BuildFreshSnap(q11: [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0, 0, 0, 0, 0], activeJoints: 6, kindMask: 0);
        p4.ApplyTelemetrySnapshot(in rev6Snap);
        Assert.Contains("deg", insp4.NumericFieldButtons["target_2"].Content?.ToString() ?? "");
        // Live DI: HI clears IMMEDIATELY to DI: — on StaleTelemetry without re-selecting row
        Assert.True(p4.SelectNodeById("wi_4"), "sel wi_4");
        insp4.UpdateDigitalIoBank(new DigitalIoBankDto(DigitalInMask64: 0b10UL, DigitalOutMask64: 0UL, RobotOutMask64: 0UL, SubmitOwnedOutMask64: 0UL, SubmitOutValuesMask64: 0UL, SubmitState: "RUNNING"));
        Assert.Contains("DI: HI", insp4.NumericFieldButtons["io_pin"].Content?.ToString() ?? "");
        var staleSnap = rev6Snap with { Freshness = ConnectionFreshnessState.StaleTelemetry };
        p4.ApplyTelemetrySnapshot(in staleSnap);
        Assert.Contains("DI: —", insp4.NumericFieldButtons["io_pin"].Content?.ToString() ?? "");

        // Bug #6, #7, #8: Standalone first telemetry tick doesn't clobber TargetIdBox; EditSelectedNode rolls back on throw;
        // atomic sidecar failure preserves _sup; InsertAfterSelected throws ArgumentNullException even when locked;
        // PairArcEndCheckBox >= 44px & UNCLOSED_SEAM; EditStrip vector icons closed (Z); deselect clears 3D highlight.
        var spyVp = new SpyViewportAdapter();
        var host8 = new CobotShellHost(spyVp);
        host8.SetUserRole(HmiUserRole.Expert);
        var p8 = new PolyScopeWorkspacePanel();
        var e8 = p8.EditorEngine;
        Assert.True(e8.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "v8", Kind = SkillFlowNodeKind.LocatePart6D, PerceptionOp = "LOCATE_6D", TargetId = "orig_t", FrameId = "orig_f" }).Ok, "b8 ins v8");
        p8.RefreshTreeDisplay();
        p8.BindShellContext(host8, spyVp, null, null);
        Assert.True(p8.SelectNodeById("v8"), "b8 sel v8");
        Assert.Equal("v8", spyVp.LastHighlightedSpan.NodeId);
        p8.InspectorView.TargetIdBox!.Text = "user_typing_now";
        p8.ApplyTelemetrySnapshot(in rev6Snap); // Same T1/Expert/Idle -> must NOT wipe TargetIdBox!
        Assert.Equal("user_typing_now", p8.InspectorView.TargetIdBox!.Text);
        // EditSelectedNode exception rolls back mutation cleanly
        Assert.Throws<InvalidOperationException>(() => e8.EditSelectedNode(n => { n.TargetId = "mutated_before_throw"; throw new InvalidOperationException("boom"); }));
        Assert.Equal("orig_t", p8.TreeModel.FindNode("v8")!.TargetId);
        // Atomic sidecar failure preserves existing suppressed set
        Assert.True(e8.ToggleSuppressSelected().Ok, "b8 sup v8");
        Assert.True(e8.IsSuppressed("v8"), "b8 isSup v8");
        Assert.False(e8.TryRestoreSuppressedSidecarJson("{\"schema\":\"skill-flow-draft-sidecar/1.0\",\"program_id\":\"cobot_skill_prog\",\"source_sha256\":\"abc\",\"suppressed_node_ids\":[\"v8\",123]}", "cobot_skill_prog", "abc"));
        Assert.True(e8.IsSuppressed("v8"), "b8 still sup v8");
        // InsertAfterSelected(null!) throws ArgumentNullException even when locked
        e8.UpdateEditAccessGates(CellOperatingMode.Auto, HmiUserRole.Operator, true);
        Assert.Throws<ArgumentNullException>(() => e8.InsertAfterSelected(null!));
        // CreateKeypadForField/CommitKeypadResult null/empty key guard
        Assert.Null(p8.InspectorView.CreateKeypadForField(""));
        Assert.False(p8.InspectorView.CommitKeypadResult("", null));
        // Toolbox PairArcEndCheckBox >= 44px & single-underscore UNCLOSED_SEAM (wrapped in TextBlock so Avalonia AccessText doesn't strip '_')
        var tb = new CommandsToolboxModal(["pack.cobot.welding"]);
        Assert.True(tb.PairArcEndCheckBox.MinHeight >= 44, "b8 PairArcEndCheckBox MinHeight");
        var pairTxt = Assert.IsType<TextBlock>(tb.PairArcEndCheckBox.Content).Text ?? "";
        Assert.Contains("UNCLOSED_SEAM", pairTxt);
        Assert.DoesNotContain("UNCLOSED__SEAM", pairTxt);
        // EditStrip uses closed PathIcon vectors (no unclosed stroke lines)
        foreach (var btn in p8.EditButtons.Values)
        {
            var icon = Assert.IsType<PathIcon>(btn.Content);
            Assert.NotNull(icon.Data);
        }
        p8.UnbindShellContext();
    }

    private sealed class V10HelloTransport(RobotHmi.MockServer.InMemoryMockTransport inner) : IHmiIpcTransport
    {
        public bool IsConnected => inner.IsConnected;
        public void Connect(string rep, string pub, int timeoutMs = 2000) => inner.Connect(rep, pub, timeoutMs);
        public void Disconnect() => inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => inner.TryPollEvent(out envelope, timeoutMs);
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? payload = null, int timeoutMs = 1500)
            => type == "HELLO"
                ? new IpcEnvelopeDto(IpcCodec.SchemaV10, "ERROR", cid, 1, new JsonObject { ["ok"] = false, ["error_code"] = "UNSUPPORTED_COMMAND", ["detail"] = "v1.0 only" })
                : inner.SendRequest(type, cid, payload, timeoutMs);
        public void Dispose() => inner.Dispose();
    }

    [AvaloniaFact]
    public void DualReview_Major1_Major2_AndMinors_RegressionSuite()
    {
        // MAJOR-1: SystemManagerModal enforces SkillFlowEditorEngine.ValidateDetailed() (asymmetric If/While, UNCLOSED_ISR_SEAM, MISSING_RECIPE, BAD_PERC_TARGET)
        // while preserving CreateProgram seeding on genuinely empty trees.
        using var mock = new RobotHmi.MockServer.InMemoryMockTransport(new RobotHmi.MockServer.MockServerOptions(ActiveJoints: 6, ArmDof: 6, StartHomed: true));
        using var dc = new CobotDaemonClient(mock, staleTimeoutMs: 5000);
        Assert.True(dc.Connect("inmem://rep", "inmem://pub"));
        Assert.True(dc.SwitchUserRole(HmiUserRole.Expert, "kuka_expert").Ok);
        _ = dc.PollNow();
        var win = new OmniCoreMainWindow(daemonClient: dc, autoLoadStandardTechPacks: true);
        string tmpFile = Path.Combine(Path.GetTempPath(), $"ci_u4_m1_{Guid.NewGuid():N}.json");
        try
        {
            _ = dc.PollNow();
            Avalonia.Threading.Dispatcher.UIThread.RunJobs();
            win.ApplySafetyBanner(dc.LastSafetyBanner);
            var p = win.PolyScopePanel;
            var e = p.EditorEngine;
            var sysMgr = win.CreateSystemManagerModal();
            Assert.True(sysMgr.CreateProgram("seed_empty_ok"), $"empty tree seed failed: {sysMgr.StatusMessage}");

            // 1a) Asymmetric If caused by Suppress: ArcStart -> If { ArcEnd; ArcStart(sup) } Else { MoveL } -> ArcEnd
            Assert.True(e.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "m1_as0", Kind = SkillFlowNodeKind.ArcStart, RecipeId = "mig_steel_default" }).Ok);
            var ifAsym = new SkillFlowTreeNode { NodeId = "m1_if", Kind = SkillFlowNodeKind.IfCondition, ConditionInPin = 1, ConditionExpectedVal = true };
            ifAsym.Children.Add(new SkillFlowTreeNode { NodeId = "m1_ae_t", Kind = SkillFlowNodeKind.ArcEnd });
            ifAsym.Children.Add(new SkillFlowTreeNode { NodeId = "m1_as_t2", Kind = SkillFlowNodeKind.ArcStart, RecipeId = "mig_steel_default" });
            ifAsym.ElseChildren.Add(MakeMoveL("m1_ml_e"));
            Assert.True(e.InsertAfterSelected(ifAsym).Ok);
            e.SelectedNodeId = null;
            Assert.True(e.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "m1_ae_end", Kind = SkillFlowNodeKind.ArcEnd }).Ok);
            p.RefreshTreeDisplay();
            Assert.True(sysMgr.ExportStudioJson(tmpFile), $"valid before suppress failed: {sysMgr.StatusMessage}");
            Assert.True(p.SelectNodeById("m1_as_t2"));
            Assert.True(e.ToggleSuppressSelected().Ok);
            Assert.Equal("UNCLOSED_SEAM", e.ValidateDetailed().FirstErrorCode);
            Assert.False(sysMgr.ExportStudioJson(tmpFile));
            Assert.False(sysMgr.CreateProgram("blocked_asym_if"));
            Assert.True(e.ToggleSuppressSelected().Ok);

            // 1b) Asymmetric While: ArcStart -> While { ArcEnd }
            p.ReplaceTreeContents(new SkillFlowTreeModel());
            Assert.True(e.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "w_as", Kind = SkillFlowNodeKind.ArcStart, RecipeId = "mig_steel_default" }).Ok);
            var wh = new SkillFlowTreeNode { NodeId = "w_loop", Kind = SkillFlowNodeKind.WhileBounded, ConditionInPin = 1, MaxLoopIterations = 3 };
            wh.Children.Add(new SkillFlowTreeNode { NodeId = "w_ae", Kind = SkillFlowNodeKind.ArcEnd });
            Assert.True(e.InsertAfterSelected(wh).Ok);
            Assert.False(sysMgr.ExportStudioJson(tmpFile));

            // 1c) UNCLOSED_ISR_SEAM, MISSING_RECIPE, BAD_PERC_TARGET all blocked by SystemManagerModal
            p.ReplaceTreeContents(new SkillFlowTreeModel());
            Assert.True(e.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "ok_mj", Kind = SkillFlowNodeKind.MoveJ, TargetQDeg = [0, 0, 0, 0, 0, 0], SpeedMmS = 100 }).Ok);
            Assert.True(sysMgr.ExportStudioJson(tmpFile));
            e.IsrSubroutines[0].Nodes.Add(new SkillFlowTreeNode { NodeId = "isr_bad_as", Kind = SkillFlowNodeKind.ArcStart, RecipeId = "mig_steel_default" });
            Assert.False(sysMgr.ExportStudioJson(tmpFile));
            e.IsrSubroutines[0].Nodes.Clear();
            e.SetKnownRecipeCatalog(["mig_steel_default"]);
            Assert.True(e.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "bad_rec_sw", Kind = SkillFlowNodeKind.ArcSwitch, RecipeId = "unknown_recipe" }).Ok);
            Assert.False(sysMgr.ExportStudioJson(tmpFile));
            Assert.True(e.Undo());
            e.SetKnownRecipeCatalog(null);
            Assert.True(e.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "bad_vis", Kind = SkillFlowNodeKind.LocatePart6D, PerceptionOp = "LOCATE_6D", TargetId = "../escape", FrameId = "base" }).Ok);
            Assert.False(sysMgr.ExportStudioJson(tmpFile));
        }
        finally
        {
            if (File.Exists(tmpFile)) File.Delete(tmpFile);
            win.Close();
            dc.Disconnect();
        }

        // MAJOR-2: ADR-009 / F058 / F059 fail-closed TargetQRad on StaleTelemetry + cross-unit CommitKeypadResult TOCTOU guard
        var p2 = new PolyScopeWorkspacePanel();
        var e2 = p2.EditorEngine;
        var insp2 = p2.InspectorView;
        var scaraNode = new SkillFlowTreeNode { NodeId = "scara_q", Kind = SkillFlowNodeKind.MoveJ, TargetQRad = [0.2, -0.3, 0.15, 0.4, 0, 0, 0, 0, 0, 0, 0], SpeedMmS = 120 };
        Assert.True(e2.InsertAfterSelected(scaraNode).Ok);
        p2.RefreshTreeDisplay();
        var scara4 = BuildFreshSnap(q11: [0.2, -0.3, 0.15, 0.4, 0, 0, 0, 0, 0, 0, 0], activeJoints: 4, kindMask: 0b0100);
        p2.ApplyTelemetrySnapshot(in scara4);
        Assert.True(p2.SelectNodeById("scara_q"));
        Assert.Contains("mm", insp2.NumericFieldButtons["target_2"].Content?.ToString() ?? "");
        Assert.False(insp2.NumericFieldButtons.ContainsKey("target_4"));
        Assert.Contains("150mm", CommandsToolboxModal.FormatNodeSummary(scaraNode, 0b0100, 4));
        // Cross-unit TOCTOU: open mm keypad on J3, switch live morphology to all-revolute (deg), CommitKeypadResult MUST reject!
        var mmKp = insp2.CreateKeypadForField("target_2");
        Assert.NotNull(mmKp);
        Assert.Equal("mm", mmKp!.UnitLabel);
        EnterKeypadValue(mmKp, "200");
        var rev6 = BuildFreshSnap(q11: [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0, 0, 0, 0, 0], activeJoints: 6, kindMask: 0);
        p2.ApplyTelemetrySnapshot(in rev6);
        Assert.False(insp2.CommitKeypadResult("target_2", mmKp));
        Assert.Equal(0.15, p2.TreeModel.FindNode("scara_q")!.TargetQRad![2], 6);
        // StaleTelemetry: TargetQRad MUST fail closed (0 target_* buttons, never flips LIN mm -> REV deg or exposes 11 slots!)
        p2.ApplyTelemetrySnapshot(in scara4);
        var stale = scara4 with { Freshness = ConnectionFreshnessState.StaleTelemetry };
        p2.ApplyTelemetrySnapshot(in stale);
        Assert.DoesNotContain(insp2.NumericFieldButtons.Keys, k => k.StartsWith("target_", StringComparison.Ordinal));
        string staleSum = CommandsToolboxModal.FormatNodeSummary(scaraNode, 0, 0);
        Assert.Contains("stale DOF", staleSum);
        Assert.DoesNotContain("°", staleSum);

        // MINOR-1: Culture-invariant formatting under vi-VN locale (never produces decimal commas)
        var prevCulture = CultureInfo.CurrentCulture;
        try
        {
            CultureInfo.CurrentCulture = new CultureInfo("vi-VN");
            string mlSum = CommandsToolboxModal.FormatNodeSummary(MakeMoveL("ml_vi", 450.5, 125.5), 0, 6);
            string wvSum = CommandsToolboxModal.FormatNodeSummary(new SkillFlowTreeNode { NodeId = "wv_vi", Kind = SkillFlowNodeKind.WeaveSet, WeavePattern = "TRIANGULAR", WeaveAmplitudeMm = 1.5, WeaveWavelengthMm = 8.5 });
            string wiSum = CommandsToolboxModal.FormatNodeSummary(new SkillFlowTreeNode { NodeId = "wi_vi", Kind = SkillFlowNodeKind.WaitInput, IoPin = 2, IoValue = true, TimeoutSec = 5.5 });
            Assert.Contains("Blend 2.0 mm", mlSum);
            Assert.Contains("A:1.5 WL:8.5mm", wvSum);
            Assert.Contains("5.5s", wiSum);
        }
        finally { CultureInfo.CurrentCulture = prevCulture; }

        // MINOR-4, MINOR-6, Spec MINOR-1/2/6/7: Delete last clears 3D highlight, stale ignores OnVpPick, ISR error isolation,
        // DefaultRecipes mm/min, PERCEPTION_OFFLINE (F068) pill, and ipc/1.0 HELLO filtering
        var spyVp = new SpyViewportAdapter();
        var host = new CobotShellHost(spyVp);
        host.SetUserRole(HmiUserRole.Expert);
        var p3 = new PolyScopeWorkspacePanel();
        var e3 = p3.EditorEngine;
        Assert.True(e3.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "vis_1", Kind = SkillFlowNodeKind.LocatePart6D, PerceptionOp = "LOCATE_6D", TargetId = "part_a", FrameId = "base" }).Ok);
        p3.RefreshTreeDisplay();
        p3.BindShellContext(host, spyVp, null, null);
        Assert.True(p3.SelectNodeById("vis_1"));
        Assert.Equal("vis_1", spyVp.LastHighlightedSpan.NodeId);
        // PerceptionOffline (Wave8) shows F068 warning pill on LocatePart6D
        var w8Off = new Wave8CellOpsStateDto(true, true, false, false, 0, 0, 0, 0, 0, 1, "", "", "IDLE", 0, false, "NONE", false, 0, 0, 0,
            false, "SWITCH_ON_DISABLED", 0, 0, false, false, "WIN", false, false, false, 0, 0, 0, 0, false, "IDLE", false, "", "", "", "", false, "", 0, 0, 0, "", "", "IDLE", false, false, 0, 0);
        var percOffSnap = rev6 with { Wave8 = w8Off };
        p3.ApplyTelemetrySnapshot(in percOffSnap);
        Assert.Contains(Avalonia.LogicalTree.LogicalExtensions.GetLogicalDescendants(p3.InspectorView).OfType<TextBlock>(), t => (t.Text ?? "").Contains("PERCEPTION_OFFLINE (F068)"));
        // Stale ignores viewport EntityPicked
        p3.ApplyTelemetrySnapshot(in stale);
        Assert.Equal(SourceSpanDto.Empty, spyVp.LastHighlightedSpan);
        e3.SelectedNodeId = null;
        spyVp.RaisePick("vis_1");
        Assert.Null(e3.SelectedNodeId);
        // Restore fresh, select vis_1, then delete last node -> clears 3D highlight
        p3.ApplyTelemetrySnapshot(in rev6);
        Assert.True(p3.SelectNodeById("vis_1"));
        Assert.Equal("vis_1", spyVp.LastHighlightedSpan.NodeId);
        Assert.True(e3.DeleteSelected(true).Ok);
        p3.RefreshTreeDisplay();
        Assert.Equal(SourceSpanDto.Empty, spyVp.LastHighlightedSpan);
        // ISR error isolation: ISR node sharing NodeId with errored main node must NOT show main program error
        Assert.True(e3.InsertAfterSelected(new SkillFlowTreeNode { NodeId = "shared_id", Kind = SkillFlowNodeKind.ArcEnd }).Ok); // unmatched ArcEnd error in main
        e3.IsrSubroutines[0].Nodes.Add(MakeMoveJ("shared_id"));
        e3.ActiveIsrName = e3.IsrSubroutines[0].Name;
        var isrRows = e3.BuildDisplayRows(out _);
        Assert.Single(isrRows);
        Assert.Null(isrRows[0].ErrorCode);
        // DefaultRecipes include wire feed speed mm/min
        Assert.All(SkillFlowInspectorView.DefaultRecipes, r => Assert.Contains("mm/min", r.Summary));
        // CommandsToolboxModal.CreateFor omits ipc/1.1 TechPacks when connected daemon negotiates ipc/1.0
        using var mockV10 = new RobotHmi.MockServer.InMemoryMockTransport(new RobotHmi.MockServer.MockServerOptions(ActiveJoints: 6, ArmDof: 6, StartHomed: true));
        using var v10Tr = new V10HelloTransport(mockV10);
        using var dcV10 = new CobotDaemonClient(v10Tr, staleTimeoutMs: 5000);
        Assert.True(dcV10.Connect("inmem://rep", "inmem://pub"));
        Assert.Equal(IpcCodec.SchemaV10, dcV10.NegotiatedSchemaVersion);
        var hostV10 = new CobotShellHost(new SpyViewportAdapter());
        hostV10.RegisterTechPack(new RobotHmi.Cobot.TechPacks.CobotWeldingTechPack(), ["ipc/1.1", "welding"]);
        hostV10.RegisterTechPack(new RobotHmi.Cobot.TechPacks.CobotVision6DTechPack(), ["ipc/1.1", "vision_6d"]);
        var pV10 = new PolyScopeWorkspacePanel(daemonClient: dcV10);
        pV10.BindShellContext(hostV10, null, null, null);
        var tbV10 = pV10.CreateCommandsToolboxModal();
        Assert.DoesNotContain(tbV10.AvailableEntries, x => x.RequiredPackId == "pack.cobot.welding");
        Assert.DoesNotContain(tbV10.AvailableEntries, x => x.RequiredPackId == "pack.cobot.vision6d");
        Assert.Contains(tbV10.AvailableEntries, x => x.Key == "MoveJ");
        pV10.UnbindShellContext();
        p3.UnbindShellContext();
        dcV10.Disconnect();
    }
}

internal static class SkillFlowTestExtensions
{
    public static bool SelectNodeIdOrSet(this SkillFlowEditorEngine eng, string id)
    {
        eng.SelectedNodeId = id;
        return eng.GetSelectedNode()?.NodeId == id;
    }
}
