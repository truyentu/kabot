using System.Runtime.CompilerServices;
using System.Text;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Headless.XUnit;
using Avalonia.Interactivity;
using Avalonia.Threading;
using Avalonia.VisualTree;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Apps;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.PolyScope;
using RobotHmi.Cobot.Shell;
using RobotHmi.Cobot.TechPacks;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using Xunit;

namespace RobotHmi.Cobot.Tests;

/// <summary>
/// CI-U3 Golden &amp; Round 2 regression test suite (M2-01..M2-05, M8-06, G-POS-02, G-NEG-04, G-NEG-09).
/// Covers 12-tile Launcher, System Manager CRUD/CAS/14-node SkillFlow round-trip, TechPack capability registry,
/// 3..11 DOF ADR-009 Robot Model Selector, SHA-256 Atomic Backup/Restore (TOCTOU + bait-and-switch), and Studio Handoff.
/// </summary>
public sealed class CobotAppsSystemManagerAndHandoffTests
{
    [ModuleInitializer]
    internal static void EnsureTestThreadPoolHeadroom()
    {
        ThreadPool.GetMinThreads(out int w, out int io);
        if (w < 32 || io < 32) ThreadPool.SetMinThreads(Math.Max(w, 32), Math.Max(io, 32));
    }

    private sealed class WireSpyTransport(InMemoryMockTransport inner) : IHmiIpcTransport
    {
        private readonly object _gate = new();
        private readonly List<(string Type, JsonObject? Payload)> _sent = [];
        public Func<string, JsonObject?, IpcEnvelopeDto, IpcEnvelopeDto>? RewriteReply { get; set; }
        public IReadOnlyList<(string Type, JsonObject? Payload)> Snapshot() { lock (_gate) return [.. _sent]; }
        public bool IsConnected => inner.IsConnected;
        public void Connect(string rep, string pub, int timeoutMs = 2000) => inner.Connect(rep, pub, timeoutMs);
        public void Disconnect() => inner.Disconnect();
        public bool TryPollEvent(out IpcEnvelopeDto? envelope, int timeoutMs = 0) => inner.TryPollEvent(out envelope, timeoutMs);
        public IpcEnvelopeDto SendRequest(string type, string cid, JsonObject? payload = null, int timeoutMs = 1500)
        {
            var copy = payload is null ? null : JsonNode.Parse(payload.ToJsonString()) as JsonObject;
            lock (_gate) _sent.Add((type, copy));
            var reply = inner.SendRequest(type, cid, payload, timeoutMs);
            return RewriteReply is not null ? RewriteReply(type, payload, reply) : reply;
        }
        public void Dispose() => inner.Dispose();
    }

    private sealed class CustomDynamicPack : ICobotTechPack
    {
        public TechPackDescriptor Descriptor { get; } = new("pack.cobot.custom_deburr", "Deburring Assist", "1.0.0", ["ipc/1.1"], HmiUserRole.Expert);
        public IReadOnlyList<PolyScopePaletteBlock> ContributedBlocks { get; } = [];
        public void RegisterRoutes(IShellRouteRegistry routes) => routes.RegisterRoute(new ShellRouteDescriptor("techpack/custom-deburr", "Deburring Assist", "TechPack", HmiUserRole.Expert, true));
        public void OnTelemetryTick(in TelemetrySnapshotV11 s, Scene3DFrameBuilder b) { }
        public ValueTask OnEmergencyOrModeChangeAsync(CellOperatingMode m, CancellationToken ct = default) => ValueTask.CompletedTask;
    }

    private static void Click(Button b) => b.RaiseEvent(new RoutedEventArgs(Button.ClickEvent));

    /// <summary>Builds a valid SkillFlow tree containing ALL 14 core SkillFlowNodeKind values (G-POS-02).</summary>
    private static SkillFlowTreeModel BuildFull14NodeTree(string progId = "prog_14nodes")
    {
        var m = new SkillFlowTreeModel { ProgramId = progId, ModuleName = "mod_14" };
        Assert.True(m.InsertNode(new() { NodeId = "n_loc", Kind = SkillFlowNodeKind.LocatePart6D, TargetId = "seam_part_1", FrameId = "jig_base", PerceptionOp = "LOCATE_6D" }));
        Assert.True(m.InsertNode(new() { NodeId = "n_mj", Kind = SkillFlowNodeKind.MoveJ, TargetQDeg = [10.5, -25.25, 48.75, 0.0, 31.5, -12.0], VelScale = 0.35 }));
        Assert.True(m.InsertNode(new() { NodeId = "n_mjr", Kind = SkillFlowNodeKind.MoveJRel, TargetQDeg = [1.5, 0.0, -2.5, 0.0, 0.5, 0.0], VelScale = 0.2 }));
        Assert.True(m.InsertNode(new() { NodeId = "n_grip", Kind = SkillFlowNodeKind.GripperAction, IoPin = 3, IoValue = true }));
        Assert.True(m.InsertNode(new() { NodeId = "n_win", Kind = SkillFlowNodeKind.WaitInput, IoPin = 2, IoValue = true, TimeoutSec = 4.5 }));
        Assert.True(m.InsertNode(new() { NodeId = "n_as", Kind = SkillFlowNodeKind.ArcStart, RecipeId = "mig_steel_default" }));
        Assert.True(m.InsertNode(new() { NodeId = "n_wv", Kind = SkillFlowNodeKind.WeaveSet, WeavePattern = "SINUSOIDAL", WeaveAmplitudeMm = 2.5, WeaveWavelengthMm = 6.0 }));
        Assert.True(m.InsertNode(new() { NodeId = "n_ml", Kind = SkillFlowNodeKind.MoveL, TargetXyzRpyMmRad = [412.5, -35.25, 298.0, 0.0, 1.5708, 0.25], SpeedMmS = 85.5, CDisMm = 3.0 }));
        Assert.True(m.InsertNode(new() { NodeId = "n_asw", Kind = SkillFlowNodeKind.ArcSwitch, RecipeId = "mig_fill_pass" }));
        Assert.True(m.InsertNode(new() { NodeId = "n_mlr", Kind = SkillFlowNodeKind.MoveLRel, TargetXyzRpyMmRad = [15.0, 0.0, 5.0, 0.0, 0.0, 0.0], SpeedMmS = 60.0 }));
        Assert.True(m.InsertNode(new() { NodeId = "n_ae", Kind = SkillFlowNodeKind.ArcEnd }));
        var ifNode = new SkillFlowTreeNode { NodeId = "n_if", Kind = SkillFlowNodeKind.IfCondition, ConditionInPin = 4, ConditionExpectedVal = true };
        ifNode.Children.Add(new() { NodeId = "n_then_w", Kind = SkillFlowNodeKind.WaitSec, WaitSec = 0.4 });
        ifNode.ElseChildren.Add(new() { NodeId = "n_else_w", Kind = SkillFlowNodeKind.WaitSec, WaitSec = 0.8 });
        Assert.True(m.InsertNode(ifNode));
        var whNode = new SkillFlowTreeNode { NodeId = "n_wh", Kind = SkillFlowNodeKind.WhileBounded, MaxLoopIterations = 5, ConditionInPin = 5, ConditionExpectedVal = true };
        whNode.Children.Add(new() { NodeId = "n_wh_w", Kind = SkillFlowNodeKind.WaitSec, WaitSec = 0.15 });
        Assert.True(m.InsertNode(whNode));
        Assert.True(m.Validate().Valid);
        return m;
    }

    private static void AssertFull14TreeEqual(SkillFlowTreeModel actual, string expectedJson)
    {
        Assert.Equal(expectedJson, actual.SerializeToSkillFlowJson());
        string[] allIds = ["n_loc", "n_mj", "n_mjr", "n_grip", "n_win", "n_as", "n_wv", "n_ml", "n_asw", "n_mlr", "n_ae", "n_if", "n_then_w", "n_else_w", "n_wh", "n_wh_w"];
        foreach (var id in allIds) Assert.NotNull(actual.FindNode(id));
        var kinds = allIds.Select(id => actual.FindNode(id)!.Kind).ToHashSet();
        Assert.Equal(14, kinds.Count);
        Assert.Equal(new[] { 412.5, -35.25, 298.0, 0.0, 1.5708, 0.25 }, actual.FindNode("n_ml")!.TargetXyzRpyMmRad);
        Assert.Equal(5u, actual.FindNode("n_wh")!.MaxLoopIterations);
        Assert.Single(actual.FindNode("n_if")!.ElseChildren);
    }

    [AvaloniaTheory]
    [InlineData(1280, 800)]
    [InlineData(1920, 1080)]
    public void M2_01_G_NEG_04_ApplicationLauncher_12Tiles_RbacT1Locks_DynamicPackRoute_ZeroStubs(double width, double height)
    {
        var window = new OmniCoreMainWindow { Width = width, Height = height };
        try
        {
            window.Show(); window.UpdateLayout();
            var launcher = window.ApplicationLauncher;
            Assert.Equal(12, launcher.AppTiles.Count);
            Assert.Equal(6, window.LauncherButtons.Count);

            string[] excludedTokens = ["force-mode", "palletizing", "screwdriving", "license", "disk-utility", "switch", "thread"];
            foreach (var (routeId, tile) in launcher.AppTiles)
            {
                Assert.True(tile.Bounds.Width >= 176, $"Tile {routeId} width {tile.Bounds.Width} < 176");
                Assert.True(tile.Bounds.Height >= 112, $"Tile {routeId} height {tile.Bounds.Height} < 112");
                foreach (var bad in excludedTokens) Assert.DoesNotContain(bad, routeId, StringComparison.OrdinalIgnoreCase);
            }

            // G-NEG-04: Operator sees lock icon on Expert, SafetyAdmin & cobot/skill-program shortcut
            Assert.True(launcher.IsTileLocked("cobot/frames-zones"));
            Assert.True(launcher.IsTileLocked("cobot/robot-model"));
            Assert.True(launcher.IsTileLocked("cobot/backup-restore"));
            Assert.True(launcher.IsTileLocked("cobot/skill-program"));
            Assert.False(launcher.IsTileLocked("cobot/machine-tending"));
            Assert.False(launcher.IsTileLocked("cobot/system-info"));

            Click(launcher.AppTiles["cobot/backup-restore"]); Dispatcher.UIThread.RunJobs();
            Assert.True(launcher.IsAccessHintVisible);
            Assert.Contains("Requires SafetyAdmin", launcher.AccessHintMessage);
            Assert.NotEqual("cobot/backup-restore", window.ShellHost.ActiveRouteId);

            // Expert + AUTO still locks cobot/skill-program quick shortcut (T1 required)
            launcher.UpdateAccessState(CellOperatingMode.Auto, HmiUserRole.Expert);
            Assert.True(launcher.IsTileLocked("cobot/skill-program"));
            Click(window.LauncherButtons["cobot/skill-program"]); Dispatcher.UIThread.RunJobs();
            Assert.True(launcher.IsAccessHintVisible);
            Assert.Contains("Manual T1", launcher.AccessHintMessage);

            // Reset to Operator + T1 -> Open Mode/Role shortcut opens Mode drawer
            launcher.UpdateAccessState(CellOperatingMode.ManualT1, HmiUserRole.Operator);
            Click(launcher.OpenModeRoleButton); Dispatcher.UIThread.RunJobs();
            Assert.Equal(MultitaskSidebarTab.Mode, window.ActiveSidebarTab);

            // Machine Tending (E7) opens with ARC OFF notice and <- Application back-bar
            Click(launcher.AppTiles["cobot/machine-tending"]); Dispatcher.UIThread.RunJobs();
            Assert.Equal("cobot/machine-tending", window.ShellHost.ActiveRouteId);
            var backBtn = window.GetVisualDescendants().OfType<Button>().FirstOrDefault(b => b.Name == "AppBackToLauncherBtn");
            Assert.NotNull(backBtn);
            Click(backBtn!); Dispatcher.UIThread.RunJobs();
            Assert.Same(launcher, window.GetVisualDescendants().OfType<ApplicationLauncherView>().FirstOrDefault());

            // Operator Screen tile switches main tab to Operator
            Click(launcher.AppTiles["cobot/operator"]); Dispatcher.UIThread.RunJobs();
            Assert.Equal(PolyScopeMainTab.Operator, window.ActiveMainTab);

            // Dynamic ITechPack adds tile AND renders route view with <- Application back-bar when clicked
            window.ShellHost.SetUserRole(HmiUserRole.Expert);
            window.ShellHost.RegisterTechPack(new CustomDynamicPack(), ["ipc/1.1"]);
            launcher.SyncLoadedTechPacks(window.ShellHost);
            window.SyncNavAccessGates();
            Assert.Equal(13, launcher.AppTiles.Count);
            Assert.True(launcher.AppTiles.ContainsKey("techpack/custom-deburr"));
            Click(launcher.AppTiles["techpack/custom-deburr"]); Dispatcher.UIThread.RunJobs();
            Assert.Equal("techpack/custom-deburr", window.ShellHost.ActiveRouteId);
            Assert.NotNull(window.GetVisualDescendants().OfType<Button>().FirstOrDefault(b => b.Name == "AppBackToLauncherBtn"));

            launcher.SetLanguage("EN");
            Assert.Contains("Applications", launcher.GetVisualDescendants().OfType<TextBlock>().First().Text);
        }
        finally { window.Close(); }
    }

    [AvaloniaFact]
    public void M2_02_G_POS_02_G_NEG_09_SystemManager_14NodeRoundTrip_CasPinnedDelete_KrlReject_AndLocks()
    {
        using var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        bool injectCasMismatch = false, injectCorruptCatalog = false, injectRunningBurst = false, injectKrlRecord = false;
        using var transport = new WireSpyTransport(inner)
        {
            RewriteReply = (type, payload, reply) =>
            {
                if (injectCasMismatch && type == "PROGRAM_SOURCE_SAVE")
                    return new IpcEnvelopeDto(IpcCodec.SchemaV11, "ERROR", reply.CorrelationId, reply.TsMs,
                        new JsonObject { ["error_code"] = "CONFLICT", ["detail"] = "cas_revision_mismatch" });
                if (injectCorruptCatalog && type == "PROGRAM_CATALOG_LIST")
                    return new IpcEnvelopeDto(IpcCodec.SchemaV11, "ERROR", reply.CorrelationId, reply.TsMs,
                        new JsonObject { ["error_code"] = "INTERNAL_ERROR", ["detail"] = "corrupt_program_catalog" });
                if (injectKrlRecord && type == "PROGRAM_CATALOG_LIST" && reply.Payload is JsonObject lp && lp["programs"] is JsonArray)
                {
                    var clone = (JsonObject)JsonNode.Parse(lp.ToJsonString())!;
                    ((JsonArray)clone["programs"]!).Add(new JsonObject
                    {
                        ["program_id"] = "legacy_krl_01", ["name"] = "Legacy KRL", ["dialect"] = "KRL_SRC",
                        ["saved_revision"] = 1UL, ["archived"] = false, ["deleted"] = false,
                        ["updated_ts_ms"] = 1700000000000L, ["source_sha256"] = new string('b', 64)
                    });
                    return reply with { Payload = clone };
                }
                if (injectKrlRecord && type == "PROGRAM_SOURCE_GET" && payload?["program_id"]?.GetValue<string>() == "legacy_krl_01")
                    return new IpcEnvelopeDto(IpcCodec.SchemaV11, "PROGRAM_SOURCE", reply.CorrelationId, reply.TsMs, new JsonObject
                    {
                        ["program_id"] = "legacy_krl_01", ["name"] = "Legacy KRL", ["dialect"] = "KRL_SRC",
                        ["saved_revision"] = 1UL, ["archived"] = false, ["deleted"] = false,
                        ["updated_ts_ms"] = 1700000000000L, ["source_sha256"] = new string('b', 64),
                        ["src_source"] = "DEF LEGACY()\nEND", ["dat_source"] = "", ["skill_flow_json"] = ""
                    });
                if (injectRunningBurst && type == "GET_STATUS" && reply.Payload is JsonObject st)
                {
                    var clone = (JsonObject)JsonNode.Parse(st.ToJsonString())!;
                    clone["runner_state"] = "TRAJECTORY_ACTIVE"; clone["job_state"] = "RUNNING";
                    clone["orchestrator_state"] = "RUNNING_BURST"; clone["job_id"] = "prog_u3_01";
                    return reply with { Payload = clone };
                }
                return reply;
            }
        };
        using var daemon = new CobotDaemonClient(transport, staleTimeoutMs: 250);
        var window = new OmniCoreMainWindow(daemonClient: daemon);
        var modal = window.CreateSystemManagerModal();
        try
        {
            window.Show(); modal.Show(); modal.SyncLiveContext();
            Assert.False(modal.CreateButton.IsEnabled); Assert.False(modal.OpenButton.IsEnabled);
            Assert.False(modal.SaveButton.IsEnabled); Assert.False(modal.RefreshProgramCatalog());
            // Null selection on Duplicate/Rename gives clear message
            Assert.False(modal.DuplicateSelectedProgram("dup_x")); Assert.Equal("Select a program.", modal.StatusMessage);
            Assert.False(modal.RenameSelectedProgram("ren_x")); Assert.Equal("Select a program.", modal.StatusMessage);

            // Connect as Operator -> read-only catalog OK, Open & Create blocked
            Assert.True(daemon.Connect("inmem://rep", "inmem://pub"));
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.True(modal.RefreshProgramCatalog());
            Assert.False(modal.CreateButton.IsEnabled); Assert.False(modal.OpenButton.IsEnabled);
            Assert.False(modal.CreateProgram("op_blocked")); Assert.Contains("INSUFFICIENT_ROLE", modal.StatusMessage);
            if (modal.SelectedProgram is not null) { Assert.False(modal.OpenSelectedProgram()); Assert.Contains("INSUFFICIENT_ROLE", modal.StatusMessage); }

            // Elevate to Expert -> full 14-node G-POS-02 CRUD + CAS + SHA-256 lossless round-trip
            Assert.True(daemon.SwitchUserRole(HmiUserRole.Expert, "kuka_expert").Ok);
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            modal.SyncLiveContext(); Assert.True(modal.CreateButton.IsEnabled);
            Assert.False(modal.CreateProgram("bad id!")); Assert.Contains("INVALID_ID", modal.StatusMessage);
            Assert.True(modal.CreateProgram("prog_seed_empty"));

            // ReplaceTreeContents: clears active highlight, clears ghost inspector on empty tree, handles self-aliasing
            var tree14 = BuildFull14NodeTree("prog_u3_01");
            window.PolyScopePanel.ReplaceTreeContents(tree14);
            window.PolyScopePanel.TreeModel.ApplyActiveSpan(new SourceSpanDto(1, 1, 1, SourceDialectKind.SkillFlowJson, 0, "n_ml"));
            Assert.Equal("n_ml", window.PolyScopePanel.TreeModel.ActiveExecutingNodeId);
            window.PolyScopePanel.ReplaceTreeContents(window.PolyScopePanel.TreeModel); // self-alias preserves nodes & clears highlight
            Assert.Null(window.PolyScopePanel.TreeModel.ActiveExecutingNodeId);
            Assert.True(window.PolyScopePanel.TreeModel.RootNodes.Count >= 13);

            // Create under different targetId aligns program_id in payload WITHOUT mutating open editor ProgramId
            Assert.True(modal.CreateProgram("prog_other_id"));
            var createOther = transport.Snapshot().Last(r => r.Type == "PROGRAM_CATALOG_CREATE");
            Assert.Contains("\"program_id\":\"prog_other_id\"", createOther.Payload!["skill_flow_json"]!.GetValue<string>());
            Assert.Equal("prog_u3_01", window.PolyScopePanel.TreeModel.ProgramId);

            // Create & Save full 14-node tree -> assert SHA-256 & CAS revision on wire + SelectedProgram.SourceSha256
            Assert.True(modal.CreateProgram("prog_u3_01"));
            modal.SelectProgramById("prog_u3_01");
            Assert.NotNull(modal.SelectedProgram);
            Assert.Contains("prog_u3_01", modal.InfoSummary);

            // Modify editor -> [ACTIVE] & [MODIFIED] badges appear before Save
            window.PolyScopePanel.TreeModel.InsertNode(new SkillFlowTreeNode { NodeId = "n_tail_w", Kind = SkillFlowNodeKind.WaitSec, WaitSec = 0.25 });
            modal.RefreshProgramCatalog();
            var progListBox = modal.GetVisualDescendants().OfType<ListBox>().First(lb => lb.ItemsSource is List<string> s && s.Any(x => x.Contains("prog_u3_01")));
            Assert.Contains((List<string>)progListBox.ItemsSource!, s => s.Contains("prog_u3_01") && s.Contains("[ACTIVE]") && s.Contains("[MODIFIED]"));

            string updatedJson = window.PolyScopePanel.TreeModel.SerializeToSkillFlowJson();
            string expectedSha = SystemManagerModal.ComputeSha256Hex(updatedJson);
            ulong revBeforeSave = modal.SelectedProgram!.SavedRevision;
            Assert.True(modal.SaveSelectedProgram());
            var saveReq = transport.Snapshot().Last(r => r.Type == "PROGRAM_SOURCE_SAVE");
            Assert.Equal((long)revBeforeSave, saveReq.Payload!["expected_revision"]!.GetValue<long>());
            Assert.Equal(expectedSha, saveReq.Payload["expected_sha256"]!.GetValue<string>());
            modal.SelectProgramById("prog_u3_01");
            Assert.Equal(expectedSha, modal.SelectedProgram!.SourceSha256);

            // Empty tree clears ghost inspector; empty Save fails gracefully; Open restores all 14 node types losslessly
            window.PolyScopePanel.ReplaceTreeContents(new SkillFlowTreeModel { ProgramId = "blank" });
            Assert.Contains("Select a SkillFlow block", window.PolyScopePanel.DisplayedInspectorText);
            Assert.False(modal.SaveSelectedProgram()); Assert.Contains("Invalid tree", modal.StatusMessage);
            Assert.True(modal.OpenSelectedProgram());
            AssertFull14TreeEqual(window.PolyScopePanel.TreeModel, updatedJson);
            Assert.Equal(PolyScopeMainTab.Program, window.ActiveMainTab);

            // KRL_SRC dialect rejected cleanly on both Open and Save
            injectKrlRecord = true;
            Assert.True(modal.RefreshProgramCatalog());
            modal.SelectProgramById("legacy_krl_01");
            Assert.False(modal.OpenSelectedProgram()); Assert.Contains("UNSUPPORTED_DIALECT", modal.StatusMessage);
            Assert.False(modal.SaveSelectedProgram()); Assert.Contains("UNSUPPORTED_DIALECT", modal.StatusMessage);
            injectKrlRecord = false;
            Assert.True(modal.RefreshProgramCatalog());

            // Duplicate, Rename, Archive + Pinned 2-step delete hardening
            modal.SelectProgramById("prog_u3_01");
            Assert.True(modal.DuplicateSelectedProgram("prog_u3_copy"));
            modal.SelectProgramById("prog_u3_copy");
            Assert.True(modal.RenameSelectedProgram("prog_u3_ren"));
            modal.SelectProgramById("prog_u3_ren");
            Assert.True(modal.ToggleArchiveSelectedProgram());
            modal.SelectProgramById("prog_u3_ren");
            Assert.True(modal.SelectedProgram!.Archived);

            // Direct ConfirmDeleteSelected without prompt fails closed (0 DELETE RPCs)
            int delBefore = transport.Snapshot().Count(r => r.Type == "PROGRAM_CATALOG_DELETE");
            Assert.False(modal.ConfirmDeleteSelected());
            Assert.Equal(delBefore, transport.Snapshot().Count(r => r.Type == "PROGRAM_CATALOG_DELETE"));

            // Prompt delete then change search filter -> cancels pending delete fail-closed
            modal.PromptDeleteSelected(); Assert.True(modal.IsDeleteConfirmVisible);
            modal.SearchInputBox.Text = "prog_u3_01";
            Assert.False(modal.IsDeleteConfirmVisible); Assert.False(modal.ConfirmDeleteButton.IsEnabled);
            Assert.False(modal.ConfirmDeleteSelected());
            Assert.Equal(delBefore, transport.Snapshot().Count(r => r.Type == "PROGRAM_CATALOG_DELETE"));
            modal.SearchInputBox.Text = "";

            // Prompt & confirm delete sends pinned expected_revision
            modal.SelectProgramById("prog_u3_ren");
            ulong delRev = modal.SelectedProgram!.SavedRevision;
            modal.PromptDeleteSelected(); Assert.True(modal.IsDeleteConfirmVisible);
            Assert.True(modal.ConfirmDeleteSelected());
            var delReq = transport.Snapshot().Last(r => r.Type == "PROGRAM_CATALOG_DELETE");
            Assert.Equal((long)delRev, delReq.Payload!["expected_revision"]!.GetValue<long>());
            Assert.DoesNotContain(modal.VisiblePrograms, p => p.ProgramId == "prog_u3_ren");

            // G-NEG-09: CAS conflict & corrupt catalog
            modal.SelectProgramById("prog_u3_01");
            injectCasMismatch = true; Assert.False(modal.SaveSelectedProgram()); Assert.Contains("cas_revision_mismatch", modal.StatusMessage); injectCasMismatch = false;
            injectCorruptCatalog = true; Assert.False(modal.RefreshProgramCatalog()); Assert.Contains("corrupt_program_catalog", modal.StatusMessage); injectCorruptCatalog = false;

            // Running program blocks Save, Open, Rename
            injectRunningBurst = true; _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs(); modal.SyncLiveContext();
            Assert.False(modal.SaveButton.IsEnabled); Assert.False(modal.OpenButton.IsEnabled);
            Assert.False(modal.OpenSelectedProgram()); Assert.Contains("cannot_open_running_program", modal.StatusMessage);
            Assert.False(modal.RenameSelectedProgram("prog_blocked")); Assert.Contains("cannot_rename_running_program", modal.StatusMessage);
            injectRunningBurst = false;

            // AUTO mode locks Create, Open & cobot/skill-program quick-shortcut fail-closed
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.True(daemon.SendCommand("SET_OPERATION_MODE", new JsonObject { ["mode"] = "AUTO" }).Ok);
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs(); modal.SyncLiveContext();
            Assert.True(window.ApplicationLauncher.IsTileLocked("cobot/skill-program"));
            Assert.False(modal.CreateButton.IsEnabled); Assert.False(modal.OpenButton.IsEnabled);
            Assert.False(modal.CreateProgram("auto_blocked")); Assert.Contains("MODE_FORBIDDEN", modal.StatusMessage);
            Assert.False(modal.OpenSelectedProgram()); Assert.Contains("MODE_FORBIDDEN", modal.StatusMessage);
        }
        finally { daemon.Disconnect(); modal.Close(); window.Close(); }
    }

    [AvaloniaFact]
    public void M2_03_SystemManager_TechPacksRegistry_DetailMetadata_DynamicPack_AndCapabilityMismatch()
    {
        var window = new OmniCoreMainWindow();
        try
        {
            window.Show();
            string[] caps = ["ipc/1.1", "welding", "machine_tending"];
            window.TechPackLoader.LoadFromType(typeof(CobotWeldingTechPack), window.ShellHost, caps);
            window.TechPackLoader.LoadFromType(typeof(CobotMachineTendingTechPack), window.ShellHost, caps);
            Assert.Throws<InvalidOperationException>(() => window.TechPackLoader.LoadFromType(typeof(CobotVision6DTechPack), window.ShellHost, caps));
            window.ShellHost.RegisterTechPack(new CustomDynamicPack(), caps);

            var modal = window.CreateSystemManagerModal();
            try
            {
                modal.Show(); modal.UpdateLayout();
                Click(modal.TechPacksTabButton); Dispatcher.UIThread.RunJobs(); modal.UpdateLayout();

                var listBox = modal.GetVisualDescendants().OfType<ListBox>().First(lb => lb.ItemsSource is List<string> s && s.Any(x => x.Contains("pack.cobot.welding")));
                var rows = Assert.IsType<List<string>>(listBox.ItemsSource);
                Assert.Contains(rows, r => r.Contains("pack.cobot.welding") && r.Contains("[CAPABILITY MATCH]") && r.Contains("Blocks:"));
                Assert.Contains(rows, r => r.Contains("pack.cobot.machine_tending") && r.Contains("[CAPABILITY MATCH]"));
                Assert.Contains(rows, r => r.Contains("pack.cobot.vision6d") && r.Contains("[DISABLED (MISSING_CAPABILITY)]"));
                Assert.Contains(rows, r => r.Contains("pack.cobot.custom_deburr") && r.Contains("[CAPABILITY MATCH]"));

                // TechPackDetailSummary exposes PackId, SemVer, MinConfigRole, RequiredIpcCapabilities & SkillFlow blocks
                listBox.SelectedIndex = 0; Dispatcher.UIThread.RunJobs();
                Assert.Contains("pack.cobot.welding", modal.TechPackDetailSummary);
                Assert.Contains("Role>=", modal.TechPackDetailSummary);
                Assert.Contains("Caps:", modal.TechPackDetailSummary);
                Assert.Contains("SkillFlow Blocks:", modal.TechPackDetailSummary);

                // Disabled Vision 6D row cannot open app
                listBox.SelectedIndex = 2; Click(modal.OpenTechPackAppButton);
                Assert.Contains("MISSING_CAPABILITY", modal.StatusMessage);

                // Dynamic Expert pack denied for Operator -> modal stays open, route does not switch
                listBox.SelectedIndex = 3; Dispatcher.UIThread.RunJobs();
                Assert.Contains("techpack/custom-deburr", modal.TechPackDetailSummary);
                Click(modal.OpenTechPackAppButton);
                Assert.NotEqual("techpack/custom-deburr", window.ShellHost.ActiveRouteId);
                Assert.True(modal.IsVisible);

                // Elevate to Expert -> dynamic pack navigates cleanly
                window.ShellHost.SetUserRole(HmiUserRole.Expert);
                Click(modal.OpenTechPackAppButton);
                Assert.Equal("techpack/custom-deburr", window.ShellHost.ActiveRouteId);
            }
            finally { modal.Close(); }
        }
        finally { window.Close(); }
    }

    [AvaloniaFact]
    public void M2_04_RobotModelSelector_3To11Dof_MalformedJson_Adr009Invariants_AndDisconnectClear()
    {
        using var inner = new InMemoryMockTransport(new MockServerOptions(ActiveJoints: 6, ArmDof: 6, StartHomed: true));
        string activeModel = "cobot_6r_weld";
        bool forceRunning = false;
        using var transport = new WireSpyTransport(inner)
        {
            RewriteReply = (type, payload, reply) =>
            {
                if (type == "GET_ROBOT_CATALOG")
                {
                    return new IpcEnvelopeDto(IpcCodec.SchemaV11, "ROBOT_CATALOG", reply.CorrelationId, reply.TsMs, new JsonObject
                    {
                        ["active_model_id"] = activeModel,
                        ["models"] = new JsonArray
                        {
                            new JsonObject { ["model_id"] = "cobot_6r_weld", ["robot_name"] = "6R Welding Arm", ["num_joints"] = 6, ["arm_dof"] = 6, ["num_external_axes"] = 0, ["joint_kind_mask11"] = 0 },
                            new JsonObject { ["model_id"] = "scara_4dof", ["robot_name"] = "4-DOF SCARA", ["num_joints"] = 4, ["arm_dof"] = 4, ["num_external_axes"] = 0, ["joint_kind_mask11"] = 0b0100 },
                            new JsonObject { ["model_id"] = "gantry_5dof", ["robot_name"] = "5-DOF Gantry PPPRR", ["num_joints"] = 5, ["arm_dof"] = 5, ["num_external_axes"] = 0, ["joint_kind_mask11"] = 0b00111 },
                            new JsonObject { ["model_id"] = "cell_11dof", ["robot_name"] = "11-DOF Cell", ["num_joints"] = 11, ["arm_dof"] = 6, ["num_external_axes"] = 5, ["joint_kind_mask11"] = 0b00001000000 },
                            // Invalid ADR-009 & malformed JSON types -> must be filtered cleanly without crashing
                            new JsonObject { ["model_id"] = "invalid_12dof", ["robot_name"] = "Invalid", ["num_joints"] = 12, ["arm_dof"] = 7, ["num_external_axes"] = 5, ["joint_kind_mask11"] = 0 },
                            new JsonObject { ["model_id"] = "bad_sum", ["robot_name"] = "BadSum", ["num_joints"] = 6, ["arm_dof"] = 5, ["num_external_axes"] = 2, ["joint_kind_mask11"] = 0 },
                            new JsonObject { ["model_id"] = "bad_mask", ["robot_name"] = "BadMask", ["num_joints"] = 4, ["arm_dof"] = 4, ["num_external_axes"] = 0, ["joint_kind_mask11"] = 0b10000 },
                            new JsonObject { ["model_id"] = "neg_mask", ["robot_name"] = "NegMask", ["num_joints"] = 5, ["arm_dof"] = 5, ["num_external_axes"] = 0, ["joint_kind_mask11"] = -1 },
                            new JsonObject { ["model_id"] = "bad_ext_type", ["robot_name"] = "BadExt", ["num_joints"] = 5, ["arm_dof"] = 5, ["num_external_axes"] = "bad", ["joint_kind_mask11"] = 0 },
                            new JsonObject { ["model_id"] = 999, ["robot_name"] = new JsonObject(), ["num_joints"] = "six", ["arm_dof"] = 6, ["num_external_axes"] = 0, ["joint_kind_mask11"] = -1 }
                        }
                    });
                }
                if (type == "SELECT_ROBOT_MODEL")
                {
                    activeModel = payload?["model_id"]?.GetValue<string>() ?? activeModel;
                    return new IpcEnvelopeDto(IpcCodec.SchemaV11, "SELECT_ROBOT_MODEL_ACK", reply.CorrelationId, reply.TsMs, new JsonObject { ["ok"] = true, ["active_model_id"] = activeModel });
                }
                if (forceRunning && type == "GET_STATUS" && reply.Payload is JsonObject st)
                {
                    var clone = (JsonObject)JsonNode.Parse(st.ToJsonString())!;
                    clone["runner_state"] = "TRAJECTORY_ACTIVE"; clone["job_state"] = "RUNNING";
                    return reply with { Payload = clone };
                }
                return reply;
            }
        };
        using var daemon = new CobotDaemonClient(transport, staleTimeoutMs: 250);
        var window = new OmniCoreMainWindow(daemonClient: daemon);
        try
        {
            window.Show();
            var v = window.ModelBackupView;
            Assert.False(v.RefreshRobotCatalog());

            Assert.True(daemon.Connect("inmem://rep", "inmem://pub"));
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.True(v.RefreshRobotCatalog());
            Assert.Equal(4, v.Models.Count);
            Assert.Contains("[REV,REV,LIN,REV]", RobotModelAndBackupView.FormatModelSummary(v.Models[1]));
            Assert.Contains("[LIN,LIN,LIN,REV,REV]", RobotModelAndBackupView.FormatModelSummary(v.Models[2]));
            Assert.Contains("11 DOF (6 Arm + 5 Ext)", RobotModelAndBackupView.FormatModelSummary(v.Models[3]));

            Assert.False(v.ActivateModelButton.IsEnabled);
            v.PromptActivateSelectedModel(); Assert.False(v.IsModelConfirmVisible);

            Assert.True(daemon.SwitchUserRole(HmiUserRole.Expert, "kuka_expert").Ok);
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.True(v.ActivateModelButton.IsEnabled);
            v.SelectModelById("gantry_5dof");
            Assert.False(v.ConfirmActivateModel()); // fail-closed without Prompt first

            string? activated = null; v.RobotModelActivated += (_, m) => activated = m;
            v.PromptActivateSelectedModel(); Assert.True(v.IsModelConfirmVisible);
            // Changing selection cancels pending model activation fail-closed
            v.SelectModelById("scara_4dof"); Assert.False(v.IsModelConfirmVisible);
            v.SelectModelById("gantry_5dof");
            v.PromptActivateSelectedModel(); Assert.True(v.IsModelConfirmVisible);
            Assert.DoesNotContain(transport.Snapshot(), r => r.Type == "SELECT_ROBOT_MODEL");
            Assert.True(v.ConfirmActivateModel());
            Assert.Equal("gantry_5dof", activated);

            forceRunning = true; _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.False(v.ActivateModelButton.IsEnabled);
            v.PromptActivateSelectedModel(); Assert.False(v.IsModelConfirmVisible);
            forceRunning = false;

            // Disconnect clears cached models and resets offline state
            window.RequestSafeDisconnect(); Dispatcher.UIThread.RunJobs();
            Assert.Empty(v.Models);
            Assert.False(v.ActivateModelButton.IsEnabled);
        }
        finally { daemon.Disconnect(); window.Close(); }
    }

    [AvaloniaFact]
    public async Task M2_05_ControllerBackupAndAtomicRestore_24PxGap_BaitAndSwitch_EpochToctou_ArcOff_AndCustomPrompt()
    {
        using var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        bool injectShaMismatch = false, injectArcOn = false;
        using var transport = new WireSpyTransport(inner)
        {
            RewriteReply = (type, _, reply) =>
            {
                if (injectShaMismatch && type == "RESTORE_CONTROLLER_BACKUP")
                    return new IpcEnvelopeDto(IpcCodec.SchemaV11, "ERROR", reply.CorrelationId, reply.TsMs,
                        new JsonObject { ["error_code"] = "CONFLICT", ["detail"] = "manifest_sha256_mismatch" });
                if (injectArcOn && (type == "GET_WELD_STATE" || type == "GET_BURST_WELD_STATE") && reply.Payload is JsonObject st)
                {
                    var clone = (JsonObject)JsonNode.Parse(st.ToJsonString())!;
                    clone["arc_on"] = true; clone["arc_cmd"] = true;
                    return reply with { Payload = clone };
                }
                return reply;
            }
        };
        using var daemon = new CobotDaemonClient(transport, staleTimeoutMs: 250);
        var window = new OmniCoreMainWindow(daemonClient: daemon);
        try
        {
            window.Show();
            var v = window.ModelBackupView;
            window.ShellHost.SetUserRole(HmiUserRole.SafetyAdmin);
            Assert.True(window.ShellHost.NavigateTo("cobot/backup-restore"));
            window.SetWorkspaceContent(window.ActiveWorkspaceContent as Control ?? v.BackupSection);
            window.UpdateLayout();

            Assert.True(v.CreateBackupButton.Bounds.Width >= 180);
            Assert.True(v.CreateBackupButton.Bounds.Height >= 52);
            double gapPx = v.RestoreBackupButton.Bounds.Left - v.CreateBackupButton.Bounds.Right;
            Assert.True(gapPx >= 24.0, $"Expected >= 24 px gap, observed {gapPx:F1} px.");

            window.ShellHost.SetUserRole(HmiUserRole.Operator);
            Assert.True(daemon.Connect("inmem://rep", "inmem://pub"));
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.False(v.CreateBackup("bak_op"));

            Assert.True(daemon.SwitchUserRole(HmiUserRole.Expert, "kuka_expert").Ok);
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.False(v.CreateBackup("bak_exp"));

            Assert.True(daemon.SwitchUserRole(HmiUserRole.SafetyAdmin, "kuka_admin").Ok);
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.False(v.CreateBackup("../bad_id"));

            Assert.True(v.CreateBackup("bak_ci_u3_01"));
            string sha1 = v.SessionBackups[0].ManifestSha256;
            string snap1 = v.SessionBackups[0].SnapshotSha256;
            Assert.True(DataFlywheelFormatter.IsValidSha256(sha1) && DataFlywheelFormatter.IsValidSha256(snap1));
            // Full 64-hex SnapshotSha256 and ManifestSha256 visible in backup list
            var bakList = ((Visual)((ScrollViewer)v.BackupSection).Content!).GetVisualDescendants().OfType<ListBox>().First();
            Assert.Contains((List<string>)bakList.ItemsSource!, row => row.Contains(snap1) && row.Contains(sha1));

            // ArcOn == true blocks CreateBackup, Restore AND disables buttons fail-closed
            injectArcOn = true; _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            Assert.False(v.CreateBackupButton.IsEnabled); Assert.False(v.RestoreBackupButton.IsEnabled);
            Assert.False(v.CreateBackup("bak_arc_on"));
            Assert.False(await v.ExecuteRestoreWithPromptAsync());
            injectArcOn = false; _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();

            // Direct execute without prompt fails closed
            Assert.False(await v.ExecuteRestoreWithPromptAsync());
            Assert.DoesNotContain(transport.Snapshot(), r => r.Type == "RESTORE_CONTROLLER_BACKUP");

            // Bait-and-switch defense: mutating BackupId or ManifestSha after prompt cancels confirmation
            v.PromptRestoreBackup();
            v.RestoreConfirmCheckBox.IsChecked = true;
            Assert.True(v.ConfirmRestoreButton.IsEnabled);
            v.BackupIdInputBox.Text = "bak_tampered";
            Assert.False(v.IsRestoreConfirmVisible);
            Assert.False(v.ConfirmRestoreButton.IsEnabled);
            Assert.False(await v.ExecuteRestoreWithPromptAsync());
            Assert.DoesNotContain(transport.Snapshot(), r => r.Type == "RESTORE_CONTROLLER_BACKUP");
            v.BackupIdInputBox.Text = "bak_ci_u3_01"; v.ExpectedManifestShaInputBox.Text = sha1;

            // SHA mismatch returns fail-closed without firing BackupRestored
            ControllerBackupRestoredDto? restored = null; v.BackupRestored += (_, d) => restored = d;
            v.PromptRestoreBackup(); v.RestoreConfirmCheckBox.IsChecked = true;
            injectShaMismatch = true;
            Assert.False(await v.ExecuteRestoreWithPromptAsync());
            Assert.Contains("manifest_sha256_mismatch", v.BackupStatusMessage);
            Assert.Null(restored);
            injectShaMismatch = false;

            // TOCTOU #1: role drops to Operator mid-await -> aborts
            int before = transport.Snapshot().Count(r => r.Type == "RESTORE_CONTROLLER_BACKUP");
            var roleDropPrompt = new FailClosedTwoStepSafetyPrompt((_, _) =>
            {
                Assert.True(daemon.SwitchUserRole(HmiUserRole.Operator, "").Ok);
                _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
                return ValueTask.FromResult((true, true));
            });
            Assert.False(await v.ExecuteRestoreWithPromptAsync(roleDropPrompt));
            Assert.Contains("TOCTOU", v.BackupStatusMessage);
            Assert.Equal(before, transport.Snapshot().Count(r => r.Type == "RESTORE_CONTROLLER_BACKUP"));

            // TOCTOU #2: SessionEpoch disconnect+reconnect mid-await -> aborts
            Assert.True(daemon.SwitchUserRole(HmiUserRole.SafetyAdmin, "kuka_admin").Ok);
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            var epochPrompt = new FailClosedTwoStepSafetyPrompt((_, _) =>
            {
                daemon.Disconnect(); Assert.True(daemon.Connect("inmem://rep", "inmem://pub"));
                Assert.True(daemon.SwitchUserRole(HmiUserRole.SafetyAdmin, "kuka_admin").Ok);
                _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
                return ValueTask.FromResult((true, true));
            });
            Assert.False(await v.ExecuteRestoreWithPromptAsync(epochPrompt));
            Assert.Contains("TOCTOU", v.BackupStatusMessage);
            Assert.Equal(before, transport.Snapshot().Count(r => r.Type == "RESTORE_CONTROLLER_BACKUP"));

            // Happy path atomic restore
            v.PromptRestoreBackup(); v.RestoreConfirmCheckBox.IsChecked = true;
            Assert.True(await v.ExecuteRestoreWithPromptAsync());
            Assert.NotNull(restored); Assert.Equal("bak_ci_u3_01", restored!.BackupId);
            Assert.False(v.IsRestoreConfirmVisible);

            // Custom host ITwoStepSafetyPrompt (BOTH subclass AND FailClosedTwoStepSafetyPrompt(customHandler)) honored even when pinOk == true!
            int restoreCountAfterHappy = transport.Snapshot().Count(r => r.Type == "RESTORE_CONTROLLER_BACKUP");
            bool customSubInvoked = false;
            var customHost = new CobotShellHost(safetyPrompt: new CustomRejectPrompt(() => customSubInvoked = true));
            var v2 = new RobotModelAndBackupView(daemon, customHost);
            v2.BackupIdInputBox.Text = "bak_ci_u3_01"; v2.ExpectedManifestShaInputBox.Text = sha1;
            v2.PromptRestoreBackup(); v2.RestoreConfirmCheckBox.IsChecked = true;
            Assert.False(await v2.ExecuteRestoreWithPromptAsync());
            Assert.True(customSubInvoked);

            bool customHandlerInvoked = false;
            var delegateHost = new CobotShellHost(safetyPrompt: new FailClosedTwoStepSafetyPrompt((_, _) => { customHandlerInvoked = true; return ValueTask.FromResult((false, false)); }));
            var v3 = new RobotModelAndBackupView(daemon, delegateHost);
            v3.BackupIdInputBox.Text = "bak_ci_u3_01"; v3.ExpectedManifestShaInputBox.Text = sha1;
            v3.PromptRestoreBackup(); v3.RestoreConfirmCheckBox.IsChecked = true;
            Assert.False(await v3.ExecuteRestoreWithPromptAsync());
            Assert.True(customHandlerInvoked);
            Assert.Equal(restoreCountAfterHappy, transport.Snapshot().Count(r => r.Type == "RESTORE_CONTROLLER_BACKUP"));
        }
        finally { daemon.Disconnect(); window.Close(); }
    }

    private sealed class CustomRejectPrompt(Action onInvoke) : ITwoStepSafetyPrompt
    {
        public ValueTask<TwoStepSafetyPromptResult> RequestConfirmationAsync(TwoStepSafetyPromptRequest r, CellOperatingMode m, HmiUserRole role, CancellationToken ct = default)
        { onInvoke(); return ValueTask.FromResult(new TwoStepSafetyPromptResult(false, false, "CUSTOM_DENIED")); }
    }

    [AvaloniaFact]
    public void M8_06_StudioHandoff_14NodeLossless_SandboxSymlinkBomStaleF058_AndReadOnlyTemplates()
    {
        using var inner = new InMemoryMockTransport(new MockServerOptions(StartHomed: true));
        string validSha = new('a', 64);
        using var transport = new WireSpyTransport(inner)
        {
            RewriteReply = (type, _, reply) => type != "GET_SKILL_TEMPLATE_STATE" ? reply : new IpcEnvelopeDto(
                IpcCodec.SchemaV11, "SKILL_TEMPLATE_STATE", reply.CorrelationId, reply.TsMs, new JsonObject
                {
                    ["bead_reject_latched"] = false, ["bead_reject_reason"] = "", ["total_cycles"] = 3UL, ["autonomous_passes"] = 3UL,
                    ["context_pin"] = new JsonObject
                    {
                        ["robot_model_id"] = "cobot_6r_weld", ["tcp_id"] = "mig_torch", ["tcp_revision"] = 1UL,
                        ["workpiece_frame_id"] = "jig_a", ["workpiece_frame_revision"] = 1UL, ["sensor_calibration_id"] = "cam1",
                        ["sensor_calib_revision"] = 1UL, ["workspace_zones_revision"] = 1UL, ["payload_id"] = "torch_2kg",
                        ["payload_revision"] = 1UL, ["payload_verified"] = true, ["active_perception_model_sha256"] = validSha
                    },
                    ["templates"] = new JsonArray
                    {
                        new JsonObject
                        {
                            ["schema"] = "skill-template/1.0", ["template_id"] = "tpl_mig_seam_01", ["status"] = "APPROVED_FROZEN",
                            ["saved_revision"] = 2UL, ["approved_ts_ms"] = 1700000000000L, ["template_sha256"] = validSha,
                            ["skill_flow_canonical_sha256"] = validSha, ["workpiece_frame_id"] = "jig_a",
                            ["approved_perception_model_hashes"] = new JsonArray { validSha },
                            ["allowed_pose_envelope"] = new JsonObject
                            { ["dx_max_mm"] = 10.0, ["dy_max_mm"] = 10.0, ["dz_max_mm"] = 10.0, ["droll_max_deg"] = 5.0, ["dpitch_max_deg"] = 5.0, ["dyaw_max_deg"] = 5.0 }
                        },
                        new JsonObject
                        {
                            ["schema"] = "skill-template/1.0", ["template_id"] = "tpl_draft_02", ["status"] = "DRAFT_PROPOSAL",
                            ["saved_revision"] = 1UL, ["approved_ts_ms"] = 0L, ["template_sha256"] = "",
                            ["skill_flow_canonical_sha256"] = validSha, ["workpiece_frame_id"] = "jig_a",
                            ["approved_perception_model_hashes"] = new JsonArray { validSha },
                            ["allowed_pose_envelope"] = new JsonObject
                            { ["dx_max_mm"] = 5.0, ["dy_max_mm"] = 5.0, ["dz_max_mm"] = 5.0, ["droll_max_deg"] = 2.0, ["dpitch_max_deg"] = 2.0, ["dyaw_max_deg"] = 2.0 }
                        }
                    }
                })
        };
        using var daemon = new CobotDaemonClient(transport, staleTimeoutMs: 250);
        var window = new OmniCoreMainWindow(daemonClient: daemon);
        var modal = window.CreateSystemManagerModal();
        string tmpDir = Path.Combine(Path.GetTempPath(), "cobot_u3_handoff_" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(tmpDir);
        try
        {
            window.Show(); modal.Show();
            Assert.True(daemon.Connect("inmem://rep", "inmem://pub"));
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();

            // Export full 14-node tree UTF-8 without BOM
            var orig = BuildFull14NodeTree("studio_handoff_14");
            window.PolyScopePanel.ReplaceTreeContents(orig);
            string origJson = window.PolyScopePanel.TreeModel.SerializeToSkillFlowJson();
            string outPath = Path.Combine(tmpDir, "handoff.json");
            Assert.True(modal.ExportStudioJson(outPath));
            byte[] raw = File.ReadAllBytes(outPath);
            Assert.False(raw.Length >= 3 && raw[0] == 0xEF && raw[1] == 0xBB && raw[2] == 0xBF, "UTF-8 BOM forbidden.");

            // Operator blocked from Import
            Assert.False(modal.ImportStudioJson(outPath)); Assert.Contains("MODE_FORBIDDEN", modal.StatusMessage);

            // Expert + T1 lossless 14-node Import
            Assert.True(daemon.SwitchUserRole(HmiUserRole.Expert, "kuka_expert").Ok);
            _ = daemon.PollNow(); Dispatcher.UIThread.RunJobs();
            window.PolyScopePanel.ReplaceTreeContents(new SkillFlowTreeModel { ProgramId = "other_prog" });
            Assert.True(modal.ImportStudioJson(outPath));
            AssertFull14TreeEqual(window.PolyScopePanel.TreeModel, origJson);

            // Valid 20-level nested IfCondition tree round-trips cleanly (MaxDepth=64 raw JSON)
            var deepValid = new SkillFlowTreeModel { ProgramId = "nested_20", ModuleName = "m20" };
            var rootIf = new SkillFlowTreeNode { NodeId = "if_0", Kind = SkillFlowNodeKind.IfCondition, ConditionInPin = 1, ConditionExpectedVal = true };
            var cur = rootIf;
            for (int d = 1; d < 20; d++) { var ch = new SkillFlowTreeNode { NodeId = $"if_{d}", Kind = SkillFlowNodeKind.IfCondition, ConditionInPin = 1, ConditionExpectedVal = true }; cur.Children.Add(ch); cur = ch; }
            cur.Children.Add(new() { NodeId = "leaf_w", Kind = SkillFlowNodeKind.WaitSec, WaitSec = 0.1 });
            Assert.True(deepValid.InsertNode(rootIf));
            string deep20Path = Path.Combine(tmpDir, "nested20.json");
            File.WriteAllText(deep20Path, deepValid.SerializeToSkillFlowJson(), new UTF8Encoding(false));
            Assert.True(modal.ImportStudioJson(deep20Path));
            Assert.NotNull(window.PolyScopePanel.TreeModel.FindNode("leaf_w"));
            window.PolyScopePanel.ReplaceTreeContents(orig);

            // Sandbox path rejections: traversal, UNC, mixed-slash UNC, ADS, DOS reserved, NUL char, directory path
            Assert.False(SystemManagerModal.TryValidateStudioFilePath("", true, out _));
            Assert.False(SystemManagerModal.TryValidateStudioFilePath(@"..\evil.json", false, out _));
            Assert.False(SystemManagerModal.TryValidateStudioFilePath(@"\\server\share\p.json", false, out _));
            Assert.False(SystemManagerModal.TryValidateStudioFilePath(@"\/server\share\p.json", false, out _));
            Assert.False(SystemManagerModal.TryValidateStudioFilePath(@"/\server\share\p.json", false, out _));
            Assert.False(SystemManagerModal.TryValidateStudioFilePath(outPath + ":hidden_ads", false, out _));
            Assert.False(SystemManagerModal.TryValidateStudioFilePath(Path.Combine(tmpDir, "CON.json"), false, out _));
            Assert.False(SystemManagerModal.TryValidateStudioFilePath(Path.Combine(tmpDir, "CON.a.json"), false, out _));
            Assert.False(SystemManagerModal.TryValidateStudioFilePath("bad\0name.json", false, out _));
            Assert.False(SystemManagerModal.TryValidateStudioFilePath(tmpDir, false, out _));

            // Real symlink & dangling symlink rejection (when OS allows creating symbolic links)
            try
            {
                string symPath = Path.Combine(tmpDir, "link_live.json");
                File.CreateSymbolicLink(symPath, outPath);
                Assert.False(SystemManagerModal.TryValidateStudioFilePath(symPath, true, out var symErr));
                Assert.Equal("SYMLINK_FORBIDDEN", symErr);
                string dangPath = Path.Combine(tmpDir, "link_dangling.json");
                File.CreateSymbolicLink(dangPath, Path.Combine(tmpDir, "nonexistent_target.json"));
                Assert.False(SystemManagerModal.TryValidateStudioFilePath(dangPath, false, out var dangErr));
                Assert.Equal("SYMLINK_FORBIDDEN", dangErr);
            }
            catch (IOException) { }
            catch (UnauthorizedAccessException) { }

            // UTF-8 BOM, invalid UTF-8, >64 KiB, bad schema, UNKNOWN_NODE, NaN, deep > 32 rejected without mutating open tree
            string bomPath = Path.Combine(tmpDir, "bom.json");
            File.WriteAllBytes(bomPath, [0xEF, 0xBB, 0xBF, .. Encoding.UTF8.GetBytes(origJson)]);
            Assert.False(modal.ImportStudioJson(bomPath)); Assert.Contains("BOM", modal.StatusMessage);

            string badUtf8 = Path.Combine(tmpDir, "bad_utf8.json");
            File.WriteAllBytes(badUtf8, [0x7B, 0xFF, 0xFE, 0x7D]);
            Assert.False(modal.ImportStudioJson(badUtf8));

            string bigPath = Path.Combine(tmpDir, "too_big.json");
            File.WriteAllBytes(bigPath, new byte[SystemManagerModal.MaxStudioJsonBytes + 16]);
            Assert.False(modal.ImportStudioJson(bigPath)); Assert.Contains("IMPORT_TOO_LARGE", modal.StatusMessage);

            string badSchemaPath = Path.Combine(tmpDir, "bad_schema.json");
            File.WriteAllText(badSchemaPath, """{"schema_version":"skill-flow/2.0","program_id":"p","module_name":"m","nodes":[]}""", new UTF8Encoding(false));
            Assert.False(modal.ImportStudioJson(badSchemaPath));

            string unknownNodePath = Path.Combine(tmpDir, "unknown_node.json");
            File.WriteAllText(unknownNodePath, """{"schema_version":"skill-flow/1.0","program_id":"p","module_name":"m","nodes":[{"type":"UNKNOWN_NODE","node_id":"n1"}]}""", new UTF8Encoding(false));
            Assert.False(modal.ImportStudioJson(unknownNodePath));

            string nanPath = Path.Combine(tmpDir, "nan.json");
            File.WriteAllText(nanPath, """{"schema_version":"skill-flow/1.0","program_id":"p","module_name":"m","nodes":[{"type":"wait_sec","node_id":"n1","wait_sec":NaN}]}""", new UTF8Encoding(false));
            Assert.False(modal.ImportStudioJson(nanPath));

            string deepPath = Path.Combine(tmpDir, "deep.json");
            File.WriteAllText(deepPath, new string('[', 70) + new string(']', 70), new UTF8Encoding(false));
            Assert.False(modal.ImportStudioJson(deepPath));
            Assert.Equal(origJson, window.PolyScopePanel.TreeModel.SerializeToSkillFlowJson());

            // Read-Only Templates: APPROVED_FROZEN vs DRAFT status label + ADR-010 Zero Freeze/Canary controls
            Click(modal.StudioTabButton); Dispatcher.UIThread.RunJobs();
            Assert.Contains("Read-Only", modal.StatusMessage);
            var tplList = modal.GetVisualDescendants().OfType<ListBox>().First(lb => lb.ItemsSource is List<string> s && s.Any(x => x.Contains("tpl_mig_seam_01")));
            var tplRows = (List<string>)tplList.ItemsSource!;
            Assert.Contains(tplRows, r => r.Contains("tpl_mig_seam_01") && r.Contains("Frozen in Studio — Read-Only"));
            Assert.Contains(tplRows, r => r.Contains("tpl_draft_02") && !r.Contains("Frozen in Studio") && r.Contains("Studio Template (Read-Only)"));

            var allTexts = modal.GetVisualDescendants().OfType<TextBlock>().Select(t => t.Text ?? "")
                .Concat(window.GetVisualDescendants().OfType<TextBlock>().Select(t => t.Text ?? "")).ToList();
            Assert.DoesNotContain(allTexts, t => t.Contains("FREEZE_SKILL_TEMPLATE", StringComparison.OrdinalIgnoreCase) || t.Contains("PROMOTE_CANARY_MODEL", StringComparison.OrdinalIgnoreCase));

            // F058 Disconnected / StaleTelemetry blocks ImportStudioJson even when role was Expert
            daemon.Disconnect(); Dispatcher.UIThread.RunJobs(); modal.SyncLiveContext();
            Assert.False(modal.ImportStudioButton.IsEnabled);
            Assert.False(modal.ImportStudioJson(outPath)); Assert.Contains("MODE_FORBIDDEN", modal.StatusMessage);
        }
        finally
        {
            daemon.Disconnect(); modal.Close(); window.Close();
            try { Directory.Delete(tmpDir, recursive: true); } catch { }
        }
    }
}
