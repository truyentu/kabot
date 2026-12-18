using System.Text.Json.Nodes;
using Avalonia.Controls;
using Avalonia.Media;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.PolyScope;
using RobotHmi.Cobot.Shell;
using RobotHmi.Cobot.TechPacks;
using RobotHmi.Protocol;
using M = RobotHmi.Protocol.CellOperatingMode;
using R = RobotHmi.Abstractions.HmiUserRole;
using S = RobotHmi.Abstractions.SafetyBannerState;
using T = RobotHmi.Cobot.DesignSystem.PolyScopeXTokens;
using U = RobotHmi.Cobot.Apps.ApplicationLauncherView;

namespace RobotHmi.Cobot.Apps;

/// <summary>M2-02 Programs CRUD, M2-03 TechPacks, and M8-06 Studio Handoff.</summary>
public sealed class SystemManagerModal : Window
{
    public const int MaxStudioJsonBytes = 65_536;
    private const StringComparison OrdI = StringComparison.OrdinalIgnoreCase;
    private readonly CobotDaemonClient? _cli; private readonly CobotShellHost _h; private readonly DynamicCobotTechPackLoader _ld;
    private readonly Func<SkillFlowTreeModel> _gm; private readonly List<ProgramCatalogRecordDto> _all = [], _vis = [];
    private List<(string Id, string Route, bool Loaded, string Detail)> _pks = [];
    private readonly ContentControl _ctr = new();
    private readonly ListBox _pl = new() { MinHeight = 220 }, _kl = new() { MinHeight = 200 }, _tl = new() { MinHeight = 140 };
    private readonly TextBox _q, _id, _fp; private readonly TextBlock _inf, _pd, _st, _dt; private readonly Border _db;
    private readonly StackPanel _pv, _kv, _sv; private bool _on, _busy; private M _mode = M.ManualT1; private R _role = R.Operator;
    private string _runId = ""; private string? _delId; private ulong _delRev;

    public Button ProgramsTabButton { get; } public Button TechPacksTabButton { get; } public Button StudioTabButton { get; }
    public Button CreateButton { get; } public Button OpenButton { get; } public Button SaveButton { get; }
    public Button DuplicateButton { get; } public Button RenameButton { get; } public Button ArchiveButton { get; }
    public Button DeleteMenuButton { get; } public Button ConfirmDeleteButton { get; } public Button OpenTechPackAppButton { get; }
    public Button ExportStudioButton { get; } public Button ImportStudioButton { get; } public Button RefreshTemplatesButton { get; }
    public TextBox SearchInputBox => _q; public TextBox TargetIdInputBox => _id; public TextBox StudioPathInputBox => _fp;
    public string StatusMessage => _st.Text ?? ""; public string InfoSummary => _inf.Text ?? ""; public string TechPackDetailSummary => _pd.Text ?? "";
    public IReadOnlyList<ProgramCatalogRecordDto> VisiblePrograms => _vis;
    public ProgramCatalogRecordDto? SelectedProgram => _pl.SelectedIndex is >= 0 and var i && i < _vis.Count ? _vis[i] : null;
    public bool IsDeleteConfirmVisible => _db.IsVisible;
    public event EventHandler<(SkillFlowTreeModel Model, ProgramCatalogRecordDto? Record)>? ProgramOpened;
    public event EventHandler<string>? TechPackRouteRequested;

    public static SystemManagerModal CreateFor(OmniCoreMainWindow w, CobotDaemonClient? c, Func<bool> closed, Func<string, bool> onPack)
    {
        var m = new SystemManagerModal(c, w.ShellHost, w.TechPackLoader, () => w.PolyScopePanel.TreeModel);
        m.ProgramOpened += (_, r) => { if (closed()) return; w.PolyScopePanel.ReplaceTreeContents(r.Model); w.SelectMainTab(PolyScopeMainTab.Program); w.ApplySafetyBanner(c?.LastSafetyBanner ?? w.ShellHost.LastSafetyBanner); };
        m.TechPackRouteRequested += (_, rid) => { if (!closed() && onPack(rid)) m.Close(); }; return m;
    }

    public SystemManagerModal(CobotDaemonClient? client, CobotShellHost host, DynamicCobotTechPackLoader loader, Func<SkillFlowTreeModel> getModel)
    {
        _cli = client; _h = host; _ld = loader; _gm = getModel;
        Title = "System Manager"; Width = 980; Height = 640; MinWidth = 860; MinHeight = 560; Background = T.CanvasBg; WindowStartupLocation = WindowStartupLocation.CenterOwner;
        ProgramsTabButton = B("TabPrograms", "Programs", 168, () => ShowTab(0), T.SurfaceBg);
        TechPacksTabButton = B("TabTechPacks", "TechPacks", 168, () => ShowTab(1), T.SurfaceBg);
        StudioTabButton = B("TabStudio", "Studio Handoff", 168, () => ShowTab(2), T.SurfaceBg);
        var left = new Border { Width = 186, Background = T.SurfaceBg, BorderBrush = T.BorderLine, BorderThickness = new(0, 0, 1, 0), Padding = new(8),
            Child = U.Col(8, U.H("System Manager", 15), ProgramsTabButton, TechPacksTabButton, StudioTabButton, B("CloseBtn", "✕ Close", 168, Close)) };

        _q = U.Box("SysMgrSearchBox", "Tìm...", 170); _q.PropertyChanged += (_, e) => { if (e.Property == TextBox.TextProperty) RebuildFilter(); };
        _id = U.Box("SysMgrTargetIdBox", "Target ID", 180, 64);
        CreateButton = BB("CreateBtn", "+ Create New", 122, () => CreateProgram()); OpenButton = BG("OpenBtn", "Open", 84, () => OpenSelectedProgram());
        SaveButton = BB("SaveBtn", "Save", 84, () => SaveSelectedProgram()); DuplicateButton = B("DupBtn", "Duplicate", 96, () => DuplicateSelectedProgram());
        RenameButton = B("RenameBtn", "Rename", 88, () => RenameSelectedProgram()); ArchiveButton = B("ArchiveBtn", "Archive", 88, () => ToggleArchiveSelectedProgram());
        DeleteMenuButton = B("MoreMenuBtn", "⋮", 48, () => { });
        DeleteMenuButton.Flyout = new Flyout { Placement = PlacementMode.Top, Content = B("DeleteItemBtn", "Delete", 160, PromptDeleteSelected, T.ErrorTint, T.FaultRed) };
        _dt = T.MakeText("", 12, T.FaultRed, FontWeight.Bold, true); ConfirmDeleteButton = B("ConfirmDelBtn", "Confirm Delete", 136, () => ConfirmDeleteSelected(), T.FaultRed, Brushes.White);
        _db = U.Card(U.DockEnd(U.Row(6, B("CancelDelBtn", "Cancel", 84, CancelDel), ConfirmDeleteButton), _dt, Dock.Right), T.ErrorTint, T.FaultRed, vis: false);
        _inf = U.Mono("Chọn chương trình.", T.TextMuted); _pl.SelectionChanged += (_, _) => { CancelDel(); UpdateInfo(); };
        var split = U.Split("*,10,Auto", _pl, U.Card(U.Col(6, U.H("Info", 13), _inf), w: 230), 2);
        _pv = U.Col(8, U.Row(6, _q, _id, CreateButton, B("RefreshBtn", "Refresh", 86, () => RefreshProgramCatalog())), split, _db, U.Row(6, OpenButton, SaveButton, DuplicateButton, RenameButton, ArchiveButton, DeleteMenuButton));
        _pd = U.Mono("", T.TextPrimary); _kl.SelectionChanged += (_, _) => _pd.Text = _kl.SelectedIndex is >= 0 and var i && i < _pks.Count ? _pks[i].Detail : "";
        OpenTechPackAppButton = BB("OpenPackBtn", "Open App", 128, OpenSelectedTechPack);
        _kv = U.Col(8, U.H("TechPacks / URCaps"), _kl, U.Card(_pd), OpenTechPackAppButton);
        _fp = U.Box("SysMgrStudioPathBox", "Path .json");
        ExportStudioButton = BB("ExportJsonBtn", "Export skill-flow/1.0 (.json)", 216, () => ExportStudioJson());
        ImportStudioButton = BG("ImportJsonBtn", "Import skill-flow/1.0 (.json)", 216, () => ImportStudioJson());
        RefreshTemplatesButton = B("RefreshTplBtn", "Refresh Templates", 176, () => RefreshFrozenTemplates());
        _sv = U.Col(8, U.H("Studio Handoff"), _fp, U.Row(8, ExportStudioButton, ImportStudioButton),
            T.CreatePill("Frozen in Studio — Read-Only (ADR-010)", T.AccentBlueTint, T.AccentBlue, out _), RefreshTemplatesButton, _tl);
        _st = T.MakeText("", 12, T.TextMuted, wrap: true); var right = U.DockEnd(_st, _ctr, Dock.Bottom); right.Margin = new(12);
        Content = U.Split("Auto,*", left, right); SyncLiveContext(); RefreshTechPacks(); ShowTab(0);
    }
    public void SyncLiveContext()
    {
        var s = _cli is { IsConnected: true } ? _cli.LastSnapshot : default; var ev = _cli?.LastSafetyBanner ?? _h.LastSafetyBanner;
        _on = _cli is { IsConnected: true } && ev.State is not (S.UnknownDisconnected or S.StaleTelemetry) && s.Status is { Configured: true };
        _mode = _on ? s.OperatingMode : _h.CurrentMode; _role = _on && s.BurstStatus is { } bs ? HmiUserRoleMapper.FromWire(bs.UserRole) : _h.CurrentRole;
        _busy = _on && RobotStatePopoverView.IsBurstOrJobActive(s.Status, s.BurstStatus); _runId = _busy ? (s.Status?.JobId ?? "") : "";
        bool mut = _on && _mode == M.ManualT1 && _role >= R.Expert && !_busy, sel = SelectedProgram is not null;
        CreateButton.IsEnabled = mut; OpenButton.IsEnabled = SaveButton.IsEnabled = DuplicateButton.IsEnabled = RenameButton.IsEnabled = ArchiveButton.IsEnabled = DeleteMenuButton.IsEnabled = mut && sel;
        if (!mut) CancelDel(); ConfirmDeleteButton.IsEnabled = mut && _db.IsVisible;
        ImportStudioButton.IsEnabled = (_cli is null || _on) && _mode == M.ManualT1 && _role >= R.Expert && !_busy; RefreshTemplatesButton.IsEnabled = _on;
    }
    public bool RefreshProgramCatalog()
    {
        if (!Send("PROGRAM_CATALOG_LIST", new() { ["include_deleted"] = false, ["include_archived"] = true }, out var p)) return false;
        if (IpcCodec.TryReadProgramCatalogList(p) is not { } l) return Stat("INVALID_CATALOG_PAYLOAD", true);
        _all.Clear(); _all.AddRange(l.Programs); RebuildFilter(); return Stat($"Loaded {_all.Count} (rev {l.Revision}).", false);
    }
    public bool CreateProgram(string? id = null) => SyncCan("Create") && ReqId(id, out var pid) && (U.SerializeForProgramId(_gm(), pid, true, out var sf, out var e)
        ? Mut("Create", "PROGRAM_CATALOG_CREATE", new() { ["program_id"] = pid, ["name"] = pid, ["dialect"] = "SKILL_FLOW_JSON", ["skill_flow_json"] = sf }, $"Created '{pid}'.") : Stat(e, true));
    public bool OpenSelectedProgram()
    {
        if (!Sel(out var r) || !SyncCan("Open", r.ProgramId) || !Send("PROGRAM_SOURCE_GET", new() { ["program_id"] = r.ProgramId }, out var p)) return false;
        if (IpcCodec.TryReadProgramSource(p) is not { } s) return Stat("INVALID_PROGRAM_SOURCE", true);
        if (s.Record.Dialect != SourceDialectKind.SkillFlowJson || string.IsNullOrWhiteSpace(s.SkillFlowJson)) return Stat($"UNSUPPORTED_DIALECT: {s.Record.Dialect}", true);
        try { ProgramOpened?.Invoke(this, (SkillFlowTreeModel.DeserializeFromSkillFlowJson(s.SkillFlowJson), s.Record)); return Stat($"Opened '{s.Record.ProgramId}'.", false); }
        catch (Exception ex) { return Stat($"Load failed: {ex.Message}", true); }
    }
    public bool SaveSelectedProgram()
    {
        if (!Sel(out var r) || !SyncCan("Save", r.ProgramId)) return false; if (r.Dialect != SourceDialectKind.SkillFlowJson) return Stat("UNSUPPORTED_DIALECT", true);
        if (!U.SerializeForProgramId(_gm(), r.ProgramId, false, out var sf, out var e)) return Stat(e, true);
        string sha = U.Sha256Hex(sf);
        return Mut("Save", "PROGRAM_SOURCE_SAVE", new() { ["program_id"] = r.ProgramId, ["expected_revision"] = r.SavedRevision, ["skill_flow_json"] = sf, ["expected_sha256"] = sha }, $"Saved '{r.ProgramId}' ({sha[..12]}).", r.ProgramId);
    }
    public bool DuplicateSelectedProgram(string? tid = null) => Sel(out var r) && ReqId(tid, out var d)
        && Mut("Duplicate", "PROGRAM_CATALOG_DUPLICATE", new() { ["source_program_id"] = r.ProgramId, ["target_program_id"] = d, ["target_name"] = d }, $"Dup '{r.ProgramId}'→'{d}'.");
    public bool RenameSelectedProgram(string? nid = null) => Sel(out var r) && ReqId(nid, out var d)
        && Mut("Rename", "PROGRAM_CATALOG_RENAME", new() { ["program_id"] = r.ProgramId, ["new_program_id"] = d, ["new_name"] = d }, $"Ren '{r.ProgramId}'→'{d}'.", r.ProgramId);
    public bool ToggleArchiveSelectedProgram() => Sel(out var r)
        && Mut("Archive", "PROGRAM_CATALOG_ARCHIVE", new() { ["program_id"] = r.ProgramId, ["archived"] = !r.Archived }, $"{(r.Archived ? "Unarchived" : "Archived")} '{r.ProgramId}'.", r.ProgramId);
    public void PromptDeleteSelected()
    {
        if (!Sel(out var r) || !SyncCan("Delete", r.ProgramId)) return;
        _delId = r.ProgramId; _delRev = r.SavedRevision; _dt.Text = $"Xóa mềm '{r.ProgramId}' (rev {r.SavedRevision})?"; _db.IsVisible = true; ConfirmDeleteButton.IsEnabled = true;
    }
    public bool ConfirmDeleteSelected()
    {
        SyncLiveContext(); if (!_db.IsVisible || string.IsNullOrEmpty(_delId)) { CancelDel(); return Stat("Delete confirmation required.", true); }
        string pid = _delId; ulong rev = _delRev; CancelDel();
        return _all.All(p => p.ProgramId != pid) ? Stat("Target missing.", true) : Mut("Delete", "PROGRAM_CATALOG_DELETE", new() { ["program_id"] = pid, ["expected_revision"] = rev }, $"Deleted '{pid}'.", pid);
    }
    public void RefreshTechPacks() { var (rows, meta) = U.BuildTechPackCatalog(_h, _ld); _pks = meta; _kl.ItemsSource = rows; if (rows.Count > 0) { _kl.SelectedIndex = 0; _pd.Text = _pks[0].Detail; } }
    public bool ExportStudioJson(string? p = null) => U.ExportStudioFile((p ?? _fp.Text ?? "").Trim(), _gm(), out var m) ? Stat(m, false) : Stat(m, true);
    public bool ImportStudioJson(string? p = null)
    {
        SyncLiveContext(); if ((_cli is not null && !_on) || _mode != M.ManualT1 || _role < R.Expert || _busy) return Stat("MODE_FORBIDDEN: Fresh+T1+Expert+IDLE.", true);
        if (!U.ImportStudioFile((p ?? _fp.Text ?? "").Trim(), out var m, out var msg) || m is null) return Stat(msg, true);
        ProgramOpened?.Invoke(this, (m, null)); return Stat(msg, false);
    }
    public bool RefreshFrozenTemplates()
    {
        if (!Send("GET_SKILL_TEMPLATE_STATE", null, out var p)) return false;
        if (BoundedAutonomyCodec.TryReadSkillTemplateState(p) is not { } st) return Stat("INVALID_TEMPLATE_STATE", true);
        var rows = st.Templates.Select(t => $"{t.TemplateId} [{t.Status}] rev={t.SavedRevision} SHA={(DataFlywheelFormatter.IsValidSha256(t.TemplateSha256) ? t.TemplateSha256[..12] : "UNFROZEN")} · "
            + (t.Status == "APPROVED_FROZEN" ? "Frozen in Studio — Read-Only" : "Studio Template (Read-Only)")).ToList();
        _tl.ItemsSource = rows.Count > 0 ? rows : new List<string> { "No ApprovedSkillTemplate." }; return Stat($"Loaded {st.Templates.Count} templates (Read-Only).", false);
    }
    public static bool TryValidateStudioFilePath(string? p, bool mustExist, out string err) => U.ValidateStudioPath(p, mustExist, out err);
    public static string ComputeSha256Hex(string utf8) => U.Sha256Hex(utf8);
    public void SelectProgramById(string id) { int i = _vis.FindIndex(p => p.ProgramId == id); if (i >= 0) _pl.SelectedIndex = i; }
    protected override void OnClosed(EventArgs e) { ProgramOpened = null; TechPackRouteRequested = null; base.OnClosed(e); }

    private static Button B(string n, string t, double w, Action a, IBrush? bg = null, IBrush? fg = null) => U.Btn("SysMgr" + n, t, w, 48, a, bg, fg);
    private static Button BB(string n, string t, double w, Action a) => B(n, t, w, a, T.AccentBlue, Brushes.White);
    private static Button BG(string n, string t, double w, Action a) => B(n, t, w, a, T.SafeGreen, Brushes.White);
    private void CancelDel() { _delId = null; _delRev = 0; _db.IsVisible = false; ConfirmDeleteButton.IsEnabled = false; }
    private bool Sel(out ProgramCatalogRecordDto r) { r = SelectedProgram!; return r is not null || Stat("Select a program.", true); }
    private bool ReqId(string? raw, out string id) { id = (raw ?? _id.Text ?? "").Trim(); return CobotAxisProjection.IsSafeId(id) || Stat("INVALID_ID", true); }
    private bool SyncCan(string act, string? tid = null) { SyncLiveContext(); return CanMut(act, tid); }
    private bool Send(string cmd, JsonObject? p, out JsonObject? pay)
    {
        SyncLiveContext(); pay = null; if (_cli is not { IsConnected: true }) return Stat("Offline.", true);
        var res = _cli.SendCommand(cmd, p); if (!res.Ok) return Stat($"{res.ErrorCode}: {res.Detail}", true); pay = res.Envelope?.Payload; return true;
    }
    private bool Mut(string act, string cmd, JsonObject p, string ok, string? tid = null)
    {
        if (!SyncCan(act, tid)) return false; var res = _cli!.SendCommand(cmd, p);
        if (!res.Ok) return Stat(res.Detail.Contains("cas_revision_mismatch", OrdI) ? $"CAS (cas_revision_mismatch): {res.Detail}" : $"{res.ErrorCode}: {res.Detail}", true);
        return RefreshProgramCatalog() && Stat(ok, false);
    }
    private bool CanMut(string act, string? tid = null) => !_on ? Stat($"{act}: offline.", true)
        : (_busy || (!string.IsNullOrEmpty(tid) && tid == _runId)) ? Stat($"BUSY: cannot_{act.ToLowerInvariant()}_running_program", true)
        : _mode != M.ManualT1 ? Stat($"MODE_FORBIDDEN: T1.", true) : _role < R.Expert ? Stat($"INSUFFICIENT_ROLE: Expert.", true) : true;
    private bool Stat(string m, bool err) { _st.Text = m; _st.Foreground = err ? T.FaultRed : T.TextMuted; return !err; }
    private void ShowTab(int tab)
    { CancelDel(); _ctr.Content = tab switch { 1 => _kv, 2 => _sv, _ => _pv }; if (tab == 0 && _on && _all.Count == 0) RefreshProgramCatalog(); else if (tab == 1) RefreshTechPacks(); else if (tab == 2 && _on) RefreshFrozenTemplates(); }
    private void RebuildFilter()
    {
        CancelDel(); string? prev = SelectedProgram?.ProgramId; string q = (_q.Text ?? "").Trim(); _vis.Clear();
        _vis.AddRange(_all.Where(p => q.Length == 0 || p.ProgramId.Contains(q, OrdI) || p.Name.Contains(q, OrdI)));
        var ed = _gm(); string sha = U.SerializeForProgramId(ed, ed.ProgramId, false, out var j, out _) ? U.Sha256Hex(j) : "";
        _pl.ItemsSource = _vis.Select(p => $"{p.ProgramId} ({p.Dialect}, rev {p.SavedRevision}){(p.ProgramId == _runId || p.ProgramId == ed.ProgramId ? " [ACTIVE]" : "")}"
            + $"{(p.ProgramId == ed.ProgramId && sha.Length > 0 && sha != p.SourceSha256 ? " [MODIFIED]" : "")}{(p.Archived ? " [ARCHIVED]" : "")}").ToList();
        int k = prev is null ? -1 : _vis.FindIndex(p => p.ProgramId == prev); if (_vis.Count > 0) _pl.SelectedIndex = k >= 0 ? k : 0; UpdateInfo();
    }
    private void UpdateInfo()
    {
        var r = SelectedProgram;
        _inf.Text = r is null ? "Chọn chương trình." : $"ID: {r.ProgramId}\nDialect: {r.Dialect}\nRev: {r.SavedRevision}\nArchived: {r.Archived}\nUpdated: {r.UpdatedTsMs}\nSHA-256:\n{r.SourceSha256}";
        SyncLiveContext();
    }
    private void OpenSelectedTechPack()
    {
        int i = _kl.SelectedIndex; if (i < 0 || i >= _pks.Count) return;
        var row = _pks[i]; if (!row.Loaded || row.Route.Length == 0) { Stat($"DISABLED (MISSING_CAPABILITY): {row.Id}", true); return; }
        TechPackRouteRequested?.Invoke(this, row.Route);
    }
}
