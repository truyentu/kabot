using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using Avalonia;
using Avalonia.Automation;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.PolyScope;
using RobotHmi.Cobot.Shell;
using RobotHmi.Cobot.TechPacks;
using RobotHmi.Protocol;
using M = RobotHmi.Protocol.CellOperatingMode;
using R = RobotHmi.Abstractions.HmiUserRole;
using T = RobotHmi.Cobot.DesignSystem.PolyScopeXTokens;

namespace RobotHmi.Cobot.Apps;

/// <summary>M2-01 (UP-10) PolyScope X 2-Row 12-Tile Application Launcher, TechPack catalog, and Studio I/O.</summary>
public sealed class ApplicationLauncherView : UserControl
{
    private const StringComparison Ord = StringComparison.Ordinal, OrdI = StringComparison.OrdinalIgnoreCase;
    private static readonly HashSet<string> ReservedDos = new("CON,PRN,AUX,NUL,COM1,COM2,COM3,COM4,COM5,COM6,COM7,COM8,COM9,LPT1,LPT2,LPT3,LPT4,LPT5,LPT6,LPT7,LPT8,LPT9".Split(','), StringComparer.OrdinalIgnoreCase);
    private static readonly (string Id, string Name, string Route, string Caps)[] StdPacks =
        [("pack.cobot.welding", "Welding Assistant", "cobot/weld-assistant", "ipc/1.1,welding"),
         ("pack.cobot.machine_tending", "Machine Tending (E7)", "cobot/machine-tending", "ipc/1.1,machine_tending"),
         ("pack.cobot.vision6d", "Vision 6D", "cobot/vision6d", "ipc/1.1,vision_6d")];

    private readonly WrapPanel _grid, _quick;
    private readonly TextBlock _title, _route, _hint;
    private readonly Border _banner;
    private readonly Button _modeBtn;
    private readonly Dictionary<string, Button> _tiles = new(StringComparer.Ordinal), _legacy = new(StringComparer.Ordinal);
    private readonly Dictionary<string, Control> _locks = new(StringComparer.Ordinal);
    private readonly Dictionary<string, OmniCoreLauncherTile> _meta = new(StringComparer.Ordinal);
    private M _mode = M.ManualT1;
    private R _role = R.Operator;

    public IReadOnlyDictionary<string, Button> AppTiles => _tiles;
    public IReadOnlyDictionary<string, Button> LegacyLauncherButtons => _legacy;
    public Button OpenModeRoleButton => _modeBtn;
    public string AccessHintMessage => _hint.Text ?? "";
    public bool IsAccessHintVisible => _banner.IsVisible;
    public event EventHandler<string>? TileLaunchRequested;
    public event EventHandler? OpenModeRoleRequested;

    public ApplicationLauncherView()
    {
        _title = H("Ứng dụng (PolyScope X · 12 Apps · 0 Stubs)", 18); _route = T.MakeText("Active Route: cobot/skill-program", 12, T.TextMuted);
        _grid = new WrapPanel { Orientation = Orientation.Horizontal, MaxWidth = 1140, HorizontalAlignment = HorizontalAlignment.Left, Margin = new(0, 4) };
        _quick = new WrapPanel { Orientation = Orientation.Horizontal, HorizontalAlignment = HorizontalAlignment.Left, Margin = new(0, 2) };
        _hint = T.MakeText("", 12, T.AmberText, FontWeight.SemiBold, true);
        _modeBtn = Btn("LauncherOpenModeRoleBtn", "Open Mode / Role", 152, 44, () => OpenModeRoleRequested?.Invoke(this, EventArgs.Empty), T.AccentBlue, Brushes.White); _modeBtn.FontWeight = FontWeight.Bold;
        _banner = Card(DockEnd(_modeBtn, _hint, Dock.Right), T.AmberTint, T.WarningAmber, vis: false); _banner.Name = "LauncherAccessBanner";
        foreach (var t in CobotShellHost.PolyScopeAppTiles) AddTile(t, _grid);
        foreach (var l in CobotShellHost.DefaultLauncherTiles)
        {
            if (_tiles.TryGetValue(l.RouteId, out var ex)) { _legacy[l.RouteId] = ex; continue; }
            var g = l.RouteId == "cobot/skill-program" ? l with { MinRole = R.Expert, RequiresT1Mode = true } : l;
            var b = MakeTile(g, 176, 60, out var lk); _locks[g.RouteId] = lk; _meta[g.RouteId] = g; _legacy[g.RouteId] = b; _quick.Children.Add(b);
        }
        var body = Col(10, _title, _banner, _grid, T.MakeText("Truy cập nhanh (Quick Shortcuts)", 12, T.TextMuted, FontWeight.SemiBold), _quick, _route);
        body.Margin = new(16); Content = new ScrollViewer { Name = "ApplicationLauncherStage", Background = T.CanvasBg, Content = body }; UpdateAccessState(_mode, _role);
    }
    public void SyncLoadedTechPacks(CobotShellHost host)
    {
        ArgumentNullException.ThrowIfNull(host);
        foreach (var r in host.RouteRegistry.Routes)
            if (r.Category == "TechPack" && !_tiles.ContainsKey(r.RouteId) && r.RouteId is not ("techpack/cobot-welding" or "techpack/cobot-machine-tending" or "techpack/cobot-vision6d"))
                AddTile(new(r.RouteId, r.DisplayTitle, "Dynamic URCap TechPack", r.MinRole, r.RequiresT1Mode), _grid);
        UpdateAccessState(_mode, _role);
    }
    public void UpdateAccessState(M mode, R role)
    {
        _mode = mode; _role = role;
        foreach (var (rid, m) in _meta)
        {
            bool ok = Allowed(m, mode, role); if (_locks.TryGetValue(rid, out var lk)) lk.IsVisible = !ok;
            if (_tiles.TryGetValue(rid, out var b) || _legacy.TryGetValue(rid, out b)) { b.Opacity = ok ? 1.0 : 0.62; ToolTip.SetTip(b, ok ? null : GateMsg(m)); }
        }
    }
    public bool IsTileLocked(string routeId) => _locks.TryGetValue(routeId, out var lk) && lk.IsVisible;
    public void SetActiveRoute(string routeId) => _route.Text = $"Active Route: {routeId}";
    public void SetLanguage(string lang) => _title.Text = string.Equals(lang, "EN", OrdI) ? "Applications (PolyScope X · 12 Apps · 0 Stubs)" : "Ứng dụng (PolyScope X · 12 Apps · 0 Stubs)";
    public static Border WrapWithBackBar(string title, Control inner, Action back)
    {
        var t = H(title, 15); t.Margin = new(12, 0, 0, 0);
        var bar = new Border { Background = T.SurfaceBg, BorderBrush = T.BorderLine, BorderThickness = new(0, 0, 0, 1), Padding = new(10, 6), Child = Row(0, Btn("AppBackToLauncherBtn", "← Application", 148, 44, back), t) };
        return new Border { Background = T.CanvasBg, Child = DockEnd(bar, inner, Dock.Top) };
    }
    public static Control CreateDynamicRouteView(ShellRouteDescriptor d, Action back) => WrapWithBackBar(d.DisplayTitle, T.CreateRouteCard(d.DisplayTitle, $"Dynamic TechPack: {d.RouteId} (Role>={d.MinRole})", d.RouteId), back);

    public static void PopulateAllRouteViews(Dictionary<string, Control> rv, Control panel, RobotModelAndBackupView mb, Action back)
    {
        rv["cobot/skill-program"] = panel; rv["cobot/system-info"] = WrapWithBackBar("System Info", mb.SystemInfoSection, back);
        rv["cobot/robot-model"] = WrapWithBackBar("Robot Model (M2-04)", mb.ModelSection, back); rv["cobot/backup-restore"] = WrapWithBackBar("Backup & Restore (M2-05)", mb.BackupSection, back);
        foreach (var (r, h, d) in new (string, string, string)[] {
            ("cobot/jog-teach", "Jog & Teach (3..11 DOF)", "Move Sidebar (CI-U6). Deadman & T1."), ("cobot/frames-zones", "Frames", "TCP & Zones (CI-U7)."),
            ("cobot/end-effectors", "End Effectors", "TCP & Payload (CI-U7)."), ("cobot/motion-profiles", "Motion Profiles", "Vel/Accel/Blend (CI-U7)."),
            ("cobot/communication", "Communication", "64-ch I/O & AUT_EXT (CI-U8)."), ("cobot/logbook-safety", "Safety & Logbook", "OBBs (CI-U9). Read-only in AUTO."),
            ("cobot/weld-assistant", "Weld Assistant", "Weld/Weave & ARC STOP (CI-U10)."), ("cobot/vision6d", "Vision 6D", "6D pose & Bead QA (CI-U10)."),
            ("cobot/machine-tending", "Machine Tending E7 (ARC OFF ENFORCED)", "ArcOn == false enforced (CI-U10).") })
            rv[r] = WrapWithBackBar(h, T.CreateRouteCard(h, d, r), back);
    }
    internal static (List<string> Rows, List<(string Id, string Route, bool Loaded, string Detail)> Meta) BuildTechPackCatalog(CobotShellHost host, DynamicCobotTechPackLoader loader)
    {
        List<string> rows = []; List<(string, string, bool, string)> meta = [];
        var loaded = host.LoadedTechPacks.ToDictionary(p => p.PackId, StringComparer.Ordinal);
        var dyn = host.RouteRegistry.Routes.Where(r => r.Category == "TechPack" && r.RouteId is not ("techpack/cobot-welding" or "techpack/cobot-machine-tending" or "techpack/cobot-vision6d")).ToList();
        void Add(string id, string nm, string rt, string fc, TechPackDescriptor? d)
        {
            if (d is null) { rows.Add($"{nm} ({id}) · [DISABLED (MISSING_CAPABILITY)]"); meta.Add((id, rt, false, $"PackId: {id} | DISABLED (MISSING_CAPABILITY)\nCaps: [{fc}]")); return; }
            var bs = loader.AllPaletteBlocks.Where(b => b.PackId == d.PackId).Select(b => b.DisplayLabel).ToArray();
            string cs = string.Join(",", d.RequiredIpcCapabilities), bt = bs.Length > 0 ? string.Join(", ", bs) : "None";
            rows.Add($"{d.DisplayName} ({d.PackId} v{d.SemVer}) · Role>={d.MinConfigRole} · Blocks:{bs.Length} · [CAPABILITY MATCH]");
            meta.Add((d.PackId, rt, true, $"PackId: {d.PackId} v{d.SemVer} | Role>={d.MinConfigRole}\nCaps: [{cs}] [CAPABILITY MATCH]\nRoute: {rt} | SkillFlow Blocks: {bt}"));
        }
        foreach (var s in StdPacks) Add(s.Id, s.Name, s.Route, s.Caps, loaded.GetValueOrDefault(s.Id));
        foreach (var d in host.LoadedTechPacks.Where(p => StdPacks.All(s => s.Id != p.PackId)))
        {
            string tl = d.PackId.Split('.').Last(), r = dyn.FirstOrDefault(x => x.RouteId.Contains(tl, OrdI) || x.DisplayTitle == d.DisplayName)?.RouteId ?? dyn.FirstOrDefault()?.RouteId ?? "";
            Add(d.PackId, d.DisplayName, r, "", d);
        }
        return (rows, meta);
    }

    private void AddTile(OmniCoreLauncherTile t, WrapPanel p) { var b = MakeTile(t, 176, 112, out var lk); _tiles[t.RouteId] = b; _locks[t.RouteId] = lk; _meta[t.RouteId] = t; p.Children.Add(b); }
    private Button MakeTile(OmniCoreLauncherTile t, double w, double h, out Control lockBadge)
    {
        var lk = new Border { HorizontalAlignment = HorizontalAlignment.Right, VerticalAlignment = VerticalAlignment.Top, IsVisible = false, Child = T.CreateIcon(T.IconLock, T.AmberText, 13) }; lockBadge = lk;
        Control body = h < 80 ? Row(8, T.CreateIcon(Icon(t.RouteId), T.AccentBlue, 20), H(t.DisplayTitle, 13))
            : Col(4, T.CreateIcon(Icon(t.RouteId), T.AccentBlue, 22), H(t.DisplayTitle, 13), T.MakeText(t.Subtitle, 11, T.TextMuted, wrap: true));
        body.VerticalAlignment = VerticalAlignment.Center; var g = new Grid(); g.Children.Add(body); g.Children.Add(lk);
        var b = T.CreateTouchButton("Tile_" + t.RouteId.Replace('/', '_').Replace('-', '_'), g, w, h);
        b.Width = w; b.Height = h; b.Margin = new(0, 0, 14, 14); b.Padding = new(10, 8);
        b.HorizontalContentAlignment = HorizontalAlignment.Stretch; b.VerticalContentAlignment = VerticalAlignment.Stretch;
        AutomationProperties.SetName(b, t.DisplayTitle); b.Click += (_, _) => OnTileClick(t); return b;
    }
    private void OnTileClick(OmniCoreLauncherTile t)
    { if (!Allowed(t, _mode, _role)) { _hint.Text = $"{t.DisplayTitle}: {GateMsg(t)}"; _banner.IsVisible = true; return; } _banner.IsVisible = false; TileLaunchRequested?.Invoke(this, t.RouteId); }
    private static bool Allowed(OmniCoreLauncherTile t, M m, R r) => r >= t.MinRole && (!t.RequiresT1Mode || m == M.ManualT1);
    private static string GateMsg(OmniCoreLauncherTile t) => t.RequiresT1Mode && t.MinRole > R.Operator ? $"Requires {t.MinRole} + Manual T1" : t.MinRole > R.Operator ? $"Requires {t.MinRole}" : "Requires Manual T1";
    private static string Icon(string r) => r switch { "cobot/frames-zones" or "cobot/end-effectors" => T.IconCube3D, "cobot/motion-profiles" or "cobot/jog-teach" => T.IconMove,
        "cobot/communication" or "cobot/system-info" => T.IconDiagnostics, "cobot/logbook-safety" => T.IconMode, "cobot/operator" => T.IconOperator,
        "cobot/robot-model" or "cobot/backup-restore" => T.IconStructure, "cobot/skill-program" => T.IconProgram, _ => T.IconApps };
    internal static TextBlock H(string t, double sz = 14) => T.MakeText(t, sz, T.TextPrimary, FontWeight.Bold, true);
    internal static TextBox Box(string n, string hint, double w = double.NaN, int max = 0) => new() { Name = n, Watermark = hint, MinHeight = 44, Width = w, MaxLength = max };
    internal static TextBlock Mono(string t, IBrush fg, double sz = 12) { var b = T.MakeText(t, sz, fg, wrap: true); b.FontFamily = new("Consolas, Monospace"); return b; }
    internal static DockPanel DockEnd(Control d, Control f, Dock s) { var p = new DockPanel { LastChildFill = true }; DockPanel.SetDock(d, s); p.Children.Add(d); p.Children.Add(f); return p; }
    internal static Grid Split(string cols, Control a, Control b, int cb = 1) { var g = new Grid { ColumnDefinitions = new(cols) }; Grid.SetColumn(a, 0); Grid.SetColumn(b, cb); g.Children.Add(a); g.Children.Add(b); return g; }
    internal static Border Card(Control? c, IBrush? bg = null, IBrush? br = null, double w = double.NaN, bool vis = true) =>
        new() { Width = w, Background = bg ?? T.SurfaceBg, BorderBrush = br ?? T.BorderLine, BorderThickness = new(1), CornerRadius = new(8), Padding = new(8), IsVisible = vis, Child = c };
    internal static StackPanel Row(double sp, params Control[] c) { var p = new StackPanel { Orientation = Orientation.Horizontal, Spacing = sp }; foreach (var x in c) p.Children.Add(x); return p; }
    internal static StackPanel Col(double sp, params Control[] c) { var p = new StackPanel { Spacing = sp }; foreach (var x in c) p.Children.Add(x); return p; }
    internal static Button Btn(string n, string t, double w, double h, Action a, IBrush? bg = null, IBrush? fg = null)
    { var b = T.CreateTouchButton(n, t, w, h, bg ?? T.SubtleBg, fg ?? T.TextPrimary); b.FontWeight = FontWeight.SemiBold; AutomationProperties.SetName(b, t); b.Click += (_, _) => a(); return b; }
    internal static string Sha256Hex(string utf8) => Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes(utf8))).ToLowerInvariant();

    internal static bool SerializeForProgramId(SkillFlowTreeModel src, string id, bool seed, out string json, out string err)
    {
        try
        {
            var m = src;
            if (seed && src.RootNodes.Count == 0) { m = new() { ProgramId = id, ModuleName = id }; m.InsertNode(new() { NodeId = "n_init", Kind = SkillFlowNodeKind.WaitSec, WaitSec = 0.5 }); }
            string raw = m.SerializeToSkillFlowJson();
            if (m.ProgramId != id && JsonNode.Parse(raw) is JsonObject o) { o["program_id"] = id; raw = o.ToJsonString(); }
            json = raw; err = ""; return true;
        }
        catch (Exception ex) { json = ""; err = $"Invalid tree: {ex.Message}"; return false; }
    }
    internal static bool ValidateStudioPath(string? p, bool mustExist, out string err)
    {
        err = ""; if (string.IsNullOrWhiteSpace(p) || p.Any(c => c < 32)) { err = "INVALID_PATH"; return false; }
        if (p.Contains("..", Ord) || (p.Length >= 2 && p[0] is '\\' or '/' && p[1] is '\\' or '/')) { err = "INVALID_PATH: traversal/UNC"; return false; }
        bool drv = p.Length > 2 && char.IsAsciiLetter(p[0]) && p[1] == ':' && p[2] is '\\' or '/';
        if (p.IndexOf(':', drv ? 2 : 0) >= 0) { err = "INVALID_PATH: colon/ADS"; return false; }
        try
        {
            string full = Path.GetFullPath(p), bn = Path.GetFileName(full).Split('.')[0].TrimEnd(' ');
            if (full.StartsWith(@"\\", Ord) || Directory.Exists(full)) { err = "INVALID_PATH: UNC/dir"; return false; }
            if (string.IsNullOrWhiteSpace(bn) || ReservedDos.Contains(bn)) { err = "INVALID_PATH: reserved"; return false; }
            if (IsReparse(new FileInfo(full)) || TryHasLink(full)) { err = "SYMLINK_FORBIDDEN"; return false; }
            if (mustExist && !File.Exists(full)) { err = "FILE_NOT_FOUND"; return false; }
            if (Path.GetDirectoryName(full) is { Length: > 0 } dp)
                for (var d = new DirectoryInfo(dp); d is not null; d = d.Parent) if (d.Exists && IsReparse(d)) { err = "JUNCTION_FORBIDDEN"; return false; }
            return true;
        }
        catch { err = "INVALID_PATH"; return false; }
    }
    internal static bool ExportStudioFile(string path, SkillFlowTreeModel m, out string msg)
    {
        if (!ValidateStudioPath(path, false, out var e) || !SerializeForProgramId(m, m.ProgramId, false, out var j, out e)) { msg = e; return false; }
        try
        {
            byte[] b = new UTF8Encoding(false, true).GetBytes(j); if (b.Length > SystemManagerModal.MaxStudioJsonBytes) { msg = "EXPORT_TOO_LARGE"; return false; }
            File.WriteAllBytes(Path.GetFullPath(path), b); msg = $"Exported ({b.Length} B, {Sha256Hex(j)[..12]})."; return true;
        }
        catch (Exception ex) { msg = $"Export failed: {ex.Message}"; return false; }
    }
    internal static bool ImportStudioFile(string path, out SkillFlowTreeModel? m, out string msg)
    {
        m = null; if (!ValidateStudioPath(path, true, out var e)) { msg = e; return false; }
        try
        {
            byte[] buf = new byte[SystemManagerModal.MaxStudioJsonBytes + 1]; int tot = 0;
            using (var fs = File.OpenRead(Path.GetFullPath(path))) while (tot < buf.Length) { int n = fs.Read(buf, tot, buf.Length - tot); if (n == 0) break; tot += n; }
            if (tot > SystemManagerModal.MaxStudioJsonBytes) { msg = "IMPORT_TOO_LARGE"; return false; }
            if (tot >= 3 && buf[0] == 0xEF && buf[1] == 0xBB && buf[2] == 0xBF) { msg = "Import rejected: UTF-8 BOM forbidden."; return false; }
            string j = new UTF8Encoding(false, true).GetString(buf, 0, tot);
            using (JsonDocument.Parse(j, new JsonDocumentOptions { MaxDepth = 64 })) { }
            var tree = SkillFlowTreeModel.DeserializeFromSkillFlowJson(j); var (ok, c, d) = tree.Validate();
            if (!ok) { msg = $"Import rejected ({c}): {d}"; return false; }
            m = tree; msg = $"Imported '{tree.ProgramId}' ({tree.RootNodes.Count} nodes)."; return true;
        }
        catch (Exception ex) { msg = $"Import rejected: {ex.Message}"; return false; }
    }

    private static bool TryHasLink(string f) { try { return File.ResolveLinkTarget(f, false) is not null; } catch (FileNotFoundException) { return false; } catch (DirectoryNotFoundException) { return false; } }
    private static bool IsReparse(FileSystemInfo f) => f.LinkTarget is not null || (f.Attributes != (FileAttributes)(-1) && (f.Attributes & FileAttributes.ReparsePoint) != 0);
}
