using System.Globalization;
using System.Text.Json.Nodes;
using Avalonia.Controls;
using Avalonia.Media;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.Shell;
using RobotHmi.Protocol;
using M = RobotHmi.Protocol.CellOperatingMode;
using R = RobotHmi.Abstractions.HmiUserRole;
using S = RobotHmi.Abstractions.SafetyBannerState;
using T = RobotHmi.Cobot.DesignSystem.PolyScopeXTokens;
using U = RobotHmi.Cobot.Apps.ApplicationLauncherView;

namespace RobotHmi.Cobot.Apps;

public sealed record RobotCatalogItemInfo(string ModelId, string DisplayName, int NumJoints, int ArmDof, int ExtDof, uint JointKindMask11);

/// <summary>M2-04 Robot Model Selector (3..11 DOF ADR-009), M2-05 Backup &amp; Atomic Restore, and M2-01 System Info.</summary>
public sealed class RobotModelAndBackupView
{
    private readonly CobotDaemonClient? _cli;
    private readonly CobotShellHost _h;
    private readonly List<RobotCatalogItemInfo> _ms = [];
    private readonly List<ControllerBackupCreatedDto> _bs = [];
    private readonly ListBox _ml = new() { MinHeight = 190 }, _bl = new() { MinHeight = 120 };
    private readonly TextBlock _act, _mm, _bm, _mt, _rt, _si;
    private readonly Border _mc, _rc;
    private readonly CheckBox _chk;
    private readonly TextBox _bid, _sha;
    private bool _on, _idle, _safe, _rBusy;
    private M _mode = M.ManualT1;
    private R _role = R.Operator;
    private string _actId = "", _pMod = "", _pBak = "", _pSha = "";

    public Control ModelSection { get; } public Control BackupSection { get; } public Control SystemInfoSection { get; }
    public Button RefreshModelsButton { get; } public Button ActivateModelButton { get; } public Button ConfirmActivateModelButton { get; }
    public Button CreateBackupButton { get; } public Button RestoreBackupButton { get; } public Button ConfirmRestoreButton { get; }
    public CheckBox RestoreConfirmCheckBox => _chk; public TextBox BackupIdInputBox => _bid; public TextBox ExpectedManifestShaInputBox => _sha;
    public IReadOnlyList<RobotCatalogItemInfo> Models => _ms; public IReadOnlyList<ControllerBackupCreatedDto> SessionBackups => _bs;
    public string ModelStatusMessage => _mm.Text ?? ""; public string BackupStatusMessage => _bm.Text ?? ""; public string SystemInfoSummary => _si.Text ?? "";
    public bool IsModelConfirmVisible => _mc.IsVisible; public bool IsRestoreConfirmVisible => _rc.IsVisible;
    public event EventHandler<string>? RobotModelActivated; public event EventHandler<ControllerBackupRestoredDto>? BackupRestored;

    public RobotModelAndBackupView(CobotDaemonClient? client, CobotShellHost host)
    {
        _cli = client; _h = host;
        _act = T.MakeText("Active Model: UNKNOWN (Offline)", 13, T.TextPrimary, FontWeight.Bold, true); _mm = T.MakeText("", 12, T.TextMuted, wrap: true);
        RefreshModelsButton = B("ModelRefreshBtn", "Refresh Catalog", 148, () => RefreshRobotCatalog());
        ActivateModelButton = B("ModelActivateBtn", "Activate Model", 168, PromptActivateSelectedModel, T.AccentBlue, Brushes.White);
        _mc = U.Card(null, T.AmberTint, T.WarningAmber, vis: false);
        ConfirmActivateModelButton = B("ModelConfirmActivateBtn", "Confirm Activate", 156, () => ConfirmActivateModel(), T.AccentBlue, Brushes.White);
        _mt = T.MakeText("", 12, T.AmberText, FontWeight.SemiBold, true);
        _mc.Child = U.Col(8, _mt, U.Row(8, B("ModelCancelConfirmBtn", "Cancel", 104, CancelMod), ConfirmActivateModelButton));
        _ml.SelectionChanged += (_, _) => CancelMod();
        ModelSection = Scroll(U.Col(10, _act, U.Row(10, RefreshModelsButton, ActivateModelButton), _ml, _mc, _mm));

        _bid = U.Box("BackupIdInputBox", "backup_id (1..64 ASCII)"); _bid.Text = $"backup_{DateTime.UtcNow:yyyyMMdd_HHmm}";
        _sha = U.Box("BackupManifestShaBox", "expected_manifest_sha256 (64-hex)");
        _bid.PropertyChanged += (_, e) => { if (e.Property == TextBox.TextProperty) CancelRes(); };
        _sha.PropertyChanged += (_, e) => { if (e.Property == TextBox.TextProperty) CancelRes(); };
        CreateBackupButton = U.Btn("BackupCreateBtn", "Create Backup", 184, 52, () => CreateBackup(), T.AccentBlue, Brushes.White);
        RestoreBackupButton = U.Btn("BackupRestoreBtn", "Restore Backup", 184, 52, PromptRestoreBackup, T.Brush(0xC2, 0x41, 0x0C), Brushes.White); RestoreBackupButton.Margin = new(24, 0, 0, 0);
        _rt = U.Mono("", T.FaultRed); _rt.FontWeight = FontWeight.SemiBold;
        _chk = new CheckBox { Name = "BackupRestoreConfirmChk", Content = "Xác nhận đối chiếu Manifest SHA-256 và khôi phục nguyên tử.", MinHeight = 48 };
        ConfirmRestoreButton = B("BackupRestoreCommitBtn", "Execute Atomic Restore", 204, () => _ = ExecuteRestoreWithPromptAsync(), T.FaultRed, Brushes.White); ConfirmRestoreButton.IsEnabled = false;
        _rc = U.Card(null, T.ErrorTint, T.FaultRed, vis: false);
        _chk.IsCheckedChanged += (_, _) => ConfirmRestoreButton.IsEnabled = !_rBusy && _rc.IsVisible && _chk.IsChecked == true && CanAdmin();
        _rc.Child = U.Col(8, _rt, _chk, U.Row(8, B("BackupRestoreCancelBtn", "Cancel", 104, CancelRes), ConfirmRestoreButton));
        _bm = T.MakeText("Backup & Restore yêu cầu T1 + SafetyAdmin + IDLE.", 12, T.TextMuted, wrap: true);
        _bl.SelectionChanged += (_, _) => { CancelRes(); if (_bl.SelectedIndex is >= 0 and var i && i < _bs.Count) { _bid.Text = _bs[i].BackupId; _sha.Text = _bs[i].ManifestSha256; } };
        BackupSection = Scroll(U.Col(10, U.H("Controller Backup & Atomic Restore (M2-05 · SHA-256)"), _bid, _sha, U.Row(0, CreateBackupButton, RestoreBackupButton), _rc, _bl, _bm));

        _si = U.Mono($"RobotHmi SDK {CobotBackendAndCapabilities.SdkVersionDisplay} | Offline", T.TextPrimary, 13);
        var box = U.Card(U.Col(8, U.H("System Information (Read-Only)", 15), _si)); box.Padding = new(16); SystemInfoSection = Scroll(box);
    }

    public void ApplyLiveState(SafetyBannerEvaluation ev, M mode, R role, bool connected, in TelemetrySnapshotV11 s)
    {
        bool off = !connected || ev.State is S.UnknownDisconnected or S.StaleTelemetry;
        if (off) { _actId = ""; _ms.Clear(); _ml.ItemsSource = null; CancelMod(); CancelRes(); }
        _on = !off && s.Status is { Configured: true }; _safe = _on && ev.State == S.SafeReady && !ev.MotionLocked && CobotDaemonClient.IsArcOff(in s); _mode = mode; _role = role;
        _idle = _on && string.Equals(s.Status!.RunnerState, "IDLE", StringComparison.OrdinalIgnoreCase) && !RobotStatePopoverView.IsBurstOrJobActive(s.Status, s.BurstStatus) && !(s.BurstStatus?.PostflowGasActive ?? false);
        bool canSel = _cli is { IsConnected: true } && _safe && _idle && _mode == M.ManualT1 && _role >= R.Expert, canBak = CanAdmin();
        RefreshModelsButton.IsEnabled = _on; ActivateModelButton.IsEnabled = canSel && _ms.Count > 0; CreateBackupButton.IsEnabled = RestoreBackupButton.IsEnabled = canBak;
        if (!canSel) CancelMod(); if (!canBak) CancelRes();
        int j = _on ? (s.JointPositions?.ActiveJoints ?? 0) : 0; string sch = _on ? (_cli?.NegotiatedSchemaVersion ?? IpcCodec.SchemaV11) : "—";
        _act.Text = _on ? $"Active Model: {(string.IsNullOrEmpty(_actId) ? "Connected" : _actId)} | {j} DOF | Mode: {mode}" : "Active Model: UNKNOWN (Offline)";
        _si.Text = CobotBackendAndCapabilities.FormatSystemInfoSummary(_on, sch, _cli?.BackendDisplayBadge ?? _h.BackendDisplayBadge, j, _cli, _h);
    }

    public bool RefreshRobotCatalog()
    {
        if (_cli is not { IsConnected: true }) return Msg(_mm, "Offline.", false);
        var res = _cli.SendCommand("GET_ROBOT_CATALOG"); if (!res.Ok) return Msg(_mm, $"{res.ErrorCode}: {res.Detail}", false);
        if (res.Envelope?.Payload is not JsonObject p || p["models"] is not JsonArray arr) return Msg(_mm, "INVALID_ROBOT_CATALOG", false);
        _actId = TryStr(p, "active_model_id", "");
        if (string.IsNullOrWhiteSpace(_actId) && _cli.SendCommand("GET_ACTIVE_ROBOT") is { Ok: true, Envelope.Payload: JsonObject ap }) _actId = TryStr(ap, "model_id", "");
        _ms.Clear(); CancelMod();
        foreach (var o in arr.OfType<JsonObject>())
        {
            string mid = TryStr(o, "model_id", ""); int nj = TryInt(o, "num_joints"), ad = TryInt(o, "arm_dof"), ed = TryInt(o, "num_external_axes", 0); uint mk = TryUInt(o, "joint_kind_mask11");
            if (CobotAxisProjection.IsSafeId(mid) && nj is >= 3 and <= 11 && ad is >= 3 and <= 7 && ed is >= 0 and <= 5 && ad + ed == nj && mk < (1u << nj)) _ms.Add(new(mid, TryStr(o, "robot_name", mid), nj, ad, ed, mk));
        }
        _ml.ItemsSource = _ms.Select(FormatModelSummary).ToList(); int idx = _ms.FindIndex(m => m.ModelId == _actId); if (_ms.Count > 0) _ml.SelectedIndex = idx >= 0 ? idx : 0;
        if (_on && !string.IsNullOrEmpty(_actId)) _act.Text = $"Active Model: {_actId} | Mode: {_mode}";
        ActivateModelButton.IsEnabled = _on && _safe && _idle && _mode == M.ManualT1 && _role >= R.Expert && _ms.Count > 0;
        return Msg(_mm, $"Loaded {_ms.Count} models (active: {_actId}).", true);
    }

    public void SelectModelById(string id) { int i = _ms.FindIndex(m => m.ModelId == id); if (i >= 0) _ml.SelectedIndex = i; }
    public void PromptActivateSelectedModel()
    {
        if (!LiveOk(R.Expert, null)) { CancelMod(); _mm.Text = "MODE_FORBIDDEN: SAFE+IDLE+T1+Expert."; return; }
        int i = _ml.SelectedIndex; if (i < 0 || i >= _ms.Count) { _mm.Text = "Select a model."; return; }
        _pMod = _ms[i].ModelId; _mt.Text = $"Kích hoạt '{_pMod}'? Sẽ xóa #BSTEP và đặt lại Homed cũ."; _mc.IsVisible = true;
    }

    public bool ConfirmActivateModel()
    {
        bool vis = _mc.IsVisible; string pid = _pMod; CancelMod();
        if (!vis || !LiveOk(R.Expert, null) || !CobotAxisProjection.IsSafeId(pid)) return Msg(_mm, "Activate rejected (fail-closed).", false);
        var res = _cli!.SendCommand("SELECT_ROBOT_MODEL", new JsonObject { ["model_id"] = pid }); if (!res.Ok) return Msg(_mm, $"{res.ErrorCode}: {res.Detail}", false);
        _actId = pid; _ = _cli.PollNow(); RobotModelActivated?.Invoke(this, _actId); return Msg(_mm, $"Activated '{_actId}'.", true);
    }

    public bool CreateBackup(string? explicitId = null)
    {
        if (!LiveOk(R.SafetyAdmin, null)) return Msg(_bm, "INSUFFICIENT_ROLE_OR_MODE: SAFE+IDLE+T1+SafetyAdmin.", false);
        string bid = (explicitId ?? _bid.Text ?? "").Trim(); if (!CobotAxisProjection.IsSafeId(bid)) return Msg(_bm, "INVALID_BACKUP_ID", false);
        var res = _cli!.SendCommand("CREATE_CONTROLLER_BACKUP", new JsonObject { ["backup_id"] = bid }); if (!res.Ok) return Msg(_bm, $"{res.ErrorCode}: {res.Detail}", false);
        if (IpcCodec.TryReadControllerBackupCreated(res.Envelope?.Payload) is not { } dto) return Msg(_bm, "INVALID_BACKUP_PAYLOAD", false);
        _bs.RemoveAll(b => b.BackupId == dto.BackupId); _bs.Insert(0, dto);
        _bl.ItemsSource = _bs.Select(b => $"{b.BackupId} | Snap:{b.SnapshotSha256} | Man:{b.ManifestSha256}").ToList(); _bid.Text = dto.BackupId; _sha.Text = dto.ManifestSha256;
        return Msg(_bm, $"Created '{dto.BackupId}' (Snap:{dto.SnapshotSha256[..12]} Man:{dto.ManifestSha256[..12]}).", true);
    }

    public void PromptRestoreBackup()
    {
        if (!LiveOk(R.SafetyAdmin, null)) { CancelRes(); _bm.Text = "INSUFFICIENT_ROLE_OR_MODE: SAFE+IDLE+T1+SafetyAdmin."; return; }
        string bid = (_bid.Text ?? "").Trim(), sha = (_sha.Text ?? "").Trim().ToLowerInvariant();
        if (!CobotAxisProjection.IsSafeId(bid) || !DataFlywheelFormatter.IsValidSha256(sha)) { CancelRes(); _bm.Text = "INVALID_RESTORE_ARGS"; return; }
        _pBak = bid; _pSha = sha; _rt.Text = $"RESTORE ATOMIC BACKUP: {bid}\nManifest SHA-256: {sha}"; _chk.IsChecked = false; ConfirmRestoreButton.IsEnabled = false; _rc.IsVisible = true;
    }

    public async Task<bool> ExecuteRestoreWithPromptAsync(ITwoStepSafetyPrompt? ov = null)
    {
        if (_rBusy) return Msg(_bm, "Restore already in progress.", false);
        if (!LiveOk(R.SafetyAdmin, null)) return Msg(_bm, "Restore blocked: SAFE+IDLE+T1+SafetyAdmin.", false);
        string bid = (_bid.Text ?? "").Trim(), sha = (_sha.Text ?? "").Trim().ToLowerInvariant();
        if (!CobotAxisProjection.IsSafeId(bid) || !DataFlywheelFormatter.IsValidSha256(sha)) return Msg(_bm, "INVALID_RESTORE_ARGS", false);
        long ep = _cli!.SessionEpoch; _rBusy = true; ConfirmRestoreButton.IsEnabled = false;
        try
        {
            var req = new TwoStepSafetyPromptRequest("RESTORE_CONTROLLER_BACKUP", "Atomic Controller Backup Restore", $"Backup={bid} | ManifestSha256={sha}", R.SafetyAdmin, true, true);
            bool usePin = ov is null && _h.UsesDefaultSafetyPrompt;
            bool pinOk = _rc.IsVisible && _chk.IsChecked == true && bid == _pBak && sha == _pSha;
            var pr = ov ?? (!usePin ? _h.SafetyPrompt : pinOk ? new FailClosedTwoStepSafetyPrompt((_, _) => ValueTask.FromResult((true, true))) : _h.SafetyPrompt);
            var s = _cli.LastSnapshot; var lr = s.BurstStatus is { } bs ? HmiUserRoleMapper.FromWire(bs.UserRole) : _role;
            var v = await pr.RequestConfirmationAsync(req, s.OperatingMode, lr); if (!v.Approved || !v.OperatorConfirmedCheckmark) return Msg(_bm, $"Restore blocked: {v.Reason}", false);
            bool same = (_bid.Text ?? "").Trim() == bid && (_sha.Text ?? "").Trim().ToLowerInvariant() == sha;
            bool still = !usePin || (_rc.IsVisible && _chk.IsChecked == true && bid == _pBak && sha == _pSha);
            if (!LiveOk(R.SafetyAdmin, ep) || !same || !still) return Msg(_bm, "Restore aborted (TOCTOU).", false);
            var res = _cli.SendCommand("RESTORE_CONTROLLER_BACKUP", new JsonObject { ["backup_id"] = bid, ["expected_manifest_sha256"] = sha });
            if (!res.Ok) return Msg(_bm, $"{res.ErrorCode}: {res.Detail}", false);
            if (IpcCodec.TryReadControllerBackupRestored(res.Envelope?.Payload) is not { Restored: true } dto) return Msg(_bm, "RESTORE_FAILED_INVALID_ACK", false);
            CancelRes(); _ = _cli.PollNow(); BackupRestored?.Invoke(this, dto); return Msg(_bm, $"Restored '{dto.BackupId}' ({dto.SnapshotSha256[..16]}...).", true);
        }
        catch (Exception ex) { return Msg(_bm, $"Restore failed: {ex.Message}", false); }
        finally { _rBusy = false; ConfirmRestoreButton.IsEnabled = _rc.IsVisible && _chk.IsChecked == true && CanAdmin(); }
    }

    public static string FormatModelSummary(RobotCatalogItemInfo m) =>
        $"{m.DisplayName} ({m.ModelId}) — {m.NumJoints} DOF ({m.ArmDof} Arm + {m.ExtDof} Ext) [{string.Join(",", Enumerable.Range(0, Math.Clamp(m.NumJoints, 0, 11)).Select(i => (m.JointKindMask11 & (1u << i)) != 0 ? "LIN" : "REV"))}]";

    private static Button B(string n, string t, double w, Action a, IBrush? bg = null, IBrush? fg = null) => U.Btn(n, t, w, 48, a, bg, fg);
    private bool CanAdmin() => _cli is { IsConnected: true } && _safe && _idle && _mode == M.ManualT1 && _role == R.SafetyAdmin;
    private bool LiveOk(R minRole, long? ep)
    {
        if (_cli is not { IsConnected: true } || (ep is { } e && _cli.SessionEpoch != e)) return false;
        var ev = _cli.LastSafetyBanner; var s = _cli.LastSnapshot;
        if (ev.State != S.SafeReady || ev.MotionLocked || s.Freshness != ConnectionFreshnessState.ConnectedFresh || s.Status is not { Configured: true }) return false;
        if (!string.Equals(s.Status.RunnerState, "IDLE", StringComparison.OrdinalIgnoreCase) || RobotStatePopoverView.IsBurstOrJobActive(s.Status, s.BurstStatus)
            || (s.BurstStatus?.PostflowGasActive ?? false) || !CobotDaemonClient.IsArcOff(in s) || s.OperatingMode != M.ManualT1) return false;
        return (s.BurstStatus is { } bs ? HmiUserRoleMapper.FromWire(bs.UserRole) : _role) >= minRole;
    }
    private void CancelMod() { _mc.IsVisible = false; _pMod = ""; }
    private void CancelRes() { _rc.IsVisible = false; _pBak = ""; _pSha = ""; _chk.IsChecked = false; ConfirmRestoreButton.IsEnabled = false; }
    private static bool Msg(TextBlock tb, string t, bool ok) { tb.Text = t; return ok; }
    private static string TryStr(JsonObject o, string k, string def) => o[k] is JsonValue v && v.TryGetValue(out string? s) && s is not null ? s : def;
    private static int TryInt(JsonObject o, string k, int miss = -1) => !o.ContainsKey(k) ? miss
        : o[k] is JsonValue v ? (v.TryGetValue(out int i) ? i : v.TryGetValue(out long l) && l is >= int.MinValue and <= int.MaxValue ? (int)l : -1) : -1;
    private static uint TryUInt(JsonObject o, string k) => !o.ContainsKey(k) ? 0u : o[k] is not JsonValue v ? uint.MaxValue
        : v.TryGetValue(out uint u) ? u : v.TryGetValue(out int i) && i >= 0 ? (uint)i
        : v.TryGetValue(out long l) && l is >= 0 and <= uint.MaxValue ? (uint)l : v.TryGetValue(out ulong ul) && ul <= uint.MaxValue ? (uint)ul : uint.MaxValue;
    private static ScrollViewer Scroll(Control c) { c.Margin = new(16); return new ScrollViewer { Content = c }; }
}
