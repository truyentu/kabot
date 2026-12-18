using System.Text.Json.Nodes;
using Avalonia.Controls;
using Avalonia.Media;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Protocol;
using B = Avalonia.Controls.Button;
using DC = RobotHmi.Cobot.Bridge.CobotDaemonClient;
using FW = Avalonia.Media.FontWeight;
using KP = RobotHmi.Cobot.DesignSystem.TouchNumericKeypadDialog;
using M = RobotHmi.Protocol.CellOperatingMode;
using T = RobotHmi.Cobot.DesignSystem.PolyScopeXTokens;
using TB = Avalonia.Controls.TextBlock;
using U = RobotHmi.Cobot.Apps.ApplicationLauncherView;
using UR = RobotHmi.Abstractions.HmiUserRole;
using V = RobotHmi.Cobot.Apps.CommunicationIoValidation;

namespace RobotHmi.Cobot.Apps;

/// <summary>M6-03 (UP-07) Background Submit SPS.SUB &amp; M6-04 (UP-03) External PLC AUT_EXT Cell Control.</summary>
public sealed class SubmitAndAutExtView : M4AppViewBase
{
  public const string ErrShipping1025 = V.ErrShipping1025;
  private static readonly string[] R2P = ["USER_SAF", "PERI_RDY", "STOPMESS", "PRO_ACT", "PGNO_REQ"];
  private static readonly (string K, string L)[] P2R = [
    ("move_enable", "$MOVE__ENABLE"), ("drives_off_n", "$DRIVES__OFF__N"), ("drives_on", "$DRIVES__ON"),
    ("conf_mess", "$CONF__MESS"), ("pgno_valid", "$PGNO__VALID"), ("ext_start", "$EXT__START"), ("pgno_parity_bit", "PARITY")];
  private static readonly (string K, string T, string U, double Mn, double Mx, int D)[] Kps = [
    ("sps_ina", "In A", "pin", 1, 64, 1), ("sps_inb", "In B", "pin", 1, 64, 2), ("sps_out", "Target DO", "pin", 0, 64, 10),
    ("ae_me", "MoveEnable", "pin", 1, 4096, 10), ("ae_plen", "PGNO Len", "bits", 1, 16, 8),
    ("ae_pgno", "PGNO", "pgno", 1, 65535, 1), ("plc_pgno", "PLC PGNO", "bits", 0, 65535, 1)];

  private readonly Action? _onM;
  private readonly Dictionary<string, B> _bt = new(Ord), _kpB = new(Ord), _p2B = new(Ord);
  private readonly Dictionary<string, (Border Bx, TB Tb)> _r2 = new(Ord);
  private readonly Dictionary<string, int> _kv = new(Ord), _ki = new(Ord);
  private readonly Dictionary<string, bool> _p2 = new(Ord) { ["move_enable"] = true, ["drives_off_n"] = true };
  private readonly List<SubmitRuleDraft> _rs = [];
  private readonly List<AutExtAllowlistItem> _al = [new(1, "job_weld_01")];
  private readonly TB _sSum, _sCfl, _aSum, _aFlt;
  private readonly Border _sCflB, _aFltB;
  private int _sr = -1, _sa;
  private string _kpK = "";

  public Control SubmitPanel { get; }
  public Control AutExtPanel { get; }
  public IReadOnlyList<SubmitRuleDraft> SubmitRules => _rs;
  public IReadOnlyList<AutExtAllowlistItem> AutExtAllowlist => _al;
  public IReadOnlyDictionary<string, B> ActionButtons => _bt;
  public IReadOnlyDictionary<string, B> NumericFieldButtons => _kpB;
  public IReadOnlyDictionary<string, B> PlcInputButtons => _p2B;
  public IReadOnlyDictionary<string, Border> RobotToPlcLamps => _r2.ToDictionary(kv => kv.Key, kv => kv.Value.Bx, Ord);
  public ListBox SubmitRulesList { get; }
  public ListBox AllowlistList { get; }
  public TextBox RuleIdBox { get; }
  public TextBox AllowJobIdBox { get; }
  public ComboBox RuleOpCombo { get; }
  public ComboBox RuleStopModeCombo { get; }
  public CheckBox RuleConstValCheck { get; }
  public ComboBox PgnoTypeCombo { get; }
  public ComboBox PgnoParityCombo { get; }
  public CheckBox CheckMoveEnableBox { get; }
  public CheckBox AutExtEnableBox { get; }
  public bool IsConflictBannerVisible => _sCflB.IsVisible;
  public string DisplayedConflictBanner => _sCfl.Text ?? "";
  public string DisplayedSubmitSummary => _sSum.Text ?? "";
  public string DisplayedAutExtSummary => _aSum.Text ?? "";
  public bool IsAutExtFaultBannerVisible => _aFltB.IsVisible;
  public string DisplayedAutExtFault => _aFlt.Text ?? "";
  public bool CanConfigureSubmit => _fr && _md == M.ManualT1 && _rl >= UR.Expert && !_bz
    && _sn.Status?.RunnerState == "IDLE" && !(_sn.BurstStatus?.PostflowGasActive ?? false)
    && !(_sn.WeldState?.ArcOn ?? false) && !(_sn.WeldState?.ArcCmd ?? false)
    && _sn.Wave8 is not { LogbookCorrupt: true } && SafeOrSpsRec;
  public bool CanConfigureAutExt => CanWrite && _sn.Status?.RunnerState == "IDLE"
    && !(_sn.BurstStatus?.PostflowGasActive ?? false) && !(_sn.WeldState?.ArcOn ?? false) && !(_sn.WeldState?.ArcCmd ?? false);

  public SubmitAndAutExtView(DC? dc, Func<Window?> w, Func<bool> cl, Action? onMutated = null) : base(dc, w, cl, null, "Offline.")
  {
    _onM = onMutated;
    for (int i = 0; i < Kps.Length; i++)
    {
      var d = Kps[i]; _kv[d.K] = d.D; _ki[d.K] = i; string fk = d.K;
      _kpB[fk] = U.Btn("M6Kp_" + fk, d.T, 144, 48,
        () => { _kpK = fk; OpenKp(CreateKeypadForField(fk), kp => CommitKeypadResult(fk, kp), () => CanKp(fk)); },
        T.SurfaceBg, T.TextPrimary);
    }
    M4Ui.Ab(_bt, "M6_",
      ("sps_start", "Start", 112, 3, () => ControlSubmit("start")), ("sps_stop", "Stop", 112, 4, () => ControlSubmit("stop")),
      ("sps_desel", "Deselect", 112, 5, () => ControlSubmit("deselect")), ("sps_clr", "Clear Error", 116, 2, () => ControlSubmit("clear_error")),
      ("sps_add", "+ Add Rule", 112, 2, () => AddSubmitRuleFromUi()), ("sps_rm", "Remove", 96, 5, () => RemoveSelectedSubmitRule()),
      ("sps_apply", "Apply SPS", 136, 1, () => ApplySubmitRules()), ("ae_add", "+ Add", 96, 2, () => AddAllowlistFromUi()),
      ("ae_rm", "Remove", 96, 5, () => RemoveSelectedAllowlist()), ("ae_apply", "Apply AUT__EXT", 140, 1, () => ConfigureAutExtFromUi()),
      ("ae_step", "Step PLC I/O", 132, 2, () => StepAutExtPlcIoFromUi()));

    _sSum = U.Mono("SUBMIT: UNKNOWN (F058)", T.TextPrimary, 12); _sCfl = T.MakeText("", 12, Brushes.White, FW.Bold, true);
    _sCflB = U.Card(_sCfl, T.FaultRed, Brushes.White, vis: false); _sCflB.Name = "SubmitConflictBanner";
    RuleIdBox = U.Box("SpsRuleIdBox", "r1", 104, 32); RuleIdBox.Text = "r1";
    RuleOpCombo = Cmb("SpsRuleOpCombo", V.SubmitOps, 0, 176); RuleStopModeCombo = Cmb("SpsStopModeCombo", V.StopModes, 0, 172);
    RuleConstValCheck = Chk("SpsConstValCheck", "Const HI", false); SubmitRulesList = M4Ui.Lst("SubmitRulesList", 140, i => _sr = i);
    SubmitPanel = new ScrollViewer
    {
      Name = "SubmitPanelScroll",
      Content = U.Col(10,
        U.Card(U.Col(8, U.H("Background Submit (SPS.SUB)", 14), _sSum, _sCflB,
          Wp(_bt["sps_start"], _bt["sps_stop"], _bt["sps_desel"], _bt["sps_clr"]))),
        U.Card(U.Col(8, U.H("SPS.SUB Rules (Max 32 · 6 Ops)", 13),
          Wp(RuleIdBox, RuleOpCombo, _kpB["sps_ina"], _kpB["sps_inb"], _kpB["sps_out"], RuleConstValCheck, RuleStopModeCombo),
          Wp(_bt["sps_add"], _bt["sps_rm"], _bt["sps_apply"]), SubmitRulesList)))
    };

    _aSum = U.Mono("AUT_EXT: UNKNOWN (F058)", T.TextPrimary, 12); _aFlt = T.MakeText("", 12, Brushes.White, FW.Bold, true);
    _aFltB = U.Card(_aFlt, T.FaultRed, Brushes.White, vis: false); _aFltB.Name = "AutExtFaultBanner";
    WrapPanel r2w = new(), p2w = new();
    foreach (var k in R2P) { var (bx, tb) = V.MakeLamp(k); _r2[k] = (bx, tb); r2w.Children.Add(bx); }
    foreach (var (k, l) in P2R)
    {
      string pk = k; var b = U.Btn("P2R_" + k, l, 134, 48, () => TogglePlcInput(pk));
      b.Margin = new(0, 0, 6, 6); _p2B[k] = b; p2w.Children.Add(b);
    }
    PgnoTypeCombo = Cmb("AutExtPgnoTypeCombo", V.PgnoTypes, 0, 128); PgnoParityCombo = Cmb("AutExtPgnoParityCombo", V.PgnoParities, 1, 112);
    CheckMoveEnableBox = Chk("AutExtCheckMoveEnable", "Check $MOVE__ENABLE (blocks 1025)", true);
    AutExtEnableBox = Chk("AutExtEnableBox", "Enable AUT__EXT", true);
    AllowJobIdBox = U.Box("AutExtAllowJobBox", "job_weld_01", 168, 64); AllowJobIdBox.Text = "job_weld_01";
    AllowlistList = M4Ui.Lst("AutExtAllowlistBox", 120, i => _sa = i);
    AutExtPanel = new ScrollViewer
    {
      Name = "AutExtPanelScroll",
      Content = U.Col(10,
        U.Card(U.Col(8, U.H("External PLC (AUT_EXT) — 2-Way Handshake", 14), _aSum, _aFltB,
          T.MakeText("Robot -> PLC (Live Read-Only):", 11, T.TextMuted, FW.SemiBold), r2w,
          T.MakeText("PLC -> Robot (Diagnostic Step):", 11, T.TextMuted, FW.SemiBold), p2w, Wp(_kpB["plc_pgno"], _bt["ae_step"]))),
        U.Card(U.Col(8, U.H("AUT_EXT Config & Allowlist (Max 32 · Pin 1025 Blocked)", 13),
          Wp(_kpB["ae_me"], CheckMoveEnableBox, AutExtEnableBox, PgnoTypeCombo, _kpB["ae_plen"], PgnoParityCombo),
          Wp(_kpB["ae_pgno"], AllowJobIdBox, _bt["ae_add"], _bt["ae_rm"], _bt["ae_apply"]), AllowlistList)))
    };
    Rebuild(); RefreshUi();
  }

  public KP? CreateKeypadForField(string k) => _ki.TryGetValue(k, out int i) ? new(Kps[i].T, Kps[i].U, _kv[k], Kps[i].Mn, Kps[i].Mx) : null;
  public bool CommitKeypadResult(string k, KP? kp) => kp?.ConfirmedValue is { } v && _ki.TryGetValue(k, out int i) && Ord.Equals(kp.UnitLabel, Kps[i].U) && SetIntField(k, v);
  public bool SetIntField(string k, double v)
  {
    if (!_ki.TryGetValue(k, out int i) || !Fin(v) || v != Math.Floor(v) || v < Kps[i].Mn || v > Kps[i].Mx) return Err(Inv, $"invalid_{k}");
    _kv[k] = (int)v; Clr(); RefreshUi(); return true;
  }
  public int GetIntField(string k) => _kv.GetValueOrDefault(k);
  public void TogglePlcInput(string k) { if (_p2B.ContainsKey(k)) { _p2[k] = !_p2.GetValueOrDefault(k); RefreshUi(); } }
  public void SetPlcInput(string k, bool v) { if (_p2B.ContainsKey(k)) { _p2[k] = v; RefreshUi(); } }
  public void ApplyLiveState(SafetyBannerEvaluation ev, M md, UR rl, bool conn, in TelemetrySnapshotV11 sn)
  {
    if (!UpdateLive(ev, md, rl, conn, in sn) || (_kpK.Length > 0 && !CanKp(_kpK))) { _kpK = ""; CloseActiveKeypad(); }
    RefreshUi();
  }

  public bool AddSubmitRule(SubmitRuleDraft r)
  {
    if (_rs.Count >= 32) return Err(Inv, "max_32_submit_rules");
    if (!V.ValidateSingleSubmitRule(r, out var e)) return Err(Inv, e);
    if (_rs.Any(x => OrdI.Equals(x.RuleId, r.RuleId))) return Err(Inv, "duplicate_rule_id");
    _rs.Add(r); Rebuild(); return Ok($"Rule {r.RuleId} added.");
  }
  public bool AddSubmitRuleFromUi()
  {
    string op = RuleOpCombo.SelectedItem as string ?? "COPY_IN", sm = RuleStopModeCombo.SelectedItem as string ?? "NONE";
    string rid = (RuleIdBox.Text ?? "").Trim(); if (rid.Length == 0) rid = $"r{_rs.Count + 1}";
    int pin = op == "REQUEST_ROB_STOP" ? 0 : _kv["sps_out"];
    string esm = op == "REQUEST_ROB_STOP" ? (sm == "NONE" ? "RAMP_DOWN" : sm) : "NONE";
    bool cv = RuleConstValCheck.IsChecked == true;
    bool ok = AddSubmitRule(new(rid, op, _kv["sps_ina"], _kv["sps_inb"], pin, cv, esm, V.FormatRuleRaw(op, _kv["sps_ina"], _kv["sps_inb"], pin, cv, esm)));
    if (ok) RuleIdBox.Text = $"r{_rs.Count + 1}";
    return ok;
  }
  public bool RemoveSelectedSubmitRule()
  { if (_sr < 0 || _sr >= _rs.Count) return false; _rs.RemoveAt(_sr); _sr = Math.Min(_sr, _rs.Count - 1); Rebuild(); return Ok("Rule removed."); }

  public bool ApplySubmitRules(IReadOnlyList<SubmitRuleDraft>? ov = null, ulong? jobMask = null)
  {
    var ls = ov ?? _rs; if (!V.TryBuildSubmitRulesJson(ls, out var arr, out var e)) return Err(Inv, e);
    if (!CanConfigureSubmit) return GateSps();
    var pl = new JsonObject { ["rules"] = arr }; if (jobMask is { } jm) pl["robot_job_out_mask64"] = jm;
    if (!Cmd("CONFIGURE_SUBMIT_TASK", pl)) return false;
    Ok($"SPS.SUB configured ({ls.Count} rules)."); _onM?.Invoke(); return true;
  }

  public bool ControlSubmit(string action, ulong? dinMask = null, string? plcStop = null)
  {
    if (action is not ("start" or "stop" or "deselect" or "clear_error" or "step") || (action == "step" && dinMask is null)
      || (plcStop is not null && !V.StopModes.Contains(plcStop, Ord))) return Err(Inv, "invalid_submit_control_args");
    if (!_fr || _dc is null) return Err("DISCONNECTED");
    if (!SafeOrSpsRec || (action == "start" && _ev.MotionLocked)) return Err("SAFETY_MOTION_LOCKED", _ev.Reason);
    if (_sn.Wave8 is not { Configured: true }) return Err("NOT_READY", "wave8_state_unavailable");
    if (action == "start" && _sn.Wave8.SubmitHasConflict) return Err("PREFLIGHT_FAILED", "submit_output_conflict");
    if (action == "start" && _sn.Wave8.SubmitState == "ERROR_STATE") return Err("PREFLIGHT_FAILED", "submit_cannot_start_in_error_state");
    if (action is "deselect" or "clear_error" && !CanConfigureSubmit) return GateSps();
    var pl = new JsonObject { ["action"] = action };
    if (dinMask is { } dm) pl["digital_in_mask64"] = dm;
    if (plcStop is not null) pl["plc_stop_req"] = plcStop;
    if (!Cmd("CONTROL_SUBMIT_STATE", pl)) return false;
    Ok($"SPS.SUB {action} ok."); _onM?.Invoke(); return true;
  }

  public bool AddAllowlistEntry(int pgno, string jobId)
  {
    jobId = (jobId ?? "").Trim(); if (_al.Count >= 32) return Err(Inv, "max_32_allowlist");
    if (pgno is < 1 or > 65535 || !ScanSupervisionFormatter.IsSafeNonBaseId(jobId, true)) return Err(Inv, "invalid_allowlist_slot");
    if (_al.Any(x => x.Pgno == pgno)) return Err(Inv, "duplicate_pgno");
    _al.Add(new(pgno, jobId)); Rebuild(); return Ok($"Allowlist PGNO={pgno} -> {jobId}.");
  }
  public bool AddAllowlistFromUi() => AddAllowlistEntry(_kv["ae_pgno"], AllowJobIdBox.Text ?? "");
  public bool RemoveSelectedAllowlist()
  { if (_sa < 0 || _sa >= _al.Count) return false; _al.RemoveAt(_sa); _sa = Math.Min(_sa, _al.Count - 1); Rebuild(); return Ok("Allowlist slot removed."); }
  public bool ConfigureAutExtFromUi() => ConfigureAutExt(_kv["ae_me"], CheckMoveEnableBox.IsChecked == true, AutExtEnableBox.IsChecked == true,
    PgnoTypeCombo.SelectedItem as string ?? "BINARY", _kv["ae_plen"], PgnoParityCombo.SelectedItem as string ?? "EVEN", _al);

  public bool ConfigureAutExt(int meIdx, bool chkMe, bool en, string pType, int pLen, string pPar, IReadOnlyList<AutExtAllowlistItem> allow)
  {
    if (!V.ValidateAutExtClient(meIdx, chkMe, en, pType, pLen, pPar, allow, out var c, out var d, out var arr)) return Err(c, d);
    if (!GateAutExt()) return false;
    if (!Cmd("CONFIGURE_AUT_EXT_CELL", V.BuildAutExtPayload(en, meIdx, chkMe, pType, pLen, pPar, arr!))) return false;
    Ok($"AUT_EXT configured ({allow.Count} allowlist)."); _onM?.Invoke(); return true;
  }

  public bool StepAutExtPlcIoFromUi() => StepAutExtPlcIo(_p2.GetValueOrDefault("move_enable"), _p2.GetValueOrDefault("drives_off_n"),
    _p2.GetValueOrDefault("drives_on"), _p2.GetValueOrDefault("conf_mess"), _p2.GetValueOrDefault("pgno_valid"),
    _p2.GetValueOrDefault("ext_start"), _kv["plc_pgno"], _p2.GetValueOrDefault("pgno_parity_bit"));

  public bool StepAutExtPlcIo(bool me, bool doff, bool don, bool cm, bool pv, bool es, int bits, bool par = false)
  {
    if (bits is < 0 or > 65535) return Err(Inv, "invalid_pgno_bits");
    if (!_fr || _dc is null) return Err("DISCONNECTED");
    if (es && (_ev.State != SafetyBannerState.SafeReady || _ev.MotionLocked || V.IsWave8Blocked(_sn.Wave8))) return Err("SAFETY_MOTION_LOCKED", "ext_start_blocked");
    if (es && (_bz || (_sn.BurstStatus?.PostflowGasActive ?? false) || (_sn.WeldState?.ArcOn ?? false))) return Err("BUSY", "burst_program_active");
    if (!Cmd("STEP_AUT_EXT_PLC_IO", V.BuildPlcStepPayload(me, doff, don, cm, pv, es, bits, par))) return false;
    Ok($"PLC I/O stepped (PGNO={bits})."); _onM?.Invoke(); return true;
  }

  private static ComboBox Cmb(string n, string[] it, int s, double w) => new() { Name = n, ItemsSource = it, SelectedIndex = s, MinHeight = 48, Width = w };
  private static CheckBox Chk(string n, string c, bool v) => new() { Name = n, Content = c, IsChecked = v, MinHeight = 44 };
  private bool CanKp(string k) => k == "plc_pgno" ? _fr : k.StartsWith("sps_", SC) ? CanConfigureSubmit : CanConfigureAutExt;
  private bool SafeOrSpsRec => _sn.IoState is { Configured: true, EstopActive: false, DriveFaultPinActive: false }
    && ((_ev.State == SafetyBannerState.SafeReady && !_ev.MotionLocked) || _ev.Reason is "SUBMIT_OUT_CONFLICT" or "SUBMIT_ROB_STOP");
  private bool GateSps() => !_fr || _dc is null ? Err("DISCONNECTED") : !SafeOrSpsRec ? Err("SAFETY_MOTION_LOCKED", _ev.Reason)
    : _md != M.ManualT1 ? Err("MODE_FORBIDDEN", "submit_config_requires_manual_t1") : _rl < UR.Expert ? Err("INSUFFICIENT_ROLE")
    : _sn.Wave8 is { LogbookCorrupt: true } ? Err("IO_ERROR", "corrupt_structured_logbook") : Err("BUSY", "submit_requires_idle");
  private bool GateAutExt() => !_fr || _dc is null ? Err("DISCONNECTED")
    : (_ev.State != SafetyBannerState.SafeReady || _ev.MotionLocked) ? Err("SAFETY_MOTION_LOCKED", _ev.Reason)
    : _md != M.ManualT1 ? Err("MODE_FORBIDDEN", "command_requires_manual_t1") : _rl < UR.Expert ? Err("INSUFFICIENT_ROLE")
    : !CanConfigureAutExt ? Err("BUSY", "cell_or_postflow_active") : true;
  private void Rebuild()
  {
    SubmitRulesList.ItemsSource = _rs.Select(r => $"{r.RuleId} | {r.Op} | IN({r.InA},{r.InB})->DO[{r.TargetOutPin}] | {r.StopMode}").ToList();
    AllowlistList.ItemsSource = _al.Select(a => $"PGNO {a.Pgno} -> {a.JobId}").ToList();
  }

  private void RefreshUi()
  {
    var w8 = _fr ? _sn.Wave8 : null; var w7 = _fr ? _sn.Wave7 : null;
    bool safe = _fr && _ev.State == SafetyBannerState.SafeReady && !_ev.MotionLocked, cfl = w8 is { Configured: true, SubmitHasConflict: true };
    _sSum.Text = V.FormatSubmitSummary(w8); _sCflB.IsVisible = cfl;
    _sCfl.Text = cfl ? $"⚠ SPS.SUB $OUT CONFLICT: {V.FormatPinList(w8!.SubmitConflictMask64)} — Start blocked." : "";
    _bt["sps_start"].IsEnabled = safe && w8 is { Configured: true, SubmitHasConflict: false } && w8.SubmitState != "ERROR_STATE";
    _bt["sps_stop"].IsEnabled = _fr && SafeOrSpsRec && w8 is { Configured: true };
    En(CanConfigureSubmit, _bt["sps_desel"], _bt["sps_clr"], _bt["sps_add"], _bt["sps_rm"], _bt["sps_apply"], RuleIdBox, RuleOpCombo, RuleStopModeCombo, RuleConstValCheck);
    En(CanConfigureAutExt, _bt["ae_add"], _bt["ae_rm"], _bt["ae_apply"], PgnoTypeCombo, PgnoParityCombo, CheckMoveEnableBox, AutExtEnableBox, AllowJobIdBox);
    _bt["ae_step"].IsEnabled = _fr;
    foreach (var d in Kps) { _kpB[d.K].Content = $"{d.T}: {_kv[d.K]} ✎"; _kpB[d.K].IsEnabled = CanKp(d.K); }
    foreach (var (k, l) in P2R) { bool on = _p2.GetValueOrDefault(k); _p2B[k].Content = $"{l}: {(on ? "1" : "0")}"; M4Ui.Sel(_p2B[k], on); _p2B[k].IsEnabled = _fr; }
    _aSum.Text = V.FormatAutExtSummary(w7);
    bool af = w7 is { Configured: true } && !Ord.Equals(w7.AutExtFaultCode, "NONE");
    _aFltB.IsVisible = af; _aFlt.Text = af ? $"⚠ AUT_EXT FAULT: {w7!.AutExtFaultCode}" : "";
    V.PaintAllR2P(_r2, w7);
  }
}
