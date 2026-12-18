using System.Text.Json.Nodes;
using Avalonia.Controls;
using Avalonia.Media;
using RobotHmi.Abstractions;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.Shell;
using RobotHmi.Protocol;
using B = Avalonia.Controls.Button;
using DC = RobotHmi.Cobot.Bridge.CobotDaemonClient;
using FW = Avalonia.Media.FontWeight;
using M = RobotHmi.Protocol.CellOperatingMode;
using T = RobotHmi.Cobot.DesignSystem.PolyScopeXTokens;
using TB = Avalonia.Controls.TextBlock;
using U = RobotHmi.Cobot.Apps.ApplicationLauncherView;
using UR = RobotHmi.Abstractions.HmiUserRole;

namespace RobotHmi.Cobot.Apps;

public sealed record SubmitRuleDraft(
  string RuleId, string Op, int InA, int InB, int TargetOutPin, bool ConstVal, string StopMode, string RawStatement);
public sealed record AutExtAllowlistItem(int Pgno, string JobId);

/// <summary>Pure client-side validators and payload builders for M6-03 SPS.SUB and M6-04 AUT_EXT.</summary>
public static class CommunicationIoValidation
{
  public const string ErrShipping1025 = "SHIPPING_1025_MOVE_ENABLE_BLOCKED";
  public static readonly string[] SubmitOps = ["COPY_IN", "NOT_IN", "AND_IN", "OR_IN", "SET_CONST", "REQUEST_ROB_STOP"];
  public static readonly string[] StopModes = ["NONE", "RAMP_DOWN", "PATH_MAINTAINING"];
  public static readonly string[] PgnoTypes = ["BINARY", "BCD", "ONE_OF_N"], PgnoParities = ["NONE", "EVEN", "ODD"];
  internal static readonly IBrush LampOkBg = T.Brush(0xDC, 0xFC, 0xE7);

  public static bool ValidateAutExtClient(
    int moveEnableIdx, bool checkMoveEnable, bool autExtEnabled, string? pgnoType, int pgnoLength, string? pgnoParity,
    IReadOnlyList<AutExtAllowlistItem>? allowlist, out string errorCode, out string detail, out JsonArray? arr)
  {
    arr = null;
    if (checkMoveEnable && moveEnableIdx == 1025)
    { errorCode = ErrShipping1025; detail = "Pin 1025 (always-TRUE shipping pin) is forbidden in AUT_EXT."; return false; }
    if (allowlist is null || allowlist.Count > 32 || (autExtEnabled && allowlist.Count == 0))
    { errorCode = "INVALID_PAYLOAD"; detail = "invalid_allowlist"; return false; }
    HashSet<int> seen = []; JsonArray ja = new();
    foreach (var it in allowlist)
    {
      if (it.Pgno is < 1 or > 65535 || !seen.Add(it.Pgno) || !ScanSupervisionFormatter.IsSafeNonBaseId(it.JobId, true))
      { errorCode = "INVALID_PAYLOAD"; detail = "invalid_or_duplicate_allowlist_slot"; return false; }
      ja.Add(new JsonObject { ["pgno"] = it.Pgno, ["job_id"] = it.JobId });
    }
    if (!Wave7CellSplineSupervisionFormatter.IsValidAutExtArgs(
        null, autExtEnabled, moveEnableIdx, checkMoveEnable, pgnoType, pgnoLength, pgnoParity, ja))
    { errorCode = "INVALID_PAYLOAD"; detail = "invalid_aut_ext_args"; return false; }
    arr = ja; errorCode = detail = ""; return true;
  }

  public static bool ValidateSingleSubmitRule(SubmitRuleDraft r, out string err)
  {
    if (!ScanSupervisionFormatter.IsSafeNonBaseId(r.RuleId, true)) { err = "invalid_rule_id"; return false; }
    if (!Wave8SupervisionFormatter.IsSafeText(r.RawStatement, 256)) { err = "invalid_raw_statement"; return false; }
    if (!SubmitOps.Contains(r.Op, M4Ui.Ord)) { err = "invalid_submit_op"; return false; }
    if (r.InA is < 0 or > 64 || r.InB is < 0 or > 64 || !StopModes.Contains(r.StopMode, M4Ui.Ord))
    { err = "invalid_submit_pins_or_stop_mode"; return false; }
    if (r.Op is "COPY_IN" or "NOT_IN" or "AND_IN" or "OR_IN" or "REQUEST_ROB_STOP" && r.InA is < 1 or > 64)
    { err = "invalid_in_a_pin"; return false; }
    if (r.Op is "AND_IN" or "OR_IN" && r.InB is < 1 or > 64) { err = "invalid_in_b_pin"; return false; }
    if (r.Op == "REQUEST_ROB_STOP")
    { if (r.TargetOutPin != 0 || r.StopMode == "NONE") { err = "invalid_rob_stop_rule"; return false; } }
    else if (r.TargetOutPin is < 1 or > 64) { err = "invalid_target_out_pin"; return false; }
    err = ""; return true;
  }

  public static bool TryBuildSubmitRulesJson(IReadOnlyList<SubmitRuleDraft>? list, out JsonArray arr, out string err)
  {
    arr = new JsonArray();
    if (list is null || list.Count > 32) { err = "invalid_submit_rule_count"; return false; }
    foreach (var r in list)
    {
      if (!ValidateSingleSubmitRule(r, out err)) return false;
      arr.Add(new JsonObject
      {
        ["rule_id"] = r.RuleId, ["raw_statement"] = r.RawStatement, ["op"] = r.Op, ["in_a"] = r.InA,
        ["in_b"] = r.InB, ["target_out_pin"] = r.TargetOutPin, ["const_val"] = r.ConstVal, ["stop_mode"] = r.StopMode
      });
    }
    if (!Wave8SupervisionFormatter.IsValidSubmitRules(arr)) { err = "invalid_submit_rules"; return false; }
    err = ""; return true;
  }

  public static bool IsWave8Blocked(Wave8CellOpsStateDto? w) =>
    w is { LogbookCorrupt: true } or { RobStopLatched: true } or { SubmitHasConflict: true }
      or { BeadRejectLatched: true } or { HasBeadProposal: true }
    || w is { Cia402Armed: true, Cia402OperationEnabled: false };

  public static string FormatPinList(ulong mask)
  {
    List<string> pins = [];
    for (int p = 1; p <= 64; p++) if (((mask >> (p - 1)) & 1UL) != 0UL) pins.Add($"DO[{p}]");
    return pins.Count > 0 ? string.Join(", ", pins) : "NONE";
  }

  internal static JsonObject BuildAutExtPayload(bool en, int meIdx, bool chkMe, string pType, int pLen, string pPar, JsonArray allow) => new()
  {
    ["aut_ext_enabled"] = en, ["move_enable_input_index"] = meIdx, ["check_move_enable"] = chkMe,
    ["pgno_type"] = pType, ["pgno_length"] = pLen, ["pgno_parity"] = pPar, ["allowlist"] = allow
  };

  internal static JsonObject BuildPlcStepPayload(bool me, bool doff, bool don, bool cm, bool pv, bool es, int bits, bool par) => new()
  {
    ["move_enable"] = me, ["drives_off_n"] = doff, ["drives_on"] = don, ["conf_mess"] = cm,
    ["pgno_valid"] = pv, ["ext_start"] = es, ["pgno_bits"] = bits, ["pgno_parity_bit"] = par
  };

  internal static (Border Bx, TB Tb) MakeLamp(string key)
  {
    var tb = U.Mono($"${key}\n—", T.TextPrimary, 11); tb.TextAlignment = TextAlignment.Center;
    var bx = U.Card(tb, T.SurfaceBg, T.BorderLine, 122); bx.Name = "R2PLamp_" + key; bx.MinHeight = 50; bx.Margin = new(0, 0, 6, 6);
    return (bx, tb);
  }

  internal static string FormatRuleRaw(string op, int inA, int inB, int pin, bool cv, string stopMode) =>
    op == "REQUEST_ROB_STOP" ? $"ROB_STOP({stopMode}) IF $IN[{inA}]" : $"$OUT[{pin}]={op}($IN[{inA}],$IN[{inB}],{cv})";

  internal static string FormatSubmitSummary(Wave8CellOpsStateDto? w8) => w8 is { Configured: true }
    ? $"State: {w8.SubmitState} | Rules: {w8.SubmitRuleCount}/32 | Cycles: {w8.SubmitCycleCount} | RobStop: {(w8.RobStopLatched ? w8.LatchedStopMode : "NO")}"
    : "SUBMIT: UNKNOWN (OFFLINE / STALE)";

  internal static string FormatAutExtSummary(Wave7CellSplineStateDto? w7) => w7 is { Configured: true }
    ? $"Enabled: {(w7.AutExtEnabled ? "YES" : "NO")} | Config: {(w7.AutExtConfigured ? "OK" : "NO")} | PGNO: {w7.DecodedPgno} | Job: {(w7.SelectedJobId.Length > 0 ? w7.SelectedJobId : "—")} | Fault: {w7.AutExtFaultCode}"
    : "AUT_EXT: UNKNOWN (OFFLINE / STALE)";

  internal static void PaintAllR2P(Dictionary<string, (Border Bx, TB Tb)> r2, Wave7CellSplineStateDto? w7)
  {
    bool ok = w7 is { Configured: true };
    PaintLamp(r2["USER_SAF"].Bx, r2["USER_SAF"].Tb, "USER_SAF", ok ? w7!.UserSafClosed : null, false, true);
    PaintLamp(r2["PERI_RDY"].Bx, r2["PERI_RDY"].Tb, "PERI_RDY", ok ? w7!.PeriRdy : null, false, false);
    PaintLamp(r2["STOPMESS"].Bx, r2["STOPMESS"].Tb, "STOPMESS", ok ? w7!.Stopmess : null, true, true);
    PaintLamp(r2["PRO_ACT"].Bx, r2["PRO_ACT"].Tb, "PRO_ACT", ok ? w7!.ProAct : null, false, false);
    PaintLamp(r2["PGNO_REQ"].Bx, r2["PGNO_REQ"].Tb, "PGNO_REQ", ok ? w7!.PgnoReq : null, false, false);
  }

  internal static void PaintLamp(Border bx, TB tb, string key, bool? value, bool invert = false, bool faultWhenBad = true)
  {
    if (value is not { } b)
    { tb.Text = $"${key}\n—"; bx.Background = T.SurfaceBg; bx.BorderBrush = T.BorderLine; tb.Foreground = T.TextMuted; return; }
    bool activeOk = invert ? !b : b;
    bool red = !activeOk && faultWhenBad;
    tb.Text = $"${key}\n{(b ? "HIGH (1)" : "LOW (0)")}";
    bx.Background = activeOk ? LampOkBg : red ? T.ErrorTint : T.SubtleBg;
    bx.BorderBrush = activeOk ? T.SafeGreen : red ? T.FaultRed : T.BorderLine;
    tb.Foreground = activeOk ? T.SafeGreen : red ? T.FaultRed : T.TextMuted;
  }
}

/// <summary>CI-U8 Communication I/O Host: pinned 100% Read-Only M6-02 Safety I/O + M6-01 Digital I/O + M6-03 SPS.SUB + M6-04 AUT_EXT.</summary>
public sealed class CommunicationIoView : UserControl
{
  private const string RouteComm = "cobot/communication";
  private static readonly IBrush SafeYellowBg = T.Brush(0xFE, 0xF0, 0x8A), SafeYellowBr = T.Brush(0xCA, 0x8A, 0x04), SafeYellowFg = T.Brush(0x71, 0x3F, 0x12);
  private static readonly IBrush TripRedBg = T.Brush(0xFE, 0xE2, 0xE2), TripRedBr = T.Brush(0xDC, 0x26, 0x26), TripRedFg = T.FaultRed;
  private static readonly (string K, string Title)[] SafetyCardDefs = [
    ("HardwareEstop", "Hardware E-Stop"), ("UserSaf", "User Safeguard ($USER_SAF)"),
    ("DriveFaultPin", "Drive Fault Pin (HW)"), ("DriveFaultLatched", "Drive Fault Latched"),
    ("DriveRunning", "Drive Running"), ("SafetyVerdict", "SafetyShield Verdict"),
    ("ViolationCode", "ViolationCode (0..14)"), ("Cia402Status", "CiA-402 Statusword")];

  private readonly DC? _dc; private readonly Func<Window?> _win; private readonly Func<bool> _cl;
  private readonly int[] _pollFlag = [0];
  private readonly Dictionary<string, (Border Card, TB Value)> _safeCards = new(M4Ui.Ord);
  private readonly B[] _tabBtns = new B[3]; private readonly B _refBtn;
  private readonly ContentControl _subHost = new() { Name = "CommIoSubHost" };
  private readonly TB _statusBar, _errorBar; private long _lastPollMs, _bankGen; private bool _fr;

  public int ActiveSubTab { get; private set; }
  public Border SafetyInterlockPanel { get; }
  public DigitalIoBankGrid DigitalIoGrid { get; }
  public SubmitAndAutExtView SubmitAutExt { get; }
  public IReadOnlyDictionary<string, Border> SafetyCards => _safeCards.ToDictionary(kv => kv.Key, kv => kv.Value.Card, M4Ui.Ord);
  public IReadOnlyList<B> SubTabButtons => _tabBtns; public B RefreshButton => _refBtn;
  public string DisplayedStatus => _statusBar.Text ?? ""; public string DisplayedError => _errorBar.Text ?? "";

  public CommunicationIoView(DC? dc, Func<Window?> win, Func<bool> cl)
  {
    _dc = dc; _win = win; _cl = cl; Margin = new(10);
    DigitalIoGrid = new DigitalIoBankGrid(dc, OnChildMutated);
    SubmitAutExt = new SubmitAndAutExtView(dc, win, cl, OnChildMutated);

    // M6-02 Safety Configurable I/O & Cell Interlock Status Panel — 100% READ-ONLY (zero write controls).
    WrapPanel sWrap = new();
    foreach (var (k, title) in SafetyCardDefs)
    {
      var val = U.Mono("UNKNOWN", SafeYellowFg, 12);
      var card = new Border
      {
        Name = "SafetyRoCard_" + k, MinWidth = 124, MinHeight = 46, Margin = new(0, 0, 5, 4), Padding = new(6, 4),
        Background = SafeYellowBg, BorderBrush = SafeYellowBr, BorderThickness = new(1.5), CornerRadius = new(8),
        Child = U.Col(2, T.MakeText(title, 10, SafeYellowFg, FW.SemiBold), val)
      };
      _safeCards[k] = (card, val); sWrap.Children.Add(card);
    }
    SafetyInterlockPanel = new Border
    {
      Name = "SafetyConfigurableIoPanel", Background = T.Brush(0xFE, 0xFB, 0xE8), BorderBrush = SafeYellowBr,
      BorderThickness = new(2), CornerRadius = new(10), Padding = new(8),
      Child = U.Col(4, T.MakeText("SAFETY CONFIGURABLE I/O & CELL INTERLOCKS — READ-ONLY HARDWARE STATUS (0 WRITE CONTROLS)", 11, SafeYellowFg, FW.Bold, true), sWrap)
    };

    _tabBtns[0] = U.Btn("CommTab_Io", "Digital I/O (64-ch)", 152, 48, () => SelectSubTab(0));
    _tabBtns[1] = U.Btn("CommTab_Submit", "Submit (SPS.SUB)", 152, 48, () => SelectSubTab(1));
    _tabBtns[2] = U.Btn("CommTab_AutExt", "External PLC (AUT__EXT)", 176, 48, () => SelectSubTab(2));
    _refBtn = U.Btn("CommRefreshBtn", "Refresh I/O", 112, 48, RefreshFromDaemonBg);
    _statusBar = T.MakeText("Offline — Safety & I/O unknown (F058).", 11, T.TextMuted, FW.SemiBold, true);
    _errorBar = T.MakeText("", 11, T.FaultRed, FW.Bold, true);
    var tabs = new WrapPanel();
    foreach (var tb in new[] { _tabBtns[0], _tabBtns[1], _tabBtns[2], _refBtn }) { tb.Margin = new(0, 0, 8, 4); tabs.Children.Add(tb); }
    Content = U.DockEnd(U.Col(6, SafetyInterlockPanel, tabs, _statusBar, _errorBar), _subHost, Dock.Top);
    SelectSubTab(0);
  }

  public void SelectSubTab(int index)
  {
    ActiveSubTab = Math.Clamp(index, 0, 2);
    _subHost.Content = ActiveSubTab switch { 1 => SubmitAutExt.SubmitPanel, 2 => SubmitAutExt.AutExtPanel, _ => DigitalIoGrid };
    for (int i = 0; i < _tabBtns.Length; i++) M4Ui.Sel(_tabBtns[i], i == ActiveSubTab);
    SyncMessages();
  }

  public string GetSafetyCardText(string key) => _safeCards.TryGetValue(key, out var c) ? (c.Value.Text ?? "") : "";

  public void ApplyLiveState(SafetyBannerEvaluation ev, M mode, UR role, bool conn, in TelemetrySnapshotV11 sn)
  {
    _fr = M4Ui.IsFresh(conn, ev, in sn);
    ulong cflMask = _fr && sn.Wave8 is { Configured: true, SubmitHasConflict: true } ? sn.Wave8.SubmitConflictMask64 : 0UL;
    _tabBtns[0].Content = cflMask != 0UL ? "Digital I/O (64-ch) [!]" : "Digital I/O (64-ch)";
    DigitalIoGrid.ApplyLiveState(ev, mode, role, conn, in sn, cflMask);
    SubmitAutExt.ApplyLiveState(ev, mode, role, conn, in sn);
    UpdateSafetyCards(in sn); SyncMessages();
    if (_fr && _win() is OmniCoreMainWindow ow && ow.ActiveMainTab == PolyScopeMainTab.Application && ow.ShellHost.ActiveRouteId == RouteComm)
    {
      long now = Environment.TickCount64;
      if (now - _lastPollMs >= 750) { _lastPollMs = now; RefreshFromDaemonBg(); }
    }
  }

  public void RefreshFromDaemonBg()
  {
    _lastPollMs = Environment.TickCount64;
    long gen = Interlocked.Read(ref _bankGen);
    M4Ui.PollBg(_dc, _pollFlag, _cl, () => M4Ui.Rd(_dc!, "GET_DIGITAL_IO_BANK", IpcCodec.TryReadDigitalIoBank), b =>
    { if (!_fr || Interlocked.Read(ref _bankGen) != gen) return; DigitalIoGrid.ApplyBank(b); SyncMessages(); });
  }

  public bool RefreshFromDaemon()
  {
    if (!_fr || _dc is not { IsConnected: true }) return false;
    _lastPollMs = Environment.TickCount64;
    Interlocked.Increment(ref _bankGen);
    var b = M4Ui.Rd(_dc, "GET_DIGITAL_IO_BANK", IpcCodec.TryReadDigitalIoBank);
    if (b is null) return false;
    DigitalIoGrid.ApplyBank(b); SyncMessages(); return true;
  }

  public void CloseActiveKeypad() => SubmitAutExt.CloseActiveKeypad();
  private void OnChildMutated()
  {
    Interlocked.Increment(ref _bankGen);
    if (_dc is { IsConnected: true }) { _ = _dc.PollNow(); _ = RefreshFromDaemon(); }
    SyncMessages();
  }
  private void SyncMessages() { _statusBar.Text = ActiveSubTab == 0 ? DigitalIoGrid.DisplayedStatus : SubmitAutExt.DisplayedStatus; _errorBar.Text = ActiveSubTab == 0 ? DigitalIoGrid.DisplayedError : SubmitAutExt.DisplayedError; }

  private void UpdateSafetyCards(in TelemetrySnapshotV11 sn)
  {
    void Set(string k, string txt, bool known, bool tripped)
    {
      var (card, val) = _safeCards[k]; val.Text = known ? txt : "UNKNOWN";
      card.Background = !known ? T.SubtleBg : tripped ? TripRedBg : SafeYellowBg;
      card.BorderBrush = !known ? T.BorderLine : tripped ? TripRedBr : SafeYellowBr;
      val.Foreground = !known ? T.TextMuted : tripped ? TripRedFg : SafeYellowFg;
    }
    var io = _fr ? sn.IoState : null; var w7 = _fr ? sn.Wave7 : null; var w8 = _fr ? sn.Wave8 : null;
    bool hasIo = io is { Configured: true }, hasW7 = w7 is { Configured: true }, hasW8 = w8 is { Configured: true };
    Set("HardwareEstop", hasIo && io!.EstopActive ? "TRIPPED" : "CLEAR", hasIo, hasIo && io!.EstopActive);
    Set("UserSaf", hasW7 && !w7!.UserSafClosed ? "OPEN!" : "CLOSED", hasW7, hasW7 && !w7!.UserSafClosed);
    Set("DriveFaultPin", hasIo && io!.DriveFaultPinActive ? "ACTIVE (HW)" : "CLEAR", hasIo, hasIo && io!.DriveFaultPinActive);
    bool latched = (hasIo && io!.DriveFaultLatched) || (hasW8 && w8!.Cia402FaultLatched);
    Set("DriveFaultLatched", latched ? "LATCHED" : "CLEAR", hasIo || hasW8, latched);
    Set("DriveRunning", hasIo && io!.DriveRunning ? "RUNNING" : "STOPPED", hasIo, false);
    string verd = hasIo && !M4Ui.Emp(io!.SafetyVerdict) ? io.SafetyVerdict : "UNKNOWN";
    Set("SafetyVerdict", verd, hasIo && verd != "UNKNOWN", hasIo && verd is not "ACCEPT");
    Set("ViolationCode", hasIo ? io!.ViolationCode.ToString() : "UNKNOWN", hasIo, hasIo && io!.ViolationCode > 0);
    string cia = hasW8 ? M4Ui.F($"0x{w8!.Cia402Statusword:X4} ({w8.Cia402State})") : "UNKNOWN";
    Set("Cia402Status", cia, hasW8, hasW8 && (w8!.Cia402FaultLatched || (w8.Cia402Armed && !w8.Cia402OperationEnabled)));
  }
}
