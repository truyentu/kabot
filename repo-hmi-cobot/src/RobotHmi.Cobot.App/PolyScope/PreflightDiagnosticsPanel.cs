using System.Globalization; using System.Text.Json.Nodes;
using Avalonia.Controls; using Avalonia.Media;
using RobotHmi.Abstractions; using RobotHmi.Cobot.Apps; using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.DesignSystem; using RobotHmi.Cobot.Shell; using RobotHmi.Protocol;
namespace RobotHmi.Cobot.PolyScope;
using B = Avalonia.Controls.Button; using FW = Avalonia.Media.FontWeight; using M = CellOperatingMode;
using PI = PreflightDiagnosticItem; using PR = SkillFlowPreflightRules; using SB = SafetyBannerEvaluation;
using SS = SafetyBannerState; using T = PolyScopeXTokens; using TS = TelemetrySnapshotV11; using U = ApplicationLauncherView;

public enum BurstCompileState { Uncompiled, CompiledOk, ModifiedRecompileRequired, CompileError }
public sealed record PreflightDiagnosticItem(string Stage, string Code, int LineNo, string Message, string NodeId = "");
public readonly record struct BstepGateEvaluation(bool Permitted, string RejectCode, string Detail);

public sealed class PreflightDiagnosticsPanel : UserControl {
  private const string Pf = "Preflight P1–P6: ";
  public static string[] StageOrder => PR.StageOrder;
  internal static readonly (IBrush Bg, IBrush Fg)[] Tones =
    [(T.SubtleBg, T.TextMuted), (T.Brush(0xDC, 0xFC, 0xE7), T.SafeGreen), (T.AmberTint, T.AmberText), (T.ErrorTint, T.FaultRed)];
  private readonly Dictionary<string, Border> _bg = new(StringComparer.Ordinal);
  private readonly List<PI> _it = [];
  private readonly StackPanel _ls = new() { Spacing = 4 };
  private readonly ScrollViewer _sc;
  private readonly TextBlock _hd = T.MakeText(Pf + "Idle", 11, T.TextMuted, FW.SemiBold, true);
  public IReadOnlyDictionary<string, Border> StageBadges => _bg;
  public IReadOnlyList<PI> Diagnostics => _it;
  public IReadOnlyList<B> DiagnosticButtons => [.. _ls.Children.OfType<B>()];
  public string FailedStage { get; private set; } = "";
  public string StatusSummary => _hd.Text ?? "";
  public event EventHandler<PI>? DiagnosticJumpRequested;
  public PreflightDiagnosticsPanel() {
    _sc = new() { MaxHeight = 96, IsVisible = false, Content = _ls };
    var c = U.Card(U.Col(4, _hd, CommandsToolboxModal.BuildPreflightBadges(_bg), _sc));
    c.Padding = new(8, 5); Content = c;
  }
  public static string ClassifyPreflightStage(string? code) => PR.ClassifyStage(code);
  public static bool TryParseDiagnosticDetail(string? errCode, string? detail, out PI item) => PR.TryParseDiagnosticDetail(errCode, detail, out item);
  public void ShowCompilePass(BurstProgramCompiledDto? dto) => ResetState(PR.PassText(dto), 1);
  public void ShowDiagnostics(IEnumerable<PI> items, string header) {
    _it.Clear(); _ls.Children.Clear();
    foreach (var it in items) { _it.Add(it); _ls.Children.Add(CommandsToolboxModal.BuildDiagnosticButton(_it.Count - 1, it, x => DiagnosticJumpRequested?.Invoke(this, x))); }
    _sc.IsVisible = _it.Count > 0; FailedStage = _it.Count > 0 ? _it[0].Stage : "COMPILE";
    int fi = Array.IndexOf(StageOrder, FailedStage);
    for (int i = 0; i < 6; i++) Paint(i, i == fi ? 3 : fi > 0 && i < fi ? 1 : 0);
    _hd.Foreground = T.FaultRed; _hd.Text = PR.Sanitize(header);
  }
  public void MarkModified() => ResetState(Pf + "Modified (Recompile Required)", 0, T.AmberText);
  public void Clear() => ResetState(Pf + "Idle", 0);
  private void ResetState(string text, int tone, IBrush? hdrFg = null) {
    FailedStage = ""; _it.Clear(); _ls.Children.Clear(); _sc.IsVisible = false;
    for (int i = 0; i < 6; i++) Paint(i, tone);
    _hd.Foreground = hdrFg ?? Tones[tone].Fg; _hd.Text = text;
  }
  private void Paint(int i, int tone) { var b = _bg[StageOrder[i]]; b.Background = Tones[tone].Bg; ((TextBlock)b.Child!).Foreground = Tones[tone].Fg; }
}

/// <summary>Pure non-UI P1–P6 preflight classifier, fail-closed parser, RPC helpers, and 6-gate #BSTEP evaluator.</summary>
public static class SkillFlowPreflightRules {
  public static readonly string[] StageOrder = ["P1", "P2", "P3", "P4", "P5", "P6"];
  internal const string BwdWarn = "Lùi quỹ đạo không tự khôi phục I/O và luôn tắt hồ quang";
  internal const string BlkBcoWarn = "BCO bắt buộc ở chế độ T1 trước khi chạy.";
  private static readonly string[][] StageKeywords = [
    "WEAVE,IK,TARGET_Q,START_Q,CIRC_AUX,MISSING_TARGET,BAD_Q,EXT_Q,EMPTY_BURST,INVALID_CONFIG,DH_CHAIN".Split(','),
    "VELOCITY,T1_SPEED,T1_TCP,SEGMENT_SPEED,PAYLOAD_DERAT,STEP_BUDGET,ARC_SWITCH_PUSH,BAD_MOTION_PARAM".Split(','),
    "SUBMIT,TRIGGER_PIN,BAD_IO_PIN,BAD_TRIG,OUT_CONFLICT,OWNED_OUTPUT".Split(','),
    "COLLISION,CAPSULE,OBB".Split(','), "ZONE,WORKSPACE".Split(','),
    "SHIELD,FK_FAILED,FAULT_LATCHED,ESTOP,SAFETY_MOTION_LOCKED".Split(',')
  ];
  public static string Sanitize(string? text) =>
    string.IsNullOrEmpty(text) ? "" : new string(text.Select(c => c < 0x20 || c == 0x7F ? ' ' : c).ToArray()).Trim();
  public static string ClassifyStage(string? code) {
    if (string.IsNullOrWhiteSpace(code)) return "COMPILE";
    string c = code.Trim().ToUpperInvariant();
    if (c.Length >= 2 && c[0] == 'P' && c[1] is >= '1' and <= '6') return c[..2];
    for (int i = 0; i < StageOrder.Length; i++) foreach (string kw in StageKeywords[i]) if (c.Contains(kw, StringComparison.Ordinal)) return StageOrder[i];
    return "COMPILE";
  }
  private static bool IsErrTok(string s) => s.Length is >= 2 and <= 64 && s.All(c => c is (>= 'A' and <= 'Z') or (>= '0' and <= '9') or '_' or '-');
  public static bool TryParseDiagnosticDetail(string? errCode, string? detail, out PI item) {
    string ec = Sanitize(errCode), dt = Sanitize(detail);
    if (ec.Length == 0 && dt.Length == 0) { item = new("COMPILE", "UNKNOWN", 0, ""); return false; }
    string code = ec.Length > 0 ? ec : "PREFLIGHT_FAILED", msg = dt;
    int ln = 0, c1 = dt.IndexOf(':');
    if (c1 > 0) {
      string p0 = dt[..c1].Trim(), rest = dt[(c1 + 1)..]; int c2 = rest.IndexOf(':');
      if (c2 > 0 && int.TryParse(rest[..c2].Trim(), NumberStyles.None, CultureInfo.InvariantCulture, out int v) && v is >= 0 and <= 1_000_000) {
        if (IsErrTok(p0)) { code = p0; ln = v; msg = rest[(c2 + 1)..].Trim(); }
      } else if ((ec.Length == 0 || ec == "PREFLIGHT_FAILED") && IsErrTok(p0)) { code = p0; msg = rest.Trim(); }
    }
    string st = ClassifyStage(code); if (st == "COMPILE" && ec.Length > 0) st = ClassifyStage(ec);
    item = new(st, code, ln, msg); return true;
  }
  public static bool IsForbiddenBstepOrchestratorState(string? o) => o is "WAITING_IO" or "FAULTED" or "RUNNING_BURST" or "ISR_BRAKING" or "ISR_ACTIVE";
  internal static bool BadOrch(string? o) => IsForbiddenBstepOrchestratorState(o);
  internal static bool IsActivelyMovingNotBstep(in TS sn, bool holdingBstep) {
    if (BadOrch(sn.BurstStatus?.OrchestratorState)) return true;
    string rs = sn.Status?.RunnerState ?? "";
    if (rs is "HOMING" or "STOPPING_HOLD" || (!holdingBstep && rs is "TRAJECTORY_ACTIVE" or "JOGGING")) return true;
    return (sn.Status?.JobState ?? "") is "RUNNING" or "PAUSING" or "STOPPING";
  }
  internal static SB MergeBanner(SB a, SB b) => a.State < b.State || (a.State == b.State && a.MotionLocked && !b.MotionLocked) ? a : b;
  internal static SB StandaloneBanner(in TS sn) =>
    sn.Freshness != ConnectionFreshnessState.ConnectedFresh ? new(SS.StaleTelemetry, "", true, false, "STALE")
    : sn.IoState is { EstopActive: true } or { DriveFaultActive: true } or { DriveFaultLatched: true } or { DriveFaultPinActive: true }
      ? new(SS.FaultOrEstop, "FAULT", true, false, "FAULT") : new(SS.SafeReady, "", false, false, "OK");
  public static BstepGateEvaluation EvaluateBstepSixGates(
    bool connFresh, bool safeReady, bool modeT1, bool deadmanAndFocus, bool arcOff, bool warningAcked,
    string? orchestratorState = null, uint leaseMs = 200, double speedMmS = 50.0) =>
    leaseMs is 0 or > 250 || !double.IsFinite(speedMmS) || speedMmS is <= 0.0 or > 250.0 ? new(false, "INVALID_PAYLOAD", "range")
    : !connFresh ? new(false, "DISCONNECTED", "stale") : !safeReady ? new(false, "SAFETY_MOTION_LOCKED", "locked")
    : !modeT1 ? new(false, "MODE_FORBIDDEN", "t1") : !arcOff ? new(false, "ARC_ACTIVE_FORBIDS_BSTEP", "arc_on")
    : !deadmanAndFocus ? new(false, "ENABLE_OR_FOCUS_REQUIRED", "dm_focus") : !warningAcked ? new(false, "WARNING_ACK_REQUIRED", "ack")
    : BadOrch(orchestratorState) ? new(false, "BSTEP_ORCH_STATE_FORBIDDEN", orchestratorState!) : new(true, "OK", "PERMITTED");
  internal static string EvalGuard(
    bool conn, bool localFr, SB localBn, M localMd, bool busy, bool expert, in TS dcSn, SB dcBan,
    bool reqT1, bool reqIdle, bool reqExp, bool useMv, bool holding, bool reqT1OrAuto = false) {
    var eff = MergeBanner(localBn, dcBan);
    bool fr = conn && localFr && dcSn.Freshness == ConnectionFreshnessState.ConnectedFresh && eff.State is not (SS.UnknownDisconnected or SS.StaleTelemetry);
    bool sf = eff.State == SS.SafeReady && !eff.MotionLocked, t1 = localMd == M.ManualT1 && dcSn.OperatingMode == M.ManualT1;
    bool liveBusy = busy || (useMv ? IsActivelyMovingNotBstep(in dcSn, holding) : RobotStatePopoverView.IsBurstOrJobActive(dcSn.Status, dcSn.BurstStatus));
    if (!fr) return "DISCONNECTED"; if (!sf) return "SAFETY_MOTION_LOCKED";
    if (reqIdle && liveBusy) return "BUSY"; if (reqExp && !expert) return "INSUFFICIENT_ROLE"; if (reqT1 && !t1) return "MODE_FORBIDDEN";
    return reqT1OrAuto && (localMd is not (M.ManualT1 or M.Auto) || dcSn.OperatingMode is not (M.ManualT1 or M.Auto)) ? "MODE_FORBIDDEN" : "OK";
  }
  internal static string FormatTraceSummary(bool fresh, BackwardTraceStateDto? tr, string? arrow, bool warnAck, bool fwdBco) {
    if (!fresh) return "BSTEP: UNKNOWN / STALE — locked";
    string flg = $"Ack:{(warnAck ? "YES" : "NO")} · FwdBCO:{(fwdBco ? "REQ" : "OK")}";
    string head = tr is not null ? $"BSTEP: {tr.BstepArrowState} · {tr.CursorOffset}/{tr.MilestoneCount} · Clr:{tr.ClearCount} ({tr.LastClearReason}) · {flg}" : $"BSTEP: {arrow ?? "HIDDEN"} · {flg}";
    return warnAck ? head : $"{head} · ⚠ {BwdWarn}";
  }
  internal static (string Text, int Tone) CompilePillState(BurstCompileState st) => st switch {
    BurstCompileState.CompiledOk => ("Compiled OK", 1), BurstCompileState.ModifiedRecompileRequired => ("Modified (Recompile Required)", 2),
    BurstCompileState.CompileError => ("Compile Error", 3), _ => ("Uncompiled", 0)
  };
  internal static (string Text, int Tone) BcoPillState(bool fresh, bool ok) => !fresh ? ("BCO: —", 0) : ok ? ("BCO: YES", 1) : ("BCO: REQUIRED", 2);
  internal static string NormalizeStepMode(string? mode) => (mode ?? "").Trim().TrimStart('#').ToUpperInvariant();
  internal static JsonObject OpPayload(bool? ov = null) { var o = new JsonObject { ["operator_confirmed"] = true }; if (ov is { } v) o["prepare_overlap_restart"] = v; return o; }
  internal static JsonObject FwdBcoPayload() => new() { ["bco_confirmed"] = true, ["bco_confirm_only"] = true };
  internal static string PassText(BurstProgramCompiledDto? d) => d is null ? "Preflight P1–P6: PASS" : $"Preflight P1–P6: PASS · {d.BlockCount} blk · {d.IsrCount} ISR";
  internal static string MetaText(int bc, int ic, string sh) => sh.Length >= 12 ? $"Blk:{bc} · ISR:{ic} · SHA:{sh[..12]}" : "Blk:— · ISR:— · SHA:—";
  internal static BstepGateEvaluation EvalLive(bool conn, BurstLiveState st, uint lms, in TS dcSn, SB dcBan, bool dmFocus, bool hasDc) {
    string? o = BadOrch(dcSn.BurstStatus?.OrchestratorState) ? dcSn.BurstStatus?.OrchestratorState : st.Snap.BurstStatus?.OrchestratorState;
    var eff = MergeBanner(st.Ban, dcBan); var lsn = st.Snap;
    bool fr = conn && st.Fresh && dcSn.Freshness == ConnectionFreshnessState.ConnectedFresh && eff.State is not (SS.UnknownDisconnected or SS.StaleTelemetry);
    bool sf = eff.State == SS.SafeReady && !eff.MotionLocked, ao = hasDc && CobotDaemonClient.IsArcOff(in dcSn) && CobotDaemonClient.IsArcOff(in lsn);
    return EvaluateBstepSixGates(fr, sf, dcSn.OperatingMode == M.ManualT1 && st.Mode == M.ManualT1, dmFocus, ao, st.WarnAck, o, lms, st.Speed);
  }
  internal static (CobotCommandResult Res, string Stage, BurstProgramCompiledDto? Cmp, ProgramBcoSelectedDto? Bco, long Ep) SendCompileAndBco(
    CobotDaemonClient dc, SkillFlowEditorEngine eng, string json, bool confirmBco) {
    long ep = dc.SessionEpoch; string expectedSha = U.Sha256Hex(json);
    JsonObject MkPl(bool isCompile) => new() {
      ["program_id"] = eng.TreeModel.ProgramId, ["dialect"] = "SKILL_FLOW_JSON", ["skill_flow_json"] = json,
      ["bco_confirmed"] = !isCompile && confirmBco, [isCompile ? "load_into_orchestrator" : "bco_confirm_only"] = false
    };
    var cp = dc.SendCommand("COMPILE_BURST_PROGRAM", MkPl(true));
    if (!cp.Ok) return (cp, "Preflight", null, null, 0);
    if (IpcCodec.TryReadBurstProgramCompiled(cp.Envelope?.Payload) is not { } dto) return (new(false, "INVALID_PAYLOAD", "Bad compile DTO", cp.Envelope), "Preflight", null, null, 0);
    if (dc.SessionEpoch != ep) return (new(false, "SESSION_CHANGED", "Session changed during compile", null), "SHA", dto, null, 0);
    bool serverShaBad = !string.Equals(dto.SourceSha256, expectedSha, StringComparison.OrdinalIgnoreCase);
    if (serverShaBad || !eng.TryExportCompileSkillFlowJson(out var j2, out _, out _) || j2 != json)
      return (new(false, "SOURCE_SHA_MISMATCH", "Source SHA mismatch before SELECT_PROGRAM_BCO", null), "SHA", dto, null, 0);
    var sl = dc.SendCommand("SELECT_PROGRAM_BCO", MkPl(false));
    if (!sl.Ok) return (sl, "SELECT_PROGRAM_BCO", dto, null, 0);
    if (dc.SessionEpoch != ep) return (new(false, "SESSION_CHANGED", "Session changed during BCO", null), "SELECT_PROGRAM_BCO", dto, null, 0);
    return IpcCodec.TryReadProgramBcoSelected(sl.Envelope?.Payload) is { } bco
      ? (sl, "OK", dto, bco, ep) : (new(false, "INVALID_PAYLOAD", "Bad BCO DTO", sl.Envelope), "SELECT_PROGRAM_BCO", dto, null, 0);
  }
  internal static (CobotCommandResult Res, BlockLineSelectedDto? Dto) SendBlockSelect(CobotDaemonClient dc, int ln, bool bco) {
    var r = dc.SendCommand("BLOCK_SELECT_LINE", new() { ["module_id"] = 0UL, ["line_no"] = (ulong)ln, ["bco_confirmed"] = bco });
    return !r.Ok ? (r, null) : IpcCodec.TryReadBlockLineSelected(r.Envelope?.Payload) is { } d ? (r, d) : (new(false, "INVALID_PAYLOAD", "Bad block DTO", r.Envelope), null);
  }
  internal static CobotCommandResult SendOverlapRestart(CobotDaemonClient dc) {
    var r = dc.SendCommand("PREPARE_SEAM_OVERLAP_RESTART", new());
    return !r.Ok && r.ErrorCode == "UNSUPPORTED_COMMAND" ? dc.SendCommand("WELD_ACK_INTERRUPT", OpPayload(true)) : r;
  }
  internal static (bool Ok, string Err, string Sid, int Line, bool NeedRecompile) ValidateBlockSelect(
    SkillFlowEditorEngine e, BurstCompileState st, string sha, bool epochOk, string pN, int pL, string sel, bool confirmed) {
    if (e.ActiveIsrName is not null) return (false, "ISR_READ_ONLY", "", 0, false);
    if (!epochOk || st != BurstCompileState.CompiledOk || !e.TryExportCompileSkillFlowJson(out var cj, out _, out _) || U.Sha256Hex(cj) != sha)
      return (false, "RECOMPILE_REQUIRED", "", 0, true);
    if (confirmed && (pN.Length == 0 || pL < 1)) return (false, "CONFIRM_REQUIRED", "", 0, false);
    string sid = confirmed ? pN : sel; int ln = e.GetCompileLineNumber(sid);
    if (ln is < 1 or > 1_000_000 || (confirmed && pL != ln))
      return (false, sid.Length > 0 && e.TreeModel.FindNode(sid) is not null ? "SUPPRESSED_NODE" : "NO_SELECTION", sid, 0, false);
    return (true, "OK", sid, ln, false);
  }
}

internal readonly record struct BarGates(bool On, bool OkB, bool T1, bool T1Ed, bool Ao, bool CanCmp, bool CanBlk, bool CanAck, bool CanHold, bool CanFwd, bool CanW, bool CanO, bool HiBrd);

internal sealed record BurstLiveState(
  TS Snap, SB Ban, M Mode, HmiUserRole Role, BackwardTraceStateDto? Trace, string StepMode, string LastArrow, double Speed,
  bool Fresh, bool EditBusy, bool MoveBusy, bool LatchedFwdBco, bool WarnAck, bool BcoReqFwd, bool BcoComplete) {
  internal static readonly BurstLiveState Initial = new(
    default, new(SS.UnknownDisconnected, SafetyBannerGuard.UnknownDisconnectedBanner, true, false, "INIT"),
    M.ManualT1, HmiUserRole.Expert, null, "GO", "HIDDEN", 50.0, false, false, false, false, false, false, false);
  internal BurstLiveState Cleared(SB ban) =>
    this with { Ban = ban, Trace = null, LastArrow = "HIDDEN", Fresh = false, MoveBusy = false, LatchedFwdBco = false, WarnAck = false, BcoReqFwd = false, BcoComplete = false };
  internal BurstLiveState WithBanner(SB ev, SB? dcBan, out bool isStaleOrDisc, out bool effSafe, out bool isDisc) {
    var eff = dcBan is { } d ? PR.MergeBanner(ev, d) : ev;
    isDisc = eff.State == SS.UnknownDisconnected; isStaleOrDisc = isDisc || eff.State == SS.StaleTelemetry;
    effSafe = eff.State == SS.SafeReady && !eff.MotionLocked;
    return isStaleOrDisc ? Cleared(eff) : this with { Ban = eff };
  }
  internal BurstLiveState WithLive(in TS sn, SB ev, SB? dcBan, HmiUserRole role, bool holdingBstep, out bool needPoll, out bool mustStop, out bool effSafe, out bool modeChg, out bool isDisc) {
    var eff = dcBan is { } d ? PR.MergeBanner(ev, d) : ev;
    isDisc = sn.Freshness == ConnectionFreshnessState.Disconnected || eff.State == SS.UnknownDisconnected;
    bool fr = sn.Freshness == ConnectionFreshnessState.ConnectedFresh && eff.State is not (SS.UnknownDisconnected or SS.StaleTelemetry);
    needPoll = false;
    if (!fr) { mustStop = true; effSafe = false; modeChg = true; return Cleared(eff) with { Snap = sn, Role = role }; }
    var md = sn.OperatingMode; modeChg = md != Mode;
    bool editBusy = RobotStatePopoverView.IsBurstOrJobActive(sn.Status, sn.BurstStatus), moveBusy = PR.IsActivelyMovingNotBstep(in sn, holdingBstep);
    bool wa = md == M.ManualT1 && WarnAck, bo = BcoComplete, bf = BcoReqFwd; string sm = StepMode, la = LastArrow;
    if (sn.BurstStatus is { } bs) {
      bo = bs.BcoComplete;
      bf = LatchedFwdBco || (Trace?.BcoRequiredForForward ?? false) || (!bs.BcoComplete && bs.OrchestratorState is "LOADED_BCO_REQUIRED" or "PAUSED");
      if (!string.IsNullOrWhiteSpace(bs.StepMode)) sm = bs.StepMode.TrimStart('#');
      if ((bs.BstepArrowState != la || (Trace is null && bs.OrchestratorState == "PAUSED")) && !holdingBstep) { la = bs.BstepArrowState; needPoll = true; }
    }
    effSafe = eff.State == SS.SafeReady && !eff.MotionLocked;
    mustStop = !effSafe || md != M.ManualT1 || !CobotDaemonClient.IsArcOff(in sn) || moveBusy;
    return this with { Snap = sn, Ban = eff, Mode = md, Role = role, StepMode = sm, LastArrow = la, Fresh = true, EditBusy = editBusy, MoveBusy = moveBusy, WarnAck = wa, BcoReqFwd = bf, BcoComplete = bo };
  }
  internal BarGates ComputeGates(bool conn, SB? dcBan, bool ao, BurstCompileState cs, bool epochOk, bool isr, bool hasSelLine, bool holding) {
    var eff = dcBan is { } d ? PR.MergeBanner(Ban, d) : Ban;
    bool on = Fresh && conn && eff.State == SS.SafeReady && !eff.MotionLocked, okB = BcoComplete && !BcoReqFwd;
    bool t1 = on && Mode == M.ManualT1, t1Ed = t1 && Role >= HmiUserRole.Expert;
    var bs = Snap.BurstStatus; bool ps = on && ao && bs is { PausedInSeam: true } && Mode is M.ManualT1 or M.Auto;
    return new(on, okB, t1, t1Ed, ao, t1Ed && !EditBusy, t1Ed && !MoveBusy && !isr && epochOk && cs == BurstCompileState.CompiledOk && hasSelLine,
      t1 && !WarnAck, t1 && ao && !PR.BadOrch(bs?.OrchestratorState) && WarnAck, t1 && !MoveBusy && !okB,
      ps && !bs!.WeldInterruptAcked, ps && bs!.WeldInterruptAcked && !bs.SeamOverlapRestartReady, Trace?.MilestoneCount > 0 || BcoReqFwd || holding);
  }
}
