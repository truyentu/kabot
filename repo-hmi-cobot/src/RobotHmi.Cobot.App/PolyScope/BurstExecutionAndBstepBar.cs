using System.Globalization; using System.Text.Json.Nodes;
using Avalonia.Controls; using Avalonia.Input; using Avalonia.Interactivity; using Avalonia.Media; using Avalonia.Threading;
using RobotHmi.Abstractions; using RobotHmi.Cobot.Bridge; using RobotHmi.Cobot.DesignSystem; using RobotHmi.Protocol;
namespace RobotHmi.Cobot.PolyScope;
using B = Avalonia.Controls.Button; using BT = BackwardTraceStateDto; using CS = BurstCompileState;
using CT = System.Threading.CancellationToken; using CTS = System.Threading.CancellationTokenSource;
using DC = CobotDaemonClient; using FW = Avalonia.Media.FontWeight; using IL = System.Threading.Interlocked;
using M = CellOperatingMode; using PR = SkillFlowPreflightRules; using SB = SafetyBannerEvaluation;
using SE = SkillFlowEditorEngine; using SP = SourceSpanDto; using T = PolyScopeXTokens;
using TS = TelemetrySnapshotV11; using U = RobotHmi.Cobot.Apps.ApplicationLauncherView; using UR = HmiUserRole;

public sealed class BurstExecutionAndBstepBar : UserControl {
  public const uint DefaultBstepLeaseMs = 200, MaxBstepLeaseMs = 250;
  public const int BstepRenewalIntervalMs = 100;
  public const double DefaultBstepSpeedMmS = 50.0, MaxBstepSpeedMmS = 250.0;
  private const string AtS = "AT_TRACE_START (Fwd BCO req).", ArcO = "ARC_ACTIVE_FORBIDS_OVERLAP";
  private static readonly IBrush Org = T.Brush(0xC2, 0x41, 0x0C), OrgBg = T.Brush(0xFF, 0xED, 0xD5);
  private readonly object _lk = new();
  private readonly SE _e; private readonly DC? _dc; private readonly Func<Window?> _win; private readonly Func<bool> _cl; private readonly Action<SP> _onSp;
  private readonly PreflightDiagnosticsPanel _dp = new();
  private readonly Dictionary<string, B> _sb = new(StringComparer.Ordinal);
  private readonly TextBlock _cT, _bT, _mT, _tT, _kT, _sT;
  private readonly Border _cP, _bP, _kB, _smB, _bCrd;
  private readonly B _bC, _bB, _bA, _bH, _bF, _bS, _bW, _bO;
  private volatile BurstLiveState _ls = BurstLiveState.Initial;
  private TouchNumericKeypadDialog? _kp; private CTS? _cts; private EventHandler<SB>? _onBan; private PointerPressedEventArgs? _lastPe;
  private CS _st; private string _sel = "", _pN = "", _sh = "", _er = "";
  private int _bc, _ic, _pL, _hd, _tb; private long _gn, _lc, _tg, _cEp;

  public PreflightDiagnosticsPanel DiagnosticsPanel => _dp;
  public B CompileBcoButton => _bC; public B BlockSelectButton => _bB;
  public B ConfirmBlockSelectButton { get; } public B CancelBlockSelectButton { get; }
  public B StepGoButton => _sb["GO"]; public B StepMstepButton => _sb["MSTEP"]; public B StepIstepButton => _sb["ISTEP"];
  public B AckBwdWarningButton => _bA; public B HoldBstepButton => _bH; public B SwitchForwardBcoButton => _bF; public B BstepSpeedButton => _bS;
  public B AckWeldInterruptButton => _bW; public B PrepareSeamOverlapButton => _bO;
  public CS CompileState => _st; public string CompiledSourceSha256 => _sh; public int CompiledBlockCount => _bc; public int CompiledIsrCount => _ic;
  public bool IsBlockSelectConfirmVisible => _kB.IsVisible; public bool IsSeamOverlapVisible => _smB.IsVisible;
  public string ActiveStepMode => _ls.StepMode; public double BstepSpeedMmS => _ls.Speed; public bool IsBstepHolding => Volatile.Read(ref _hd) != 0;
  public bool IsWarningAcknowledged => _ls.WarnAck; public bool IsBcoRequiredForForward => _ls.BcoReqFwd; public bool IsBcoComplete => _ls.BcoComplete;
  public BT? LastTraceState => _ls.Trace; public long BstepLeaseSentCount => IL.Read(ref _lc);
  public string LastErrorCode => _er; public string LastStatusMessage => _sT.Text ?? "";
  public string DisplayedCompileStatus => _cT.Text ?? ""; public string DisplayedCompileMeta => _mT.Text ?? "";
  public string DisplayedBcoBadge => _bT.Text ?? ""; public string DisplayedTraceSummary => _tT.Text ?? "";
  private bool Conn => _dc is { IsConnected: true };
  private bool EpochOk => _cEp != 0 && _dc is { IsConnected: true } d && d.SessionEpoch == _cEp;

  public static BstepGateEvaluation EvaluateBstepSixGates(
    bool connFresh, bool safeReady, bool modeT1, bool deadmanAndFocus, bool arcOff, bool warningAcked,
    string? orchestratorState = null, uint leaseMs = DefaultBstepLeaseMs, double speedMmS = DefaultBstepSpeedMmS) =>
    PR.EvaluateBstepSixGates(connFresh, safeReady, modeT1, deadmanAndFocus, arcOff, warningAcked, orchestratorState, leaseMs, speedMmS);

  public BurstExecutionAndBstepBar(SE e, DC? dc, Func<Window?> win, Func<bool> cl, Action<SP> onSp) {
    _e = e; _dc = dc; _win = win; _cl = cl; _onSp = onSp; BindDaemonEvents();
    B Mk(string n, string t, double w, Action f, double h = 48, int st = 0) {
      var b = U.Btn(n, t, w, h, f, st == 1 ? Org : st == 2 ? T.AccentBlue : st == 3 ? T.SubtleBg : T.SurfaceBg, st is 1 or 2 ? Brushes.White : T.TextPrimary);
      b.Padding = new(8, 4); return b;
    }
    TextBlock Tx(IBrush f, FW w = FW.Normal) => T.MakeText("", 11, f, w, true);
    _cP = T.CreatePill("Uncompiled", T.SubtleBg, T.TextMuted, out _cT); _bP = T.CreatePill("BCO: —", T.SubtleBg, T.TextMuted, out _bT);
    _mT = Tx(T.TextMuted); _tT = Tx(T.AmberText, FW.SemiBold); _kT = Tx(T.AmberText, FW.Bold); _sT = Tx(T.TextMuted);
    _bC = Mk("BCmp", "Compile & BCO", 156, () => CompileAndSelectBco(true), 48, 2); _bB = Mk("BBlk", "Block Select", 120, () => RequestBlockSelect(false));
    var okB = ConfirmBlockSelectButton = Mk("BBlkOk", "Confirm Block Select", 148, () => RequestBlockSelect(true), 44, 1);
    var noB = CancelBlockSelectButton = Mk("BBlkNo", "Cancel", 76, HideBlk, 44, 3);
    foreach (var m in "GO,MSTEP,ISTEP".Split(',')) { var k = m; _sb[k] = Mk("BSt_" + k, "#" + k, 64, () => SetStepMode(k), 44); }
    _bA = Mk("BAck", "Ack BWD Warning", 128, () => AcknowledgeBackwardWarning(), 52, 1); ToolTip.SetTip(_bA, PR.BwdWarn);
    _bH = Mk("BHold", "HOLD #BSTEP", 116, static () => { }, 52, 1); _bH.FontWeight = FW.Bold;
    var rt = RoutingStrategies.Tunnel | RoutingStrategies.Bubble;
    _bH.AddHandler(PointerPressedEvent, (_, pe) => OnHoldPressed(pe), rt);
    _bH.AddHandler(PointerReleasedEvent, (_, _) => Stop("rel"), rt);
    _bH.PointerCaptureLost += (_, _) => Stop("cap"); _bH.PointerExited += (_, _) => Stop("exit");
    _bF = Mk("BFwd", "Switch → Forward (BCO)", 152, () => SwitchToForwardBco(), 52, 1);
    _bS = Mk("BSpd", "50 mm/s", 74, () => _ = OpenSpdKp(), 52);
    _bW = Mk("SAck", "1. Ack Interrupt", 132, () => AcknowledgeWeldInterrupt(), 48, 1);
    _bO = Mk("SOvl", "2. Prepare Overlap", 144, () => PrepareSeamOverlapRestart(), 48, 2);
    _kB = Cd(U.DockEnd(U.Row(6, noB, okB), _kT, Dock.Right), T.AmberTint, T.WarningAmber, false);
    _smB = Cd(U.DockEnd(U.Row(6, _bW, _bO), T.MakeText("Paused in seam — Ack & overlap.", 11, T.AmberText, FW.Bold, true), Dock.Right), OrgBg, Org, false);
    _bCrd = Cd(U.Col(4, _tT, Wr(_bA, _bH, _bF, _bS)), OrgBg, Org);
    Content = U.Col(5, Cd(U.Col(4, Wr(_cP, _bP, _mT), Wr(_bC, _bB, _sb["GO"], _sb["MSTEP"], _sb["ISTEP"]), _kB, _smB, _sT)), _bCrd);
    RefreshUi();
  }
  private void OnHoldPressed(PointerPressedEventArgs pe) {
    if (ReferenceEquals(_lastPe, pe) || IsBstepHolding) return;
    if (pe.Pointer.Type == PointerType.Mouse && !pe.GetCurrentPoint(_bH).Properties.IsLeftButtonPressed) return;
    _lastPe = pe; BeginBstepHold();
  }
  public void BindDaemonEvents() { if (_dc is not null && _onBan is null) _dc.SafetyBannerChanged += _onBan = (_, ev) => ApplySafetyBanner(ev); }
  public void Unbind() { if (_dc is not null && _onBan is not null) { _dc.SafetyBannerChanged -= _onBan; _onBan = null; } Stop("unbound"); CloseActiveDialogs(); }
  public bool CompileAndSelectBco(bool confirmBco = true) {
    Stop("cmp"); HideBlk();
    if (!_e.TryPrepareCompile(out var j, out var its, out var c, out var d)) { _st = CS.CompileError; _cEp = 0; _dp.ShowDiagnostics(its, $"Blocked ({c})"); return Fail(c, $"{c}: {d}"); }
    if (!Guard(out var err, true, true, true)) return Fail(err);
    var (res, stg, dto, bd, ep) = PR.SendCompileAndBco(_dc!, _e, j, confirmBco);
    if (!res.Ok || dto is null || bd is null) { _cEp = 0; return FailDiag(res, stg); }
    _bc = dto.BlockCount; _ic = dto.IsrCount; _sh = U.Sha256Hex(j); _cEp = ep; _st = CS.CompiledOk;
    SetBco(bd.BcoComplete, bd.ActiveSpan); _dp.ShowCompilePass(dto); RefTrc();
    return Ok($"Compiled ({_bc} blk, SHA {_sh[..12]}).", true);
  }
  public bool RequestBlockSelect(bool confirmed = false, bool bcoConfirmed = false) {
    Stop("blk"); string pN = _pN; int pL = _pL; HideBlk();
    if (!Guard(out var e, true, true, true, useMv: true)) return Fail(e);
    var v = PR.ValidateBlockSelect(_e, _st, _sh, EpochOk, pN, pL, _sel, confirmed);
    if (!v.Ok) { if (v.NeedRecompile) MarkModifiedRecompileRequired(); return Fail(v.Err); }
    if (!confirmed) {
      _pN = v.Sid; _pL = v.Line; _kT.Text = $"Block Select L{v.Line} ({v.Sid})? {PR.BlkBcoWarn}";
      _kB.IsVisible = true; ConfirmBlockSelectButton.IsEnabled = true; SetMsg($"Confirm L{v.Line}.", false); return false;
    }
    var (r, d) = PR.SendBlockSelect(_dc!, v.Line, bcoConfirmed); if (!r.Ok || d is null) return Fail(r);
    IL.Increment(ref _tg); SetBco(d.BcoComplete, d.ActiveSpan); return Ok($"Block Selected L{v.Line}.", true);
  }
  public bool SetStepMode(string mode) {
    Stop("cmd"); var n = PR.NormalizeStepMode(mode);
    if (n is not ("GO" or "MSTEP" or "ISTEP")) return Fail("INVALID_PAYLOAD");
    if (!Guard(out var e, t1: n != "GO")) return Fail(e);
    var r = _dc!.SetStepMode(n); if (!r.Ok) return Fail(r);
    Mut(s => s with { StepMode = n }); return Ok($"Step: #{n}", true);
  }
  public bool AcknowledgeBackwardWarning() =>
    GSend("ACK_BACKWARD_WARNING", PR.OpPayload(), () => { Mut(s => s with { WarnAck = true }); RefTrc(); }, "BWD acked.", false, true);
  public bool SetBstepSpeedMmS(double s) {
    if (!double.IsFinite(s) || s is <= 0 or > MaxBstepSpeedMmS) return Fail("INVALID_PAYLOAD");
    Mut(x => x with { Speed = s }); PostUi(() => _bS.Content = string.Create(CultureInfo.InvariantCulture, $"{s:0.#} mm/s")); return true;
  }
  public bool BeginBstepHold(uint leaseMs = DefaultBstepLeaseMs) {
    var g = EvalBstep(leaseMs, out double spd);
    if (!g.Permitted) { if (IsBstepHolding && g.RejectCode != "INVALID_PAYLOAD") Stop("gate"); return Fail(g.RejectCode, $"{g.RejectCode}: {g.Detail}"); }
    Stop("rst", false); long gen = IL.Increment(ref _gn), ep = _dc!.SessionEpoch; Volatile.Write(ref _hd, 1);
    var r = _dc.StepBackwardHoldLease(leaseMs, spd); if (!r.Ok) { Stop("rej"); return Fail(r); }
    if (IL.Read(ref _gn) != gen || Volatile.Read(ref _hd) == 0) { _dc.EndJogHold(); return Fail("STOPPED_IN_FLIGHT"); }
    IL.Increment(ref _lc); Mut(s => s with { LatchedFwdBco = true, BcoReqFwd = true, BcoComplete = false }); PollTrcBg();
    if (!_dc.IsJogOrBstepActive) { Stop("at_start", false); return Ok(AtS, false); }
    var cts = new CTS(); try { IL.Exchange(ref _cts, cts)?.Cancel(); } catch { }
    if (IL.Read(ref _gn) != gen || Volatile.Read(ref _hd) == 0) {
      try { IL.CompareExchange(ref _cts, null, cts)?.Cancel(); } catch { } cts.Dispose(); _dc.EndJogHold(); return Fail("STOPPED_IN_FLIGHT");
    }
    var tok = cts.Token; _ = Task.Run(() => RenewLoop(cts, tok, gen, ep, leaseMs));
    return Ok("#BSTEP retracing…", false);
  }
  public void EndBstepHold(string reason = "released", bool dispatchStop = true) => Stop(reason, dispatchStop);
  public bool SwitchToForwardBco() { Stop("fwd"); return GSend("SELECT_PROGRAM_BCO", PR.FwdBcoPayload(), () => { SetBco(true); RefTrc(); }, "Fwd BCO OK.", true, true, true, useMv: true); }
  public bool AcknowledgeWeldInterrupt() => GuardSeam(out _) && GSend("WELD_ACK_INTERRUPT", PR.OpPayload(false), null, "Weld interrupt acked.", t1OrAuto: true);
  public bool PrepareSeamOverlapRestart() => GuardSeam(out var bs)
    && (!bs.WeldInterruptAcked ? Fail("WELD_INTERRUPT_ACK_REQUIRED") : PR.SendOverlapRestart(_dc!) is var r && r.Ok ? Ok("Seam overlap prepared.", true) : Fail(r));
  private bool GuardSeam(out BurstStatusExtensionDto bs) {
    bs = default!; Stop("cmd"); if (!Guard(out var e, t1OrAuto: true)) return Fail(e);
    if (!ArcOff()) return Fail(ArcO);
    if (_ls.Snap.BurstStatus is not { PausedInSeam: true } b || _dc?.LastSnapshot.BurstStatus is not { PausedInSeam: true }) return Fail("INVALID_STATE");
    bs = b; return true;
  }
  public BT? RefreshBackwardTraceState() => RefTrc();
  public void MarkModifiedRecompileRequired() { HideBlk(); _cEp = 0; _st = CS.ModifiedRecompileRequired; _dp.MarkModified(); RefreshUi(); }
  internal void NotifyTreePossiblyChanged() {
    if (_st == CS.Uncompiled && !_e.HasUnsavedChanges) { RefreshUi(); return; }
    if (_st == CS.CompiledOk && EpochOk && _e.TryExportCompileSkillFlowJson(out var j, out _, out _) && U.Sha256Hex(j) == _sh) { RefreshUi(); return; }
    MarkModifiedRecompileRequired();
  }
  public void ResetForLoadedTree() { Stop("load"); HideBlk(); IL.Increment(ref _tg); Mut(s => s with { LatchedFwdBco = false }); ClearCompile(); }
  public void SyncAccessGates(M m, UR r, bool run) {
    lock (_lk) { if (_ls.Mode != m) IL.Increment(ref _tg); _ls = _ls with { Mode = m, Role = r, EditBusy = run, WarnAck = m == M.ManualT1 && _ls.WarnAck }; }
    if (m != M.ManualT1) Stop("gate"); RefreshUi();
  }
  public void NotifySelectionChanged(string? id) { _sel = id ?? ""; RefreshUi(); }
  public void CloseActiveDialogs() { try { _kp?.Close(); } catch { } _kp = null; HideBlk(); }
  public void ApplySafetyBanner(SB ev) {
    var db = _dc?.LastSafetyBanner; bool st, effSafe, disc;
    lock (_lk) { _ls = _ls.WithBanner(ev, db, out st, out effSafe, out disc); if (st) IL.Increment(ref _tg); }
    if (!effSafe || st) Stop("ban");
    PostUi(() => { if (disc) ClearCompile(); if (!effSafe || st) CloseActiveDialogs(); if (st) _smB.IsVisible = false; RefreshUi(); });
  }
  public void ApplyLiveState(in TS sn, SB ev, UR role) {
    var db = _dc?.LastSafetyBanner; bool poll, stop, effSafe, modeChg, disc; BurstLiveState nx;
    lock (_lk) { nx = _ls = _ls.WithLive(in sn, ev, db, role, IsBstepHolding, out poll, out stop, out effSafe, out modeChg, out disc); if (!nx.Fresh || modeChg) IL.Increment(ref _tg); }
    if (!nx.Fresh) { Stop("stale"); if (disc) ClearCompile(); CloseActiveDialogs(); _smB.IsVisible = false; RefreshUi(); return; }
    if (!effSafe) CloseActiveDialogs(); if (_cEp != 0 && !EpochOk) ClearCompile();
    _smB.IsVisible = sn.BurstStatus is { PausedInSeam: true };
    if (poll) PollTrcBg(); if (stop) Stop("live"); RefreshUi();
  }
  private void ClearCompile() { HideBlk(); _cEp = 0; _st = CS.Uncompiled; _sh = ""; _bc = _ic = 0; _dp.Clear(); RefreshUi(); }
  private void Mut(Func<BurstLiveState, BurstLiveState> f) { lock (_lk) _ls = f(_ls); }
  private void SetBco(bool ok, SP? sp = null) { Mut(s => s with { BcoComplete = ok, BcoReqFwd = !ok, LatchedFwdBco = !ok && s.LatchedFwdBco }); if (sp is { } x) _onSp(x); }
  private void Stop(string r, bool disp = true) {
    IL.Increment(ref _gn); bool was = IL.Exchange(ref _hd, 0) != 0; try { IL.Exchange(ref _cts, null)?.Cancel(); } catch { }
    if (disp && was) _dc?.EndJogHold();
    if (was) PostUi(() => {
      if (r != "unbound" && _ls.Fresh && Conn) PollTrcBg();
      if (r == "at_start") SetMsg(AtS, false); else if (r is "renew" or "err" or "ban" or "stale" or "gate") SetMsg($"#BSTEP stopped ({r}).", true);
      RefreshUi();
    });
  }
  private BT? RefTrc() { IL.Increment(ref _tg); if (Conn && _dc!.GetBackwardTraceState() is { } st) ApplyTrc(st); return _ls.Trace; }
  private void ApplyTrc(BT st) {
    bool t1 = _dc?.LastSnapshot.OperatingMode == M.ManualT1;
    Mut(s => s with { Trace = st, WarnAck = s.Mode == M.ManualT1 && t1 && st.WarningAcknowledged, BcoReqFwd = st.BcoRequiredForForward || s.LatchedFwdBco });
    if (!string.IsNullOrEmpty(st.ActiveSpan.NodeId)) _onSp(st.ActiveSpan);
  }
  private void PollTrcBg() {
    if (!Conn || IL.Exchange(ref _tb, 1) != 0) return; var dc = _dc!; long ep = dc.SessionEpoch, tg = IL.Read(ref _tg);
    _ = Task.Run(() => {
      try { if (dc.GetBackwardTraceState() is { } st) PostUi(() => { if (_ls.Fresh && dc.IsConnected && dc.SessionEpoch == ep && IL.Read(ref _tg) == tg) { ApplyTrc(st); RefreshUi(); } }); }
      catch { } finally { Volatile.Write(ref _tb, 0); }
    });
  }
  private BstepGateEvaluation EvalBstep(uint lms, out double spd) {
    var st = _ls; spd = st.Speed; var dsn = _dc?.LastSnapshot ?? st.Snap; var dbn = _dc?.LastSafetyBanner ?? st.Ban;
    return PR.EvalLive(Conn, st, lms, in dsn, dbn, _dc is { WindowHasFocus: true, TouchDeadmanHeld: true }, _dc is not null);
  }
  private async Task RenewLoop(CTS cts, CT ct, long gen, long ep, uint lms) {
    bool Alive() => !ct.IsCancellationRequested && Volatile.Read(ref _hd) != 0 && IL.Read(ref _gn) == gen;
    try {
      while (Alive()) {
        await Task.Delay(BstepRenewalIntervalMs, ct).ConfigureAwait(false); if (!Alive()) break;
        if (_dc is null || _dc.SessionEpoch != ep || !EvalBstep(lms, out double spd).Permitted) { Stop("renew"); break; }
        if (!Alive()) break; if (!_dc.StepBackwardHoldLease(lms, spd).Ok) { Stop("renew"); break; }
        if (!Alive()) { if (Volatile.Read(ref _hd) == 0) _dc.EndJogHold(); else Stop("stale"); break; }
        IL.Increment(ref _lc); if (!_dc.IsJogOrBstepActive) { Stop("at_start", false); break; }
      }
    } catch (OperationCanceledException) { } catch { Stop("err"); } finally { cts.Dispose(); }
  }
  private async Task OpenSpdKp() {
    if (_kp is not null || _cl() || _win() is not { } ow) return;
    var kp = _kp = new("BSTEP Speed", "mm/s", _ls.Speed, 0.1, MaxBstepSpeedMmS);
    try { await kp.ShowDialog(ow); } catch { return; } finally { _kp = null; }
    if (!_cl() && kp.ConfirmedValue is { } v) SetBstepSpeedMmS(v);
  }
  private void HideBlk() { _kB.IsVisible = false; _pN = ""; _pL = 0; }
  private bool Ok(string m, bool poll) { _er = ""; if (poll) _ = _dc!.PollNow(); SetMsg(m, false); RefreshUi(); return true; }
  private bool GSend(string c, JsonObject pl, Action? ok, string m, bool poll = true, bool t1 = false, bool idle = false, bool useMv = false, bool t1OrAuto = false) {
    if (!Guard(out var e, t1, idle, false, useMv, t1OrAuto)) return Fail(e);
    var r = _dc!.SendCommand(c, pl); if (!r.Ok) return Fail(r); ok?.Invoke(); return Ok(m, poll);
  }
  private bool Guard(out string e, bool t1 = false, bool idle = false, bool exp = false, bool useMv = false, bool t1OrAuto = false) {
    var s = _ls; var dsn = _dc?.LastSnapshot ?? default; var dbn = _dc?.LastSafetyBanner ?? s.Ban;
    return (e = PR.EvalGuard(Conn, s.Fresh, s.Ban, s.Mode, useMv ? s.MoveBusy : s.EditBusy, s.Role >= UR.Expert, in dsn, dbn, t1, idle, exp, useMv, IsBstepHolding, t1OrAuto)) == "OK";
  }
  private bool Fail(string c, string? m = null) { _er = c; SetMsg(m ?? c, true); RefreshUi(); return false; }
  private bool Fail(CobotCommandResult r) => Fail(r.ErrorCode, $"{r.ErrorCode}: {r.Detail}");
  private bool FailDiag(CobotCommandResult r, string hdr) {
    _st = CS.CompileError; var it = _e.ResolveDiagnostic(r.ErrorCode, r.Detail);
    _dp.ShowDiagnostics([it], $"{hdr}: {r.ErrorCode}"); return Fail(r.ErrorCode, $"{it.Code} (L{it.LineNo}): {it.Message}");
  }
  private bool ArcOff() { var lsn = _ls.Snap; if (_dc is null || !DC.IsArcOff(in lsn)) return false; var d = _dc.LastSnapshot; return DC.IsArcOff(in d); }
  private void RefreshUi() {
    if (_cEp != 0 && !EpochOk) { _cEp = 0; _st = CS.Uncompiled; _sh = ""; _bc = _ic = 0; _dp.Clear(); }
    var s = _ls; var g = s.ComputeGates(Conn, _dc?.LastSafetyBanner, ArcOff(), _st, EpochOk, _e.ActiveIsrName is not null, _e.GetCompileLineNumber(_sel) > 0, IsBstepHolding);
    Pill(_cP, _cT, PR.CompilePillState(_st)); Pill(_bP, _bT, PR.BcoPillState(s.Fresh, g.OkB)); _mT.Text = PR.MetaText(_bc, _ic, _sh);
    _bC.IsEnabled = g.CanCmp; _bB.IsEnabled = g.CanBlk;
    if (!g.T1Ed || s.MoveBusy || _st != CS.CompiledOk || !EpochOk || _e.ActiveIsrName is not null) HideBlk();
    ConfirmBlockSelectButton.IsEnabled = _kB.IsVisible && g.T1Ed && !s.MoveBusy && _st == CS.CompiledOk && EpochOk && _e.ActiveIsrName is null;
    _sb["GO"].IsEnabled = g.On; _sb["MSTEP"].IsEnabled = _sb["ISTEP"].IsEnabled = g.T1;
    foreach (var (k, b) in _sb) { bool a = k == s.StepMode; b.Background = a ? T.AccentBlueTint : T.SurfaceBg; b.BorderBrush = a ? T.AccentBlue : T.BorderLine; b.Foreground = a ? T.AccentBlue : T.TextPrimary; }
    _bA.IsEnabled = g.CanAck; _bH.IsEnabled = g.CanHold; _bF.IsEnabled = g.CanFwd; _bS.IsEnabled = g.T1; _bW.IsEnabled = g.CanW; _bO.IsEnabled = g.CanO;
    _tT.Text = PR.FormatTraceSummary(s.Fresh, s.Trace, s.Snap.BurstStatus?.BstepArrowState, s.WarnAck, s.BcoReqFwd);
    _bCrd.BorderThickness = new(g.HiBrd ? 2 : 1);
  }
  private static void Pill(Border p, TextBlock t, (string S, int Tn) v) { var c = PreflightDiagnosticsPanel.Tones[v.Tn]; t.Text = v.S; p.Background = c.Bg; t.Foreground = c.Fg; }
  private void SetMsg(string t, bool e) { _sT.Text = t; _sT.Foreground = e ? T.FaultRed : T.TextMuted; }
  private void PostUi(Action a) { if (_cl()) return; if (Dispatcher.UIThread.CheckAccess()) a(); else Dispatcher.UIThread.Post(() => { if (!_cl()) a(); }); }
  private static Border Cd(Control c, IBrush? bg = null, IBrush? br = null, bool vis = true) { var b = U.Card(c, bg, br, vis: vis); b.Padding = new(8, 5); return b; }
  private static WrapPanel Wr(params Control[] cs) { var w = new WrapPanel(); foreach (var c in cs) { c.Margin = new(0, 0, 5, 4); w.Children.Add(c); } return w; }
}
