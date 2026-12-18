using System.Text.Json.Nodes;
using Avalonia.Automation;
using Avalonia.Controls;
using Avalonia.Layout;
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

public enum DigitalIoFilter { All, Inputs, Outputs, ActiveHigh, SubmitOwned }

/// <summary>M6-01 (UP-07) 64-ch Digital I/O Bank Grid (DI 1..64 RO, DO 1..64 safe T1+IDLE toggle, SPS lock badges, 0 GAP-04/05 stubs).</summary>
public sealed class DigitalIoBankGrid : UserControl
{
  private const int ChannelCount = 64;
  private static readonly IBrush HiBg = T.Brush(0xDC, 0xFC, 0xE7), HiBr = T.SafeGreen, HiFg = T.Brush(0x14, 0x53, 0x2D);
  private static readonly (DigitalIoFilter F, string L)[] FilterDefs = [
    (DigitalIoFilter.All, "All (128)"), (DigitalIoFilter.Inputs, "Inputs DI"),
    (DigitalIoFilter.Outputs, "Outputs DO"), (DigitalIoFilter.ActiveHigh, "Active HI"), (DigitalIoFilter.SubmitOwned, "Submit-Owned")];

  private readonly DC? _dc; private readonly Action? _onMutated;
  private readonly Dictionary<DigitalIoFilter, B> _flt = new(); private readonly Dictionary<int, Border> _spsBadges = new();
  private readonly Border[] _diCards = new Border[ChannelCount]; private readonly TB[] _diLabels = new TB[ChannelCount];
  private readonly B[] _doBtns = new B[ChannelCount]; private readonly TB[] _doLabels = new TB[ChannelCount];
  private readonly TB _sum, _st, _err; private readonly Border _diSection, _doSection;
  private SafetyBannerEvaluation _ev = M4Ui.OffEval; private M _md = M.ManualT1; private UR _rl = UR.Operator;
  private TelemetrySnapshotV11 _sn; private DigitalIoBankDto? _bank; private ulong _conflictMask; private bool _fr, _bz;

  public DigitalIoFilter ActiveFilter { get; private set; } = DigitalIoFilter.All;
  public string SearchQuery { get; private set; } = "";
  public DigitalIoBankDto? LastBank => _bank;
  public ulong HighlightedConflictMask64 => _conflictMask;
  public string LastErrorCode { get; private set; } = "";
  public string DisplayedSummary => _sum.Text ?? ""; public string DisplayedStatus => _st.Text ?? ""; public string DisplayedError => _err.Text ?? "";
  public bool CanToggleOutputs => _fr && _ev.State == SafetyBannerState.SafeReady && !_ev.MotionLocked
    && _md == M.ManualT1 && _sn.Status?.RunnerState == "IDLE" && !_bz && _rl >= UR.Operator;
  public TextBox SearchBox { get; }
  public IReadOnlyDictionary<DigitalIoFilter, B> FilterButtons => _flt;
  public IReadOnlyList<Border> InputCards => _diCards;
  public IReadOnlyList<B> OutputButtons => _doBtns;
  public IReadOnlyDictionary<int, Border> SubmitLockBadges => _spsBadges;

  public DigitalIoBankGrid(DC? dc, Action? onMutated = null)
  {
    _dc = dc; _onMutated = onMutated;
    _sum = U.Mono("DI: — | DO: — | SPS: — | Mode: OFFLINE", T.TextMuted, 11);
    _st = T.MakeText("Offline — Digital I/O unknown (F058).", 11, T.TextMuted, FW.SemiBold, true);
    _err = T.MakeText("", 11, T.FaultRed, FW.Bold, true);
    SearchBox = U.Box("IoSearchBox", "Search pin (4, DO4, DI12, SPS, HI)...", 260, 32);
    SearchBox.TextChanged += (_, _) => SetSearchQuery(SearchBox.Text);

    var fltRow = new WrapPanel { Orientation = Orientation.Horizontal };
    foreach (var (f, lbl) in FilterDefs)
    { var fk = f; var b = U.Btn("IoFilter_" + f, lbl, 96, 48, () => SetFilter(fk)); b.Margin = new(0, 0, 6, 6); _flt[f] = b; fltRow.Children.Add(b); }

    WrapPanel diWrap = new(), doWrap = new();
    for (int i = 0; i < ChannelCount; i++)
    {
      int pin = i + 1;
      var dit = U.Mono($"DI {pin:D2}\n—", T.TextPrimary, 11); dit.TextAlignment = TextAlignment.Center;
      var dic = new Border { Name = $"DiCard_{pin}", MinWidth = 112, MinHeight = 52, Margin = new(0, 0, 6, 6), Padding = new(6, 4),
        Background = T.SurfaceBg, BorderBrush = T.BorderLine, BorderThickness = new(1), CornerRadius = new(8), Child = dit };
      AutomationProperties.SetName(dic, $"DI {pin}"); _diLabels[i] = dit; _diCards[i] = dic; diWrap.Children.Add(dic);

      var dot = U.Mono($"DO {pin:D2}\n—", T.TextPrimary, 11); dot.TextAlignment = TextAlignment.Center;
      var sps = new Border { Name = $"DoSpsBadge_{pin}", Background = T.AmberTint, BorderBrush = T.WarningAmber, BorderThickness = new(1), CornerRadius = new(4),
        Padding = new(4, 1), HorizontalAlignment = HorizontalAlignment.Right, VerticalAlignment = VerticalAlignment.Top, IsVisible = false, Child = T.MakeText("SPS", 9, T.AmberText, FW.Bold) };
      var cell = new Grid(); cell.Children.Add(dot); cell.Children.Add(sps);
      var dob = T.CreateTouchButton($"DoBtn_{pin}", cell, 116, 56, T.SurfaceBg, T.TextPrimary);
      dob.Margin = new(0, 0, 6, 6); dob.Padding = new(6, 4); dob.HorizontalContentAlignment = HorizontalAlignment.Stretch; dob.VerticalContentAlignment = VerticalAlignment.Stretch;
      AutomationProperties.SetName(dob, $"DO {pin}"); dob.Click += (_, _) => _ = TryToggleOutput(pin);
      _doLabels[i] = dot; _doBtns[i] = dob; _spsBadges[pin] = sps; doWrap.Children.Add(dob);
    }

    _diSection = U.Card(U.Col(6, U.H("Digital Inputs DI[1..64] (Read-Only)", 13), diWrap));
    _doSection = U.Card(U.Col(6, U.H("Digital Outputs DO[1..64] (Write in T1 + IDLE only)", 13), doWrap));
    Content = U.DockEnd(U.Col(6, U.Row(8, SearchBox, _sum), fltRow, _st, _err), new ScrollViewer { Name = "DigitalIoScroll", Content = U.Col(10, _doSection, _diSection) }, Dock.Top);
    SetFilter(DigitalIoFilter.All); RefreshCards();
  }

  public void SetFilter(DigitalIoFilter filter) { ActiveFilter = filter; foreach (var (k, b) in _flt) M4Ui.Sel(b, k == filter); ApplyVisibility(); }
  public void SetSearchQuery(string? query)
  {
    string q = (query ?? "").Trim(); if (string.Equals(SearchQuery, q, StringComparison.Ordinal)) return;
    SearchQuery = q; if (!string.Equals(SearchBox.Text ?? "", q, StringComparison.Ordinal)) SearchBox.Text = q; ApplyVisibility();
  }
  public void ApplyBank(DigitalIoBankDto? bank) { _bank = bank; RefreshCards(); }

  public void ApplyLiveState(SafetyBannerEvaluation ev, M mode, UR role, bool conn, in TelemetrySnapshotV11 sn, ulong conflictMask64)
  {
    _ev = ev; _md = mode; _rl = role; _sn = sn; _conflictMask = conflictMask64;
    _fr = M4Ui.IsFresh(conn, ev, in sn);
    _bz = _fr && RobotStatePopoverView.IsBurstOrJobActive(sn.Status, sn.BurstStatus);
    if (!_fr) { _bank = null; _st.Text = "Offline — Digital I/O unknown (F058)."; }
    else _st.Text = CanToggleOutputs ? "T1 + IDLE: DO[1..64] writable (except SPS-owned pins)." : $"Read-Only ({mode} / {sn.Status?.RunnerState ?? "UNKNOWN"}{(_bz ? " / BUSY" : "")}).";
    RefreshCards();
  }

  public bool IsSubmitOwned(int pin) => _fr && _bank is { } b && pin is >= 1 and <= ChannelCount && Bit(b.SubmitOwnedOutMask64, pin);

  public bool TryToggleOutput(int pin, bool? explicitValue = null)
  {
    if (pin is < 1 or > ChannelCount) return Err("INVALID_PAYLOAD", "invalid_pin");
    if (!_fr || _dc is null) return Err("DISCONNECTED");
    if (_ev.State != SafetyBannerState.SafeReady || _ev.MotionLocked) return Err("SAFETY_MOTION_LOCKED", _ev.Reason);
    if (_md != M.ManualT1) return Err("MODE_FORBIDDEN", "manual_mode_required");
    if (_bz || _sn.Status?.RunnerState != "IDLE") return Err("BUSY", "burst_or_motion_active");
    if (_rl < UR.Operator) return Err("INSUFFICIENT_ROLE");
    if (IsSubmitOwned(pin) || Bit(_conflictMask, pin)) return Err("PREFLIGHT_FAILED", "submit_owned_output_pin");

    bool next = explicitValue ?? !(_bank is { } cur && Bit(cur.DigitalOutMask64, pin));
    var r = _dc.SendCommand("SET_DIGITAL_OUTPUT_SAFE", new JsonObject { ["pin"] = pin, ["value"] = next });
    if (!r.Ok) return Err(r.ErrorCode, r.Detail);
    if (IpcCodec.TryReadDigitalOutputUpdated(r.Envelope?.Payload) is not { } upd || upd.Pin != pin) return Err("INVALID_REPLY", "malformed_digital_output_reply");
    if (_bank is { } b)
    {
      ulong rob = upd.Value ? (b.RobotOutMask64 | (1UL << (pin - 1))) : (b.RobotOutMask64 & ~(1UL << (pin - 1)));
      _bank = b with { DigitalOutMask64 = upd.DigitalOutMask64, RobotOutMask64 = rob };
    }
    LastErrorCode = _err.Text = ""; _st.Text = $"DO[{pin}] -> {(upd.Value ? "HI" : "LO")} (ok).";
    RefreshCards(); _onMutated?.Invoke(); return true;
  }

  private void RefreshCards()
  {
    bool ok = _fr && _bank is not null, canWr = CanToggleOutputs;
    ulong din = ok ? _bank!.DigitalInMask64 : 0UL, dout = ok ? _bank!.DigitalOutMask64 : 0UL, sown = ok ? _bank!.SubmitOwnedOutMask64 : 0UL, conf = ok ? _conflictMask : 0UL;
    int diHi = 0, doHi = 0, spsCnt = 0;
    for (int i = 0; i < ChannelCount; i++)
    {
      int pin = i + 1;
      bool inOn = ok && Bit(din, pin), outOn = ok && Bit(dout, pin), owned = ok && Bit(sown, pin), cfl = ok && Bit(conf, pin);
      if (inOn) diHi++; if (outOn) doHi++; if (owned) spsCnt++;
      _diLabels[i].Text = ok ? $"DI {pin:D2}\n{(inOn ? "HI" : "LO")}" : $"DI {pin:D2}\n—";
      _diLabels[i].Foreground = inOn ? HiFg : T.TextPrimary; _diCards[i].Background = inOn ? HiBg : T.SurfaceBg; _diCards[i].BorderBrush = inOn ? HiBr : T.BorderLine;

      _doLabels[i].Text = ok ? $"DO {pin:D2}\n{(outOn ? "HI" : "LO")}" : $"DO {pin:D2}\n—";
      _doLabels[i].Foreground = cfl ? T.FaultRed : outOn ? T.AccentBlue : T.TextPrimary;
      _doBtns[i].Background = cfl ? T.ErrorTint : outOn ? T.AccentBlueTint : owned ? T.AmberTint : T.SurfaceBg;
      _doBtns[i].BorderBrush = cfl ? T.FaultRed : owned ? T.WarningAmber : outOn ? T.AccentBlue : T.BorderLine;
      _doBtns[i].BorderThickness = new(cfl || owned ? 2 : 1); _doBtns[i].IsEnabled = ok && canWr && !owned && !cfl;
      _spsBadges[pin].IsVisible = owned;
      ToolTip.SetTip(_doBtns[i], !ok ? "Offline (F058)" : cfl ? "SPS.SUB $OUT conflict — locked"
        : owned ? "Owned by SPS.SUB — locked" : canWr ? "Tap to toggle DO" : "Read-only outside T1+IDLE");
    }
    _sum.Text = ok ? $"DI HI: {diHi}/64 | DO HI: {doHi}/64 | SPS-Owned: {spsCnt} | Submit: {_bank!.SubmitState}" : "DI: — | DO: — | SPS: — | Mode: OFFLINE";
    ApplyVisibility();
  }

  private void ApplyVisibility()
  {
    bool ok = _fr && _bank is not null;
    ulong din = ok ? _bank!.DigitalInMask64 : 0UL, dout = ok ? _bank!.DigitalOutMask64 : 0UL, sown = ok ? _bank!.SubmitOwnedOutMask64 : 0UL;
    string q = SearchQuery; int diVis = 0, doVis = 0;
    for (int i = 0; i < ChannelCount; i++)
    {
      int pin = i + 1;
      bool inOn = ok && Bit(din, pin), outOn = ok && Bit(dout, pin), owned = ok && Bit(sown, pin), cfl = ok && Bit(_conflictMask, pin);
      bool showDi = (ActiveFilter is DigitalIoFilter.All or DigitalIoFilter.Inputs || (ActiveFilter == DigitalIoFilter.ActiveHigh && inOn)) && Matches(q, "DI", pin, inOn, false);
      bool showDo = (ActiveFilter is DigitalIoFilter.All or DigitalIoFilter.Outputs || (ActiveFilter == DigitalIoFilter.ActiveHigh && outOn)
        || (ActiveFilter == DigitalIoFilter.SubmitOwned && (owned || cfl))) && Matches(q, "DO", pin, outOn, owned);
      _diCards[i].IsVisible = showDi; if (showDi) diVis++; _doBtns[i].IsVisible = showDo; if (showDo) doVis++;
    }
    _diSection.IsVisible = diVis > 0; _doSection.IsVisible = doVis > 0;
  }

  private static bool Matches(string q, string k, int p, bool on, bool owned) => q.Length == 0
    || $"{k}{p}".Contains(q, StringComparison.OrdinalIgnoreCase) || $"{k} {p:D2}".Contains(q, StringComparison.OrdinalIgnoreCase)
    || $"{k}[{p}]".Contains(q, StringComparison.OrdinalIgnoreCase) || p.ToString().Contains(q, StringComparison.OrdinalIgnoreCase)
    || (on ? "HI" : "LO").Equals(q, StringComparison.OrdinalIgnoreCase) || (owned && "SPS".Contains(q, StringComparison.OrdinalIgnoreCase));
  private bool Err(string code, string detail = "") { LastErrorCode = code; _err.Text = detail.Length == 0 ? code : $"{code}: {detail}"; return false; }
  private static bool Bit(ulong mask, int pin) => ((mask >> (pin - 1)) & 1UL) != 0UL;
}
