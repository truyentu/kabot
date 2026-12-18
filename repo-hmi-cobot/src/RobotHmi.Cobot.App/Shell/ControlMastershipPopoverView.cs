using Avalonia;
using Avalonia.Automation;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;
using Avalonia.Threading;
using RobotHmi.Cobot.Bridge;
using RobotHmi.Cobot.DesignSystem;
using RobotHmi.Protocol;
using T = RobotHmi.Cobot.DesignSystem.PolyScopeXTokens;

namespace RobotHmi.Cobot.Shell;

/// <summary>ICD-07 Exclusive Control Mastership popover for PolyScope X (Acquire / Release / Refresh / masked ADMIN Takeover).</summary>
public sealed class ControlMastershipPopoverView : UserControl
{
    private readonly Border _headlineBanner;
    private readonly TextBlock _headlineText, _summaryText, _noticeText;
    private readonly Button _acquireBtn, _releaseBtn, _refreshBtn, _takeoverBtn;
    private readonly TextBox _passcodeBox;
    private CobotDaemonClient? _client;
    private Action? _onUpdated;
    private CobotControlAuthoritySnapshot? _authority;
    private (bool Connected, bool Local, bool Other, bool Strict, ulong Epoch) _authNoticeSig;
    private bool _busy, _connected;
    private string _notice = "";

    public Button AcquireButton => _acquireBtn;
    public Button ReleaseButton => _releaseBtn;
    public Button RefreshButton => _refreshBtn;
    public Button AdminTakeoverButton => _takeoverBtn;
    public TextBox AdminPasscodeBox => _passcodeBox;
    public string DisplayedHeadline => _headlineText.Text ?? "";
    public string DisplayedSummary => _summaryText.Text ?? "";
    public string DisplayedNotice => _noticeText.Text ?? "";
    public bool CanAcquire => !_busy && _connected && _client is not null && _authority is { Connected: true, Supported: true, IdentityAwareTransport: true, IsLocalHolder: false, HeldByOther: false };
    public bool CanRelease => !_busy && _connected && _client is not null && _authority is { Connected: true, Supported: true, IsLocalHolder: true };
    public bool CanForceTakeover => !_busy && _connected && _client is not null && _authority is { Connected: true, Supported: true, IdentityAwareTransport: true, HeldByOther: true };
    public bool CanRefresh => !_busy && _connected && _client is not null && _authority is { Connected: true, Supported: true };

    public ControlMastershipPopoverView()
    {
        _headlineText = T.MakeText("OFFLINE · No control authority", 12, Brushes.White, FontWeight.Bold, true);
        _headlineBanner = new Border { CornerRadius = new CornerRadius(4), Padding = new Thickness(10, 6), Background = T.Brush(0x64, 0x74, 0x8B), Child = _headlineText };
        _summaryText = T.MakeText("Emergency Stop (6 commands) remains unconditional regardless of mastership.", 11.5, T.TextPrimary, wrap: true);
        _noticeText = T.MakeText("ICD-07: Connect never auto-acquires. Release/expiry cuts motion & resets role to OPERATOR.", 11, T.AmberText, wrap: true);
        _acquireBtn = MakeActionBtn("MastershipAcquireBtn", "Acquire", 110, T.SafeGreen, Brushes.White); _acquireBtn.Click += async (_, _) => await RunAcquireAsync();
        _releaseBtn = MakeActionBtn("MastershipReleaseBtn", "Release", 110, T.SubtleBg, T.TextPrimary); _releaseBtn.Click += async (_, _) => await RunReleaseAsync();
        _refreshBtn = MakeActionBtn("MastershipRefreshBtn", "Refresh", 110, T.SubtleBg, T.TextPrimary); _refreshBtn.Click += async (_, _) => await RunRefreshAsync();
        _passcodeBox = new TextBox { Name = "MastershipAdminPasscodeBox", PasswordChar = '•', Watermark = "ADMIN passcode (never stored)", MinHeight = 44, MaxLength = ControlAuthorityConstants.MaxPasscodeBytes, IsEnabled = false };
        AutomationProperties.SetName(_passcodeBox, "Admin takeover passcode");
        _takeoverBtn = MakeActionBtn("MastershipAdminTakeoverBtn", "Admin Takeover", 136, T.Brush(0xB4, 0x53, 0x09), Brushes.White);
        _takeoverBtn.Margin = new Thickness(6, 0, 0, 0); _takeoverBtn.Click += async (_, _) => await OnAdminTakeoverClickAsync();
        var takeoverRow = new DockPanel { LastChildFill = true }; DockPanel.SetDock(_takeoverBtn, Dock.Right);
        takeoverRow.Children.Add(_takeoverBtn); takeoverRow.Children.Add(_passcodeBox);
        var noticeCard = new Border { Background = T.AmberTint, BorderBrush = T.WarningAmber, BorderThickness = new Thickness(3, 0, 0, 0), Padding = new Thickness(8, 6), Child = _noticeText };
        Content = new StackPanel
        {
            MinWidth = 368, MaxWidth = 420, Spacing = 8, Margin = new Thickness(4),
            Children = { T.MakeText("Control Authority · Mastership Lease (ICD-07)", 13.5, T.TextPrimary, FontWeight.Bold), _headlineBanner, _summaryText,
                new StackPanel { Orientation = Orientation.Horizontal, Spacing = 8, Children = { _acquireBtn, _releaseBtn, _refreshBtn } }, takeoverRow, noticeCard }
        };
        DetachedFromVisualTree += (_, _) => ClearSensitiveInputs();
        RefreshControls();
    }

    public void BindDaemon(CobotDaemonClient? client, Action? onUpdated = null) { _client = client; _onUpdated = onUpdated; ApplyLiveState(client?.ControlAuthority, client?.IsConnected ?? false); }
    public void ClearSensitiveInputs() { _passcodeBox.Text = ""; _passcodeBox.PasswordChar = '•'; }
    public void ApplyLiveState(CobotControlAuthoritySnapshot? authority, bool connected)
    {
        _authority = authority; _connected = connected;
        var sig = BuildSig(authority);
        if (sig != _authNoticeSig) { _authNoticeSig = sig; if (!_busy) _notice = ""; }
        if (!CanForceTakeover) ClearSensitiveInputs();
        RefreshControls();
    }

    public Task<bool> RunAcquireAsync() => RunMastershipActionAsync(CanAcquire, "Acquiring HMI_COBOT mastership lease…",
        async c => { bool ok = await c.AcquireMastershipAsync(); return (ok, ok ? $"Mastership acquired (Epoch #{c.ControlAuthority.LeaseEpoch}, TTL {c.ControlAuthority.LeaseTtlMs} ms)." : FormatFailure(c.ControlAuthority, "Acquire rejected.")); });
    public Task<bool> RunReleaseAsync() => RunMastershipActionAsync(CanRelease, "Releasing mastership lease…",
        async c => { bool ok = await c.ReleaseMastershipAsync(); return (ok, ok ? "Mastership released; motion cut & daemon role reset to OPERATOR." : FormatFailure(c.ControlAuthority, "Release rejected.")); });
    public Task<bool> RunRefreshAsync() => RunMastershipActionAsync(CanRefresh, "",
        async c => { var st = await c.RefreshControlAuthorityAsync(); return (st.Connected, $"Authority synced: {st.LastTransitionReason} (epoch #{st.LeaseEpoch})."); });
    public async Task<bool> ForceTakeoverAsync(string adminPasscode)
    {
        if (!CanForceTakeover || _client is null) return false;
        if (string.IsNullOrEmpty(adminPasscode)) { _notice = "ADMIN passcode is required for force takeover."; RefreshControls(); return false; }
        return await RunMastershipActionAsync(true, "Requesting ADMIN force takeover…",
            async c => { bool ok = await c.ForceTakeoverMastershipAsync(adminPasscode); return (ok, ok ? $"ADMIN takeover confirmed (Epoch #{c.ControlAuthority.LeaseEpoch}). Previous holder evicted." : FormatFailure(c.ControlAuthority, "ADMIN takeover rejected.")); });
    }

    private async Task OnAdminTakeoverClickAsync()
    {
        string pass = _passcodeBox.Text ?? ""; ClearSensitiveInputs();
        try { await ForceTakeoverAsync(pass); } catch { } finally { ClearSensitiveInputs(); }
    }
    private async Task<bool> RunMastershipActionAsync(bool allowed, string pendingNote, Func<CobotDaemonClient, Task<(bool Ok, string Msg)>> action)
    {
        if (!allowed || _client is not { } cli) return false;
        void Begin() { _busy = true; if (pendingNote.Length > 0) _notice = pendingNote; RefreshControls(); }
        if (Dispatcher.UIThread.CheckAccess()) Begin(); else await Dispatcher.UIThread.InvokeAsync(Begin);
        bool ok = false; string msg;
        try { (ok, msg) = await action(cli); }
        catch (Exception ex) { msg = ex.Message; }
        void Done()
        {
            if (ReferenceEquals(_client, cli)) { _authority = cli.ControlAuthority; _connected = cli.IsConnected; _authNoticeSig = BuildSig(_authority); _notice = msg; }
            _busy = false; RefreshControls(); _onUpdated?.Invoke();
        }
        if (Dispatcher.UIThread.CheckAccess()) Done(); else Dispatcher.UIThread.Post(Done);
        return ok;
    }

    private void RefreshControls()
    {
        var a = _authority;
        _headlineBanner.Background = a switch {
            null or { Connected: false } => T.Brush(0x64, 0x74, 0x8B), { Supported: false } => T.Brush(0x47, 0x55, 0x69),
            { IsLocalHolder: true } => T.SafeGreen, { HeldByOther: true } => T.Brush(0xB4, 0x53, 0x09), { StrictMode: true } => T.FaultRed, _ => T.Brush(0x2B, 0x59, 0x68) };
        _headlineText.Text = a switch {
            null or { Connected: false } => "OFFLINE · No control authority", { Supported: false } => "LEGACY DAEMON · Mastership lease unsupported",
            { IsLocalHolder: true } => $"MASTER (THIS COBOT) · Epoch #{a.LeaseEpoch}", { HeldByOther: true } => $"HELD BY OTHER · {a.HolderClientId} ({a.HolderClientKind})",
            { StrictMode: true } => "STRICT MODE · Explicit Acquire required", _ => "COMPAT MODE · No active mastership lease" };
        _summaryText.Text = a is { Connected: true, Supported: true }
            ? $"Policy: {ControlAuthorityCodec.ToWireString(a.PolicyMode)} · Client: {a.LocalClientId} (HMI_COBOT)" +
              (a.MastershipActive ? $" · TTL: {a.RemainingTtlMs}/{a.LeaseTtlMs} ms" : " · Mutators: " + (a.CanDispatchMutators ? "ALLOWED (compat)" : "LOCKED"))
            : "Emergency Stop (6 commands) remains unconditional regardless of mastership.";
        _noticeText.Text = !string.IsNullOrEmpty(_notice) ? _notice
            : a is { LastErrorCode.Length: > 0 } ? FormatFailure(a, "")
            : "ICD-07: Connect never auto-acquires. Release/expiry cuts motion & resets role to OPERATOR. 6 E-Stop commands stay unconditional.";
        _acquireBtn.IsEnabled = CanAcquire; _releaseBtn.IsEnabled = CanRelease; _refreshBtn.IsEnabled = CanRefresh; _passcodeBox.IsEnabled = _takeoverBtn.IsEnabled = CanForceTakeover;
    }

    private static (bool, bool, bool, bool, ulong) BuildSig(CobotControlAuthoritySnapshot? a) => a is null ? default : (a.Connected, a.IsLocalHolder, a.HeldByOther, a.StrictMode, a.LeaseEpoch);
    private static string FormatFailure(CobotControlAuthoritySnapshot a, string fallback) => string.IsNullOrEmpty(a.LastErrorCode) ? fallback : $"{a.LastErrorCode}{(string.IsNullOrEmpty(a.LastErrorDetail) ? "" : ": " + a.LastErrorDetail)}";
    private static Button MakeActionBtn(string name, string text, double w, IBrush bg, IBrush fg) { var b = T.CreateTouchButton(name, text, w, 44, bg, fg); b.FontWeight = FontWeight.Bold; b.IsEnabled = false; AutomationProperties.SetName(b, text); return b; }
}
