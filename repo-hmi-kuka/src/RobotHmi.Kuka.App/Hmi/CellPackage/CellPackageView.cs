using System.ComponentModel;
using System.Windows;
using System.Windows.Automation;
using System.Windows.Controls;
using System.Windows.Controls.Primitives;
using System.Windows.Media;

namespace RobotController.UI.Hmi.CellPackage;

public sealed class CellPackageView : UserControl
{
    private readonly TextBlock _headerTitle = new() { Foreground = Brushes.White, FontSize = 12.5, FontWeight = FontWeights.Bold, VerticalAlignment = VerticalAlignment.Center };
    private readonly TextBlock _revisionBadge = new() { Foreground = Brushes.White, FontWeight = FontWeights.Bold, FontSize = 10.5 };
    private readonly TextBlock _activeValue = new() { FontWeight = FontWeights.Bold }, _draftValue = new() { FontWeight = FontWeights.Bold };
    private readonly Border _writeLockStrip;
    private readonly TextBlock _writeLockText = new() { Foreground = Brush(0x5C, 0x11, 0x09), FontWeight = FontWeights.Bold, VerticalAlignment = VerticalAlignment.Center };
    private readonly Button _stopProgramButton, _refreshButton;
    private readonly TextBlock _catalogCountText = new() { Foreground = Brush(0x36, 0x4E, 0x56), FontWeight = FontWeights.Bold, VerticalAlignment = VerticalAlignment.Center };
    private readonly StackPanel _cardsPanel = new();
    private readonly TextBlock _inlineLeft = new() { FontWeight = FontWeights.Bold, TextTrimming = TextTrimming.CharacterEllipsis };
    private readonly TextBlock _inlineRight = new() { Foreground = Brush(0x7D, 0x26, 0x20), FontWeight = FontWeights.Bold };
    private readonly TextBlock _noticeText = new() { Margin = new Thickness(0, 5, 0, 0), TextWrapping = TextWrapping.Wrap, Foreground = Brush(0x27, 0x42, 0x49), FontSize = 10.5 };
    private readonly Button[] _softkeyButtons = new Button[6];
    private readonly Border[] _softkeyAccents = new Border[6];
    private readonly List<Button> _cardButtons = [];
    private CellPackageViewModel? _vm;
    private string _cardsSignature = "";
    private bool _renderQueued;

    public CellPackageView()
    {
        MinWidth = 515; Height = 696; Background = Brush(0xE5, 0xEC, 0xEB);
        FontFamily = new FontFamily("Tahoma"); FontSize = 11; Foreground = Brush(0x10, 0x24, 0x2C);
        SnapsToDevicePixels = true; UseLayoutRounding = true;
        AutomationProperties.SetName(this, "Start-up Cell and Robot Package");

        var root = new Grid();
        foreach (var h in new[] { new GridLength(28), new GridLength(26), new GridLength(1, GridUnitType.Star), new GridLength(42) })
            root.RowDefinitions.Add(new RowDefinition { Height = h });
        var headerBg = new LinearGradientBrush(Color.FromRgb(0xFF, 0xC0, 0x8B), Color.FromRgb(0xE9, 0x71, 0x25), 90.0);
        headerBg.GradientStops.Insert(1, new GradientStop(Color.FromRgb(0xFF, 0x7F, 0x2C), 0.6));
        var headerDock = new DockPanel { LastChildFill = false };
        DockPanel.SetDock(_headerTitle, Dock.Left);
        var revBox = new Border { Background = new SolidColorBrush(Color.FromArgb(0x55, 0x00, 0x18, 0x20)), CornerRadius = new CornerRadius(2), Padding = new Thickness(6, 1, 6, 1), VerticalAlignment = VerticalAlignment.Center, Child = _revisionBadge };
        DockPanel.SetDock(revBox, Dock.Right);
        headerDock.Children.Add(_headerTitle); headerDock.Children.Add(revBox);
        root.Children.Add(new Border { Padding = new Thickness(9, 0, 9, 0), Background = headerBg, Child = headerDock });
        var subDock = new DockPanel { LastChildFill = false };
        var leftSub = new TextBlock { FontSize = 11.5, VerticalAlignment = VerticalAlignment.Center }; leftSub.Inlines.Add("Active: "); leftSub.Inlines.Add(_activeValue); DockPanel.SetDock(leftSub, Dock.Left);
        var rightSub = new TextBlock { FontSize = 11.5, VerticalAlignment = VerticalAlignment.Center }; rightSub.Inlines.Add("Draft: "); rightSub.Inlines.Add(_draftValue); DockPanel.SetDock(rightSub, Dock.Right);
        subDock.Children.Add(leftSub); subDock.Children.Add(rightSub);
        var subBar = new Border { Background = Brush(0x4E, 0xE2, 0xFF), BorderBrush = Brush(0x6E, 0x8A, 0x90), BorderThickness = new Thickness(0, 0, 0, 1), Padding = new Thickness(9, 0, 9, 0), Child = subDock };
        Grid.SetRow(subBar, 1); root.Children.Add(subBar);
        var body = new Grid { Margin = new Thickness(8) };
        foreach (var h in new[] { GridLength.Auto, GridLength.Auto, new GridLength(1, GridUnitType.Star), GridLength.Auto })
            body.RowDefinitions.Add(new RowDefinition { Height = h });
        _stopProgramButton = new Button { Content = "STOP Program", Background = Brushes.White, BorderBrush = Brush(0x5F, 0x73, 0x7A), FontWeight = FontWeights.Bold, Padding = new Thickness(8, 2, 8, 2) };
        AutomationProperties.SetName(_stopProgramButton, "Stop program to unlock cell setup");
        _stopProgramButton.Click += async (_, _) => { if (_vm is not null) await _vm.StopProgramCommand.ExecuteAsync(null); };
        var lockDock = new DockPanel { LastChildFill = false }; DockPanel.SetDock(_writeLockText, Dock.Left); DockPanel.SetDock(_stopProgramButton, Dock.Right);
        lockDock.Children.Add(_writeLockText); lockDock.Children.Add(_stopProgramButton);
        _writeLockStrip = new Border { Background = Brush(0xFF, 0xE5, 0xDE), BorderBrush = Brush(0xC2, 0x4B, 0x3B), BorderThickness = new Thickness(1), Padding = new Thickness(8, 5, 8, 5), Margin = new Thickness(0, 0, 0, 6), Child = lockDock };
        body.Children.Add(_writeLockStrip);
        _refreshButton = new Button { Content = "Refresh", Height = 24, Padding = new Thickness(10, 0, 10, 0), FontSize = 10.5, FontWeight = FontWeights.Bold, Foreground = Brush(0x10, 0x24, 0x2C), Background = Brush(0xF3, 0xF7, 0xF7), BorderBrush = Brush(0x6E, 0x85, 0x8C), BorderThickness = new Thickness(1) };
        AutomationProperties.SetName(_refreshButton, "Refresh Robot and External Axis Catalog");
        _refreshButton.Click += (_, _) => _vm?.RefreshCatalog();
        var toolbar = new DockPanel { LastChildFill = false, Margin = new Thickness(0, 0, 0, 6) }; DockPanel.SetDock(_catalogCountText, Dock.Left); DockPanel.SetDock(_refreshButton, Dock.Right);
        toolbar.Children.Add(_catalogCountText); toolbar.Children.Add(_refreshButton);
        Grid.SetRow(toolbar, 1); body.Children.Add(toolbar);
        var scroll = new ScrollViewer { VerticalScrollBarVisibility = ScrollBarVisibility.Auto, HorizontalScrollBarVisibility = ScrollBarVisibility.Disabled, Content = _cardsPanel };
        Grid.SetRow(scroll, 2); body.Children.Add(scroll);
        var stripDock = new DockPanel { LastChildFill = false }; DockPanel.SetDock(_inlineLeft, Dock.Left); DockPanel.SetDock(_inlineRight, Dock.Right);
        stripDock.Children.Add(_inlineLeft); stripDock.Children.Add(_inlineRight);
        var footerStack = new StackPanel { Margin = new Thickness(0, 6, 0, 0) };
        footerStack.Children.Add(new Border { Background = Brush(0xD6, 0xE2, 0xE2), BorderBrush = Brush(0x8C, 0xA0, 0xA4), BorderThickness = new Thickness(1), Padding = new Thickness(8, 5, 8, 5), Child = stripDock });
        footerStack.Children.Add(_noticeText);
        Grid.SetRow(footerStack, 3); body.Children.Add(footerStack);
        Grid.SetRow(body, 2); root.Children.Add(body);
        var skGrid = new UniformGrid { Rows = 1, Columns = 6 };
        var skBg = new LinearGradientBrush(Color.FromRgb(0xDB, 0xE6, 0xE3), Color.FromRgb(0x7B, 0x90, 0x90), 90.0);
        skBg.GradientStops.Insert(1, new GradientStop(Color.FromRgb(0xA9, 0xBF, 0xBE), 0.48));
        for (int i = 0; i < 6; i++)
        {
            int idx = i;
            var accent = new Border { Height = 3, VerticalAlignment = VerticalAlignment.Top, Background = Brush(0xFF, 0x7F, 0x2C), Visibility = Visibility.Collapsed };
            var label = new TextBlock { FontWeight = FontWeights.Bold, FontSize = 11, Foreground = Brush(0x05, 0x19, 0x29), HorizontalAlignment = HorizontalAlignment.Center, VerticalAlignment = VerticalAlignment.Center };
            var cellGrid = new Grid(); cellGrid.Children.Add(accent); cellGrid.Children.Add(label);
            var btn = new Button { Margin = new Thickness(0, 0, 3, 0), Padding = new Thickness(0), Background = skBg, BorderBrush = Brush(0x4E, 0x5E, 0x63), BorderThickness = new Thickness(1), HorizontalContentAlignment = HorizontalAlignment.Stretch, VerticalContentAlignment = VerticalAlignment.Stretch, Content = cellGrid, Tag = label };
            btn.Click += async (_, _) => { if (_vm is not null && idx < _vm.Softkeys.Count) await _vm.SoftkeyCommand.ExecuteAsync(_vm.Softkeys[idx].Action); };
            _softkeyButtons[i] = btn; _softkeyAccents[i] = accent; skGrid.Children.Add(btn);
        }
        var skBar = new Border { Background = Brush(0x84, 0xA1, 0xA6), BorderBrush = Brush(0x55, 0x6B, 0x70), BorderThickness = new Thickness(0, 1, 0, 0), Padding = new Thickness(3, 3, 0, 3), Child = skGrid };
        Grid.SetRow(skBar, 3); root.Children.Add(skBar);
        Content = root;
        DataContextChanged += OnDataContextChanged; Loaded += (_, _) => Render(); IsVisibleChanged += (_, _) => { if (IsVisible) Render(); };
    }

    public Border WriteLockStrip => _writeLockStrip;
    public TextBlock WriteLockReasonText => _writeLockText;
    public TextBlock AppliedBadgeText => _revisionBadge;
    public TextBlock NoticeLabel => _noticeText;
    public IReadOnlyList<Button> CardButtons => _cardButtons;
    public IReadOnlyList<Button> SoftkeyButtons => _softkeyButtons;
    public Button RefreshButton => _refreshButton;
    private void OnDataContextChanged(object sender, DependencyPropertyChangedEventArgs e)
    {
        if (_vm is not null) _vm.PropertyChanged -= OnVmPropertyChanged;
        _vm = e.NewValue as CellPackageViewModel;
        _cardsSignature = "";
        if (_vm is not null) { _vm.PropertyChanged += OnVmPropertyChanged; Render(); }
    }
    private void OnVmPropertyChanged(object? s, PropertyChangedEventArgs e)
    {
        if (_renderQueued || (!IsVisible && _cardsSignature.Length > 0)) return;
        _renderQueued = true;
        _ = Dispatcher.BeginInvoke(() => { _renderQueued = false; Render(); }, System.Windows.Threading.DispatcherPriority.Render);
    }
    public void Render()
    {
        if (_vm is null) return;
        _headerTitle.Text = _vm.HeaderTitle; _revisionBadge.Text = _vm.AppliedRevisionBadge;
        _activeValue.Text = _vm.ActiveDisplayValue; _draftValue.Text = _vm.DraftDisplayValue;
        _writeLockStrip.Visibility = _vm.IsWriteLocked ? Visibility.Visible : Visibility.Collapsed;
        _writeLockText.Text = _vm.WriteLockReason;
        _stopProgramButton.Visibility = _vm.IsConnectedFresh && !_vm.IsExecutionIdle ? Visibility.Visible : Visibility.Collapsed;
        _refreshButton.IsEnabled = !_vm.Busy;
        _inlineLeft.Text = _vm.InlineStripLeft; _inlineRight.Text = _vm.InlineStripRight; _noticeText.Text = _vm.Notice;

        var cards = _vm.RobotCards;
        _catalogCountText.Text = $"Discovered Robot Packages ({cards.Count})";
        string sig = $"{cards.Count}|{_vm.AppliedModelId}|{_vm.DraftModelId}|{_vm.Busy}|{string.Join(',', cards.Select(c => $"{c.ModelId}:{c.RobotName}:{c.DetailLine}"))}";
        if (!string.Equals(sig, _cardsSignature, StringComparison.Ordinal))
        {
            _cardsSignature = sig; _cardsPanel.Children.Clear(); _cardButtons.Clear();
            foreach (var card in cards)
            {
                var topDock = new DockPanel { LastChildFill = false };
                var title = new TextBlock { Text = $"{card.Brand} · {card.RobotName} ({card.ModelId})", FontSize = 11.5, FontWeight = FontWeights.Bold };
                DockPanel.SetDock(title, Dock.Left);
                var tags = new StackPanel { Orientation = Orientation.Horizontal };
                if (card.IsApplied) tags.Children.Add(MakeTag("APPLIED", Brush(0x1E, 0x7E, 0x45)));
                if (card.IsDraft) tags.Children.Add(MakeTag("DRAFT", Brush(0xFF, 0x7F, 0x2C)));
                DockPanel.SetDock(tags, Dock.Right); topDock.Children.Add(title); topDock.Children.Add(tags);
                var stack = new StackPanel(); stack.Children.Add(topDock);
                stack.Children.Add(new TextBlock { Text = card.DetailLine, FontSize = 10.5, Foreground = Brush(0x42, 0x58, 0x60), Margin = new Thickness(0, 2, 0, 0) });
                string id = card.ModelId;
                var btn = new Button { Margin = new Thickness(0, 0, 0, 6), Padding = new Thickness(9, 7, 9, 7), HorizontalContentAlignment = HorizontalAlignment.Stretch, Background = card.IsDraft ? Brush(0xFF, 0xF2, 0xE4) : Brushes.White, BorderBrush = card.IsDraft ? Brush(0xFF, 0x7F, 0x2C) : Brush(0x8B, 0xA0, 0xA5), BorderThickness = new Thickness(card.IsDraft ? 2 : 1), IsEnabled = !_vm.Busy, Content = stack, Tag = id };
                AutomationProperties.SetName(btn, $"Robot Package {id}"); btn.Click += (_, _) => _vm?.SelectDraftRobot(id);
                _cardsPanel.Children.Add(btn); _cardButtons.Add(btn);
            }
        }

        var sks = _vm.Softkeys;
        for (int i = 0; i < 6 && i < sks.Count; i++)
        {
            var sk = sks[i]; var btn = _softkeyButtons[i];
            if (btn.Tag is TextBlock tb) tb.Text = sk.Label;
            _softkeyAccents[i].Visibility = sk.Accent ? Visibility.Visible : Visibility.Collapsed;
            btn.IsEnabled = sk.Enabled; btn.Opacity = sk.Enabled ? 1.0 : 0.48;
            AutomationProperties.SetName(btn, $"Cell Softkey {sk.Label}");
        }
    }
    private static Border MakeTag(string text, SolidColorBrush bg) => new() { Background = bg, CornerRadius = new CornerRadius(2), Padding = new Thickness(5, 1, 5, 1), Margin = new Thickness(4, 0, 0, 0), Child = new TextBlock { Text = text, Foreground = Brushes.White, FontSize = 9.5, FontWeight = FontWeights.Bold } };
    private static SolidColorBrush Brush(byte r, byte g, byte b) { var br = new SolidColorBrush(Color.FromRgb(r, g, b)); br.Freeze(); return br; }
}
