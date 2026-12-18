using System.Globalization;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Input.TextInput;
using Avalonia.Interactivity;
using Avalonia.Layout;
using Avalonia.Media;

namespace RobotHmi.Cobot.DesignSystem;

/// <summary>UP-11 touchscreen numeric keypad (>= 52x52 px) blocking Vietnamese IME, comma decimals, NaN/Inf, -0.0, and out-of-range inputs.</summary>
public sealed class TouchNumericKeypadDialog : Window
{
    public const string ErrEmpty = "EMPTY_INPUT", ErrComma = "COMMA_DECIMAL_REJECTED", ErrInvalidChar = "INVALID_CHAR_OR_IME";
    public const string ErrMalformed = "MALFORMED_NUMBER", ErrNonFinite = "NON_FINITE_NUMBER", ErrOutOfRange = "OUT_OF_RANGE";
    private const int MaxKeyInputLength = 32;

    private readonly double _minValue, _maxValue;
    private readonly TextBox _inputBox;
    private readonly Border _inputBorder;
    private readonly TextBlock _errorText;
    private readonly Button _confirmBtn;
    private readonly List<Button> _keypadButtons = [];
    private double _parsedValue;
    private bool _suppressTextEvent;

    public string UnitLabel { get; }
    public string RawInput => _inputBox.Text ?? "";
    public bool IsCurrentInputValid { get; private set; }
    public string CurrentErrorCode { get; private set; } = "";
    public string CurrentErrorMessage => _errorText.Text ?? "";
    public double? ConfirmedValue { get; private set; }
    public Button ConfirmButton => _confirmBtn;
    public TextBox RawInputBox => _inputBox;
    public IReadOnlyList<Button> KeypadButtons => _keypadButtons;

    public TouchNumericKeypadDialog(string fieldTitle, string unitLabel, double initialValue, double minValue, double maxValue)
    {
        if (!double.IsFinite(minValue) || !double.IsFinite(maxValue) || minValue > maxValue)
            throw new ArgumentOutOfRangeException(nameof(minValue), "Finite range [min, max] with min <= max required.");
        _minValue = minValue; _maxValue = maxValue;
        UnitLabel = string.IsNullOrWhiteSpace(unitLabel) ? "" : unitLabel.Trim();
        Title = string.IsNullOrEmpty(UnitLabel) ? fieldTitle : $"{fieldTitle} ({UnitLabel})";
        Width = 420; MinWidth = 400; MinHeight = 520; SizeToContent = SizeToContent.Height;
        CanResize = false; WindowStartupLocation = WindowStartupLocation.CenterOwner; Background = PolyScopeXTokens.SurfaceBg;

        var closeBtn = PolyScopeXTokens.CreateTouchButton("KeypadCloseBtn", "X", 52, 52);
        closeBtn.Click += (_, _) => CancelAndClose(); _keypadButtons.Add(closeBtn);
        var header = new DockPanel { LastChildFill = true };
        DockPanel.SetDock(closeBtn, Dock.Right); header.Children.Add(closeBtn);
        header.Children.Add(PolyScopeXTokens.MakeText(Title, 16, PolyScopeXTokens.TextPrimary, FontWeight.Bold));

        string rangeStr = string.Format(CultureInfo.InvariantCulture, "Range: [{0:G8} .. {1:G8}] {2}", _minValue, _maxValue, UnitLabel).Trim();
        _inputBox = new TextBox
        {
            Name = "KeypadRawInputBox", Text = double.IsFinite(initialValue) ? FormatInitialDecimal(initialValue) : "",
            MaxLength = MaxKeyInputLength, FontSize = 24, FontWeight = FontWeight.Bold, HorizontalContentAlignment = HorizontalAlignment.Right,
            Foreground = PolyScopeXTokens.TextPrimary, Background = Brushes.Transparent, BorderThickness = new Thickness(0), MinHeight = 48
        };
        InputMethod.SetIsInputMethodEnabled(_inputBox, false);
        _inputBox.TextChanged += (_, _) => { if (!_suppressTextEvent) ValidateAndRefresh(); };
        _inputBorder = new Border { Background = PolyScopeXTokens.CanvasBg, BorderBrush = PolyScopeXTokens.BorderLine, BorderThickness = new Thickness(2),
            CornerRadius = new CornerRadius(8), Padding = new Thickness(10, 4), Child = _inputBox };
        _errorText = PolyScopeXTokens.MakeText("", 12, PolyScopeXTokens.FaultRed, FontWeight.SemiBold, wrap: true);
        _errorText.Name = "KeypadErrorText"; _errorText.MinHeight = 32;

        var backBtn = PolyScopeXTokens.CreateTouchButton("KeypadBackBtn", "DEL", 96, 52); backBtn.Click += (_, _) => ApplyKey("DEL");
        var clearBtn = PolyScopeXTokens.CreateTouchButton("KeypadClearBtn", "Clear", 96, 52); clearBtn.Click += (_, _) => ApplyKey("CLEAR");
        _confirmBtn = PolyScopeXTokens.CreateTouchButton("KeypadConfirmBtn", "Confirm", 140, 52, PolyScopeXTokens.AccentBlue, Brushes.White);
        _confirmBtn.FontWeight = FontWeight.Bold; _confirmBtn.Click += (_, _) => TryConfirmAndClose();
        _keypadButtons.AddRange([backBtn, clearBtn, _confirmBtn]);

        var actions = new Grid { ColumnDefinitions = new ColumnDefinitions("*,8,*,8,1.3*"), Margin = new Thickness(0, 6, 0, 0) };
        Grid.SetColumn(backBtn, 0); Grid.SetColumn(clearBtn, 2); Grid.SetColumn(_confirmBtn, 4);
        actions.Children.Add(backBtn); actions.Children.Add(clearBtn); actions.Children.Add(_confirmBtn);

        Content = new StackPanel { Margin = new Thickness(16), Spacing = 10, Children = { header, PolyScopeXTokens.MakeText(rangeStr, 12, PolyScopeXTokens.TextMuted), _inputBorder, _errorText, BuildKeypadGrid(), actions } };
        AddHandler(KeyDownEvent, OnDialogKeyDown, RoutingStrategies.Tunnel);
        ValidateAndRefresh();
    }

    public static bool TryParseIndustrialDouble(
        string? raw, double minValue, double maxValue, out double value, out string errorCode, out string errorMessage)
    {
        value = double.NaN;
        if (!double.IsFinite(minValue) || !double.IsFinite(maxValue) || minValue > maxValue)
            return Fail(ErrOutOfRange, "Invalid keypad bounds.", out errorCode, out errorMessage);
        if (string.IsNullOrEmpty(raw)) return Fail(ErrEmpty, "Value is required.", out errorCode, out errorMessage);
        if (raw.IndexOf(',') >= 0) return Fail(ErrComma, "IME/Locale Guard: Comma ',' rejected — use '.' decimal point.", out errorCode, out errorMessage);

        int dotCount = 0;
        for (int i = 0; i < raw.Length; i++)
        {
            char c = raw[i];
            if (c is >= '0' and <= '9' || (c == '-' && i == 0)) continue;
            if (c == '.') { if (++dotCount > 1) return Fail(ErrMalformed, "Malformed number: duplicate decimal point.", out errorCode, out errorMessage); continue; }
            string safeChar = char.IsControl(c) ? $"U+{(int)c:X4}" : c.ToString();
            return Fail(ErrInvalidChar, $"IME/Guard: Forbidden character '{safeChar}' rejected (ASCII 0-9, '.', '-' only).", out errorCode, out errorMessage);
        }
        if (raw is "-" or "." or "-.") return Fail(ErrMalformed, "Incomplete number.", out errorCode, out errorMessage);

        const NumberStyles style = NumberStyles.AllowLeadingSign | NumberStyles.AllowDecimalPoint;
        if (!double.TryParse(raw, style, CultureInfo.InvariantCulture, out double parsed) || !double.IsFinite(parsed))
            return Fail(ErrNonFinite, "Non-finite or overflow value rejected (NaN/Infinity blocked).", out errorCode, out errorMessage);
        if (parsed == 0.0) parsed = 0.0;
        if (parsed < minValue || parsed > maxValue)
            return Fail(ErrOutOfRange, string.Format(CultureInfo.InvariantCulture, "Out of range [{0:G8} .. {1:G8}].", minValue, maxValue), out errorCode, out errorMessage);

        value = parsed; errorCode = ""; errorMessage = ""; return true;
    }

    public void SetRawInput(string text) { _suppressTextEvent = true; _inputBox.Text = text ?? ""; _suppressTextEvent = false; ValidateAndRefresh(); }

    public void ApplyKey(string? key) => SetRawInput(key switch
    {
        null or "" => RawInput,
        "CLEAR" => "",
        "DEL" => RawInput.Length > 0 ? RawInput[..^1] : "",
        "+/-" => RawInput.StartsWith('-') ? RawInput[1..] : (RawInput.Length < MaxKeyInputLength ? "-" + RawInput : RawInput),
        _ => RawInput.Length + key.Length <= MaxKeyInputLength ? RawInput + key : RawInput
    });

    public bool TryConfirmAndClose() { ValidateAndRefresh(); if (!IsCurrentInputValid) return false; ConfirmedValue = _parsedValue; Close(ConfirmedValue); return true; }
    public void CancelAndClose() { ConfirmedValue = null; Close(null); }

    private Grid BuildKeypadGrid()
    {
        string[] keys = ["7", "8", "9", "4", "5", "6", "1", "2", "3", "+/-", "0", "."];
        var grid = new Grid { ColumnDefinitions = new ColumnDefinitions("*,8,*,8,*"), RowDefinitions = new RowDefinitions("52,8,52,8,52,8,52") };
        for (int idx = 0; idx < keys.Length; idx++)
        {
            string k = keys[idx];
            var btn = PolyScopeXTokens.CreateTouchButton($"KeypadKey_{idx}", k, 52, 52);
            btn.FontSize = 18; btn.FontWeight = FontWeight.Bold; btn.Click += (_, _) => ApplyKey(k);
            Grid.SetRow(btn, (idx / 3) * 2); Grid.SetColumn(btn, (idx % 3) * 2); grid.Children.Add(btn); _keypadButtons.Add(btn);
        }
        return grid;
    }

    private void OnDialogKeyDown(object? sender, KeyEventArgs e)
    {
        if (e.Key is not (Key.Escape or Key.Enter)) return;
        e.Handled = true; if (e.Key == Key.Escape) CancelAndClose(); else TryConfirmAndClose();
    }

    private void ValidateAndRefresh()
    {
        bool ok = TryParseIndustrialDouble(RawInput, _minValue, _maxValue, out double val, out string code, out string msg);
        IsCurrentInputValid = ok; _parsedValue = ok ? val : double.NaN; CurrentErrorCode = code;
        _errorText.Text = msg; _confirmBtn.IsEnabled = ok;
        _inputBorder.BorderBrush = ok ? PolyScopeXTokens.AccentBlue : PolyScopeXTokens.FaultRed;
        _inputBorder.Background = ok ? PolyScopeXTokens.CanvasBg : PolyScopeXTokens.ErrorTint;
    }

    private static string FormatInitialDecimal(double v) => (v == 0.0 ? 0.0 : v).ToString("0.##########", CultureInfo.InvariantCulture);
    private static bool Fail(string code, string msg, out string errCode, out string errMsg) { errCode = code; errMsg = msg; return false; }
}
