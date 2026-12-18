using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Xml;
using ICSharpCode.AvalonEdit;
using ICSharpCode.AvalonEdit.Folding;
using ICSharpCode.AvalonEdit.Highlighting;
using ICSharpCode.AvalonEdit.Highlighting.Xshd;
using ICSharpCode.AvalonEdit.Rendering;
using RobotController.UI.Editor;

namespace RobotController.UI.Hmi.Programs;

public sealed class HmiCodeEditor : TextEditor
{
    public static readonly DependencyProperty DraftTextProperty = DependencyProperty.Register(
        nameof(DraftText),
        typeof(string),
        typeof(HmiCodeEditor),
        new FrameworkPropertyMetadata(
            "",
            FrameworkPropertyMetadataOptions.BindsTwoWayByDefault,
            (d, e) => ((HmiCodeEditor)d).ApplyText((string)e.NewValue)));

    public string DraftText
    {
        get => (string)GetValue(DraftTextProperty);
        set => SetValue(DraftTextProperty, value);
    }

    public static readonly DependencyProperty CaretLineProperty = DependencyProperty.Register(
        nameof(CaretLine),
        typeof(int),
        typeof(HmiCodeEditor),
        new FrameworkPropertyMetadata(
            1,
            FrameworkPropertyMetadataOptions.BindsTwoWayByDefault,
            (d, e) => ((HmiCodeEditor)d).ApplyCaret((int)e.NewValue)));

    public int CaretLine
    {
        get => (int)GetValue(CaretLineProperty);
        set => SetValue(CaretLineProperty, value);
    }

    public static readonly DependencyProperty ExecutionLineProperty = DependencyProperty.Register(
        nameof(ExecutionLine),
        typeof(int),
        typeof(HmiCodeEditor),
        new PropertyMetadata(0, (d, _) => ((HmiCodeEditor)d).RedrawPointer()));

    public int ExecutionLine
    {
        get => (int)GetValue(ExecutionLineProperty);
        set => SetValue(ExecutionLineProperty, value);
    }

    public static readonly DependencyProperty ErrorLineProperty = DependencyProperty.Register(
        nameof(ErrorLine),
        typeof(int),
        typeof(HmiCodeEditor),
        new PropertyMetadata(
            0,
            (d, _) => ((HmiCodeEditor)d).TextArea.TextView.InvalidateLayer(KnownLayer.Background)));

    public int ErrorLine
    {
        get => (int)GetValue(ErrorLineProperty);
        set => SetValue(ErrorLineProperty, value);
    }

    public static readonly DependencyProperty ExecutionPhaseProperty = DependencyProperty.Register(
        nameof(ExecutionPhase),
        typeof(string),
        typeof(HmiCodeEditor),
        new PropertyMetadata("", (d, _) => ((HmiCodeEditor)d).RedrawPointer()));

    public string ExecutionPhase
    {
        get => (string)GetValue(ExecutionPhaseProperty);
        set => SetValue(ExecutionPhaseProperty, value);
    }

    /// <summary>
    /// Resolves KSS 8.3 §8.4 block-pointer geometry (blue Figs. 8-1..8-2 forward arrows
    /// and red Figs. 8-7..8-10 backward #BSTEP arrows).
    /// </summary>
    public static (string PathData, string? ExtraShapeData, string FillHex) ResolvePointerVisual(string? phase) =>
        phase switch
        {
            "BWD_APPROACHING" or "Backward approaching" =>
                ("M 6,-7 L 11,-2 L 8,-2 L 8,4 L 13,4 L 13,7 L 4,7 L 4,-2 L 1,-2 Z", null, "#E0160D"),
            "BWD_REACHED" or "Backward reached" =>
                ("M 1,-2 L 10,-2 L 10,-5 L 17,0 L 10,5 L 10,2 L 1,2 Z", null, "#E0160D"),
            "BWD_AUX_APPROACHING" or "Backward aux approaching" =>
                ("M 5,-7 L 9.5,-2 L 7,-2 L 7,4 L 11,4 L 11,7 L 3,7 L 3,-2 L 0.5,-2 Z",
                 "M 13,3 L 17,3 L 17,7 L 13,7 Z", "#E0160D"),
            "BWD_AUX_REACHED" or "Backward aux reached" =>
                ("M 1,-2 L 8,-2 L 8,-5 L 14,0 L 8,5 L 8,2 L 1,2 Z",
                 "M 15,-4 L 18,-4 L 18,4 L 15,4 Z", "#E0160D"),
            "Approaching point" or "APPROACHING" =>
                ("M 2,-10 L 6,-10 L 6,-2 L 10,-2 L 10,-5 L 17,0 L 10,5 L 10,2 L 2,2 Z", null, "#177DCC"),
            _ =>
                ("M 1,-2 L 10,-2 L 10,-5 L 17,0 L 10,5 L 10,2 L 1,2 Z", null, "#177DCC")
        };

    private void RedrawPointer()
    {
        TextArea.TextView.InvalidateLayer(KnownLayer.Background);
        _pointerMargin?.InvalidateVisual();
    }

    private readonly PointerMargin _pointerMargin;
    private readonly FoldingManager _foldings;
    private readonly WeldSeamFoldingStrategy _strategy = new();
    private bool _sync;

    public HmiCodeEditor()
    {
        ShowLineNumbers = true;
        HorizontalScrollBarVisibility = ScrollBarVisibility.Auto;
        VerticalScrollBarVisibility = ScrollBarVisibility.Auto;
        using var stream = typeof(HmiCodeEditor).Assembly.GetManifestResourceStream(
            "RobotController.UI.Resources.KRL.xshd");
        if (stream != null)
        {
            using var reader = XmlReader.Create(stream);
            SyntaxHighlighting = HighlightingLoader.Load(reader, HighlightingManager.Instance);
        }
        _foldings = FoldingManager.Install(TextArea);
        TextArea.TextView.BackgroundRenderers.Add(new PointerRenderer(this));
        _pointerMargin = new(this);
        TextArea.LeftMargins.Add(_pointerMargin);
        LineNumbersForeground = new SolidColorBrush(Color.FromRgb(148, 9, 0));
        TextArea.TextView.VisualLinesChanged += (_, _) => _pointerMargin.InvalidateVisual();
        TextChanged += (_, _) =>
        {
            if (!_sync) SetCurrentValue(DraftTextProperty, Text);
            _strategy.UpdateFoldings(_foldings, Document);
        };
        TextArea.Caret.PositionChanged += (_, _) => SetCurrentValue(CaretLineProperty, TextArea.Caret.Line);
    }

    private void ApplyText(string text)
    {
        if (Text == text) return;
        var offset = CaretOffset;
        _sync = true;
        Text = text ?? "";
        CaretOffset = Math.Min(offset, Document.TextLength);
        _sync = false;
    }

    private void ApplyCaret(int line)
    {
        if (Document != null && line > 0 && line <= Document.LineCount && TextArea.Caret.Line != line)
            TextArea.Caret.Line = line;
    }

    private sealed class PointerRenderer(HmiCodeEditor owner) : IBackgroundRenderer
    {
        public KnownLayer Layer => KnownLayer.Background;

        public void Draw(TextView view, DrawingContext context)
        {
            if (!view.VisualLinesValid) return;
            bool isBwd = (owner.ExecutionPhase ?? "").StartsWith("BWD_", StringComparison.Ordinal) ||
                         (owner.ExecutionPhase ?? "").StartsWith("Backward", StringComparison.Ordinal);
            Highlight(owner.ExecutionLine, isBwd ? Color.FromRgb(254, 226, 226) : Color.FromRgb(230, 230, 230));
            Highlight(owner.ErrorLine, Color.FromArgb(100, 240, 65, 65));

            void Highlight(int line, Color color)
            {
                if (line < 1 || line > owner.Document.LineCount) return;
                foreach (var rect in BackgroundGeometryBuilder.GetRectsForSegment(
                             view, owner.Document.GetLineByNumber(line)))
                {
                    context.DrawRectangle(
                        new SolidColorBrush(color),
                        null,
                        new Rect(0, rect.Y, view.ActualWidth, rect.Height));
                }
            }
        }
    }

    private sealed class PointerMargin(HmiCodeEditor owner) : FrameworkElement
    {
        protected override Size MeasureOverride(Size availableSize) => new(19, 0);

        protected override void OnRender(DrawingContext context)
        {
            var view = owner.TextArea.TextView;
            if (!view.VisualLinesValid || owner.ExecutionLine < 1) return;
            foreach (var line in view.VisualLines)
            {
                if (owner.ExecutionLine < line.FirstDocumentLine.LineNumber ||
                    owner.ExecutionLine > line.LastDocumentLine.LineNumber)
                    continue;
                var y = line.VisualTop - view.VerticalOffset + line.Height / 2;
                var (pathData, extraData, fillHex) = ResolvePointerVisual(owner.ExecutionPhase);
                var fill = (SolidColorBrush)new BrushConverter().ConvertFromString(fillHex)!;
                var strokePen = new Pen(
                    fillHex == "#E0160D"
                        ? new SolidColorBrush(Color.FromRgb(110, 5, 0))
                        : new SolidColorBrush(Color.FromRgb(8, 72, 125)),
                    0.7);
                context.PushTransform(new TranslateTransform(0, y));
                context.DrawGeometry(fill, strokePen, Geometry.Parse(pathData));
                if (extraData != null)
                    context.DrawGeometry(fill, strokePen, Geometry.Parse(extraData));
                context.Pop();
            }
        }
    }
}
