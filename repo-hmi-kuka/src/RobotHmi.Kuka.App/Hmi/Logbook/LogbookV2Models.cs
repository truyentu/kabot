using CommunityToolkit.Mvvm.ComponentModel;

namespace RobotController.UI.Hmi.Logbook;

/// <summary>Shared data models for Logbook v2 (UI08-LOG-R11 B02).</summary>
public sealed record LogbookEntry(
    long Sequence,
    string KukaTime,
    string FilterType,
    string FilterClass,
    string Module,
    int MessageNumber,
    string EntryText,
    string SourceSession)
{
    public string DatePart
    {
        get
        {
            var idx = KukaTime.IndexOf(' ');
            return idx > 0 ? KukaTime[..idx] : KukaTime;
        }
    }

    public string TimePart
    {
        get
        {
            var idx = KukaTime.IndexOf(' ');
            return idx > 0 && idx + 1 < KukaTime.Length ? KukaTime[(idx + 1)..] : "";
        }
    }

    public string ClassColor => FilterClass switch
    {
        "Error" => "#D62828",
        "Warning" => "#EAB308",
        "Information" => "#2F4EA8",
        _ => "#6B7280"
    };

    public string TypeGlyph => LogbookV2Constants.GlyphForType(FilterType);

    public string GlyphColor => FilterClass == "Warning" ? "#111827" : "White";

    public bool IsError => FilterClass == "Error";
    public bool IsWarning => FilterClass == "Warning";
    public bool IsInfo => FilterClass != "Error" && FilterClass != "Warning";
}

public sealed class LogbookFilterOption : ObservableObject
{
    private readonly Action<bool> _onToggle;
    private bool _isChecked;

    public LogbookFilterOption(
        string name, string glyph, string color, string shape,
        bool isChecked, Action<bool> onToggle)
    {
        Name = name;
        Glyph = glyph;
        Color = color;
        Shape = shape;
        _isChecked = isChecked;
        _onToggle = onToggle;
    }

    public string Name { get; }
    public string Glyph { get; }
    public string Color { get; }
    public string Shape { get; }
    public bool IsOctagon => Shape == "Octagon";
    public bool IsCircle => Shape == "Circle";
    public bool IsSquare => Shape == "Square";

    public bool IsChecked
    {
        get => _isChecked;
        set
        {
            if (_isChecked == value) return;
            _isChecked = value;
            OnPropertyChanged();
            _onToggle(value);
        }
    }

    public void SyncChecked(bool value)
    {
        if (_isChecked == value) return;
        _isChecked = value;
        OnPropertyChanged(nameof(IsChecked));
    }
}

public sealed class LogbookFilterState
{
    public bool UserDefinedMode { get; set; } = true;
    public HashSet<string> ConfirmedTypes { get; set; } =
        ["Boot", "User action", "Process", "System", "Installation", "Operating"];
    public HashSet<string> ConfirmedClasses { get; set; } =
        ["Information", "Warning", "Error"];
    public HashSet<string> DraftTypes { get; set; } =
        ["Boot", "User action", "Process", "System", "Installation", "Operating"];
    public HashSet<string> DraftClasses { get; set; } =
        ["Information", "Warning", "Error"];
    public bool Dirty { get; set; }
}

public sealed class LogbookConfigState
{
    public bool ApplyFilterOnExport { get; set; } = true;
    public string ExportFilename { get; set; } = "Logbuch.txt";
    public bool ShowMessagesAfterBufferOverrun { get; set; } = true;
    public int MaxEntries { get; set; } = 500;
}

public sealed class LogbookConfigDraft
{
    private int _maxEntries = 500;
    private string _maxEntriesText = "500";

    public bool ApplyFilterOnExport { get; set; } = true;
    public string ExportFilename { get; set; } = "Logbuch.txt";
    public bool ShowMessagesAfterBufferOverrun { get; set; } = true;

    public int MaxEntries
    {
        get => _maxEntries;
        set { _maxEntries = value; _maxEntriesText = value.ToString(); }
    }

    public string MaxEntriesText
    {
        get => _maxEntriesText;
        set
        {
            _maxEntriesText = value;
            if (int.TryParse(value, out var parsed)) _maxEntries = parsed;
        }
    }

    public string? Error { get; set; }
}

public sealed class LogbookOverrunState
{
    public bool HasOverrun { get; set; }
    public bool GrayIndicator { get; set; }
    public int EvictedCount { get; set; }
    public long FirstEvictedSeq { get; set; }
    public long LastEvictedSeq { get; set; }
}

public sealed class LogbookExportReceipt
{
    public string ExportPath { get; set; } = "";
    public int ExportedCount { get; set; }
    public bool ApplyFilter { get; set; }
    public string Revision { get; set; } = "";
    public string PreviewText { get; set; } = "";
}

public static class LogbookV2Constants
{
    public static readonly string[] FilterTypes =
        ["Boot", "User action", "Process", "System", "Installation", "Operating"];
    public static readonly string[] FilterClasses =
        ["Information", "Warning", "Error"];

    public static string GlyphForType(string type) => type switch
    {
        "Boot" => "↗",
        "User action" => "✎",
        "Process" => "⚒",
        "System" => "⚡",
        "Installation" => "⚙",
        "Operating" => "↻",
        _ => "•"
    };

    public static string ColorForClass(string cls) => cls switch
    {
        "Error" => "#D62828",
        "Warning" => "#EAB308",
        "Information" => "#2F4EA8",
        _ => "#6B7280"
    };

    public static string ShapeForClass(string cls) => cls switch
    {
        "Error" => "Octagon",
        "Warning" => "Circle",
        _ => "Square"
    };
}
