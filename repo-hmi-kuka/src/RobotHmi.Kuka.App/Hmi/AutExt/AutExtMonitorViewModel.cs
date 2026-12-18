using System.Collections.ObjectModel;
using System.Globalization;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.AutExt;

public sealed record AutExtDiagramChoice(string Id, string Label, bool IsSelected);

public sealed class AutExtMonitorViewModel : ObservableObject, IDisposable
{
    private readonly HmiSessionContext _session;
    private readonly object _rebuildLock = new();
    private AutExtMonitorTab _tab = AutExtMonitorTab.Io;
    private bool _detailView = true;
    private string _selectedDiagramId = "FIG_6_23_NORMAL_START";
    private string _notice = "CONFIG_SIM — Scratch IOManager Handshake Simulator · motion_dispatched = FALSE.";
    private bool _disposed;

    public AutExtRuntimeService Service { get; }
    public event Action<string>? NavigationRequested;

    public ObservableCollection<AutExtMonitorSignalRow> MonitorRows { get; } = [];
    public ObservableCollection<AutExtPgnoBitItem> PgnoBits { get; } = [];
    public ObservableCollection<P00ErrorEntry> ErrRows { get; } = [];
    public ObservableCollection<AutExtDiagramChoice> DiagramChoices { get; } = [];
    public ObservableCollection<AutExtWaveSeries> CurrentWaves { get; } = [];

    public AutExtMonitorViewModel(HmiSessionContext session, AutExtRuntimeService service)
    {
        _session = session;
        Service = service;
        Service.PropertyChanged += OnServiceChanged;

        SyncCommand = new AsyncRelayCommand(SyncAsync);
        ToggleDetailViewCommand = new RelayCommand(() =>
        {
            _detailView = !_detailView;
            RebuildAll();
            OnPropertyChanged(string.Empty);
        });
        SelectTabCommand = new RelayCommand<string>(SelectTab);
        SelectDiagramCommand = new AsyncRelayCommand<string>(SelectDiagramAsync);
        TogglePgnoBitCommand = new RelayCommand<int>(ch =>
        {
            Service.ToggleSimBit(ch);
            RebuildAll();
            OnPropertyChanged(string.Empty);
        });
        DecodeDryRunCommand = new AsyncRelayCommand(DecodeDryRunAsync);
        PulseDrivesOnCommand = new AsyncRelayCommand(() => StepHandshakeAsync("pulse-drives-on"));
        EdgeConfMessCommand = new AsyncRelayCommand(() => StepHandshakeAsync("edge-conf-mess"));
        EdgeExtStartCommand = new AsyncRelayCommand(() => StepHandshakeAsync("edge-ext-start"));
        EdgePgnoValidCommand = new AsyncRelayCommand(() => StepHandshakeAsync("edge-pgno-valid"));
        ResetHandshakeCommand = new AsyncRelayCommand(async () =>
        {
            await Service.ResetOrInjectScenarioAsync(CurrentDiagram.CppScenario, reset: true);
            Notice = "Reset scratch handshake simulator (motion_dispatched = FALSE).";
            RebuildAll();
            OnPropertyChanged(string.Empty);
        });
        OpenConfigCommand = new RelayCommand(() => NavigationRequested?.Invoke("E06-AUTEXT-CONFIG-R01"));
        OpenDiagramsTabCommand = new RelayCommand(() => SelectTab("diagrams"));

        RebuildAll();
    }

    public bool Busy =>
        SyncCommand.IsRunning || DecodeDryRunCommand.IsRunning ||
        PulseDrivesOnCommand.IsRunning || EdgeConfMessCommand.IsRunning ||
        EdgeExtStartCommand.IsRunning || EdgePgnoValidCommand.IsRunning;

    public bool DetailView => _detailView;
    public bool IsIoTab => _tab == AutExtMonitorTab.Io;
    public bool IsPgnoTab => _tab == AutExtMonitorTab.Pgno;
    public bool IsDiagramsTab => _tab == AutExtMonitorTab.Diagrams;

    public string TitleText => "Display > Inputs/outputs > Automatic External";
    public string ProvenanceBanner =>
        "CONFIG_SIM — Scratch IOManager Simulator · motion_dispatched = FALSE · 0 MOTION";
    public string ContextModeBadge => $"{Service.RoleText} / {Service.ModeText}";
    public string DetailToggleLabel => _detailView ? "Normal View" : "Details View";

    public string BlockOrReadySummary =>
        !string.IsNullOrEmpty(Service.Handshake.BlockReason)
            ? $"Block: {Service.Handshake.BlockReason}"
            : $"Ready: $PRO_I_O[]=\"/R1/SPS()\" · Latched PGNO={Service.Handshake.LatchedPgno} · UI08-IO-R11 Untouched";

    public string WindowHeaderTitle => _tab switch
    {
        AutExtMonitorTab.Io => "Automatic External — Monitor (Figs. 4-28..4-29 · Gray=FALSE, Red=TRUE)",
        AutExtMonitorTab.Pgno => "Automatic External — PGNO & P00.DAT Dry-Run Decoder",
        _ => "Automatic External — 6 Timing Diagrams (Figs. 6-23..6-28)"
    };

    public string DryRunSummaryLine
    {
        get
        {
            var p = Service.ConfirmedPolicy;
            string fmt = p.PgnoType == 1 ? "1 (Binary)" : p.PgnoType == 2 ? "2 (BCD)" : "3 (1-of-n)";
            return $"Dry-Run Readback: PGNO_TYPE={fmt} · Decoded={Service.LastDecode.Pgno} · Latched={Service.Handshake.LatchedPgno} · motion_dispatched=FALSE";
        }
    }

    public string DecodeStatusBadge => Service.LastDecode.Valid
        ? $"VALID PGNO = {Service.LastDecode.Pgno}"
        : Service.LastDecode.ErrorCodeSym;
    public string DecodeStatusBg => Service.LastDecode.Valid ? "#DCFCE7" : "#FEE2E2";
    public string DecodeStatusFg => Service.LastDecode.Valid ? "#166534" : "#991B1B";

    public string DecodeMetaSummary
    {
        get
        {
            var p = Service.ConfirmedPolicy;
            string fmt = p.PgnoType == 1 ? "Binary (1)" : p.PgnoType == 2 ? "BCD (2)" : "1-of-n (3)";
            string par = p.PgnoParity < 0
                ? $"Odd ($IN[{Math.Abs(p.PgnoParity)}])"
                : p.PgnoParity > 0 ? $"Even ($IN[{p.PgnoParity}])" : "None (0)";
            return $"Format: {fmt} · Parity: {par} · Reflect: $OUT[{p.PgnoFbitRefl}..{p.PgnoFbitRefl + p.PgnoLength - 1}]";
        }
    }

    public string ErrHeaderText
    {
        get
        {
            var p = Service.ConfirmedPolicy;
            return $"P00.DAT ERR_FILE[64] & 8-Bit ERR ($OUT[{p.ErrToPlcFbit}..{p.ErrToPlcFbit + 7}]) · {Service.ErrFileEntries.Count}/64";
        }
    }

    public AutExtDiagramSpec CurrentDiagram =>
        AutExtValidation.Diagrams.FirstOrDefault(d => d.Id == _selectedDiagramId)
        ?? AutExtValidation.Diagrams[0];

    public string CurrentDiagramTitle =>
        $"{CurrentDiagram.FigLabel} (PDF {CurrentDiagram.PdfPage}): {CurrentDiagram.Title}";
    public string CurrentDiagramSummary => CurrentDiagram.Summary;

    public string HandshakeCompactSummary
    {
        get
        {
            var hs = Service.Handshake;
            return $"PERI={(hs.PeriRdy ? 1 : 0)} STOPM={(hs.Stopmess ? 1 : 0)} PRO={(hs.ProAct ? 1 : 0)} REQ={(hs.PgnoReq ? 1 : 0)} APPL={(hs.ApplRun ? 1 : 0)} PATH={(hs.OnPath ? 1 : 0)}";
        }
    }

    public string Notice
    {
        get => _notice;
        private set => SetProperty(ref _notice, value);
    }

    public IAsyncRelayCommand SyncCommand { get; }
    public IRelayCommand ToggleDetailViewCommand { get; }
    public IRelayCommand<string> SelectTabCommand { get; }
    public IAsyncRelayCommand<string> SelectDiagramCommand { get; }
    public IRelayCommand<int> TogglePgnoBitCommand { get; }
    public IAsyncRelayCommand DecodeDryRunCommand { get; }
    public IAsyncRelayCommand PulseDrivesOnCommand { get; }
    public IAsyncRelayCommand EdgeConfMessCommand { get; }
    public IAsyncRelayCommand EdgeExtStartCommand { get; }
    public IAsyncRelayCommand EdgePgnoValidCommand { get; }
    public IAsyncRelayCommand ResetHandshakeCommand { get; }
    public IRelayCommand OpenConfigCommand { get; }
    public IRelayCommand OpenDiagramsTabCommand { get; }

    public void OpenPage(string? selectionId = null)
    {
        if (_disposed) return;
        _tab = selectionId?.ToLowerInvariant() switch
        {
            "pgno" => AutExtMonitorTab.Pgno,
            "diagrams" => AutExtMonitorTab.Diagrams,
            _ => AutExtMonitorTab.Io
        };
        RebuildAll();
        OnPropertyChanged(string.Empty);
    }

    private void SelectTab(string? key)
    {
        _tab = key switch
        {
            "pgno" => AutExtMonitorTab.Pgno,
            "diagrams" => AutExtMonitorTab.Diagrams,
            _ => AutExtMonitorTab.Io
        };
        RebuildAll();
        OnPropertyChanged(string.Empty);
    }

    private async Task SelectDiagramAsync(string? id)
    {
        if (string.IsNullOrWhiteSpace(id)) return;
        _selectedDiagramId = id;
        RebuildAll();
        OnPropertyChanged(string.Empty);
        if (_session.Runtime.Fresh)
        {
            try
            {
                await Service.ResetOrInjectScenarioAsync(CurrentDiagram.CppScenario);
                Notice = $"Loaded {CurrentDiagram.FigLabel} ({CurrentDiagram.CppScenario} · motion_dispatched = FALSE).";
            }
            catch (Exception ex) { Notice = ex.Message; }
            RebuildAll();
            OnPropertyChanged(string.Empty);
        }
    }

    private async Task SyncAsync()
    {
        try
        {
            await Service.SyncAsync();
            Notice = $"Synced AUT_EXT_SYNC ({Service.Revision} · motion_dispatched = FALSE).";
        }
        catch (Exception ex) { Notice = "AUT_EXT_SYNC error: " + ex.Message; }
        RebuildAll();
        OnPropertyChanged(string.Empty);
    }

    private async Task DecodeDryRunAsync()
    {
        try
        {
            var dec = await Service.DecodeDryRunAsync();
            Notice = dec.Valid
                ? $"AUT_EXT_DECODE_DRYRUN -> PGNO = {dec.Pgno} · motion_dispatched = FALSE."
                : $"P00.DAT ERR_FILE: code {dec.P00ErrorByte} ({dec.ErrorCodeSym}) — {dec.Reason}";
        }
        catch (Exception ex) { Notice = "Decode error: " + ex.Message; }
        RebuildAll();
        OnPropertyChanged(string.Empty);
    }

    private async Task StepHandshakeAsync(string step)
    {
        try
        {
            var hs = await Service.StepHandshakeAsync(step);
            Notice = !string.IsNullOrEmpty(hs.BlockReason)
                ? hs.BlockReason
                : $"Handshake step '{step}' -> PERI={(hs.PeriRdy ? 1 : 0)}, STOPM={(hs.Stopmess ? 1 : 0)}, REQ={(hs.PgnoReq ? 1 : 0)}, APPL={(hs.ApplRun ? 1 : 0)} (0 motion).";
        }
        catch (Exception ex) { Notice = "Handshake sim error: " + ex.Message; }
        RebuildAll();
        OnPropertyChanged(string.Empty);
    }

    private void OnServiceChanged(object? sender, System.ComponentModel.PropertyChangedEventArgs e)
    {
        RebuildAll();
        OnPropertyChanged(string.Empty);
    }

    private void RebuildAll()
    {
        lock (_rebuildLock)
        {
            var p = Service.ConfirmedPolicy;
            var hs = Service.Handshake;
            var dec = Service.LastDecode;

            MonitorRows.Clear();
        bool Bit(int ch) => AutExtValidation.GetSimInputBit(Service.SimInputs, ch);
        AutExtMonitorSignalRow[] rows =
        [
            new(1, (dec.Valid ? dec.Pgno : 0).ToString(CultureInfo.InvariantCulture), false, false, "current programno.", "Var", "PGNO", (dec.Valid ? dec.Pgno : 0).ToString(CultureInfo.InvariantCulture)),
            new(2, "", true, Bit(p.ExtStartInput), "Programstart (PLC -> KRC)", "I/O", "$EXT_START", p.ExtStartInput.ToString(CultureInfo.InvariantCulture)),
            new(3, "", true, Bit(p.MoveEnableInput), "Move enable (PLC -> KRC)", "I/O", "$MOVE_ENABLE", p.MoveEnableInput.ToString(CultureInfo.InvariantCulture)),
            new(4, "", true, Bit(p.DrivesOffInput), "Drives off (invers · $IN[1025]=TRUE)", "I/O", "$DRIVES_OFF", p.DrivesOffInput.ToString(CultureInfo.InvariantCulture)),
            new(5, "", true, Bit(p.IoActInput), "Activate interface ($IN[1025]=TRUE)", "I/O", "$I_O_ACT", p.IoActInput.ToString(CultureInfo.InvariantCulture)),
            new(6, "", true, hs.PeriRdy, "Drives ready (KRC -> PLC)", "I/O", "$PERI_RDY", p.PeriRdyOutput.ToString(CultureInfo.InvariantCulture)),
            new(7, "", true, hs.AlarmStopOk && hs.UserSafOk, "Alarm/User safety OK", "I/O", "$RC_RDY1", "137"),
            new(8, "", true, hs.Stopmess, "Error collection (KRC -> PLC)", "I/O", "$STOPMESS", p.StopmessOutput.ToString(CultureInfo.InvariantCulture)),
            new(9, "", true, hs.ProAct, "Program active ($PRO_ACT)", "I/O", "$PRO_ACT", p.ProActOutput.ToString(CultureInfo.InvariantCulture)),
            new(10, "", true, hs.PgnoReq, "Programno. request (PGNO_REQ)", "I/O", "PGNO_REQ", p.PgnoReq.ToString(CultureInfo.InvariantCulture)),
            new(11, "", true, hs.ApplRun, "Application running (APPL_RUN)", "I/O", "APPL_RUN", p.ApplRun.ToString(CultureInfo.InvariantCulture)),
            new(12, "", true, hs.OnPath, "Robot on path ($ON_PATH)", "I/O", "$ON_PATH", p.OnPathOutput.ToString(CultureInfo.InvariantCulture))
        ];
        foreach (var r in rows) MonitorRows.Add(r);

        PgnoBits.Clear();
        for (int b = 0; b < p.PgnoLength; b++)
        {
            int ch = p.PgnoFbit + b;
            bool on = Bit(ch);
            PgnoBits.Add(new(b, ch, on, $"b{b}:$IN[{ch}]={(on ? 1 : 0)}"));
        }

        ErrRows.Clear();
        if (Service.ErrFileEntries.Count == 0)
            ErrRows.Add(new(0, 0, "NO_ERRORS", "ERR_FILE[64] clean; 8-bit PLC error bus = 0x00"));
        else
            foreach (var e in Service.ErrFileEntries) ErrRows.Add(e);

        DiagramChoices.Clear();
        foreach (var d in AutExtValidation.Diagrams)
            DiagramChoices.Add(new(d.Id, d.FigLabel, d.Id == _selectedDiagramId));

        CurrentWaves.Clear();
        foreach (var w in CurrentDiagram.Waves) CurrentWaves.Add(w);
        }
    }

    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;
        Service.PropertyChanged -= OnServiceChanged;
    }
}
