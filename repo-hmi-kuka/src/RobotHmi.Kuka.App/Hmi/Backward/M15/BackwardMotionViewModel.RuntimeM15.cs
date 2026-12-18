using System.Collections.ObjectModel;
using System.Collections.Specialized;
using System.ComponentModel;
using RobotController.UI.Hmi.Programs;

namespace RobotController.UI.Hmi.Backward;

public sealed partial class BackwardMotionViewModel
{
    private ProgramWorkspaceViewModel? _attachedPrograms;
    private string _lastSilentClearReason = "NONE";

    public ObservableCollection<BackwardRuntimeTraceEntry> RuntimeTraceRows { get; } = [];
    public ObservableCollection<BackwardSysVarRow> SysVarRows { get; } = [];

    public string LastSilentClearReason => _lastSilentClearReason;

    public string TraceHeaderSummary
    {
        get
        {
            int cap = ConfirmedSnapshot?.Reloaded.Movements ?? 30;
            return $"Motion-Only Ring Buffer (m_backwardBuffer: {RuntimeTraceRows.Count}/{cap} · NO $OUT / VAR RESTORE)";
        }
    }

    public string PersistedOutNotice =>
        "§8.12.2 Non-Restoration Proof: $OUT[12] = TRUE & KRL variables are NEVER recorded or restored during #BSTEP. " +
        "5 Silent Clear Triggers: Reset, Deselect, Line Edit, RESUME, Block Select, plus DELETE_BACKWARD_BUFFER().";

    private void InitM15Defaults()
    {
        SeedDefaultDemoTrace();
        RefreshSysVarRows();
    }

    public void SeedDefaultDemoTrace()
    {
        RuntimeTraceRows.Clear();
        RuntimeTraceRows.Add(new(1, 5, "PTP", "PTP P5 (8-axis joints [0,-90,90,0,0,0,0,0])"));
        RuntimeTraceRows.Add(new(2, 7, "CIRC", "CIRC P6 P7 (arcMidJoints + sweep)", HasAux: true));
        RuntimeTraceRows.Add(new(3, 8, "PTP", "PTP P8 -> P7 (exact stop #BSTEP)"));
    }

    public void AttachPrograms(ProgramWorkspaceViewModel programs)
    {
        DetachPrograms();
        _attachedPrograms = programs;
        _attachedPrograms.BackwardTrace.CollectionChanged += OnProgramTraceChanged;
        _attachedPrograms.PropertyChanged += OnAttachedProgramsPropertyChanged;
        if (_attachedPrograms.BackwardTrace.Count > 0)
            SyncTraceFromPrograms();
    }

    private void DetachPrograms()
    {
        if (_attachedPrograms == null) return;
        _attachedPrograms.BackwardTrace.CollectionChanged -= OnProgramTraceChanged;
        _attachedPrograms.PropertyChanged -= OnAttachedProgramsPropertyChanged;
        _attachedPrograms = null;
    }

    private void OnProgramTraceChanged(object? sender, NotifyCollectionChangedEventArgs e)
    {
        SyncTraceFromPrograms();
    }

    private void OnAttachedProgramsPropertyChanged(object? sender, PropertyChangedEventArgs e)
    {
        if (e.PropertyName == nameof(ProgramWorkspaceViewModel.LastSilentClearReason) &&
            _attachedPrograms is { LastSilentClearReason.Length: > 0 } p)
        {
            _lastSilentClearReason = p.LastSilentClearReason;
            OnPropertyChanged(nameof(LastSilentClearReason));
            OnPropertyChanged(nameof(TraceHeaderSummary));
        }
    }

    private void SyncTraceFromPrograms()
    {
        if (_attachedPrograms == null) return;
        if (RuntimeTraceRows.SequenceEqual(_attachedPrograms.BackwardTrace)) return;
        RuntimeTraceRows.Clear();
        foreach (var item in _attachedPrograms.BackwardTrace)
            RuntimeTraceRows.Add(item);
        OnPropertyChanged(nameof(TraceHeaderSummary));
    }

    private void TriggerSimulatedBufferClear(string reason)
    {
        _lastSilentClearReason = reason;
        if (_attachedPrograms != null)
            _attachedPrograms.ClearBackwardTraceSilently(reason);
        RuntimeTraceRows.Clear();
        Notice = $"Backward motion buffer cleared silently ({reason} · KSS 8.3 §8.12.2).";
        Notify();
    }

    private void RefreshSysVarRows()
    {
        bool en = ConfirmedSnapshot?.Reloaded.Enable ?? true;
        int mv = ConfirmedSnapshot?.Reloaded.Movements ?? 30;
        bool warn = ConfirmedSnapshot?.Reloaded.BackwardWarning ?? false;
        var next = BackwardSysVarRow.ComputeV836(en, mv, warn);
        if (SysVarRows.SequenceEqual(next)) return;
        SysVarRows.Clear();
        foreach (var r in next) SysVarRows.Add(r);
    }
}
