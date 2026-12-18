using System.Globalization;
using System.Windows.Media;

namespace RobotController.UI.Hmi.Welding;

public sealed partial class WeldingWorkspaceViewModel
{
    public bool CanEditWeaveFields => CanMutateCatalog;
    public bool IsWeaveZigzag => _weaveType == PendelWeaveType.Zigzag;
    public bool CanEditWeaveDwell => CanEditWeaveFields && IsWeaveZigzag;
    public bool CanDeleteWeave => CanMutateCatalog && !_weaveIsNew && Adapter.Weaves.ContainsKey(_selectedWeaveId);

    public int SelectedWeaveId
    {
        get => _selectedWeaveId;
        set
        {
            if (_selectedWeaveId == value && !_weaveIsNew) return;
            if (Adapter.Weaves.ContainsKey(value))
            {
                LoadWeaveDraftFromAdapter(value);
                Notify();
            }
        }
    }

    public int? SelectedWeaveIdBox
    {
        get => _selectedWeaveId;
        set { if (value.HasValue) SelectedWeaveId = value.Value; }
    }

    public string WeaveIdInput { get => _weaveIdInput; set { if (SetProperty(ref _weaveIdInput, value)) { _catalogValidationError = ""; Notify(); } } }
    public string WeaveNameInput { get => _weaveNameInput; set { if (SetProperty(ref _weaveNameInput, value)) { _catalogValidationError = ""; Notify(); } } }
    public bool WeaveIsMove { get => _weaveIsMove; set { if (SetProperty(ref _weaveIsMove, value)) { _catalogValidationError = ""; Notify(); } } }
    public bool? WeaveIsMoveBox { get => _weaveIsMove; set { if (value.HasValue) WeaveIsMove = value.Value; } }
    public string WeaveFreqInput { get => _weaveFreqInput; set { if (SetProperty(ref _weaveFreqInput, value)) { _catalogValidationError = ""; Notify(); } } }
    public string WeaveAmpInput { get => _weaveAmpInput; set { if (SetProperty(ref _weaveAmpInput, value)) { _catalogValidationError = ""; Notify(); } } }
    public int WeaveInitDirection { get => _weaveInitDirection; set { if (SetProperty(ref _weaveInitDirection, value)) { _catalogValidationError = ""; Notify(); } } }
    public int? WeaveInitDirectionBox { get => _weaveInitDirection; set { if (value.HasValue) WeaveInitDirection = value.Value; } }
    public string WeaveHorizDegInput { get => _weaveHorizDegInput; set { if (SetProperty(ref _weaveHorizDegInput, value)) { _catalogValidationError = ""; Notify(); } } }
    public string WeaveVertDegInput { get => _weaveVertDegInput; set { if (SetProperty(ref _weaveVertDegInput, value)) { _catalogValidationError = ""; Notify(); } } }
    public string WeaveUpStandInput { get => _weaveUpStandInput; set { if (SetProperty(ref _weaveUpStandInput, value)) { _catalogValidationError = ""; Notify(); } } }
    public string WeaveDownStandInput { get => _weaveDownStandInput; set { if (SetProperty(ref _weaveDownStandInput, value)) { _catalogValidationError = ""; Notify(); } } }

    public PendelWeaveType WeaveType
    {
        get => _weaveType;
        set
        {
            if (!SetProperty(ref _weaveType, value)) return;
            if (value != PendelWeaveType.Zigzag)
            {
                _weaveUpStandInput = "0";
                _weaveDownStandInput = "0";
            }
            _catalogValidationError = "";
            Notify();
        }
    }

    public PendelWeaveType? WeaveTypeBox
    {
        get => _weaveType;
        set { if (value.HasValue) WeaveType = value.Value; }
    }

    public IReadOnlyList<WeldChoiceItem<PendelWeaveType>> WeaveTypeOptions { get; } =
    [
        new(PendelWeaveType.Sine, "0 · Sine (LIN/CIRC)"),
        new(PendelWeaveType.Zigzag, "1 · Zigzag (LIN/CIRC)"),
        new(PendelWeaveType.Circle, "2 · Circle (LIN only)")
    ];

    public IReadOnlyList<WeldChoiceItem<bool>> WeaveIsMoveOptions { get; } =
    [
        new(true, "true · Moving plateau"),
        new(false, "false · Dwell hold (5ms)")
    ];

    public IReadOnlyList<WeldChoiceItem<int>> WeaveInitDirOptions { get; } =
    [
        new(0, "0 · Positive (+1.0)"),
        new(1, "1 · Negative (−1.0)")
    ];

    public IReadOnlyList<WeldChoiceItem<int>> WeaveSlotOptions
    {
        get
        {
            var list = Adapter.Weaves.Values.OrderBy(w => w.WeaveId)
                .Select(w => new WeldChoiceItem<int>(w.WeaveId, $"#{w.WeaveId} · {w.Name} (r{w.Revision})"))
                .ToList();
            if (_weaveIsNew && !Adapter.Weaves.ContainsKey(_selectedWeaveId))
                list.Add(new WeldChoiceItem<int>(_selectedWeaveId, $"#{_selectedWeaveId} · {_weaveNameInput} (new r0)"));
            return list;
        }
    }

    public IReadOnlyList<WeldWeaveCatalogItem> CatalogWeaves =>
        Adapter.Weaves.Values.OrderBy(w => w.WeaveId).Select(w => new WeldWeaveCatalogItem(
            w.WeaveId, w.WeaveId.ToString(CultureInfo.InvariantCulture), $"{w.Name} · r{w.Revision}",
            w.Type switch
            {
                PendelWeaveType.Sine => "Type 0 Sine (LIN/CIRC)",
                PendelWeaveType.Zigzag => w.IsMove ? "Type 1 Zigzag Move (LIN/CIRC)" : "Type 1 Zigzag Dwell (LIN/CIRC)",
                _ => "Type 2 Circle (LIN only)"
            },
            string.Create(CultureInfo.InvariantCulture, $"{w.FreqHz:0.##} Hz · ±{w.AmplitudeMm:0.##} mm · {w.UpStandingTimeS:0.##}/{w.DownStandingTimeS:0.##}s"),
            w.WeaveId == (Adapter.Inline?.WeaveId ?? _selectedWeaveId))).ToArray();

    public WeldWeavePreviewModel WeavePreview => WeldWeavePreviewBuilder.Build(BuildWeaveCandidate(), 158.0, 54.0);

    public PointCollection WeavePreviewPoints
    {
        get
        {
            var pc = new PointCollection(WeavePreview.WavePoints);
            pc.Freeze();
            return pc;
        }
    }

    public IReadOnlyList<WeldPreviewDotView> WeavePreviewDwellDots =>
        WeavePreview.DwellDots.Select(p => new WeldPreviewDotView(p.X - 2.5, p.Y - 2.5)).ToArray();

    public double WeavePreviewStartLeft => WeavePreview.StartDot.X - 3.0;
    public double WeavePreviewStartTop => WeavePreview.StartDot.Y - 3.0;
    public double WeavePreviewEndLeft => WeavePreview.EndDot.X - 3.0;
    public double WeavePreviewEndTop => WeavePreview.EndDot.Y - 3.0;

    public string WeaveBannerText =>
        HasCatalogValidationError
            ? _catalogValidationError
            : $"WELD_WEAVE_UPSERT (expected_revision={(_weaveIsNew ? 0 : (Adapter.Weaves.TryGetValue(_selectedWeaveId, out var w) ? w.Revision : 0))}) · locked when weave/arc active.";

    private void OpenWeaveTabFromAnywhere()
    {
        CloseTransientModals();
        ShowContextSheet = false;
        if (!RecipeDialogOpen) OpenRecipeDialogOrReadOnly(Adapter.Draft.JobId, WeldRecipeTab.Weave);
        else _selectedRecipeTab = WeldRecipeTab.Weave;
        if (Adapter.Weaves.Count > 0 && !Adapter.Weaves.ContainsKey(_selectedWeaveId))
            LoadWeaveDraftFromAdapter(Adapter.Weaves.Keys.Min());
        Notify();
    }

    private void SelectWeaveSlot(string? weaveText)
    {
        if (!int.TryParse(weaveText, NumberStyles.Integer, CultureInfo.InvariantCulture, out var id) || !Adapter.Weaves.ContainsKey(id)) return;
        LoadWeaveDraftFromAdapter(id);
        _catalogValidationError = "";
        Notify();
    }

    private void BeginNewWeaveSlot()
    {
        var freeId = Enumerable.Range(1, 99).FirstOrDefault(i => !Adapter.Weaves.ContainsKey(i), 99);
        _weaveIsNew = true;
        _selectedWeaveId = freeId;
        _weaveIdInput = freeId.ToString(CultureInfo.InvariantCulture);
        _weaveNameInput = $"Custom Weave {freeId}";
        _weaveType = PendelWeaveType.Sine;
        _weaveIsMove = true;
        _weaveFreqInput = "2";
        _weaveAmpInput = "3";
        _weaveInitDirection = 0;
        _weaveHorizDegInput = "0";
        _weaveVertDegInput = "0";
        _weaveUpStandInput = "0";
        _weaveDownStandInput = "0";
        _catalogValidationError = "";
        Notify();
    }

    private void NudgeWeaveField(string? spec)
    {
        if (!CanEditWeaveFields || string.IsNullOrWhiteSpace(spec)) return;
        var parts = spec.Split(':', 2);
        if (parts.Length != 2 || !WeldRecipeValidation.TryParseFinite(parts[1], out var delta)) return;
        static void Step(ref string field, double d)
        {
            var v = WeldRecipeValidation.TryParseFinite(field, out var parsed) ? parsed : 0.0;
            field = FormatNumber(Math.Round(v + d, 4, MidpointRounding.AwayFromZero));
        }
        switch (parts[0])
        {
            case "Freq": Step(ref _weaveFreqInput, delta); break;
            case "Amp": Step(ref _weaveAmpInput, delta); break;
            case "Horiz": Step(ref _weaveHorizDegInput, delta); break;
            case "Vert": Step(ref _weaveVertDegInput, delta); break;
            case "UpStand" when CanEditWeaveDwell: Step(ref _weaveUpStandInput, delta); break;
            case "DownStand" when CanEditWeaveDwell: Step(ref _weaveDownStandInput, delta); break;
        }
        _catalogValidationError = "";
        Notify();
    }

    private async Task UpsertWeaveAsync()
    {
        var cand = BuildWeaveCandidate();
        if (!WeldRecipeValidation.TryValidateWeave(cand, out var valErr))
        {
            _catalogValidationError = valErr ?? "Invalid weave parameters.";
            Notify();
            return;
        }
        var expRev = _weaveIsNew ? 0 : (Adapter.Weaves.TryGetValue(cand.WeaveId, out var cur) ? cur.Revision : 0);
        var ok = await ExecuteB02ActionAsync(
            "WELD_WEAVE_UPSERT",
            new() { ["expected_revision"] = expRev, ["weave"] = WeldCoreSimClient.ToWeavePayload(cand) },
            () => Adapter.UpsertWeaveLocal(cand, expRev, out _, out var err) ? null : err,
            $"WELD_WEAVE_UPSERT ACK: saved Weave_ID {cand.WeaveId}.");
        if (ok && Adapter.Weaves.ContainsKey(cand.WeaveId)) LoadWeaveDraftFromAdapter(cand.WeaveId);
        Notify();
    }

    private async Task DeleteWeaveAsync()
    {
        if (!Adapter.Weaves.TryGetValue(_selectedWeaveId, out var cur)) return;
        var ok = await ExecuteB02ActionAsync(
            "WELD_WEAVE_DELETE",
            new() { ["weave_id"] = cur.WeaveId, ["expected_revision"] = cur.Revision },
            () => Adapter.DeleteWeaveLocal(cur.WeaveId, cur.Revision, out var err) ? null : err,
            $"WELD_WEAVE_DELETE ACK: deleted Weave_ID {cur.WeaveId}.");
        if (ok && Adapter.Weaves.Count > 0) LoadWeaveDraftFromAdapter(Adapter.Weaves.Keys.Min());
        Notify();
    }

    private void LoadWeaveDraftFromAdapter(int weaveId)
    {
        if (!Adapter.Weaves.TryGetValue(weaveId, out var w)) return;
        _weaveIsNew = false;
        _selectedWeaveId = w.WeaveId;
        _weaveIdInput = w.WeaveId.ToString(CultureInfo.InvariantCulture);
        _weaveNameInput = w.Name;
        _weaveType = w.Type;
        _weaveIsMove = w.IsMove;
        _weaveFreqInput = FormatNumber(w.FreqHz);
        _weaveAmpInput = FormatNumber(w.AmplitudeMm);
        _weaveInitDirection = w.InitDirection;
        _weaveHorizDegInput = FormatNumber(w.HorizontalAngleDeg);
        _weaveVertDegInput = FormatNumber(w.VerticalAngleDeg);
        _weaveUpStandInput = FormatNumber(w.UpStandingTimeS);
        _weaveDownStandInput = FormatNumber(w.DownStandingTimeS);
    }

    private WeaveSlotRecord BuildWeaveCandidate()
    {
        var id = int.TryParse(_weaveIdInput, NumberStyles.Integer, CultureInfo.InvariantCulture, out var wId) ? wId : _selectedWeaveId;
        static double D(string text) => WeldRecipeValidation.TryParseFinite(text, out var v) ? v : double.NaN;
        var rev = _weaveIsNew ? 0 : (Adapter.Weaves.TryGetValue(id, out var existing) ? existing.Revision : 1);
        return new WeaveSlotRecord(
            id, _weaveNameInput.Trim(), rev, _weaveType, _weaveIsMove, D(_weaveFreqInput), D(_weaveAmpInput),
            _weaveInitDirection, D(_weaveHorizDegInput), D(_weaveVertDegInput), D(_weaveUpStandInput), D(_weaveDownStandInput));
    }
}
