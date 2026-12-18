using System.Globalization;

namespace RobotController.UI.Hmi.Welding;

public sealed partial class WeldingWorkspaceViewModel
{
    public string PreFlowInput { get => _preFlowInput; set { if (RecipeEditable && SetProperty(ref _preFlowInput, value)) Notify(); } }
    public string ArcTimeoutInput { get => _arcTimeoutInput; set { if (RecipeEditable && SetProperty(ref _arcTimeoutInput, value)) Notify(); } }
    public string CurrentInput { get => _currentInput; set { if (RecipeEditable && SetProperty(ref _currentInput, value)) Notify(); } }
    public string VoltageInput { get => _voltageInput; set { if (RecipeEditable && SetProperty(ref _voltageInput, value)) Notify(); } }
    public string WireSpeedInput { get => _wireSpeedInput; set { if (RecipeEditable && SetProperty(ref _wireSpeedInput, value)) Notify(); } }
    public string TravelSpeedInput { get => _travelSpeedInput; set { if (RecipeEditable && SetProperty(ref _travelSpeedInput, value)) Notify(); } }
    public string CraterFillInput { get => _craterFillInput; set { if (RecipeEditable && SetProperty(ref _craterFillInput, value)) Notify(); } }
    public string PostFlowInput { get => _postFlowInput; set { if (RecipeEditable && SetProperty(ref _postFlowInput, value)) Notify(); } }
    public string BurnBackInput { get => _burnBackInput; set { if (RecipeEditable && SetProperty(ref _burnBackInput, value)) Notify(); } }

    public int RecipeDefaultWeaveId
    {
        get => _recipeDefaultWeaveId;
        set { if (RecipeEditable && SetProperty(ref _recipeDefaultWeaveId, value)) Notify(); }
    }

    public int? RecipeDefaultWeaveIdBox
    {
        get => _recipeDefaultWeaveId;
        set { if (value.HasValue) RecipeDefaultWeaveId = value.Value; }
    }

    public int CatalogSelectedJobId => _catalogSelectedJobId;
    public bool CatalogRecipeIsNew => _catalogRecipeIsNew;
    public string CatalogJobIdInput { get => _catalogJobIdInput; set { if (SetProperty(ref _catalogJobIdInput, value)) Notify(); } }
    public string CatalogRecipeIdInput { get => _catalogRecipeIdInput; set { if (SetProperty(ref _catalogRecipeIdInput, value)) Notify(); } }
    public string CatalogRecipeNameInput { get => _catalogRecipeNameInput; set { if (SetProperty(ref _catalogRecipeNameInput, value)) Notify(); } }
    public string CatalogSynergicInput { get => _catalogSynergicInput; set { if (SetProperty(ref _catalogSynergicInput, value)) Notify(); } }
    public string CatalogTravelSpeedInput { get => _catalogTravelSpeedInput; set { if (SetProperty(ref _catalogTravelSpeedInput, value)) Notify(); } }
    public string CatalogCurrentInput { get => _catalogCurrentInput; set { if (SetProperty(ref _catalogCurrentInput, value)) Notify(); } }
    public string CatalogVoltageInput { get => _catalogVoltageInput; set { if (SetProperty(ref _catalogVoltageInput, value)) Notify(); } }
    public int CatalogDefaultWeaveId { get => _catalogDefaultWeaveId; set { if (SetProperty(ref _catalogDefaultWeaveId, value)) Notify(); } }

    public int? CatalogDefaultWeaveIdBox
    {
        get => _catalogDefaultWeaveId;
        set { if (value.HasValue) CatalogDefaultWeaveId = value.Value; }
    }

    public string CatalogValidationError => _catalogValidationError;
    public bool HasCatalogValidationError => !string.IsNullOrWhiteSpace(_catalogValidationError);

    public bool CanMutateCatalog =>
        CanMutate && !ProcessActive && !Adapter.RuntimeWeld.ArcActive && !Adapter.RuntimeWeld.WeaveActive &&
        Adapter.RuntimeWeld.SessionState is not ("PRE_FLOW" or "ARC_START" or "WELDING" or "WELDING_DRY_RUN"
            or "CRATER_FILL" or "ARC_END" or "BURN_BACK" or "POST_FLOW");

    public bool CanDeleteCatalogRecipe => CanMutateCatalog && !_catalogRecipeIsNew && Adapter.Recipes.ContainsKey(_catalogSelectedJobId);
    public string DeleteCatalogRecipeButtonLabel => _catalogRecipeIsNew ? "Delete Job" : $"Delete Job {_catalogSelectedJobId}";

    public IReadOnlyList<WeldChoiceItem<int>> DefaultWeaveOptions =>
        new[] { new WeldChoiceItem<int>(0, "0 · Off (None)") }
            .Concat(Adapter.Weaves.Values.OrderBy(w => w.WeaveId)
                .Select(w => new WeldChoiceItem<int>(w.WeaveId, $"#{w.WeaveId} · {w.Name}")))
            .ToArray();

    public IReadOnlyList<WeldRecipeCatalogRow> CatalogRecipes =>
        Adapter.Recipes.Values.OrderBy(r => r.JobId).Select(r => new WeldRecipeCatalogRow(
            r.JobId, r.JobId.ToString(CultureInfo.InvariantCulture), $"{r.RecipeId} · {r.Name} (r{r.Revision})",
            string.Create(CultureInfo.InvariantCulture, $"{r.CurrentA:0.#}A · {r.VoltageV:0.#}V · {r.TravelSpeedMmPerS:0.#}mm/s"),
            r.DefaultWeaveId > 0 && Adapter.Weaves.TryGetValue(r.DefaultWeaveId, out var w) ? $"#{w.WeaveId} ({w.Name})" : "0 · Off",
            r.JobId == _catalogSelectedJobId)).ToArray();

    public string CatalogRecipeRevisionText =>
        _catalogRecipeIsNew ? "NEW (expected_revision=0)"
        : Adapter.Recipes.TryGetValue(_catalogSelectedJobId, out var r) ? $"CAS r{r.Revision}" : "CAS r0";

    private void OpenRecipeEditorFromSidebar()
    {
        CloseTransientModals();
        ShowContextSheet = false;
        OpenRecipeDialogOrReadOnly(Adapter.Draft.JobId, WeldRecipeTab.Start);
        Notify();
    }

    private void OpenRecipeDialogOrReadOnly(int jobId, WeldRecipeTab initialTab)
    {
        _weldingEngaged = true;
        _catalogValidationError = "";
        _selectedRecipeTab = initialTab;
        if (Adapter.CanOpenRecipeEditor && Adapter.OpenRecipe(jobId))
        {
            SyncRecipeInputs(Adapter.RecipeDraft!);
            return;
        }
        var reason = !ContextBinding.Connected || !ContextBinding.Fresh
            ? "Read-only recipe inspection: Fresh CORE_SIM readback required."
            : InlineOpen ? "Read-only recipe inspection: Close or confirm active inline form before editing recipes."
            : Adapter.Loaded != null ? "Read-only recipe inspection: Deselect loaded program before editing recipes."
            : string.IsNullOrWhiteSpace(DisabledReason) ? "Read-only recipe inspection: Recipe editing unavailable."
            : $"Read-only recipe inspection: {DisabledReason}";
        if (Adapter.OpenReadOnlyRecipe(jobId, reason)) SyncRecipeInputs(Adapter.GetRecipe(jobId));
    }

    private void OpenRecipeCatalogModal()
    {
        CloseTransientModals();
        if (Adapter.RecipeDraft != null) Adapter.CancelRecipe();
        Adapter.CloseRecipeInspection();
        ShowContextSheet = false;
        RecipeCatalogOpen = true;
        _catalogValidationError = "";
        var id = Adapter.Recipes.ContainsKey(_catalogSelectedJobId) ? _catalogSelectedJobId : Adapter.Recipes.Keys.Min();
        LoadCatalogRecipeDraft(id);
        Notify();
    }

    private void CloseRecipeCatalogModal()
    {
        RecipeCatalogOpen = false;
        _catalogValidationError = "";
        Notify();
    }

    private void SelectCatalogRecipe(string? jobText)
    {
        if (!int.TryParse(jobText, NumberStyles.Integer, CultureInfo.InvariantCulture, out var id) || !Adapter.Recipes.ContainsKey(id)) return;
        LoadCatalogRecipeDraft(id);
        _catalogValidationError = "";
        Notify();
    }

    private void BeginNewRecipeSlot()
    {
        var freeId = Enumerable.Range(1, 99).FirstOrDefault(i => !Adapter.Recipes.ContainsKey(i), 99);
        _catalogRecipeIsNew = true;
        _catalogSelectedJobId = freeId;
        _catalogJobIdInput = freeId.ToString(CultureInfo.InvariantCulture);
        _catalogRecipeIdInput = $"RCP-MAG-{freeId:D2}";
        _catalogRecipeNameInput = $"Custom Seam {freeId}";
        _catalogSynergicInput = "25";
        _catalogTravelSpeedInput = "18";
        _catalogCurrentInput = "175";
        _catalogVoltageInput = "21.5";
        _catalogDefaultWeaveId = 0;
        _catalogValidationError = "";
        Notify();
    }

    private async Task UpsertCatalogRecipeAsync()
    {
        var cand = BuildCatalogRecipeCandidate();
        if (!WeldRecipeValidation.TryValidate(cand, out _, out var valErr))
        {
            _catalogValidationError = valErr ?? "Invalid recipe parameters.";
            Notify();
            return;
        }
        var expRev = _catalogRecipeIsNew ? 0 : (Adapter.Recipes.TryGetValue(cand.JobId, out var cur) ? cur.Revision : 0);
        var ok = await ExecuteB02ActionAsync(
            "WELD_RECIPE_UPSERT",
            new() { ["expected_revision"] = expRev, ["recipe"] = WeldCoreSimClient.ToRecipePayload(cand) },
            () => Adapter.UpsertRecipeLocal(cand, expRev, out _, out var err) ? null : err,
            $"WELD_RECIPE_UPSERT ACK: saved Job_ID {cand.JobId}.");
        if (ok && Adapter.Recipes.ContainsKey(cand.JobId)) LoadCatalogRecipeDraft(cand.JobId);
        Notify();
    }

    private async Task DeleteCatalogRecipeAsync()
    {
        if (!Adapter.Recipes.TryGetValue(_catalogSelectedJobId, out var cur)) return;
        var ok = await ExecuteB02ActionAsync(
            "WELD_RECIPE_DELETE",
            new() { ["job_id"] = cur.JobId, ["expected_revision"] = cur.Revision },
            () => Adapter.DeleteRecipeLocal(cur.JobId, cur.Revision, out var err) ? null : err,
            $"WELD_RECIPE_DELETE ACK: deleted Job_ID {cur.JobId}.");
        if (ok && Adapter.Recipes.Count > 0) LoadCatalogRecipeDraft(Adapter.Recipes.Keys.Min());
        Notify();
    }

    private void SelectRecipeTab(string? tabName)
    {
        if (Busy) return;
        SelectedRecipeTab = tabName switch
        {
            "Weld" => WeldRecipeTab.Weld,
            "End" => WeldRecipeTab.End,
            "Weave" => WeldRecipeTab.Weave,
            _ => WeldRecipeTab.Start
        };
    }

    private void NudgeRecipeField(string? spec)
    {
        if (!RecipeEditable || string.IsNullOrWhiteSpace(spec)) return;
        var parts = spec.Split(':', 2);
        if (parts.Length != 2 || !WeldRecipeValidation.TryParseFinite(parts[1], out var delta)) return;
        static void Step(ref string field, double d)
        {
            var v = WeldRecipeValidation.TryParseFinite(field, out var parsed) ? parsed : 0.0;
            field = FormatNumber(Math.Round(v + d, 4, MidpointRounding.AwayFromZero));
        }
        switch (parts[0])
        {
            case "PreFlow": Step(ref _preFlowInput, delta); break;
            case "ArcTimeout": Step(ref _arcTimeoutInput, delta); break;
            case "Current": Step(ref _currentInput, delta); break;
            case "Voltage": Step(ref _voltageInput, delta); break;
            case "WireSpeed": Step(ref _wireSpeedInput, delta); break;
            case "TravelSpeed": Step(ref _travelSpeedInput, delta); break;
            case "CraterFill": Step(ref _craterFillInput, delta); break;
            case "PostFlow": Step(ref _postFlowInput, delta); break;
            case "BurnBack": Step(ref _burnBackInput, delta); break;
        }
        Notify();
    }

    private async Task CommitRecipeSaveAsync()
    {
        if (Adapter.RecipeDraft is not { } cur || !RecipeEditable) return;
        static double ParseOrNaN(string text) => WeldRecipeValidation.TryParseFinite(text, out var v) ? v : double.NaN;
        var cand = cur with
        {
            PreFlowS = ParseOrNaN(_preFlowInput), ArcTimeoutS = ParseOrNaN(_arcTimeoutInput),
            CurrentA = ParseOrNaN(_currentInput), VoltageV = ParseOrNaN(_voltageInput),
            WireSpeedMPerMin = ParseOrNaN(_wireSpeedInput), TravelSpeedMmPerS = ParseOrNaN(_travelSpeedInput),
            CraterFillS = ParseOrNaN(_craterFillInput), PostFlowS = ParseOrNaN(_postFlowInput),
            BurnBackS = ParseOrNaN(_burnBackInput), DefaultWeaveId = _recipeDefaultWeaveId
        };
        Adapter.UpdateRecipeDraft(cand);
        if (!CoreWeldAvailable) { Adapter.SaveRecipe(); Notify(); return; }
        if (!WeldRecipeValidation.TryValidate(cand, out var timingsMs, out _)) { Adapter.SaveRecipe(); Notify(); return; }
        _weldingEngaged = true;
        await ExecuteCoreTransactionAsync(
            "recipe", "WELD_RECIPE_SAVE",
            new() { ["expected_revision"] = cand.Revision, ["recipe"] = WeldCoreSimClient.ToRecipePayload(cand) },
            cand, onAcceptedBeforeApply: () => Adapter.ClearRecipeDraftOnCoreCommit(timingsMs));
    }

    private void CloseOrCancelRecipeDialog()
    {
        if (Busy) return;
        if (Adapter.RecipeDraft != null) Adapter.CancelRecipe();
        else if (Adapter.RecipeInspectionJobId != null) Adapter.CloseRecipeInspection();
        _catalogValidationError = "";
        SyncInputsFromDraftAndRecipe();
        Notify();
    }

    private void SyncInputsFromDraftAndRecipe()
    {
        _linSpeedInput = FormatNumber(Adapter.Draft.LinSpeedMmPerS);
        var jobId = Adapter.RecipeInspectionJobId ?? Adapter.Draft.JobId;
        var active = Adapter.RecipeDraft ?? (Adapter.Recipes.TryGetValue(jobId, out var r) ? r : Adapter.Recipes.Values.First());
        SyncRecipeInputs(active);
    }

    private void SyncRecipeInputs(WeldRecipeRecord r)
    {
        _preFlowInput = FormatNumber(r.PreFlowS);
        _arcTimeoutInput = FormatNumber(r.ArcTimeoutS);
        _currentInput = FormatNumber(r.CurrentA);
        _voltageInput = FormatNumber(r.VoltageV);
        _wireSpeedInput = FormatNumber(r.WireSpeedMPerMin);
        _travelSpeedInput = FormatNumber(r.TravelSpeedMmPerS);
        _craterFillInput = FormatNumber(r.CraterFillS);
        _postFlowInput = FormatNumber(r.PostFlowS);
        _burnBackInput = FormatNumber(r.BurnBackS);
        _recipeDefaultWeaveId = r.DefaultWeaveId;
    }

    private void LoadCatalogRecipeDraft(int jobId)
    {
        if (!Adapter.Recipes.TryGetValue(jobId, out var r)) return;
        _catalogRecipeIsNew = false;
        _catalogSelectedJobId = r.JobId;
        _catalogJobIdInput = r.JobId.ToString(CultureInfo.InvariantCulture);
        _catalogRecipeIdInput = r.RecipeId;
        _catalogRecipeNameInput = r.Name;
        _catalogSynergicInput = r.SynergicProgram.ToString(CultureInfo.InvariantCulture);
        _catalogTravelSpeedInput = FormatNumber(r.TravelSpeedMmPerS);
        _catalogCurrentInput = FormatNumber(r.CurrentA);
        _catalogVoltageInput = FormatNumber(r.VoltageV);
        _catalogDefaultWeaveId = r.DefaultWeaveId;
    }

    private WeldRecipeRecord BuildCatalogRecipeCandidate()
    {
        var jobId = int.TryParse(_catalogJobIdInput, NumberStyles.Integer, CultureInfo.InvariantCulture, out var j) ? j : 0;
        var ps = int.TryParse(_catalogSynergicInput, NumberStyles.Integer, CultureInfo.InvariantCulture, out var s) ? s : 0;
        var baseRec = Adapter.Recipes.TryGetValue(jobId, out var existing) ? existing : Adapter.Recipes.Values.First();
        static double D(string text) => WeldRecipeValidation.TryParseFinite(text, out var v) ? v : double.NaN;
        return baseRec with
        {
            JobId = jobId, RecipeId = _catalogRecipeIdInput.Trim(), Name = _catalogRecipeNameInput.Trim(),
            SynergicProgram = ps, TravelSpeedMmPerS = D(_catalogTravelSpeedInput),
            CurrentA = D(_catalogCurrentInput), VoltageV = D(_catalogVoltageInput), DefaultWeaveId = _catalogDefaultWeaveId
        };
    }
}
