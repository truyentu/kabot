namespace RobotController.UI.Hmi.Welding;

public sealed partial class WeldingWorkspaceViewModel
{
    public static IReadOnlyList<string> AllVariantIds { get; } =
    [
        "inline-start", "jobs", "inline-end", "menu",
        "recipe-start", "recipe-weld", "recipe-end", "recipe-pending",
        "snapshot-ready", "snapshot-mismatch",
        "process-accepted", "process-welding", "process-end", "process-complete",
        "program-complete", "stop-terminal", "fault", "unknown"
    ];

    public static IReadOnlyList<string> B02VariantIds { get; } =
    [
        "menu-b02",
        "inline-arcstart-weave-b02",
        "inline-arcswitch-b02",
        "inline-weavestart-b02",
        "weave-picker-b02",
        "recipe-catalog-crud-b02",
        "weave-sine-b02",
        "weave-zigzag-move-b02",
        "weave-zigzag-dwell-b02",
        "weave-circle-b02",
        "weave-guard-error-b02",
        "context-dryrun-ready-b02",
        "context-speed-override-b02",
        "context-weave-preflight-b02",
        "runtime-welding-weave-b02",
        "runtime-arcswitch-b02",
        "runtime-dryrun-weave-b02",
        "runtime-interrupted-postflow-b02",
        "runtime-ack-dryrun-recovery-b02"
    ];

    public static IReadOnlyList<string> AllB02ScopeVariantIds { get; } =
        AllVariantIds.Concat(B02VariantIds).ToArray();

    public void LoadVariantPreview(string variantId)
    {
        _previewMode = true;
        PresentationHidden = false;
        LeavePrompt = false;
        CloseTransientModals();
        ShowContextSheet = false;
        ForceMonitorDeck = false;
        _selectedRecipeTab = WeldRecipeTab.Start;
        _catalogValidationError = "";
        _diagnosticOverride = "";
        Adapter.ResetToDefault(FeatureSimWeldAdapter.DefaultFeatureSimContext);
        LoadCatalogRecipeDraft(1);
        LoadWeaveDraftFromAdapter(1);

        if (!TryLoadB01Variant(variantId))
            LoadB02Variant(variantId);

        SyncInputsFromDraftAndRecipe();
        Notify();
    }

    private void StageB01SelectedAndPreflighted()
    {
        Adapter.OpenInline(WeldInlineKind.Start);
        Adapter.ConfirmInline();
        Adapter.OpenInline(WeldInlineKind.End);
        Adapter.ConfirmInline();
        Adapter.SaveProgram();
        Adapter.Reply(Adapter.Pending!.Id, "ACK");
        Adapter.Select();
        Adapter.Reply(Adapter.Pending!.Id, "ACK");
        Adapter.Preflight();
        Adapter.Reply(Adapter.Pending!.Id, "ACK");
    }

    private void StageB02MultiSegmentSeam(bool includeSplineTail = false)
    {
        Adapter.OpenInline(WeldInlineKind.Start, WeldWeaveInlineMode.Explicit, 1);
        Adapter.ConfirmInline();
        Adapter.OpenInline(WeldInlineKind.Switch, WeldWeaveInlineMode.Explicit, 2);
        Adapter.PickJob(2);
        Adapter.ConfirmInline();
        if (includeSplineTail)
        {
            Adapter.OpenInline(WeldInlineKind.WeaveEnd);
            Adapter.ConfirmInline();
        }
        Adapter.OpenInline(WeldInlineKind.End);
        Adapter.ConfirmInline();
        Adapter.SaveProgram();
        Adapter.Reply(Adapter.Pending!.Id, "ACK");
        Adapter.Select();
        Adapter.Reply(Adapter.Pending!.Id, "ACK");
        Adapter.Preflight();
        Adapter.Reply(Adapter.Pending!.Id, "ACK");
    }

    private bool TryLoadB01Variant(string variantId)
    {
        switch (variantId)
        {
            case "inline-start":
                _currentRoute = "UI07-INLINE-R10";
                Adapter.OpenInline(WeldInlineKind.Start);
                return true;
            case "jobs":
                _currentRoute = "UI07-INLINE-R10";
                Adapter.OpenInline(WeldInlineKind.Start);
                JobCatalogOpen = true;
                return true;
            case "inline-end":
                _currentRoute = "UI07-INLINE-R10";
                Adapter.OpenInline(WeldInlineKind.Start);
                Adapter.ConfirmInline();
                Adapter.OpenInline(WeldInlineKind.End);
                return true;
            case "menu":
                _currentRoute = "UI07-INLINE-R10";
                CommandsMenuOpen = true;
                return true;
            case "recipe-start":
                _currentRoute = "UI07-RECIPE-R10";
                Adapter.OpenRecipe(1);
                _selectedRecipeTab = WeldRecipeTab.Start;
                return true;
            case "recipe-weld":
                _currentRoute = "UI07-RECIPE-R10";
                Adapter.OpenRecipe(1);
                _selectedRecipeTab = WeldRecipeTab.Weld;
                return true;
            case "recipe-end":
                _currentRoute = "UI07-RECIPE-R10";
                Adapter.OpenRecipe(1);
                _selectedRecipeTab = WeldRecipeTab.End;
                return true;
            case "recipe-pending":
                _currentRoute = "UI07-RECIPE-R10";
                Adapter.OpenRecipe(1);
                Adapter.UpdateRecipeDraft(Adapter.RecipeDraft! with { PreFlowS = 0.4 });
                Adapter.SaveRecipe();
                _selectedRecipeTab = WeldRecipeTab.Start;
                return true;
            case "snapshot-ready":
                _currentRoute = "UI07-CONTEXT-R10";
                StageB01SelectedAndPreflighted();
                ShowContextSheet = true;
                return true;
            case "snapshot-mismatch":
                _currentRoute = "UI07-CONTEXT-R10";
                StageB01SelectedAndPreflighted();
                Adapter.UpdateContext(Adapter.Context with { BaseRevision = "r5" });
                ShowContextSheet = true;
                return true;
            case "process-accepted":
                _currentRoute = "UI07-PROCESS-R10";
                StageB01SelectedAndPreflighted();
                Adapter.Start();
                Adapter.Reply(Adapter.Pending!.Id, "ACK");
                ForceMonitorDeck = true;
                return true;
            case "process-welding":
                StartAndApplyB01Events(["PRE_FLOW", "ARC_START", "ARC_CONFIRMED"]);
                return true;
            case "process-end":
                StartAndApplyB01Events(["PRE_FLOW", "ARC_START", "ARC_CONFIRMED", "SEGMENT_COMPLETE", "END_ACCEPTED", "ARC_EXTINGUISHED", "BURN_BACK", "POST_FLOW"]);
                return true;
            case "process-complete":
                StartAndApplyB01Events(["PRE_FLOW", "ARC_START", "ARC_CONFIRMED", "SEGMENT_COMPLETE", "END_ACCEPTED", "ARC_EXTINGUISHED", "BURN_BACK", "POST_FLOW", "PROCESS_COMPLETE"]);
                return true;
            case "program-complete":
                StartAndApplyB01Events(["PRE_FLOW", "ARC_START", "ARC_CONFIRMED", "SEGMENT_COMPLETE", "END_ACCEPTED", "ARC_EXTINGUISHED", "BURN_BACK", "POST_FLOW", "PROCESS_COMPLETE", "RETREAT_COMPLETE"]);
                return true;
            case "stop-terminal":
                StartAndApplyB01Events(["PRE_FLOW", "ARC_START", "ARC_CONFIRMED"]);
                Adapter.Stop();
                Adapter.Reply(Adapter.Pending!.Id, "ACK");
                return true;
            case "fault":
                StartAndApplyB01Events(["PRE_FLOW", "ARC_START", "ARC_CONFIRMED"]);
                Adapter.TriggerFault("ARC_LOST");
                return true;
            case "unknown":
                StartAndApplyB01Events(["PRE_FLOW", "ARC_START", "ARC_CONFIRMED"]);
                Adapter.UpdateContext(Adapter.Context with { Fresh = false });
                return true;
            default:
                return false;
        }
    }

    private void StartAndApplyB01Events(string[] events)
    {
        _currentRoute = "UI07-PROCESS-R10";
        StageB01SelectedAndPreflighted();
        Adapter.Start();
        Adapter.Reply(Adapter.Pending!.Id, "ACK");
        foreach (var ev in events) Adapter.ApplyEvent(ev);
        ForceMonitorDeck = true;
    }

    private void LoadB02Variant(string variantId)
    {
        switch (variantId)
        {
            case "menu-b02":
                _currentRoute = "UI07-INLINE-R10";
                StageB02MultiSegmentSeam();
                Adapter.Deselect();
                CommandsMenuOpen = true;
                break;
            case "inline-arcstart-weave-b02":
                _currentRoute = "UI07-INLINE-R10";
                Adapter.OpenInline(WeldInlineKind.Start, WeldWeaveInlineMode.Explicit, 1);
                break;
            case "inline-arcswitch-b02":
                _currentRoute = "UI07-INLINE-R10";
                Adapter.OpenInline(WeldInlineKind.Switch, WeldWeaveInlineMode.Explicit, 2);
                break;
            case "inline-weavestart-b02":
                _currentRoute = "UI07-INLINE-R10";
                Adapter.OpenInline(WeldInlineKind.WeaveStart, WeldWeaveInlineMode.Explicit, 1);
                break;
            case "weave-picker-b02":
                _currentRoute = "UI07-INLINE-R10";
                Adapter.OpenInline(WeldInlineKind.Start, WeldWeaveInlineMode.Explicit, 1);
                WeavePickerOpen = true;
                break;
            case "recipe-catalog-crud-b02":
                _currentRoute = "UI07-RECIPE-R10";
                RecipeCatalogOpen = true;
                LoadCatalogRecipeDraft(2);
                break;
            case "weave-sine-b02":
                OpenWeaveVariant(1);
                break;
            case "weave-zigzag-move-b02":
                OpenWeaveVariant(2);
                break;
            case "weave-zigzag-dwell-b02":
                OpenWeaveVariant(3);
                break;
            case "weave-circle-b02":
                OpenWeaveVariant(4);
                break;
            case "weave-guard-error-b02":
                OpenWeaveVariant(1);
                _weaveUpStandInput = "0.2";
                _catalogValidationError = "Rejected WELD_WEAVE_UPSERT: up_standing_time_s must be 0.0 s for Type 0 Sine (only Type 1 Zigzag allows edge dwell).";
                break;
            case "context-dryrun-ready-b02":
                _currentRoute = "UI07-CONTEXT-R10";
                StageB02MultiSegmentSeam();
                Adapter.SetDryRunLocal(true, out _);
                ShowContextSheet = true;
                break;
            case "context-speed-override-b02":
                _currentRoute = "UI07-CONTEXT-R10";
                StageB02MultiSegmentSeam();
                Adapter.Deselect();
                Adapter.SetLinSpeed(18.0);
                Adapter.SaveProgram();
                Adapter.Reply(Adapter.Pending!.Id, "ACK");
                Adapter.Select();
                Adapter.Reply(Adapter.Pending!.Id, "ACK");
                _diagnosticOverride = "WELD_SPEED_OVERRIDE_MISMATCH";
                ShowContextSheet = true;
                break;
            case "context-weave-preflight-b02":
                _currentRoute = "UI07-CONTEXT-R10";
                StageB02MultiSegmentSeam(includeSplineTail: true);
                _diagnosticOverride = "WEAVE_CDIS_SUPPRESSED_EXACT_STOP";
                ShowContextSheet = true;
                break;
            case "runtime-welding-weave-b02":
                LoadRuntimeMonitorVariant("WELDING", false, true, false, "", 1, 1, true, 179.4, 22.1, 8.0, true,
                    new WeldRuntimeOutputs(true, true, true, true, true), "WEAVE_CDIS_SUPPRESSED_EXACT_STOP");
                break;
            case "runtime-arcswitch-b02":
                LoadRuntimeMonitorVariant("WELDING", false, true, false, "", 2, 2, true, 160.6, 21.0, 7.0, true,
                    new WeldRuntimeOutputs(true, true, true, true, true), "");
                break;
            case "runtime-dryrun-weave-b02":
                LoadRuntimeMonitorVariant("WELDING_DRY_RUN", true, false, false, "", 1, 1, true, null, null, null, null,
                    WeldRuntimeOutputs.AllOff, "WEAVE_CDIS_SUPPRESSED_EXACT_STOP");
                break;
            case "runtime-interrupted-postflow-b02":
                LoadRuntimeMonitorVariant("FAULT", false, false, true, "ARC_LOST", 1, 0, false, null, null, null, null,
                    new WeldRuntimeOutputs(true, false, false, false, true), "");
                break;
            case "runtime-ack-dryrun-recovery-b02":
                LoadRuntimeMonitorVariant("IDLE", true, false, false, "", 0, 0, false, null, null, null, null,
                    WeldRuntimeOutputs.AllOff, "");
                break;
        }
    }

    private void OpenWeaveVariant(int weaveId)
    {
        _currentRoute = "UI07-RECIPE-R10";
        Adapter.OpenRecipe(1);
        _selectedRecipeTab = WeldRecipeTab.Weave;
        LoadWeaveDraftFromAdapter(weaveId);
    }

    private void LoadRuntimeMonitorVariant(
        string sessionState, bool dryRun, bool arcActive, bool latch, string faultCode,
        int jobId, int weaveId, bool weaveActive, double? curA, double? voltV, double? wire, bool? gasOk,
        WeldRuntimeOutputs outputs, string diag)
    {
        _currentRoute = "UI07-PROCESS-R10";
        StageB02MultiSegmentSeam();
        _diagnosticOverride = diag;
        Adapter.ApplyRuntimeWeldFacts(new WeldRuntimeSnapshot(
            sessionState, dryRun, arcActive, latch,
            latch ? $"Weld runtime fault: {faultCode}" : "", faultCode,
            jobId, weaveId, weaveActive, curA, voltV, wire, gasOk, outputs, diag));
        ForceMonitorDeck = true;
    }
}
