using System.Diagnostics;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Windows;
using System.Windows.Controls;
using CommunityToolkit.Mvvm.Input;
using RobotController.Tests.Hmi.Shell;
using RobotController.UI.Hmi.Welding;

namespace RobotController.Tests.Hmi.Welding;

public class WeldB02PresentationAndViewModelTests
{
    private sealed class BindingErrorCollector : TraceListener
    {
        private readonly int _ownerThreadId = Environment.CurrentManagedThreadId;
        public List<string> Errors { get; } = [];
        public override void Write(string? message) { }
        public override void WriteLine(string? message)
        {
            if (Environment.CurrentManagedThreadId == _ownerThreadId && !string.IsNullOrWhiteSpace(message))
                Errors.Add(message);
        }
    }

    private static Task InvokeAsync(IRelayCommand cmd) =>
        cmd is IAsyncRelayCommand asyncCmd ? asyncCmd.ExecuteAsync(null) : Task.Run(() => cmd.Execute(null));

    private static bool IsEffectivelyVisible(DependencyObject node, DependencyObject root)
    {
        var cur = node;
        while (cur != null)
        {
            if (cur is UIElement ui && ui.Visibility != Visibility.Visible) return false;
            if (ReferenceEquals(cur, root)) return true;
            cur = System.Windows.Media.VisualTreeHelper.GetParent(cur);
        }
        return false;
    }

    private static JsonObject MakeCoreWeldPayload(bool dryRun = false, string sessionState = "IDLE", bool arcActive = false, bool latch = false)
    {
        var r1 = new JsonObject
        {
            ["job_id"] = 1, ["recipe_id"] = "RCP-MAG-01", ["name"] = "Steel 1.0", ["revision"] = 1,
            ["synergic_program"] = 17, ["travel_speed_mm_s"] = 20.0, ["current_a"] = 180.0, ["voltage_v"] = 22.0,
            ["wire_speed_m_min"] = 8.0, ["pre_flow_s"] = 0.3, ["arc_timeout_s"] = 0.5, ["crater_fill_s"] = 0.5,
            ["post_flow_s"] = 0.5, ["burn_back_s"] = 0.05, ["default_weave_id"] = 0,
            ["timings_ms"] = new JsonObject
            {
                ["pre_flow_ms"] = 300, ["arc_timeout_ms"] = 500, ["crater_fill_ms"] = 500,
                ["post_flow_ms"] = 500, ["burn_back_ms"] = 50
            }
        };
        var w1 = new JsonObject
        {
            ["weave_id"] = 1, ["name"] = "Sine Standard", ["revision"] = 1, ["type"] = 0, ["is_move"] = true,
            ["freq_hz"] = 2.0, ["amplitude_mm"] = 3.0, ["init_direction"] = 0,
            ["horizontal_angle_deg"] = 0.0, ["vertical_angle_deg"] = 0.0,
            ["up_standing_time_s"] = 0.0, ["down_standing_time_s"] = 0.0
        };
        return new JsonObject
        {
            ["schema"] = 1,
            ["adapter"] = WeldCoreSimClient.ExpectedAdapter,
            ["barrier_mode"] = "STEPPED_SIM",
            ["program_state"] = "NONE",
            ["process_phase"] = "IDLE",
            ["preflight_eligible"] = false,
            ["process_complete"] = false,
            ["worker_active"] = false,
            ["fault_code"] = "—",
            ["current_line"] = 0,
            ["next_expected_event"] = null,
            ["run_token"] = "",
            ["stop_fence"] = 0,
            ["program_revision"] = 1,
            ["saved_source"] = "DEF Seam1()\nEND",
            ["saved_seam"] = new JsonObject
            {
                ["has_arc_start"] = false, ["has_arc_end"] = false, ["job_id"] = 1, ["lin_speed_mm_s"] = 20.0
            },
            ["recipes"] = new JsonArray(r1),
            ["loaded"] = null,
            ["telemetry"] = new JsonObject
            {
                ["arc_present"] = null, ["gas_flow_ok"] = null, ["actual_current_a"] = null,
                ["actual_voltage_v"] = null, ["actual_wire_speed_m_min"] = null,
                ["wire_feeding"] = null, ["wire_consumed_m"] = null
            },
            ["weaves"] = new JsonArray(w1),
            ["runtime_weld"] = new JsonObject
            {
                ["session_state"] = sessionState,
                ["dry_run"] = dryRun,
                ["arc_active"] = arcActive,
                ["arc_interrupted_latch"] = latch,
                ["interruption_reason"] = latch ? "Weld runtime fault: ARC_LOST" : "",
                ["fault_code"] = latch ? "ARC_LOST" : "",
                ["active_job_id"] = arcActive ? 1 : 0,
                ["active_weave_id"] = arcActive ? 1 : 0,
                ["weave_active"] = arcActive,
                ["actual_current_a"] = arcActive ? 180.0 : null,
                ["actual_voltage_v"] = arcActive ? 22.0 : null,
                ["actual_wire_speed_m_min"] = arcActive ? 8.0 : null,
                ["gas_flow_ok"] = arcActive ? true : null,
                ["outputs"] = new JsonObject
                {
                    ["gas_valve"] = arcActive || latch,
                    ["wire_feed"] = arcActive,
                    ["arc_enable"] = arcActive,
                    ["torch_trigger"] = arcActive,
                    ["robot_ready"] = true
                }
            }
        };
    }

    [Fact]
    public void AllThirtySevenVariantsArrangeIn515x696WithZeroBindingErrorsAndNoClippedControls() =>
        ShellLayoutTests.OnSta(() =>
        {
            Assert.Equal(18, WeldingWorkspaceViewModel.AllVariantIds.Count);
            Assert.Equal(19, WeldingWorkspaceViewModel.B02VariantIds.Count);
            Assert.Equal(37, WeldingWorkspaceViewModel.AllB02ScopeVariantIds.Count);

            using var f = new WeldTestFixture();
            lock (WeldPresentationTests.BindingTraceLock)
            {
                PresentationTraceSources.Refresh();
                var collector = new BindingErrorCollector();
                var trace = PresentationTraceSources.DataBindingSource;
                var prev = trace.Switch.Level;
                trace.Listeners.Add(collector);
                trace.Switch.Level = SourceLevels.Warning | SourceLevels.Error;

                try
                {
                    var view = new WeldingWorkspaceView { DataContext = f.Vm };
                    foreach (var variantId in WeldingWorkspaceViewModel.AllB02ScopeVariantIds)
                    {
                        collector.Errors.Clear();
                        f.Vm.LoadVariantPreview(variantId);
                        view.Measure(new Size(515, 696));
                        view.Arrange(new Rect(0, 0, 515, 696));
                        view.UpdateLayout();

                        Assert.Equal(515, view.ActualWidth, 3);
                        Assert.Equal(696, view.ActualHeight, 3);
                        Assert.True(collector.Errors.Count == 0,
                            $"Variant {variantId} binding errors: {string.Join(" || ", collector.Errors)}");

                        var visibleButtons = ShellLayoutTests.Descendants(view)
                            .OfType<Button>()
                            .Where(b => IsEffectivelyVisible(b, view) && b.ActualWidth > 0 && b.ActualHeight > 0)
                            .ToArray();
                        Assert.NotEmpty(visibleButtons);
                        foreach (var btn in visibleButtons)
                        {
                            var bounds = btn.TransformToAncestor(view).TransformBounds(new Rect(btn.RenderSize));
                            Assert.True(bounds.Left >= -0.5 && bounds.Right <= 515.5,
                                $"Variant {variantId}: button '{btn.Content}' horizontal clip [{bounds.Left:F1}, {bounds.Right:F1}]");
                            Assert.True(bounds.Top >= -0.5 && bounds.Bottom <= 696.5,
                                $"Variant {variantId}: button '{btn.Content}' vertical clip [{bounds.Top:F1}, {bounds.Bottom:F1}]");
                        }
                    }
                }
                finally
                {
                    trace.Listeners.Remove(collector);
                    trace.Switch.Level = prev;
                }
            }
        });

    [Fact]
    public void CommandsMenuUnlocksW1W2KeepsW3DisabledAndInlineSupportsWeaveModesAndPicker() =>
        ShellLayoutTests.OnSta(() =>
        {
            using var f = new WeldTestFixture();
            f.Vm.LoadVariantPreview("menu-b02");
            var view = new WeldingWorkspaceView { DataContext = f.Vm };
            view.Measure(new Size(515, 696));
            view.Arrange(new Rect(0, 0, 515, 696));
            view.UpdateLayout();

            var buttons = ShellLayoutTests.Descendants(view)
                .OfType<Button>()
                .Where(b => IsEffectivelyVisible(b, view))
                .ToArray();
            Assert.Contains(buttons, b => Equals(b.Content, "Arc Switch (Job_ID [, Weave_ID])") && b.IsEnabled);
            Assert.Contains(buttons, b => Equals(b.Content, "Weave Start (Weave_ID)") && b.IsEnabled);
            Assert.Contains(buttons, b => Equals(b.Content, "Weave End ()") && b.IsEnabled);
            Assert.Contains(buttons, b => Equals(b.Content, "Recipe & Weave Catalog (1..99)…") && b.IsEnabled);
            Assert.Contains(buttons, b => b.Content is string s && s.Contains("Touch Sense", StringComparison.Ordinal) && !b.IsEnabled);

            // I-A6-B02 & I-A8-B02: ArcStart weave modes + WeavePicker + Cancel byte-identical
            f.Vm.OpenPage("UI07-INLINE-R10");
            var before = f.Vm.Adapter.RenderedSource;
            f.Requests.Clear();

            f.Vm.BeginArcStartCommand.Execute(null);
            f.Vm.SelectedInlineWeaveMode = WeldWeaveInlineMode.SuppressOff;
            Assert.Equal("ArcStart(Job_ID:=1, Weave_ID:=0)", f.Vm.InlineKrlPreviewText);
            f.Vm.OpenWeavePickerCommand.Execute(null);
            Assert.True(f.Vm.WeavePickerOpen);
            f.Vm.PickWeaveSlotCommand.Execute("2");
            Assert.False(f.Vm.WeavePickerOpen);
            Assert.Equal("ArcStart(Job_ID:=1, Weave_ID:=2)", f.Vm.InlineKrlPreviewText);
            Assert.Empty(f.Requests);

            f.Vm.CancelInlineCommand.Execute(null);
            Assert.Equal(before, f.Vm.Adapter.RenderedSource);

            // ArcSwitch + Confirm updates multi-segment KRL
            f.Vm.BeginArcSwitchCommand.Execute(null);
            f.Vm.ChooseJobCommand.Execute("2");
            f.Vm.PickWeaveSlotCommand.Execute("2");
            Assert.Equal("ArcSwitch(Job_ID:=2, Weave_ID:=2)", f.Vm.InlineKrlPreviewText);
            f.Vm.ConfirmInlineCommand.Execute(null);
            Assert.Contains("ArcSwitch(Job_ID:=2, Weave_ID:=2)", f.Vm.Adapter.RenderedSource);
        });

    [Fact]
    public async Task RecipeCatalogAndWeaveTabEnforceCasDwellLockAndActiveLocks()
    {
        using var f = new WeldTestFixture();
        f.Vm.OpenPage("UI07-INLINE-R10");

        // Recipe Catalog 1..99 CRUD
        f.Vm.OpenRecipeCatalogCommand.Execute(null);
        Assert.True(f.Vm.RecipeCatalogOpen);
        f.Vm.NewRecipeSlotCommand.Execute(null);
        Assert.Equal("3", f.Vm.CatalogJobIdInput);
        await InvokeAsync(f.Vm.UpsertCatalogRecipeCommand);
        Assert.True(f.Vm.Adapter.Recipes.ContainsKey(3));
        Assert.Equal(1, f.Vm.Adapter.GetRecipe(3).Revision);
        await InvokeAsync(f.Vm.DeleteCatalogRecipeCommand);
        Assert.False(f.Vm.Adapter.Recipes.ContainsKey(3));
        f.Vm.CloseRecipeCatalogCommand.Execute(null);

        // Tab 4 Pendeln / Weave: Type 0/2 auto-zeros & disables dwell, Type 1 enables dwell + preview dots
        f.Vm.OpenWeaveTabCommand.Execute(null);
        Assert.True(f.Vm.RecipeDialogOpen);
        Assert.True(f.Vm.IsRecipeWeaveTab);
        f.Vm.SelectWeaveSlotCommand.Execute("3");
        Assert.True(f.Vm.IsWeaveZigzag);
        Assert.True(f.Vm.CanEditWeaveDwell);
        Assert.NotEmpty(f.Vm.WeavePreviewDwellDots);

        f.Vm.WeaveType = PendelWeaveType.Circle;
        Assert.False(f.Vm.IsWeaveZigzag);
        Assert.False(f.Vm.CanEditWeaveDwell);
        Assert.Equal("0", f.Vm.WeaveUpStandInput);
        Assert.Equal("0", f.Vm.WeaveDownStandInput);
        Assert.Empty(f.Vm.WeavePreviewDwellDots);
        Assert.True(f.Vm.WeavePreviewPoints.Count >= 6);

        // R-A7-B02 + R3: invalid frequency & non-Zigzag dwell reject explicitly without mutating catalog
        var prevRev = f.Vm.Adapter.GetWeave(3).Revision;
        f.Vm.WeaveFreqInput = "0";
        await InvokeAsync(f.Vm.UpsertWeaveCommand);
        Assert.True(f.Vm.HasCatalogValidationError);
        Assert.Equal(prevRev, f.Vm.Adapter.GetWeave(3).Revision);

        f.Vm.SelectWeaveSlotCommand.Execute("1");
        f.Vm.WeaveUpStandInput = "0.2";
        await InvokeAsync(f.Vm.UpsertWeaveCommand);
        Assert.True(f.Vm.HasCatalogValidationError);
        Assert.Contains("WELD_WEAVE_UPSERT", f.Vm.CatalogValidationError, StringComparison.Ordinal);
        Assert.Contains("up_standing_time_s", f.Vm.CatalogValidationError, StringComparison.Ordinal);
        Assert.True(f.Vm.WeavePreviewPoints.Count >= 6);

        // R-A8-B02 + P4: active weave oscillation locks catalog mutation & quick catalog open
        f.Vm.LoadVariantPreview("runtime-dryrun-weave-b02");
        Assert.False(f.Vm.CanMutateCatalog);
        Assert.False(f.Vm.UpsertWeaveCommand.CanExecute(null));
        Assert.False(f.Vm.DeleteWeaveCommand.CanExecute(null));
        Assert.False(f.Vm.OpenRecipeEditorCommand.CanExecute(null));
        Assert.False(f.Vm.OpenWeaveTabCommand.CanExecute(null));
        Assert.False(f.Vm.OpenRecipeCatalogCommand.CanExecute(null));
        Assert.False(f.Vm.CanToggleDryRun);
    }

    [Fact]
    public async Task DryRunFaultInjectionAndAckRecoveryControlLedsAndSafetyGuards()
    {
        using var f = new WeldTestFixture();
        f.Vm.OpenPage("UI07-CONTEXT-R10");

        // C-A5-B02 + C2: Dry-Run toggle works when idle and Sync $VEL.CP aligns LIN speed to Recipe
        f.Vm.LinSpeedInput = "15";
        f.Vm.SetLinSpeedCommand.Execute(null);
        Assert.True(f.Vm.SyncLinSpeedToRecipeCommand.CanExecute(null));
        f.Vm.SyncLinSpeedToRecipeCommand.Execute(null);
        Assert.Equal(20.0, f.Vm.Adapter.Draft.LinSpeedMmPerS, 6);
        Assert.False(f.Vm.SyncLinSpeedToRecipeCommand.CanExecute(null));

        Assert.True(f.Vm.CanToggleDryRun);
        await InvokeAsync(f.Vm.ToggleDryRunCommand);
        Assert.True(f.Vm.DryRunEnabled);
        Assert.Equal("DRY-RUN ON", f.Vm.ProvenanceModeBadgeText);

        // P-A5..P-A8-B02 + P5/P6: Live welding LEDs -> ARC_LOST preserves PostFlow gas -> ACK clears latch with 0 auto-reignite
        f.Vm.LoadVariantPreview("runtime-welding-weave-b02");
        Assert.True(f.Vm.GasLedOn);
        Assert.True(f.Vm.WireLedOn);
        Assert.True(f.Vm.ArcEnLedOn);
        Assert.True(f.Vm.WeaveLedOn);
        Assert.False(f.Vm.LatchLedOn);
        Assert.False(f.Vm.CanToggleDryRun);
        Assert.Contains(f.Vm.TelemetryRows, r => r.ActualValue.Contains("latch=false", StringComparison.Ordinal));

        f.Vm.SelectedRuntimeFaultCode = "ARC_LOST";
        await InvokeAsync(f.Vm.InjectRuntimeFaultCommand);
        Assert.True(f.Vm.GasLedOn);
        Assert.False(f.Vm.WireLedOn);
        Assert.False(f.Vm.ArcEnLedOn);
        Assert.False(f.Vm.WeaveLedOn);
        Assert.True(f.Vm.LatchLedOn);
        Assert.Contains(f.Vm.TelemetryRows, r => r.ActualValue.Contains("latch=true", StringComparison.Ordinal));

        Assert.True(f.Vm.CanAckInterrupt);
        await InvokeAsync(f.Vm.AckInterruptCommand);
        Assert.False(f.Vm.LatchLedOn);
        Assert.False(f.Vm.ArcEnLedOn);
        Assert.False(f.Vm.Adapter.RuntimeWeld.ArcActive);
        Assert.Contains(f.Vm.TelemetryRows, r => r.ActualValue.Contains("ACKED", StringComparison.Ordinal));

        // GAS_FAULT cuts Gas LED immediately
        f.Vm.LoadVariantPreview("runtime-welding-weave-b02");
        f.Vm.SelectedRuntimeFaultCode = "GAS_FAULT";
        await InvokeAsync(f.Vm.InjectRuntimeFaultCommand);
        Assert.False(f.Vm.GasLedOn);
        Assert.True(f.Vm.LatchLedOn);
    }

    [Fact]
    public async Task CoreSimB02CommandsSendExactZmqOperationsAndPayloads()
    {
        using var f = new WeldTestFixture();
        f.Facts["weld"] = MakeCoreWeldPayload();
        f.Publish();
        Assert.True(f.Vm.CoreWeldAvailable);
        f.Requests.Clear();

        // 1. WELD_SET_DRY_RUN
        await InvokeAsync(f.Vm.ToggleDryRunCommand);
        Assert.Contains(f.Requests, r => r.GetProperty("op").GetString() == "WELD_SET_DRY_RUN" && r.GetProperty("dry_run").GetBoolean());

        // 2. WELD_RECIPE_UPSERT & WELD_RECIPE_DELETE
        f.Requests.Clear();
        f.Vm.OpenRecipeCatalogCommand.Execute(null);
        f.Vm.NewRecipeSlotCommand.Execute(null);
        await InvokeAsync(f.Vm.UpsertCatalogRecipeCommand);
        Assert.Contains(f.Requests, r => r.GetProperty("op").GetString() == "WELD_RECIPE_UPSERT" && r.GetProperty("expected_revision").GetInt32() == 0);

        f.Requests.Clear();
        f.Vm.SelectCatalogRecipeCommand.Execute("1");
        await InvokeAsync(f.Vm.DeleteCatalogRecipeCommand);
        Assert.Contains(f.Requests, r => r.GetProperty("op").GetString() == "WELD_RECIPE_DELETE" && r.GetProperty("job_id").GetInt32() == 1);
        f.Vm.CloseRecipeCatalogCommand.Execute(null);

        // 3. WELD_WEAVE_UPSERT & WELD_WEAVE_DELETE
        f.Requests.Clear();
        f.Vm.OpenWeaveTabCommand.Execute(null);
        f.Vm.NewWeaveSlotCommand.Execute(null);
        await InvokeAsync(f.Vm.UpsertWeaveCommand);
        Assert.Contains(f.Requests, r => r.GetProperty("op").GetString() == "WELD_WEAVE_UPSERT" && r.GetProperty("expected_revision").GetInt32() == 0);

        f.Requests.Clear();
        f.Vm.SelectWeaveSlotCommand.Execute("1");
        await InvokeAsync(f.Vm.DeleteWeaveCommand);
        Assert.Contains(f.Requests, r => r.GetProperty("op").GetString() == "WELD_WEAVE_DELETE" && r.GetProperty("weave_id").GetInt32() == 1);
        f.Vm.CancelRecipeDialogCommand.Execute(null);

        // 4. WELD_INJECT_RUNTIME_FAULT & WELD_ACK_INTERRUPT
        f.Facts["weld"] = MakeCoreWeldPayload(dryRun: false, sessionState: "WELDING", arcActive: true, latch: false);
        f.Publish();
        f.Requests.Clear();
        f.Vm.SelectedRuntimeFaultCode = "STICK_WIRE";
        await InvokeAsync(f.Vm.InjectRuntimeFaultCommand);
        Assert.Contains(f.Requests, r => r.GetProperty("op").GetString() == "WELD_INJECT_RUNTIME_FAULT" && r.GetProperty("fault_code").GetString() == "STICK_WIRE");

        f.Facts["weld"] = MakeCoreWeldPayload(dryRun: false, sessionState: "FAULT", arcActive: false, latch: true);
        f.Publish();
        f.Requests.Clear();
        await InvokeAsync(f.Vm.AckInterruptCommand);
        Assert.Contains(f.Requests, r => r.GetProperty("op").GetString() == "WELD_ACK_INTERRUPT");
    }

    [Fact]
    public void KrlSpeedOverrideDetectionIgnoresApproachAndRetractVelCpAndFlagsActiveArcOverride()
    {
        static double RecipeSpeed(int jobId) => jobId == 2 ? 15.0 : 20.0;

        // Approach $VEL.CP = 0.2 (200 mm/s) BEFORE ArcStart and retract 0.05 AFTER ArcEnd must NOT flag mismatch!
        const string cleanWithApproach =
            "DEF SeamApproach()\n" +
            "$VEL.CP = 0.2\n" +
            "LIN P1\n" +
            "ArcStart(Job_ID:=1)\n" +
            "$VEL.CP = 0.02\n" +
            "LIN P2\n" +
            "ArcEnd()\n" +
            "$VEL.CP = 0.05\n" +
            "LIN P3\n" +
            "END\n";

        Assert.False(WeldRecipeValidation.TryFindKrlWeldSpeedOverride(
            cleanWithApproach, currentLine: 6, limitToCurrentLine: true, RecipeSpeed, 1, out _, out _));
        Assert.False(WeldRecipeValidation.TryFindKrlWeldSpeedOverride(
            cleanWithApproach, currentLine: 0, limitToCurrentLine: false, RecipeSpeed, 1, out _, out _));

        // $VEL.CP = 0.018 (18 mm/s) INSIDE ArcStart..ArcEnd MUST flag mismatch against Job 1 (20 mm/s)
        const string overrideInArc =
            "DEF SeamOverride()\n" +
            "$VEL.CP = 0.2\n" +
            "LIN P1\n" +
            "ArcStart(Job_ID:=1)\n" +
            "$VEL.CP = 0.018\n" +
            "LIN P2\n" +
            "ArcSwitch(Job_ID:=2)\n" +
            "$VEL.CP = 0.015\n" +
            "LIN P3\n" +
            "ArcEnd()\n" +
            "END\n";

        Assert.True(WeldRecipeValidation.TryFindKrlWeldSpeedOverride(
            overrideInArc, currentLine: 6, limitToCurrentLine: true, RecipeSpeed, 1, out var vel, out var jobId));
        Assert.Equal(18.0, vel, 4);
        Assert.Equal(1, jobId);

        // After ArcSwitch(Job_ID:=2) resets speed to 0.015 (15 mm/s == Recipe 2), current line 9 is clean!
        Assert.False(WeldRecipeValidation.TryFindKrlWeldSpeedOverride(
            overrideInArc, currentLine: 9, limitToCurrentLine: true, RecipeSpeed, 1, out _, out _));

        // P-R2-1 + P-R2-2 + I-R2-2: PAUSED POST_FLOW sets STOP 2 notice, keeps Weave/Pendel enabled while Recipe editor stays disabled, and active inline disables its own Begin* command
        using var f = new WeldTestFixture();
        f.Vm.OpenPage("UI07-INLINE-R10");
        f.Vm.BeginArcSwitchCommand.Execute(null);
        Assert.False(f.Vm.BeginArcSwitchCommand.CanExecute(null));
        Assert.True(f.Vm.BeginWeaveStartCommand.CanExecute(null));
        f.Vm.CancelInlineCommand.Execute(null);

        f.Facts["execution_state"] = "PAUSED";
        f.Facts["weld"] = MakeCoreWeldPayload(dryRun: false, sessionState: "POST_FLOW", arcActive: false, latch: true);
        f.Publish();
        Assert.Contains("STOP 2", f.Vm.Notice, StringComparison.Ordinal);
        Assert.False(f.Vm.OpenRecipeEditorCommand.CanExecute(null));
        Assert.True(f.Vm.OpenWeaveTabCommand.CanExecute(null));
    }
}
