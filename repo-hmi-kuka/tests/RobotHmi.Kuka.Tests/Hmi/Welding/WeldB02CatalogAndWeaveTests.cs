using System.Text.Json;
using System.Text.Json.Nodes;
using RobotController.UI.Hmi.Welding;

namespace RobotController.Tests.Hmi.Welding;

public class WeldB02CatalogAndWeaveTests
{
    private static WeldRecipeRecord SampleRecipe(int jobId = 1, int defaultWeaveId = 0) => new(
        JobId: jobId,
        RecipeId: $"RCP-MAG-{jobId:D2}",
        Name: $"Steel Slot {jobId}",
        Revision: 1,
        SynergicProgram: 17,
        TravelSpeedMmPerS: 20.0,
        CurrentA: 180.0,
        VoltageV: 22.0,
        WireSpeedMPerMin: 8.0,
        PreFlowS: 0.3,
        ArcTimeoutS: 0.5,
        CraterFillS: 0.5,
        PostFlowS: 0.5,
        BurnBackS: 0.05,
        DefaultWeaveId: defaultWeaveId);

    private static WeaveSlotRecord SampleWeave(
        int id = 1,
        PendelWeaveType type = PendelWeaveType.Sine,
        bool isMove = true,
        double freqHz = 2.0,
        double ampMm = 3.0,
        int initDir = 0,
        double hDeg = 0.0,
        double vDeg = 0.0,
        double upS = 0.0,
        double dnS = 0.0) => new(
            WeaveId: id,
            Name: $"Weave {id}",
            Revision: 1,
            Type: type,
            IsMove: isMove,
            FreqHz: freqHz,
            AmplitudeMm: ampMm,
            InitDirection: initDir,
            HorizontalAngleDeg: hDeg,
            VerticalAngleDeg: vDeg,
            UpStandingTimeS: upS,
            DownStandingTimeS: dnS);

    [Fact]
    public void RecipeValidationEnforcesB02SlotBoundsAndDefaultWeaveId()
    {
        Assert.True(WeldRecipeValidation.TryValidate(SampleRecipe(99, 99), out _, out var err));
        Assert.Null(err);
        Assert.False(WeldRecipeValidation.TryValidate(SampleRecipe(100, 0), out _, out _));
        Assert.False(WeldRecipeValidation.TryValidate(SampleRecipe(1, -1), out _, out _));
        Assert.False(WeldRecipeValidation.TryValidate(SampleRecipe(1, 100), out _, out _));
        Assert.False(WeldRecipeValidation.TryValidate(SampleRecipe(1, 0) with { Name = "  " }, out _, out _));
        Assert.False(WeldRecipeValidation.TryValidate(SampleRecipe(1, 0) with { SynergicProgram = 65536 }, out _, out _));
    }

    [Fact]
    public void WeaveValidationEnforcesStrictNabotBoundsWithoutClamping()
    {
        Assert.True(WeldRecipeValidation.TryValidateWeave(SampleWeave(1, PendelWeaveType.Sine), out var err));
        Assert.Null(err);
        Assert.True(WeldRecipeValidation.TryValidateWeave(
            SampleWeave(2, PendelWeaveType.Zigzag, false, 1.5, 4.5, 1, -180.0, 180.0, 0.25, 5.0), out err));
        Assert.Null(err);
        Assert.True(WeldRecipeValidation.TryValidateWeave(
            SampleWeave(4, PendelWeaveType.Circle, true, 20.0, 50.0, 0, 0.0, 10.0, 0.0, 0.0), out err));
        Assert.Null(err);

        Assert.False(WeldRecipeValidation.TryValidateWeave(SampleWeave(0), out _));
        Assert.False(WeldRecipeValidation.TryValidateWeave(SampleWeave(100), out _));
        Assert.False(WeldRecipeValidation.TryValidateWeave(SampleWeave(1) with { Name = " " }, out _));
        Assert.False(WeldRecipeValidation.TryValidateWeave(SampleWeave(1, (PendelWeaveType)3), out _));
        Assert.False(WeldRecipeValidation.TryValidateWeave(SampleWeave(1, freqHz: 0.0), out _));
        Assert.False(WeldRecipeValidation.TryValidateWeave(SampleWeave(1, freqHz: 20.01), out _));
        Assert.False(WeldRecipeValidation.TryValidateWeave(SampleWeave(1, freqHz: double.NaN), out _));
        Assert.False(WeldRecipeValidation.TryValidateWeave(SampleWeave(1, ampMm: 0.0), out _));
        Assert.False(WeldRecipeValidation.TryValidateWeave(SampleWeave(1, ampMm: 50.01), out _));
        Assert.False(WeldRecipeValidation.TryValidateWeave(SampleWeave(1, initDir: 2), out _));
        Assert.False(WeldRecipeValidation.TryValidateWeave(SampleWeave(1, hDeg: -180.1), out _));
        Assert.False(WeldRecipeValidation.TryValidateWeave(SampleWeave(1, vDeg: 180.1), out _));
        Assert.False(WeldRecipeValidation.TryValidateWeave(SampleWeave(1, PendelWeaveType.Zigzag, upS: -0.01), out _));
        Assert.False(WeldRecipeValidation.TryValidateWeave(SampleWeave(1, PendelWeaveType.Zigzag, dnS: 5.01), out _));
        // Non-zero standing times forbidden on Sine (Type 0) and Circle (Type 2)
        Assert.False(WeldRecipeValidation.TryValidateWeave(SampleWeave(1, PendelWeaveType.Sine, upS: 0.05), out _));
        Assert.False(WeldRecipeValidation.TryValidateWeave(SampleWeave(4, PendelWeaveType.Circle, dnS: 0.1), out _));
    }

    [Fact]
    public void WeavePreviewBuilderGuaranteesZeroEndpointResidualAndStationaryDwellDots()
    {
        var adapter = new FeatureSimWeldAdapter();
        foreach (var id in new[] { 1, 2, 3, 4 })
        {
            var slot = adapter.GetWeave(id);
            var preview = WeldWeavePreviewBuilder.Build(slot, width: 164.0, height: 56.0);
            Assert.True(preview.WavePoints.Count >= 6);
            Assert.Equal(preview.StartDot, preview.WavePoints[0]);
            Assert.Equal(preview.EndDot, preview.WavePoints[^1]);
            Assert.Equal(preview.CenterY, preview.StartDot.Y);
            Assert.Equal(preview.CenterY, preview.EndDot.Y);
            Assert.All(preview.WavePoints, p =>
            {
                Assert.True(double.IsFinite(p.X) && p.X >= 0 && p.X <= 164.0);
                Assert.True(double.IsFinite(p.Y) && p.Y >= 0 && p.Y <= 56.0);
            });
            Assert.False(string.IsNullOrWhiteSpace(preview.Caption));
            Assert.False(string.IsNullOrWhiteSpace(preview.ValiditySummary));
        }

        // Weave #2 (Zigzag isMove=true): plateaus without stationary dwell dots
        var movePreview = WeldWeavePreviewBuilder.Build(adapter.GetWeave(2));
        Assert.Empty(movePreview.DwellDots);

        // Weave #3 (Zigzag isMove=false with up/down dwell > 0): stationary dwell dots populated
        var dwellPreview = WeldWeavePreviewBuilder.Build(adapter.GetWeave(3));
        Assert.NotEmpty(dwellPreview.DwellDots);

        // Invalid weave returns finite fallback with exact start/end dots
        var invalidPreview = WeldWeavePreviewBuilder.Build(SampleWeave(1, freqHz: 0.0));
        Assert.Equal(invalidPreview.StartDot, invalidPreview.WavePoints[0]);
        Assert.Equal(invalidPreview.EndDot, invalidPreview.WavePoints[^1]);
    }

    [Fact]
    public void DialectCodecPreservesByteIdenticalB01AndRendersB02MultiSegmentAndStandaloneWeave()
    {
        // Exact B01 backward compatibility
        var b01 = WeldDialectCodec.RenderSource(new WeldSeamDraft(true, true, 1, 20));
        var expectedB01 = string.Join("\n",
            "DEF Seam1()",
            "$TOOL = TOOL_DATA[1]",
            "$BASE = BASE_DATA[1]",
            "$VEL.CP = 0.05",
            "LIN P1",
            "ArcStart(Job_ID:=1)",
            "$VEL.CP = 0.02",
            "LIN P2",
            "ArcEnd",
            "$VEL.CP = 0.05",
            "LIN P3",
            "END");
        Assert.Equal(expectedB01, b01);

        // Explicit formatters
        Assert.Equal("ArcStart(Job_ID:=2)", WeldDialectCodec.FormatArcStart(2, WeldWeaveInlineMode.Default, 1));
        Assert.Equal("ArcStart(Job_ID:=2, Weave_ID:=0)", WeldDialectCodec.FormatArcStart(2, WeldWeaveInlineMode.SuppressOff, 4));
        Assert.Equal("ArcStart(Job_ID:=2, Weave_ID:=3)", WeldDialectCodec.FormatArcStart(2, WeldWeaveInlineMode.Explicit, 3));
        Assert.Equal("ArcSwitch(Job_ID:=3)", WeldDialectCodec.FormatArcSwitch(3, WeldWeaveInlineMode.Default, 1));
        Assert.Equal("ArcSwitch(Job_ID:=3, Weave_ID:=0)", WeldDialectCodec.FormatArcSwitch(3, WeldWeaveInlineMode.SuppressOff, 1));
        Assert.Equal("ArcSwitch(Job_ID:=3, Weave_ID:=4)", WeldDialectCodec.FormatArcSwitch(3, WeldWeaveInlineMode.Explicit, 4));
        Assert.Equal("WeaveStart(Weave_ID:=2)", WeldDialectCodec.FormatWeaveStart(2));
        Assert.Equal("WeaveEnd()", WeldDialectCodec.FormatWeaveEnd());

        // Multi-segment with ArcSwitch + CIRC + WeaveEnd + SPLINE + ArcEnd()
        var multi = WeldDialectCodec.RenderSource(new WeldSeamDraft(
            HasArcStart: true,
            HasArcEnd: true,
            JobId: 1,
            LinSpeedMmPerS: 20,
            StartWeaveMode: WeldWeaveInlineMode.Explicit,
            StartWeaveId: 1,
            HasArcSwitch: true,
            SwitchJobId: 2,
            SwitchWeaveMode: WeldWeaveInlineMode.Explicit,
            SwitchWeaveId: 2,
            HasStandaloneWeave: false,
            StandaloneWeaveId: 1,
            HasWeaveEndBeforeSpline: true));
        Assert.Contains("ArcStart(Job_ID:=1, Weave_ID:=1)", multi);
        Assert.Contains("LIN P2 C_DIS", multi);
        Assert.Contains("ArcSwitch(Job_ID:=2, Weave_ID:=2)", multi);
        Assert.Contains("CIRC P3, P4", multi);
        Assert.Contains("WeaveEnd()", multi);
        Assert.Contains("SPLINE SLIN P5 ENDSPLINE", multi);
        Assert.Contains("ArcEnd()", multi);

        // Standalone weave
        var standalone = WeldDialectCodec.RenderSource(new WeldSeamDraft(
            HasArcStart: false,
            HasArcEnd: false,
            JobId: 1,
            LinSpeedMmPerS: 20,
            HasStandaloneWeave: true,
            StandaloneWeaveId: 3));
        Assert.Contains("WeaveStart(Weave_ID:=3)", standalone);
        Assert.Contains("LIN P2", standalone);
        Assert.Contains("WeaveEnd()", standalone);
        Assert.DoesNotContain("ArcStart", standalone);
    }

    [Fact]
    public void CoreSimClientSerializesB02PayloadsAndParsesRuntimeWeldAndWeavesWithLegacyCompatibility()
    {
        var rec = SampleRecipe(5, defaultWeaveId: 3);
        var recPayload = WeldCoreSimClient.ToRecipePayload(rec);
        Assert.Equal(3, recPayload["default_weave_id"]);

        var weave = SampleWeave(4, PendelWeaveType.Circle, true, 2.5, 2.5, 0, 0.0, 10.0, 0.0, 0.0);
        var weavePayload = WeldCoreSimClient.ToWeavePayload(weave);
        Assert.Equal(4, weavePayload["weave_id"]);
        Assert.Equal(2, weavePayload["type"]);
        Assert.Equal(true, weavePayload["is_move"]);
        Assert.Equal(2.5, weavePayload["freq_hz"]);
        Assert.Equal(2.5, weavePayload["amplitude_mm"]);
        Assert.Equal(10.0, weavePayload["vertical_angle_deg"]);

        var runtimeJson = new JsonObject
        {
            ["session_state"] = "WELDING",
            ["dry_run"] = false,
            ["arc_active"] = true,
            ["arc_interrupted_latch"] = false,
            ["interruption_reason"] = "",
            ["fault_code"] = "",
            ["active_job_id"] = 1,
            ["active_weave_id"] = 2,
            ["weave_active"] = true,
            ["actual_current_a"] = 179.5,
            ["actual_voltage_v"] = 22.1,
            ["actual_wire_speed_m_min"] = 8.0,
            ["gas_flow_ok"] = true,
            ["outputs"] = new JsonObject
            {
                ["gas_valve"] = true,
                ["wire_feed"] = true,
                ["arc_enable"] = true,
                ["torch_trigger"] = true,
                ["robot_ready"] = true
            },
            ["weaves"] = new JsonArray(JsonSerializer.SerializeToNode(weavePayload))
        };

        using var rtDoc = JsonDocument.Parse(runtimeJson.ToJsonString());
        Assert.True(WeldCoreSimClient.TryParseRuntimeWeld(rtDoc.RootElement, out var parsedRt, out var parsedWeaves));
        Assert.Equal("WELDING", parsedRt.SessionState);
        Assert.True(parsedRt.ArcActive);
        Assert.True(parsedRt.WeaveActive);
        Assert.Equal(2, parsedRt.ActiveWeaveId);
        Assert.Equal(179.5, parsedRt.ActualCurrentA);
        Assert.True(parsedRt.Outputs.GasValve);
        Assert.True(parsedWeaves.ContainsKey(4));
        Assert.Equal(PendelWeaveType.Circle, parsedWeaves[4].Type);

        var snapJson = new JsonObject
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
            ["recipes"] = new JsonArray(new JsonObject
            {
                ["job_id"] = 1, ["recipe_id"] = "RCP-MAG-01", ["name"] = "Steel 1.0", ["revision"] = 1,
                ["synergic_program"] = 17, ["travel_speed_mm_s"] = 20.0, ["current_a"] = 180.0, ["voltage_v"] = 22.0,
                ["wire_speed_m_min"] = 8.0, ["pre_flow_s"] = 0.3, ["arc_timeout_s"] = 0.5, ["crater_fill_s"] = 0.5,
                ["post_flow_s"] = 0.5, ["burn_back_s"] = 0.05, ["default_weave_id"] = 4,
                ["timings_ms"] = new JsonObject
                {
                    ["pre_flow_ms"] = 300, ["arc_timeout_ms"] = 500, ["crater_fill_ms"] = 500,
                    ["post_flow_ms"] = 500, ["burn_back_ms"] = 50
                }
            }),
            ["loaded"] = null,
            ["telemetry"] = new JsonObject
            {
                ["arc_present"] = null, ["gas_flow_ok"] = null, ["actual_current_a"] = null,
                ["actual_voltage_v"] = null, ["actual_wire_speed_m_min"] = null,
                ["wire_feeding"] = null, ["wire_consumed_m"] = null
            },
            ["weaves"] = new JsonArray(JsonSerializer.SerializeToNode(weavePayload)),
            ["runtime_weld"] = runtimeJson.DeepClone()
        };

        using var snapDoc = JsonDocument.Parse(snapJson.ToJsonString());
        Assert.True(WeldCoreSimClient.TryParseSnapshot(snapDoc.RootElement, out var snap, out var snapErr), snapErr);
        Assert.NotNull(snap);
        Assert.Equal(4, snap!.Recipes[1].Record.DefaultWeaveId);
        Assert.NotNull(snap.Weaves);
        Assert.True(snap.Weaves!.ContainsKey(4));
        Assert.NotNull(snap.RuntimeWeld);
        Assert.Equal("WELDING", snap.RuntimeWeld!.SessionState);

        // Legacy snapshot without weaves/runtime_weld/default_weave_id still parses cleanly
        snapJson.Remove("weaves");
        snapJson.Remove("runtime_weld");
        ((JsonObject)snapJson["recipes"]![0]!).Remove("default_weave_id");
        using var legacyDoc = JsonDocument.Parse(snapJson.ToJsonString());
        Assert.True(WeldCoreSimClient.TryParseSnapshot(legacyDoc.RootElement, out var legacySnap, out var legacyErr), legacyErr);
        Assert.Equal(0, legacySnap!.Recipes[1].Record.DefaultWeaveId);
        Assert.Null(legacySnap.Weaves);
        Assert.Null(legacySnap.RuntimeWeld);
    }

    [Fact]
    public void AdapterCrudReferenceGuardsPrecedenceDryRunAndFaultRecoveryMatchCoreContracts()
    {
        var adapter = new FeatureSimWeldAdapter();
        Assert.Equal(2, adapter.Recipes.Count);
        Assert.Equal(0, adapter.GetRecipe(1).DefaultWeaveId);
        Assert.Equal(4, adapter.Weaves.Count);
        Assert.Equal(PendelWeaveType.Circle, adapter.GetWeave(4).Type);

        // Recipe CAS create + update + weave reference delete guard
        var slot5 = SampleRecipe(5, defaultWeaveId: 3);
        Assert.True(adapter.UpsertRecipeLocal(slot5, expectedRevision: 0, out var createdRec, out var err), err);
        Assert.Equal(1, createdRec!.Revision);
        Assert.Equal(3, adapter.GetRecipe(5).DefaultWeaveId);

        // Weave resolution precedence: SuppressOff(0) > Explicit(W) > Default(recipe.DefaultWeaveId)
        Assert.Equal(3, adapter.ResolveEffectiveWeaveId(5, WeldWeaveInlineMode.Default, 2));
        Assert.Equal(0, adapter.ResolveEffectiveWeaveId(5, WeldWeaveInlineMode.SuppressOff, 2));
        Assert.Equal(2, adapter.ResolveEffectiveWeaveId(5, WeldWeaveInlineMode.Explicit, 2));

        // Stale CAS update rejected
        Assert.False(adapter.UpsertRecipeLocal(slot5, expectedRevision: 9, out _, out err));
        Assert.NotNull(err);

        // Weave #3 referenced by recipe #5 cannot be deleted
        Assert.False(adapter.DeleteWeaveLocal(3, expectedRevision: 1, out err));
        Assert.Contains("RCP-MAG-05", err);

        // Unreferenced weave create + CAS update + delete
        var w10 = SampleWeave(10, PendelWeaveType.Sine, true, 3.0, 2.0);
        Assert.True(adapter.UpsertWeaveLocal(w10, expectedRevision: 0, out var createdW, out err), err);
        Assert.Equal(1, createdW!.Revision);
        Assert.True(adapter.UpsertWeaveLocal(w10 with { FreqHz = 4.0 }, expectedRevision: 1, out var updatedW, out err), err);
        Assert.Equal(2, updatedW!.Revision);
        Assert.True(adapter.DeleteWeaveLocal(10, expectedRevision: 2, out err), err);
        Assert.False(adapter.Weaves.ContainsKey(10));

        // Unreferenced recipe #5 can be deleted, then weave #3 can be deleted
        Assert.True(adapter.DeleteRecipeLocal(5, expectedRevision: 1, out err), err);
        Assert.False(adapter.Recipes.ContainsKey(5));
        Assert.True(adapter.DeleteWeaveLocal(3, expectedRevision: 1, out err), err);

        // Inline B02 staging: ArcSwitch + PickJob + PickWeave + SetInlineWeaveMode
        Assert.True(adapter.OpenInline(WeldInlineKind.Switch));
        Assert.True(adapter.PickJob(2));
        Assert.True(adapter.PickWeave(2));
        Assert.Equal(WeldWeaveInlineMode.Explicit, adapter.Inline!.WeaveMode);
        Assert.Equal(2, adapter.Inline!.WeaveId);
        Assert.True(adapter.SetInlineWeaveMode(WeldWeaveInlineMode.SuppressOff));
        Assert.Equal(WeldWeaveInlineMode.SuppressOff, adapter.Inline!.WeaveMode);
        Assert.True(adapter.ConfirmInline());
        Assert.True(adapter.Draft.HasArcSwitch);
        Assert.Contains("ArcSwitch(Job_ID:=2, Weave_ID:=0)", adapter.RenderedSource);

        // Saved seam protects referenced Job_ID from deletion
        Assert.True(adapter.OpenInline(WeldInlineKind.Start));
        Assert.True(adapter.PickJob(1));
        Assert.True(adapter.ConfirmInline());
        Assert.True(adapter.SaveProgram());
        Assert.True(adapter.Reply(adapter.Pending!.Id, "ACK"));
        Assert.False(adapter.DeleteRecipeLocal(1, expectedRevision: 1, out err));
        Assert.Contains("saved", err, StringComparison.OrdinalIgnoreCase);

        // Dry-Run toggle + active weave lock
        Assert.True(adapter.SetDryRunLocal(true, out err), err);
        Assert.True(adapter.RuntimeWeld.DryRun);
        adapter.ApplyRuntimeWeldFacts(adapter.RuntimeWeld with
        {
            SessionState = "WELDING_DRY_RUN",
            DryRun = true,
            ActiveWeaveId = 1,
            WeaveActive = true
        });
        Assert.False(adapter.SetDryRunLocal(false, out err));
        Assert.False(adapter.UpsertWeaveLocal(SampleWeave(11), 0, out _, out err));

        // Live runtime fault injection: ARC_LOST preserves PostFlow gas; GAS_FAULT cuts gas immediately
        adapter.ApplyRuntimeWeldFacts(new WeldRuntimeSnapshot(
            SessionState: "WELDING",
            DryRun: false,
            ArcActive: true,
            ArcInterruptedLatch: false,
            InterruptionReason: "",
            FaultCode: "",
            ActiveJobId: 1,
            ActiveWeaveId: 1,
            WeaveActive: true,
            ActualCurrentA: 180.0,
            ActualVoltageV: 22.0,
            ActualWireSpeedMPerMin: 8.0,
            GasFlowOk: true,
            Outputs: new WeldRuntimeOutputs(true, true, true, true, true)));

        Assert.False(adapter.SetDryRunLocal(true, out err)); // locked while ArcActive
        Assert.True(adapter.InjectRuntimeFaultLocal("ARC_LOST", out err), err);
        Assert.False(adapter.RuntimeWeld.ArcActive);
        Assert.False(adapter.RuntimeWeld.WeaveActive);
        Assert.True(adapter.RuntimeWeld.ArcInterruptedLatch);
        Assert.Equal("ARC_LOST", adapter.RuntimeWeld.FaultCode);
        Assert.True(adapter.RuntimeWeld.Outputs.GasValve); // PostFlow preserved
        Assert.False(adapter.RuntimeWeld.Outputs.ArcEnable);
        Assert.False(adapter.RuntimeWeld.Outputs.WireFeed);
        Assert.Null(adapter.RuntimeWeld.ActualCurrentA);

        // Acknowledge clears latch & fault code with zero auto-reignite, and allows Dry-Run enable
        Assert.True(adapter.AcknowledgeInterruptLocal(out err), err);
        Assert.False(adapter.RuntimeWeld.ArcInterruptedLatch);
        Assert.Equal("", adapter.RuntimeWeld.FaultCode);
        Assert.False(adapter.RuntimeWeld.ArcActive);
        Assert.True(adapter.SetDryRunLocal(true, out err), err);

        // GAS_FAULT cuts gas_valve immediately
        adapter.ApplyRuntimeWeldFacts(new WeldRuntimeSnapshot(
            SessionState: "WELDING",
            DryRun: false,
            ArcActive: true,
            ArcInterruptedLatch: false,
            InterruptionReason: "",
            FaultCode: "",
            ActiveJobId: 1,
            ActiveWeaveId: 1,
            WeaveActive: true,
            ActualCurrentA: 180.0,
            ActualVoltageV: 22.0,
            ActualWireSpeedMPerMin: 8.0,
            GasFlowOk: true,
            Outputs: new WeldRuntimeOutputs(true, true, true, true, true)));
        Assert.True(adapter.InjectRuntimeFaultLocal("GAS_FAULT", out err), err);
        Assert.False(adapter.RuntimeWeld.Outputs.GasValve);
        Assert.Equal(false, adapter.RuntimeWeld.GasFlowOk);
        Assert.True(adapter.RuntimeWeld.ArcInterruptedLatch);
    }
}
