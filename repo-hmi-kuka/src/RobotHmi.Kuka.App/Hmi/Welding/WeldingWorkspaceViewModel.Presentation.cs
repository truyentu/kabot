using System.Globalization;

namespace RobotController.UI.Hmi.Welding;

public sealed partial class WeldingWorkspaceViewModel
{
    public string HeaderTitle => ShowContextSheet
        ? "Program context"
        : (HasLiveProgramMonitor ? $"{_programs!.Document!.Saved.Name} · Welding" : "Seam1 · Welding");
    public string HeaderContext => $"SIM · {ContextBinding.Role} / {ContextBinding.Mode}";

    public string ProvenanceBanner => CoreWeldAvailable
        ? "CORE_SIM weld & recipe · CORE_SIM context · KRL G08 active (SIM only)"
        : "FEATURE_SIM process & recipe RAM · CORE_SIM context · core weld Start locked (G08)";

    public string ContextSheetHeading => "Program context · Dry-Run & Weave preflight";

    public string ContextSheetFootnote =>
        "Wave W1+W2 safety: PTP forbidden during arc; SPLINE/#JOINT/RTCP rejected when weave active; #ISTEP/#BSTEP live-arc blocked; whole-path zero-retiming LINPreflight (0 ULP when weave OFF).";

    public string Notice => ProcessActive && LeavePrompt
        ? "Stop active SIM welding process before leaving."
        : (HasCatalogValidationError ? _catalogValidationError : Adapter.Notice);

    public string DisabledReason
    {
        get
        {
            if (!ContextBinding.Connected || !ContextBinding.Fresh) return "Fresh CORE_SIM readback required";
            if (!ContextBinding.CoreStopped) return "Stopped CORE_SIM execution/jog with Enable released required before Welding edits";
            if (UnknownState) return "Outcome/context UNKNOWN: explicit Readback IDLE required";
            if (Busy && Adapter.Pending is { } p) return $"Pending {p.Kind} #{p.Id}: waiting for correlated SIM ACK";
            if (ProcessActive) return "Active SIM welding process; Stop or wait for terminal state";
            if (Adapter.Program is WeldProgramState.Error or WeldProgramState.Stopped) return "Terminal Stop/Fault state: explicit Readback IDLE required";
            if (ContextBinding.Role != "Expert") return "Expert role required; Operator is read-only";
            if (ContextBinding.Mode != "T1") return "T1 mode required for Welding edits";
            return "";
        }
    }

    public string EditorHeaderText => HasLiveProgramMonitor
        ? $"{_programs!.Document!.Saved.Name}.src · Active Runtime (r{_programs.Document.Loaded!.Revision})"
        : $"Seam1.src {(Dirty ? "*" : "")} · {(Adapter.Loaded != null ? "Selected snapshot" : "Edit")}";

    public string EditorFooterText => HasLiveProgramMonitor
        ? (_programs!.ExecutionMonitorLine > 0
            ? $"Execution line {_programs.ExecutionMonitorLine} | KRL-based dialect"
            : $"Loaded {_programs.Document!.Saved.Name}.src | KRL-based dialect")
        : (Adapter.CurrentLine > 0
            ? $"Execution line {Adapter.CurrentLine} | KRL-based dialect"
            : $"Caret line {_caretLine} ≠ execution pointer | KRL-based dialect");

    public string SidebarProgramText => HasLiveProgramMonitor
        ? $"Program: {LiveProgramExecState}"
        : $"Program: {WeldFormat.ProgramState(Adapter.Program)}";
    public string SidebarModeText => DryRunEnabled ? "Mode: DRY-RUN (0 A)" : "Mode: LIVE SIM";
    public string SidebarRevisionText => HasLiveProgramMonitor
        ? $"saved r{_programs!.Document!.Saved.Revision} / loaded r{_programs.Document.Loaded!.Revision}"
        : $"saved r{Adapter.ProgramRevision} / loaded {(Adapter.Loaded is { } l ? "r" + l.ProgramRevision.ToString(CultureInfo.InvariantCulture) : "—")}";

    public string SidebarFramesText =>
        $"{ContextBinding.ToolName} [{ContextBinding.ToolId}] · {WeldFormat.ShortRev(ContextBinding.ToolRevision)}\n" +
        $"{ContextBinding.BaseName} [{ContextBinding.BaseId}] · {WeldFormat.ShortRev(ContextBinding.BaseRevision)}\n" +
        $"{ContextBinding.StationSummary} · {WeldFormat.ShortRev(ContextBinding.StationRevision)}";

    public string SidebarRecipeText
    {
        get
        {
            var r = SafeRecipe(Adapter.RuntimeWeld.ActiveJobId > 0 ? Adapter.RuntimeWeld.ActiveJobId : Adapter.Draft.JobId);
            return $"Job_ID {r.JobId} · {r.RecipeId} r{r.Revision}\nPS #{r.SynergicProgram} · DefWeave {r.DefaultWeaveId}";
        }
    }

    public string SidebarWeaveText
    {
        get
        {
            var eff = Adapter.RuntimeWeld.ActiveJobId > 0 || Adapter.RuntimeWeld.WeaveActive
                ? Adapter.RuntimeWeld.ActiveWeaveId
                : (Adapter.Draft.HasStandaloneWeave
                    ? Adapter.Draft.StandaloneWeaveId
                    : Adapter.ResolveEffectiveWeaveId(Adapter.Draft.JobId, Adapter.Draft.StartWeaveMode, Adapter.Draft.StartWeaveId));
            return eff > 0 && Adapter.Weaves.TryGetValue(eff, out var w)
                ? $"Weave: #{w.WeaveId} {w.Name} r{w.Revision}"
                : "Weave: 0 · OFF";
        }
    }

    public string InlineBadgeText => Adapter.Inline?.Kind switch
    {
        WeldInlineKind.Switch => "ArcSwitch",
        WeldInlineKind.End => "ArcEnd",
        WeldInlineKind.WeaveStart => "WeaveStart",
        WeldInlineKind.WeaveEnd => "WeaveEnd",
        _ => "ArcStart"
    };

    public string InlineJobLabel => $"Job_ID := {(Adapter.Inline?.JobId ?? Adapter.Draft.JobId).ToString(CultureInfo.InvariantCulture)}";

    public string InlineWeaveLabel =>
        Adapter.Inline is { Kind: WeldInlineKind.WeaveStart } i ? $"Weave_ID := {i.WeaveId} ➜" : "Weave ➜";

    public string InlinePlacementLabel => Adapter.Inline?.Kind switch
    {
        WeldInlineKind.Switch => Adapter.RenderedSource.Contains("CIRC", StringComparison.OrdinalIgnoreCase)
            ? "Mid-seam · LIN C_DIS → CIRC"
            : $"Mid-seam · line {_caretLine} transition",
        WeldInlineKind.End => "After weld · exact ArcEnd",
        WeldInlineKind.WeaveStart => DryRunEnabled ? "Dry-Run ON · standalone OK" : "Outside arc requires Dry-Run",
        WeldInlineKind.WeaveEnd => "Zero-arg · required before SPLINE",
        _ => "After LIN P1 · exact stop"
    };

    public string InlineKrlPreviewText => Adapter.Inline is { } inline
        ? WeldDialectCodec.FormatInlineCall(inline)
        : "Precedence: explicit Weave_ID (0 suppresses) > recipe.default_weave_id > 0 (OFF)";

    public string InlineSummaryText
    {
        get
        {
            var inline = Adapter.Inline;
            var r = SafeRecipe(inline?.JobId ?? Adapter.Draft.JobId);
            var effW = inline is { Kind: WeldInlineKind.WeaveStart }
                ? inline.WeaveId
                : (inline != null
                    ? Adapter.ResolveEffectiveWeaveId(inline.JobId, inline.WeaveMode, inline.WeaveId)
                    : Adapter.ResolveEffectiveWeaveId(Adapter.Draft.JobId, Adapter.Draft.StartWeaveMode, Adapter.Draft.StartWeaveId));
            var wDesc = effW > 0 && Adapter.Weaves.TryGetValue(effW, out var w)
                ? string.Create(CultureInfo.InvariantCulture, $"#{w.WeaveId} {WeldFormat.WeaveTypeShort(w)} {w.FreqHz:0.##}Hz ±{w.AmplitudeMm:0.##}mm")
                : "0 (OFF)";
            var loadedTag = Adapter.Loaded is { } l ? $"loaded r{l.ProgramRevision}" : "loaded —";
            return string.Create(
                CultureInfo.InvariantCulture,
                $"{r.RecipeId} ({r.CurrentA:0.#}A/{r.VoltageV:0.#}V/{r.TravelSpeedMmPerS:0.#}mm/s) · EffWeave: {wDesc} · {(Dirty ? "draft ≠ saved" : "draft = saved")} · {loadedTag}");
        }
    }

    public string VelCpPreviewText => $"→ KRL {WeldDialectCodec.FormatVelCp(Adapter.Draft.LinSpeedMmPerS)} m/s";

    public WeldRecipeRecord DisplayRecipe
    {
        get
        {
            if (Adapter.RecipeDraft is { } draft) return draft;
            if (Adapter.RecipeInspectionJobId is { } inspectId) return SafeRecipe(inspectId);
            return SafeRecipe(Adapter.Draft.JobId);
        }
    }

    public string RecipeModalTitle
    {
        get
        {
            var r = DisplayRecipe;
            var mode = IsRecipeWeaveTab ? "Weave 1..99" : (RecipeInspectionOnly ? "Read-only" : (Busy ? "Pending ACK" : "Edit"));
            return $"MIG/MAG Recipe · Job{r.JobId} {r.Name} r{r.Revision} ({mode})";
        }
    }

    public string RecipeIdentityFootprint
    {
        get
        {
            var r = DisplayRecipe;
            return $"{r.RecipeId} · PS #{r.SynergicProgram} ≠ Job_ID {r.JobId} · DefWeave #{r.DefaultWeaveId} · s → checked uint32 ms.";
        }
    }

    public string RecipeJobIdReadOnlyText => $"{DisplayRecipe.JobId} (read-only)";
    public string RecipeSynergicReadOnlyText => $"PS #{DisplayRecipe.SynergicProgram} (read-only)";
    public string RecipeSaveButtonLabel => Busy ? "Pending ACK…" : "Save recipe";
    public string RecipeCancelButtonLabel => RecipeInspectionOnly ? "Back" : "Cancel";

    public string MonitorProgramBanner => HasLiveProgramMonitor
        ? $"Program: {LiveProgramExecState} · line {(_programs!.ExecutionMonitorLine > 0 ? _programs.ExecutionMonitorLine.ToString(CultureInfo.InvariantCulture) : "—")}"
        : $"Program: {WeldFormat.ProgramState(Adapter.Program)} · line {(Adapter.CurrentLine > 0 ? Adapter.CurrentLine.ToString(CultureInfo.InvariantCulture) : "—")}";

    public string MonitorPhaseBanner => Adapter.RuntimeWeld.SessionState != "IDLE"
        ? $"Process: {Adapter.RuntimeWeld.SessionState}"
        : $"Process: {WeldFormat.ProcessPhase(Adapter.Phase)}";

    public string MonitorSessionText => UseB01SteppedProcessMirror
        ? $"Session: {WeldFormat.ProcessPhase(Adapter.Phase)}"
        : $"Session: {Adapter.RuntimeWeld.SessionState}";

    public bool IsPreflightBannerReady
    {
        get
        {
            if (HasKrlSpeedOverrideMismatch) return false;
            if (PreflightEligible && Adapter.IsLoadedMatching && Adapter.IsLoadedSpeedConsistent) return true;
            var r = SafeRecipe(Adapter.Saved.JobId);
            return IsLiveProgramUsable && WeldRecipeValidation.IsSpeedConsistent(r.TravelSpeedMmPerS, Adapter.Saved.LinSpeedMmPerS);
        }
    }

    public string ContextPreflightChipText =>
        HasKrlSpeedOverrideMismatch ? "RE-PREFLIGHT / OVERRIDE"
        : IsPreflightBannerReady ? "ELIGIBLE SIM"
        : "NOT ELIGIBLE";

    public string PreflightHeadline =>
        HasKrlSpeedOverrideMismatch ? "RE-PREFLIGHT / OVERRIDE · KRL $VEL.CP differs from recipe"
        : IsPreflightBannerReady ? "ELIGIBLE SIM · binding and speed match"
        : "BLOCKED / NOT CHECKED · explicit Reselect + Preflight required";

    public string NextExpectedEventLabel =>
        Adapter.NextExpectedEvent() is { } ev ? $"Next feedback ({ev})" : "Next feedback (—)";

    public IReadOnlyList<WeldCodeLineView> CodeLines
    {
        get
        {
            var liveMon = HasLiveProgramMonitor;
            var source = liveMon
                ? _programs!.ExecutionMonitorText
                : (Adapter.Loaded != null &&
                   (ProcessActive || Adapter.Program is WeldProgramState.Stopped or WeldProgramState.Error or WeldProgramState.Completed)
                    ? Adapter.Loaded.Source
                    : Adapter.RenderedSource);
            var ptrLine = liveMon ? _programs!.ExecutionMonitorLine : Adapter.CurrentLine;
            var raw = source.Replace("\r\n", "\n").Split('\n');
            var list = new List<WeldCodeLineView>(raw.Length);
            for (var i = 0; i < raw.Length; i++)
            {
                var n = i + 1;
                var ptr = ptrLine == n;
                var caret = !ptr && ptrLine == 0 && _caretLine == n;
                list.Add(new WeldCodeLineView(n, ptr ? "➜ " : "  ", raw[i], ptr, caret));
            }
            return list;
        }
    }

    public IReadOnlyList<WeldJobCatalogItem> CatalogJobs =>
        Adapter.Recipes.Values.OrderBy(r => r.JobId).Select(r => new WeldJobCatalogItem(
            r.JobId, r.JobId.ToString(CultureInfo.InvariantCulture), $"{r.Name} · r{r.Revision} ({r.RecipeId})", r.SynergicProgram)).ToArray();

    public IReadOnlyList<WeldContextComparisonRow> ContextRows
    {
        get
        {
            var r = SafeRecipe(Adapter.RuntimeWeld.ActiveJobId > 0 ? Adapter.RuntimeWeld.ActiveJobId : Adapter.Saved.JobId);
            var loaded = Adapter.Loaded;
            var liveUsable = IsLiveProgramUsable;
            var krlOverride = TryReadKrlSpeedOverride(out var krlVel, out var krlJobId);
            var overrideRec = SafeRecipe(krlOverride ? krlJobId : r.JobId);
            var speedOk = !krlOverride && WeldRecipeValidation.IsSpeedConsistent(r.TravelSpeedMmPerS, Adapter.Saved.LinSpeedMmPerS);
            var effW = Adapter.ResolveEffectiveWeaveId(Adapter.Saved.JobId, Adapter.Saved.StartWeaveMode, Adapter.Saved.StartWeaveId);
            var wText = effW > 0 && Adapter.Weaves.TryGetValue(effW, out var w)
                ? $"#{w.WeaveId} {w.Name} ({w.FreqHz:0.##} Hz, ±{w.AmplitudeMm:0.##} mm)" : "0 · OFF";
            var liveHasSwitch = liveUsable && _programs!.ExecutionMonitorText.Contains("ArcSwitch", StringComparison.OrdinalIgnoreCase);
            var hasSwitch = Adapter.Saved.HasArcSwitch || Adapter.Draft.HasArcSwitch || liveHasSwitch;
            var switchJob = Adapter.Saved.HasArcSwitch ? Adapter.Saved.SwitchJobId : (liveHasSwitch ? 2 : Adapter.Draft.SwitchJobId);
            var jobText = hasSwitch
                ? $"Start Job {r.JobId} → Switch Job {switchJob} (r{r.Revision})"
                : $"{r.JobId} / {r.RecipeId} r{r.Revision} / PS #{r.SynergicProgram}";
            var curFrames = $"{ContextBinding.ToolId} {WeldFormat.ShortRev(ContextBinding.ToolRevision)} / {ContextBinding.BaseId} {WeldFormat.ShortRev(ContextBinding.BaseRevision)} / {WeldFormat.ShortRev(ContextBinding.StationRevision)}";
            var speedCurrent = krlOverride
                ? string.Create(CultureInfo.InvariantCulture, $"Override KRL {krlVel:0.###} mm/s ≠ Recipe {overrideRec.TravelSpeedMmPerS:0.###} mm/s · WELD_SPEED_OVERRIDE_MISMATCH")
                : string.Create(CultureInfo.InvariantCulture, $"Recipe {r.TravelSpeedMmPerS:0.###} / LIN {Adapter.Saved.LinSpeedMmPerS:0.###} ({(speedOk ? "Δ ≤ 1e-6" : "Strict UI07 speed mismatch")})");
            var chipTone = krlOverride ? "warn" : (IsPreflightBannerReady ? "ok" : "err");
            return
            [
                new("Seam / Snapshot",
                    loaded != null ? $"r{loaded.ProgramRevision}" : (liveUsable ? $"{_programs!.Document!.Saved.Name}.src r{_programs.Document.Loaded!.Revision}" : "— (not Selected)"),
                    liveUsable ? $"saved r{_programs!.Document!.Saved.Revision} (clean)" : $"r{Adapter.ProgramRevision} · {(Dirty ? "dirty draft" : "saved clean")}"),
                new("Job_ID / Recipe / PS",
                    loaded != null ? $"{loaded.Recipe.JobId} / {loaded.Recipe.RecipeId} r{loaded.Recipe.Revision} / PS #{loaded.Recipe.SynergicProgram}" : (liveUsable ? $"{r.JobId} / {r.RecipeId} r{r.Revision} / PS #{r.SynergicProgram}" : "—"),
                    jobText),
                new("Weave slot (0..99)", effW > 0 ? $"Weave_ID {effW}" : "OFF (0)", wText),
                new("Tool / Base / Station",
                    loaded != null ? $"{loaded.Context.ToolId} {WeldFormat.ShortRev(loaded.Context.ToolRevision)} / {loaded.Context.BaseId} {WeldFormat.ShortRev(loaded.Context.BaseRevision)} / {WeldFormat.ShortRev(loaded.Context.StationRevision)}" : (liveUsable ? curFrames : "—"),
                    curFrames),
                new("Speed [$VEL.CP]",
                    loaded != null ? string.Create(CultureInfo.InvariantCulture, $"{loaded.Seam.LinSpeedMmPerS:0.###} mm/s → {WeldDialectCodec.ToMetersPerSecond(loaded.Seam.LinSpeedMmPerS):0.######} m/s")
                        : (liveUsable
                            ? string.Create(CultureInfo.InvariantCulture, $"{(krlOverride ? krlVel : r.TravelSpeedMmPerS):0.###} mm/s → {WeldDialectCodec.ToMetersPerSecond(krlOverride ? krlVel : r.TravelSpeedMmPerS):0.######} m/s")
                            : "—"),
                    speedCurrent),
                new("Preflight / C_DIS", ContextPreflightChipText,
                    HasDiagnosticBadge ? $"{PreflightHeadline} · {DiagnosticBadgeText}" : PreflightHeadline, chipTone)
            ];
        }
    }

    public IReadOnlyList<WeldFeedbackRow> TelemetryRows
    {
        get
        {
            var rw = Adapter.RuntimeWeld;
            var useRuntime = rw.SessionState != "IDLE" || rw.DryRun || rw.ArcActive || rw.ArcInterruptedLatch || rw.WeaveActive;
            if (useRuntime)
            {
                var r = SafeRecipe(rw.ActiveJobId > 0 ? rw.ActiveJobId : Adapter.Draft.JobId);
                var wText = rw.ActiveWeaveId > 0 && Adapter.Weaves.TryGetValue(rw.ActiveWeaveId, out var w)
                    ? $"Weave #{w.WeaveId} ({w.Name})" : "Weave OFF";
                string FmtRt(double? v, string u) => v is null ? (rw.DryRun ? "INHIBITED (Dry-Run)" : "null (OFF)") : $"{v.Value.ToString("0.##", CultureInfo.InvariantCulture)} {u}";
                var curVolt = rw.DryRun && rw.ActualCurrentA is null && rw.ActualVoltageV is null
                    ? "INHIBITED / INHIBITED (Dry-Run)"
                    : $"{FmtRt(rw.ActualCurrentA, "A")} / {FmtRt(rw.ActualVoltageV, "V")}";
                var gasStr = rw.GasFlowOk is null ? "null" : (rw.GasFlowOk.Value ? "true" : "false");
                var latchDetail = rw.ArcInterruptedLatch
                    ? (!string.IsNullOrEmpty(rw.FaultCode) ? $"[{rw.FaultCode}]" : (!string.IsNullOrEmpty(rw.InterruptionReason) ? $"({rw.InterruptionReason})" : ""))
                    : (!string.IsNullOrEmpty(_lastAckedInterruptReason) ? $"({_lastAckedInterruptReason} · ACKED)" : "");
                var latchVal = string.IsNullOrEmpty(latchDetail)
                    ? $"latch={(rw.ArcInterruptedLatch ? "true" : "false")}"
                    : $"latch={(rw.ArcInterruptedLatch ? "true" : "false")} {latchDetail}";
                return
                [
                    new("Active Job / Weave", $"Job={rw.ActiveJobId} · Weave={rw.ActiveWeaveId} ({(rw.WeaveActive ? "ON" : "OFF")})", $"{r.RecipeId} · {wText}"),
                    new("Current / Voltage", curVolt, string.Create(CultureInfo.InvariantCulture, $"{r.CurrentA:0.#} A / {r.VoltageV:0.#} V")),
                    new("Wire / Gas flow OK", $"{FmtRt(rw.ActualWireSpeedMPerMin, "m/min")} / {gasStr}", string.Create(CultureInfo.InvariantCulture, $"{r.WireSpeedMPerMin:0.#} m/min · no inference")),
                    new("Latch / Fault", latchVal,
                        rw.ArcInterruptedLatch ? "NO AUTO-REIGNITE: ACK + Reset or Dry-Run" : "Ready / latch clear")
                ];
            }

            var t = Adapter.Telemetry;
            var rec = Adapter.Loaded?.Recipe ?? SafeRecipe(Adapter.Draft.JobId);
            return
            [
                new("Arc / Gas flow OK", $"{WeldFormat.BoolUnknown(t.ArcPresent)} / {WeldFormat.BoolUnknown(t.GasFlowOk)}", $"Job_ID {rec.JobId} · no inference"),
                new("Current / Voltage", $"{WeldFormat.Measurement(t.ActualCurrentA, "A")} / {WeldFormat.Measurement(t.ActualVoltageV, "V")}", string.Create(CultureInfo.InvariantCulture, $"{rec.CurrentA:0.##} A / {rec.VoltageV:0.##} V")),
                new("Wire speed / feeding", $"{WeldFormat.Measurement(t.ActualWireSpeedMPerMin, "m/min")} / {WeldFormat.BoolUnknown(t.WireFeeding)}", string.Create(CultureInfo.InvariantCulture, $"{rec.WireSpeedMPerMin:0.##} m/min · consumed {WeldFormat.Measurement(t.WireConsumedM, "m")}")),
                new("Complete / Fault", $"{(Adapter.ProcessComplete ? "YES" : "NO")} / {Adapter.FaultCode}", UnknownState ? "STALE / UNKNOWN" : "Injected SIM fixture")
            ];
        }
    }

    private WeldRecipeRecord SafeRecipe(int jobId) =>
        Adapter.Recipes.TryGetValue(jobId, out var r) ? r : Adapter.Recipes.Values.First();
}
