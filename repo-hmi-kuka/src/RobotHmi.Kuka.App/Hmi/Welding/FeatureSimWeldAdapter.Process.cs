namespace RobotController.UI.Hmi.Welding;

public sealed partial class FeatureSimWeldAdapter
{
    public bool SaveProgram()
    {
        if (!IsWritable || Inline != null || RecipeDraft != null)
            return RejectWith("Close inline/recipe dialogs and verify Expert/T1 before saving seam source.");
        return IssueRequest("save", Draft);
    }

    public bool Select()
    {
        if (!IsWritable || Dirty || Inline != null || RecipeDraft != null || !Saved.HasArcStart || !Saved.HasArcEnd)
            return RejectWith("Select requires a clean saved seam with both ArcStart and ArcEnd in Expert/T1.");
        var snapshot = new WeldLoadedSnapshot(SavedSource, Saved, ProgramRevision, _recipes[Saved.JobId], Context);
        return IssueRequest("select", snapshot);
    }

    public bool Deselect()
    {
        if (Pending != null || IsProcessActive || UnknownState ||
            Program is WeldProgramState.Error or WeldProgramState.Stopped || !Context.CanMutate)
            return false;
        Loaded = null;
        ResetProcessState(WeldProgramState.None);
        Notice = "Deselected loaded snapshot; source and catalog recipes unchanged.";
        return true;
    }

    public bool Preflight()
    {
        if (!IsWritable || Program != WeldProgramState.Ready || Inline != null || RecipeDraft != null ||
            !IsLoadedMatching || Loaded is not { } loaded)
            return RejectWith("Preflight blocked: saved/loaded/recipe/context binding mismatch or program not READY; Select required.");
        if (!WeldRecipeValidation.IsSpeedConsistent(loaded.Recipe.TravelSpeedMmPerS, loaded.Seam.LinSpeedMmPerS))
            return RejectWith("Preflight blocked: recipe travel speed != LIN $VEL.CP (> 1e-6 mm/s); values not overwritten.");
        return IssueRequest("preflight", loaded);
    }

    public bool Start()
    {
        if (!RuntimeWeld.DryRun && RuntimeWeld.ArcInterruptedLatch)
            return RejectWith("Welding arc was interrupted; auto-reignite is prohibited. Acknowledge/Reset or enable Dry-Run.");
        if (!IsWritable || Program != WeldProgramState.Ready || !PreflightEligible ||
            !IsLoadedMatching || !IsLoadedSpeedConsistent || Inline != null || RecipeDraft != null || Loaded == null)
            return RejectWith("Start SIM blocked: clean saved + Selected + matching Preflight required.");
        Program = WeldProgramState.Starting;
        return IssueRequest("run", Loaded);
    }

    public bool Stop()
    {
        if (Pending != null || !IsProcessActive || UnknownState) return false;
        Program = WeldProgramState.Stopping;
        PreflightEligible = false;
        return IssueRequest("stop", "STOP");
    }

    public bool CheckTimeout()
    {
        if (!_enforceClockTimeout || Pending is not { } p || _clockMs() - p.RequestedAtMs < _requestTimeoutMs)
            return false;
        Invalidate("Request timeout: outcome UNKNOWN; explicit Readback IDLE required, zero automatic replay.");
        return true;
    }

    public bool Reply(long id, string result)
    {
        if (Pending is not { } p || p.Id != id || p.Epoch != Epoch)
            return RejectWith("Late or mismatched ACK ignored.");
        if (_enforceClockTimeout && _clockMs() - p.RequestedAtMs >= _requestTimeoutMs)
            return InvalidateAndReturn("Reply arrived after timeout window: outcome UNKNOWN; explicit Readback IDLE required.", false);

        Pending = null;
        if (result == "TIMEOUT")
            return InvalidateAndReturn("Timeout: outcome UNKNOWN; explicit Readback IDLE required, no automatic retry.", true);
        if (result == "REJECT")
        {
            if (p.Kind is "run" or "stop")
                return InvalidateAndReturn($"Operational {p.Kind} rejected: state unconfirmed UNKNOWN; explicit Readback IDLE required.", true);
            if (p.Kind == "preflight") PreflightEligible = false;
            Notice = $"REJECT ({p.Kind}): confirmed state preserved; local draft remains editable.";
            return true;
        }
        if (result != "ACK") return false;

        ApplyPendingAck(p);
        Notice = $"{p.Kind} ACK SIM: transport/record confirmed; actual process feedback remains independent.";
        return true;
    }

    public bool ApplyEvent(string eventName)
    {
        if (Pending != null || UnknownState || !Context.Fresh || !Context.Connected) return false;
        if (eventName == "ABORT_CONFIRMED")
        {
            if (Program != WeldProgramState.Stopped || Phase != WeldProcessPhase.AbortRequested)
                return RejectWith("Rejected out-of-order process event: ABORT_CONFIRMED");
            Phase = WeldProcessPhase.Idle;
            ProcessComplete = false;
            Telemetry = WeldTelemetrySnapshot.Unknown with { ArcPresent = false };
            Notice = "Abort confirmed SIM: Stop is terminal; no retreat to LIN P3 and no auto-resume.";
            return true;
        }
        if (Program != WeldProgramState.Running || Loaded is not { } loaded) return false;

        switch (eventName)
        {
            case "PRE_FLOW" when Phase == WeldProcessPhase.Accepted:
                Phase = WeldProcessPhase.PreFlow;
                Telemetry = WeldTelemetrySnapshot.Unknown with { ArcPresent = false };
                break;
            case "ARC_START" when Phase == WeldProcessPhase.PreFlow:
                Phase = WeldProcessPhase.ArcStart;
                Telemetry = WeldTelemetrySnapshot.Unknown with { ArcPresent = false };
                break;
            case "ARC_CONFIRMED" when Phase == WeldProcessPhase.ArcStart:
                Phase = WeldProcessPhase.Welding;
                Telemetry = new WeldTelemetrySnapshot(true, true, 178.0, 21.8, 7.9, null, null);
                CurrentLine = WeldDialectCodec.FindLine(loaded.Source, "LIN P2");
                break;
            case "SEGMENT_COMPLETE" when Phase == WeldProcessPhase.Welding:
                Phase = WeldProcessPhase.EndRequested;
                CurrentLine = WeldDialectCodec.FindLine(loaded.Source, "ArcEnd");
                break;
            case "END_ACCEPTED" when Phase == WeldProcessPhase.EndRequested:
                Phase = WeldProcessPhase.CraterFill;
                break;
            case "ARC_EXTINGUISHED" when Phase == WeldProcessPhase.CraterFill:
                Phase = WeldProcessPhase.ArcEnd;
                Telemetry = WeldTelemetrySnapshot.Unknown with { ArcPresent = false };
                break;
            case "BURN_BACK" when Phase == WeldProcessPhase.ArcEnd:
                Phase = WeldProcessPhase.BurnBack;
                break;
            case "POST_FLOW" when Phase == WeldProcessPhase.BurnBack:
                Phase = WeldProcessPhase.PostFlow;
                break;
            case "PROCESS_COMPLETE" when Phase == WeldProcessPhase.PostFlow:
                Phase = WeldProcessPhase.Idle;
                ProcessComplete = true;
                Telemetry = WeldTelemetrySnapshot.Unknown with { ArcPresent = false };
                var retLine = WeldDialectCodec.FindLine(loaded.Source, "LIN P_RET");
                CurrentLine = retLine > 0 ? retLine : WeldDialectCodec.FindLine(loaded.Source, "LIN P3");
                break;
            case "RETREAT_COMPLETE" when Phase == WeldProcessPhase.Idle && ProcessComplete:
                Program = WeldProgramState.Completed;
                PreflightEligible = false;
                CurrentLine = WeldDialectCodec.FindLine(loaded.Source, "END");
                break;
            default:
                return RejectWith($"Rejected out-of-order process event: {eventName}");
        }

        Notice = $"Injected SIM feedback: {eventName}";
        return true;
    }

    public string? NextExpectedEvent()
    {
        if (CoreBacked) return CoreNextExpectedEvent;
        if (Program == WeldProgramState.Stopped && Phase == WeldProcessPhase.AbortRequested) return "ABORT_CONFIRMED";
        if (Program != WeldProgramState.Running) return null;
        return Phase switch
        {
            WeldProcessPhase.Accepted => "PRE_FLOW",
            WeldProcessPhase.PreFlow => "ARC_START",
            WeldProcessPhase.ArcStart => "ARC_CONFIRMED",
            WeldProcessPhase.Welding => "SEGMENT_COMPLETE",
            WeldProcessPhase.EndRequested => "END_ACCEPTED",
            WeldProcessPhase.CraterFill => "ARC_EXTINGUISHED",
            WeldProcessPhase.ArcEnd => "BURN_BACK",
            WeldProcessPhase.BurnBack => "POST_FLOW",
            WeldProcessPhase.PostFlow => "PROCESS_COMPLETE",
            WeldProcessPhase.Idle when ProcessComplete => "RETREAT_COMPLETE",
            _ => null
        };
    }

    public bool TriggerFault(string faultCode = "ARC_LOST")
    {
        if (!IsProcessActive || UnknownState) return false;
        Pending = null;
        Epoch++;
        Program = WeldProgramState.Error;
        Phase = WeldProcessPhase.Fault;
        FaultCode = string.IsNullOrWhiteSpace(faultCode) ? "ARC_LOST" : faultCode;
        PreflightEligible = false;
        Telemetry = WeldTelemetrySnapshot.Unknown with { ArcPresent = FaultCode == "ARC_LOST" ? false : null };
        Notice = $"SIM fault {FaultCode}: actuals cleared to UNKNOWN; no automatic retry, reset, or resume.";
        return true;
    }

    public bool UpdateContext(WeldContextBinding next)
    {
        if (next == Context) return false;
        var wasLive = Context.Connected && Context.Fresh;
        var hadPendingOrActive = Pending != null || IsProcessActive;
        var hadWeldingState = HasUnsentEdits || Loaded != null || Program != WeldProgramState.None;
        ClearFormsForContextChange(next);
        Epoch++;

        if (hadPendingOrActive || ((wasLive || hadWeldingState) && (!next.Fresh || !next.Connected)))
            Invalidate("Context/stale/link changed: sticky UNKNOWN; explicit Readback IDLE and reselect required.");
        else if (UnknownState)
            Notice = "Source fresh; state remains sticky UNKNOWN until explicit Readback IDLE.";
        else if (!next.Connected || !next.Fresh)
            Notice = "Fresh CORE_SIM readback required before Welding edits.";
        else
            Notice = "Context changed: local forms canceled and preflight invalidated; loaded snapshot preserved.";
        return true;
    }

    public bool ReadbackIdle()
    {
        if (!Context.Fresh || !Context.Connected || Pending != null) return false;
        UnknownState = false;
        Loaded = null;
        ResetProcessState(WeldProgramState.None);
        Epoch++;
        Notice = "Readback IDLE confirmed: cleared sticky state; explicit Select + Preflight required before Start.";
        return true;
    }

    public void RejectLeaveWhileActive() => Notice = "Stop active SIM welding process before leaving.";

    public bool BeginCoreRequest(string kind, object payload)
    {
        if (Pending != null) return false;
        if (kind == "run") Program = WeldProgramState.Starting;
        else if (kind == "stop")
        {
            Program = WeldProgramState.Stopping;
            PreflightEligible = false;
        }
        var id = ++Counter;
        Pending = new WeldPendingRequest(id, Epoch, kind, payload, _clockMs());
        Notice = $"{kind} · waiting for correlated CORE_SIM ACK #{id}";
        return true;
    }

    public void ClearCorePending() => Pending = null;

    public void ClearRecipeDraftOnCoreCommit(WeldCoreTimingMs timingsMs)
    {
        LastValidatedTimingsMs = timingsMs;
        RecipeDraft = null;
    }

    public void RejectCoreRequest(string kind, string errorMessage)
    {
        Pending = null;
        if (kind is "run" or "stop")
        {
            Invalidate($"Operational {kind} rejected by CORE_SIM: {errorMessage}; explicit Readback IDLE required.");
            return;
        }
        if (kind == "preflight") PreflightEligible = false;
        Notice = $"REJECT ({kind}): {errorMessage}";
    }

    public void UpdateContextForUnknownCore(WeldContextBinding next)
    {
        ClearFormsForContextChange(next);
        Notice = !next.Connected || !next.Fresh
            ? "Fresh CORE_SIM readback required before Readback IDLE."
            : "Source fresh; state remains sticky UNKNOWN until explicit Readback IDLE.";
    }

    private void ClearFormsForContextChange(WeldContextBinding next)
    {
        Context = next;
        Inline = null;
        RecipeDraft = null;
        RecipeInspectionJobId = null;
        PreflightEligible = false;
    }

    public void Invalidate(string reason)
    {
        Epoch++;
        Pending = null;
        UnknownState = true;
        PreflightEligible = false;
        Program = WeldProgramState.Unknown;
        Phase = WeldProcessPhase.Unknown;
        Telemetry = WeldTelemetrySnapshot.Unknown;
        Notice = reason;
    }

    private bool InvalidateAndReturn(string reason, bool result)
    {
        Invalidate(reason);
        return result;
    }

    private void ApplyPendingAck(WeldPendingRequest p)
    {
        switch (p.Kind)
        {
            case "recipe":
                var r = (WeldRecipeRecord)p.Payload;
                _recipes[r.JobId] = r with { Revision = r.Revision + 1 };
                RecipeDraft = null;
                PreflightEligible = false;
                break;
            case "save":
                Saved = (WeldSeamDraft)p.Payload;
                ProgramRevision++;
                PreflightEligible = false;
                break;
            case "select":
                Loaded = (WeldLoadedSnapshot)p.Payload;
                ResetProcessState(WeldProgramState.Ready);
                break;
            case "preflight":
                PreflightEligible = true;
                break;
            case "run":
                Program = WeldProgramState.Running;
                Phase = WeldProcessPhase.Accepted;
                ProcessComplete = false;
                FaultCode = "—";
                Telemetry = WeldTelemetrySnapshot.Unknown;
                CurrentLine = WeldDialectCodec.FindLine(Loaded!.Source, "ArcStart(");
                break;
            case "stop":
                Program = WeldProgramState.Stopped;
                Phase = WeldProcessPhase.AbortRequested;
                ProcessComplete = false;
                Telemetry = WeldTelemetrySnapshot.Unknown;
                break;
        }
    }

    private void ResetProcessState(WeldProgramState programState)
    {
        Program = programState;
        Phase = WeldProcessPhase.Idle;
        PreflightEligible = false;
        ProcessComplete = false;
        FaultCode = "—";
        CurrentLine = 0;
        Telemetry = WeldTelemetrySnapshot.Unknown;
    }
}
