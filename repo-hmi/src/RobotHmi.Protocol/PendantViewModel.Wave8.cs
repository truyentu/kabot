using System.Text.Json.Nodes;

namespace RobotHmi.Protocol;

public sealed partial class PendantViewModel
{
    public bool HasValidWave8Ops => IsTelemetryFresh && _configured && !_wave8OpsPollFailed && _hasValidWave8Ops && _wave8OpsSnapshot is { Configured: true };
    public Wave8CellOpsStateDto? Wave8OpsState => HasValidWave8Ops ? _wave8OpsSnapshot : null;
    public RtQualificationSnapshotDto? RtQualificationSnapshot => IsTelemetryFresh && !_wave8OpsPollFailed ? _rtQualSnapshot : null;
    public IReadOnlyList<LogbookEntryDto> LogbookEntries => Wave8OpsState is { LogbookCorrupt: false } ? _logbookEntries : Array.Empty<LogbookEntryDto>();
    public bool IsWave8MotionBlocked => _wave8OpsPollFailed ||
        Wave8OpsState is { LogbookCorrupt: true } or { RobStopLatched: true } or { SubmitHasConflict: true } or { BeadRejectLatched: true } or { HasBeadProposal: true } ||
        Wave8OpsState is { Cia402Armed: true, Cia402OperationEnabled: false };
    public string Wave8OpsBadgeText => Wave8SupervisionFormatter.FormatBadge(IsTelemetryFresh && _configured, Wave8OpsState);
    public string Wave8RtBadgeText => Wave8SupervisionFormatter.FormatRtBadge(IsTelemetryFresh && _configured, Wave8OpsState);
    public string Wave8OpsReadoutText => Wave8SupervisionFormatter.FormatReadout(IsTelemetryFresh && _configured, Wave8OpsState);
    public bool CanQueryLogbook => IsSystemSafeReady && !_wave8OpsPollFailed && Wave8OpsState is { LogbookCorrupt: false };
    public bool CanConfigureSubmitInT1 => IsSystemSafeReady && !_wave8OpsPollFailed && _isHomed && _operationMode == "MANUAL_T1" && _runnerState == "IDLE" && !IsJogActive && IsNoActiveAnyJob && Wave8OpsState is { LogbookCorrupt: false };
    public bool CanStepCia402Drive => IsSystemSafeReady && !_wave8OpsPollFailed && Wave8OpsState is not null;
    public bool CanInspectPostWeldBead => IsSystemSafeReady && !_wave8OpsPollFailed && _isHomed && _runnerState == "IDLE" && !IsJogActive && IsNoActiveAnyJob && Wave8OpsState is { PerceptionConfigured: true, LogbookCorrupt: false, BeadRejectLatched: false };
    public bool CanRejectBeadProposal => IsSystemSafeReady && !_wave8OpsPollFailed && _isHomed && _runnerState == "IDLE" && !IsJogActive && IsNoActiveAnyJob && Wave8OpsState is { HasBeadProposal: true, BeadReviewStatus: "proposal", BeadRejectLatched: false, LogbookCorrupt: false };
    public bool CanAcceptBeadProposal => CanRejectBeadProposal && Wave8OpsState is { BeadQualityClass: "REWORK_CAP_PROPOSAL", BeadReworkPermitted: true } && (WeldState is null || WeldState.RecipeConfigured);
    public bool CanConfirmBeadDefectAckInT1 => IsSystemSafeReady && !_wave8OpsPollFailed && _isHomed && _operationMode == "MANUAL_T1" && _runnerState == "IDLE" && !IsJogActive && IsNoActiveAnyJob && Wave8OpsState is { BeadRejectLatched: true, BeadReviewStatus: "proposal", LogbookCorrupt: false };
    public bool OperatorBeadDefectConfirmed { get => _operatorBeadDefectConfirmed && CanConfirmBeadDefectAckInT1; set { _operatorBeadDefectConfirmed = value && CanConfirmBeadDefectAckInT1; NotifyAll(); } }
    public bool CanAckBeadDefectInT1 => OperatorBeadDefectConfirmed && CanConfirmBeadDefectAckInT1;
    public bool CanExecuteTypedSkill => IsSystemSafeReady && !IsWave8MotionBlocked && !_wave7CellPollFailed && !_multiSeamZonePollFailed && !_extAxesPollFailed &&
        _isHomed && _runnerState == "IDLE" && !IsJogActive && IsNoActiveAnyJob &&
        Wave7CellState is not { PayloadCorrupt: true } and not { PayloadGateOk: false } and not { HasGrooveProposal: true } &&
        MultiSeamZoneState is not { ZoneCorrupt: true } and not { HasCadProposal: true } && Workcell6dState is not { HasPoseProposal: true } && ScanState is not { HasProposal: true };
    public bool CanExecuteApprovedReworkSkill => CanExecuteTypedSkill && Wave8OpsState is { BeadReviewStatus: "accepted", BeadQualityClass: "REWORK_CAP_PROPOSAL", BeadReworkPermitted: true } && (WeldState is null || WeldState.RecipeConfigured);

    public bool QueryLogbook(int maxResults = 64, uint? filterMask = null)
    {
        if (maxResults is < 1 or > 256 || (filterMask is { } fm && fm > 0x3FFFFu)) { ReportClientValidationError("INVALID_PAYLOAD: invalid_query_logbook_args"); return false; }
        if (!CanQueryLogbook) return false;
        var pl = new JsonObject { ["max_results"] = maxResults };
        if (filterMask is { } m) pl["filter_mask"] = m;
        var resp = SendRaw("QUERY_LOGBOOK", pl);
        if (resp is not { Type: "LOGBOOK_ENTRIES", IsOk: true } || IpcCodec.TryReadLogbookEntries(resp.Payload) is not { } rows)
        {
            _logbookEntries = Array.Empty<LogbookEntryDto>();
            if (resp is not null) _lastCommandError = string.IsNullOrEmpty(resp.ErrorCode) ? "INVALID_LOGBOOK_REPLY" : $"{resp.ErrorCode}: {resp.ErrorDetail}";
            NotifyAll(); return false;
        }
        _logbookEntries = rows; _lastCommandError = ""; NotifyAll(); return true;
    }

    public bool ConfigureLogbookFilter(uint? enabledMask = null, JsonObject? appendEntry = null)
    {
        if ((enabledMask is null && appendEntry is null) || (enabledMask is { } m && m > 0x3FFFFu))
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_logbook_filter_args"); return false; }
        if (appendEntry is not null && (!OptStr(appendEntry, "type", out var tp) || tp is not ("STATUS" or "NOTIFICATION" or "ACKNOWLEDGEMENT" or "WAIT" or "DIALOG" or "ERROR_MSG") ||
            !OptStr(appendEntry, "user_class", out var uc) || uc is not ("USER" or "EXPERT" or "INTERNAL") ||
            !OptStr(appendEntry, "code", out var cd) || !IsSafeIdentifier(cd) || !OptStr(appendEntry, "module_name", out var md) || !IsSafeIdentifier(md) ||
            !OptStr(appendEntry, "message", out var msg) || !Wave8SupervisionFormatter.IsSafeText(msg, 240) ||
            (appendEntry.ContainsKey("safety_protected") && !(appendEntry["safety_protected"] is JsonValue spv && spv.TryGetValue<bool>(out _)))))
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_append_entry"); return false; }
        if (!CanQueryLogbook) return false;
        var pl = new JsonObject();
        if (enabledMask is { } em) pl["enabled_mask"] = em;
        if (appendEntry is not null) pl["append_entry"] = appendEntry.DeepClone();
        if (!TryCheckJsonByteCap(pl, out bool tooLarge)) { ReportClientValidationError(tooLarge ? "INVALID_PAYLOAD: logbook_payload_too_large" : "INVALID_PAYLOAD: invalid_logbook_json"); return false; }
        return ExecAndSyncScan("CONFIGURE_LOGBOOK_FILTER", pl);
    }

    public bool ConfigureSubmitTask(JsonArray rules, ulong? robotJobOutMask64 = null)
    {
        if (!Wave8SupervisionFormatter.IsValidSubmitRules(rules)) { ReportClientValidationError("INVALID_PAYLOAD: invalid_submit_rules"); return false; }
        var pl = new JsonObject { ["rules"] = rules.DeepClone() };
        if (robotJobOutMask64 is { } jm) pl["robot_job_out_mask64"] = jm;
        if (!TryCheckJsonByteCap(pl, out bool tooLarge)) { ReportClientValidationError(tooLarge ? "INVALID_PAYLOAD: submit_payload_too_large" : "INVALID_PAYLOAD: invalid_submit_json"); return false; }
        if (!CanConfigureSubmitInT1) return false;
        EndAllJogHolds("configure_submit_task");
        return _runnerState == "IDLE" && ExecAndSyncScan("CONFIGURE_SUBMIT_TASK", pl);
    }

    public bool ControlSubmitState(string action, ulong? digitalInMask64 = null, string? plcStopReq = null)
    {
        if (action is not ("start" or "stop" or "deselect" or "clear_error" or "step") || (action == "step" && digitalInMask64 is null) ||
            (plcStopReq is not null && plcStopReq is not ("NONE" or "RAMP_DOWN" or "PATH_MAINTAINING")))
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_submit_control_args"); return false; }
        if (!IsSystemSafeReady || _wave8OpsPollFailed || Wave8OpsState is null) return false;
        if (action is "deselect" or "clear_error" && (_operationMode != "MANUAL_T1" || _runnerState != "IDLE" || IsJogActive || !IsNoActiveAnyJob)) return false;
        var pl = new JsonObject { ["action"] = action };
        if (digitalInMask64 is { } dm) pl["digital_in_mask64"] = dm;
        if (plcStopReq is not null) pl["plc_stop_req"] = plcStopReq;
        if (action is "deselect" or "clear_error" or "stop" || plcStopReq is "RAMP_DOWN" or "PATH_MAINTAINING") EndAllJogHolds("control_submit");
        return ExecAndSyncScan("CONTROL_SUBMIT_STATE", pl);
    }

    public bool StepCia402DriveState(int controlword0x6040, bool dcBusReady = true, bool armSupervision = true, bool simHwFaultPin = false)
    {
        if (controlword0x6040 is < 0 or > 65535) { ReportClientValidationError("INVALID_PAYLOAD: invalid_cia402_controlword"); return false; }
        if (!CanStepCia402Drive) return false;
        if (!armSupervision && (_operationMode != "MANUAL_T1" || _runnerState != "IDLE" || IsJogActive || !IsNoActiveAnyJob || simHwFaultPin || Wave8OpsState is { Cia402FaultLatched: true })) return false;
        var pl = new JsonObject { ["controlword_0x6040"] = controlword0x6040, ["dc_bus_ready"] = dcBusReady, ["arm_supervision"] = armSupervision, ["sim_hw_fault_pin"] = simHwFaultPin };
        if (simHwFaultPin || !dcBusReady || (controlword0x6040 & 0x008F) != 0x000F || Wave8OpsState is not { Cia402State: "SWITCHED_ON" or "OPERATION_ENABLED" }) EndAllJogHolds("step_cia402");
        return ExecAndSyncScan("STEP_CIA402_DRIVE_STATE", pl);
    }

    public bool RefreshRtQualificationSnapshot(ulong? minTotalCycles = null, ulong? maxP99JitterNs = null)
    {
        if ((minTotalCycles is { } mc && mc == 0UL) || (maxP99JitterNs is { } mj && mj == 0UL))
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_rt_qual_args"); return false; }
        if (!IsTelemetryFresh || _wave8OpsPollFailed) { _rtQualSnapshot = null; NotifyAll(); return false; }
        var pl = new JsonObject();
        if (minTotalCycles is { } c) pl["min_total_cycles"] = c;
        if (maxP99JitterNs is { } j) pl["max_p99_jitter_ns"] = j;
        var resp = SendRaw("GET_RT_QUALIFICATION_SNAPSHOT", pl);
        if (resp is not { Type: "RT_QUALIFICATION_SNAPSHOT", IsOk: true } || IpcCodec.TryReadRtQualificationSnapshot(resp.Payload) is not { } dto)
        {
            _rtQualSnapshot = null;
            if (resp is not null) _lastCommandError = string.IsNullOrEmpty(resp.ErrorCode) ? "INVALID_RT_QUAL_REPLY" : $"{resp.ErrorCode}: {resp.ErrorDetail}";
            NotifyAll(); return false;
        }
        _rtQualSnapshot = dto; _lastCommandError = ""; NotifyAll(); return true;
    }

    public bool InspectPostWeldBead(string workpieceFrameId, string seamId = "weld_seam_01", string beadPreset = "iso5817_pass",
        int stationCount = 7, double seamLengthMm = 120.0, double spatterOutlierRatio = 0.20, double noiseSigmaMm = 0.03, bool useCanary = false, JsonArray? fixtureObstacles = null)
    {
        if (!Wave8SupervisionFormatter.IsValidInspectBeadArgs(workpieceFrameId, seamId, beadPreset, stationCount, seamLengthMm, spatterOutlierRatio, noiseSigmaMm) || fixtureObstacles is { Count: > 64 })
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_inspect_bead_args"); return false; }
        var pl = new JsonObject { ["workpiece_frame_id"] = workpieceFrameId, ["seam_id"] = seamId, ["bead_preset"] = beadPreset, ["station_count"] = stationCount, ["seam_length_mm"] = seamLengthMm, ["spatter_outlier_ratio"] = spatterOutlierRatio, ["noise_sigma_mm"] = noiseSigmaMm, ["use_canary"] = useCanary };
        if (fixtureObstacles is not null) pl["fixture_obstacles"] = fixtureObstacles.DeepClone();
        if (!TryCheckJsonByteCap(pl, out bool tooLarge)) { ReportClientValidationError(tooLarge ? "INVALID_PAYLOAD: bead_payload_too_large" : "INVALID_PAYLOAD: invalid_bead_json"); return false; }
        if (!CanInspectPostWeldBead) return false;
        EndAllJogHolds("inspect_postweld_bead");
        return _runnerState == "IDLE" && ExecAndSyncScan("INSPECT_POSTWELD_BEAD", pl);
    }

    public bool AcceptBeadReworkProposal()
    {
        if (!CanAcceptBeadProposal) return false;
        EndAllJogHolds("accept_bead_rework");
        return ExecAndSyncScan("REVIEW_BEAD_INSPECTION", new JsonObject { ["proposal_id"] = _wave8OpsSnapshot!.BeadProposalId, ["decision"] = "accept" });
    }

    public bool RejectBeadProposal()
    {
        if (!CanRejectBeadProposal) return false;
        EndAllJogHolds("reject_bead_rework");
        return ExecAndSyncScan("REVIEW_BEAD_INSPECTION", new JsonObject { ["proposal_id"] = _wave8OpsSnapshot!.BeadProposalId, ["decision"] = "reject" });
    }

    public bool AckBeadDefectInT1()
    {
        bool eligible = CanAckBeadDefectInT1; _operatorBeadDefectConfirmed = false;
        try
        {
            if (!eligible) return false;
            EndAllJogHolds("ack_bead_defect");
            return ExecAndSyncScan("REVIEW_BEAD_INSPECTION", new JsonObject { ["proposal_id"] = _wave8OpsSnapshot!.BeadProposalId, ["decision"] = "ack_defect", ["operator_confirmed"] = true });
        }
        finally { _operatorBeadDefectConfirmed = false; NotifyAll(); }
    }

    public bool ExecuteMachineTendSkill(string skillId, JsonArray qKnotsDeg, ulong digitalOutMask64 = 0UL, int externalAxisIgnoreMask = 0,
        double speedScale = 0.50, bool autoStart = true, JsonArray? segmentTimeBlockS = null)
    {
        if (!Wave8SupervisionFormatter.IsValidMachineTendArgs(skillId, qKnotsDeg, externalAxisIgnoreMask, speedScale, segmentTimeBlockS))
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_machine_tend_args"); return false; }
        var qKnotsRad = new JsonArray();
        foreach (var row in qKnotsDeg)
        {
            var r = row!.AsArray(); var jr = new JsonArray();
            for (int k = 0; k < 11; k++) { _ = Workcell6dSupervisionFormatter.TryJsonDouble(r[k], out double d); jr.Add(HmiUnits.DegToRad(d)); }
            qKnotsRad.Add(jr);
        }
        var pl = new JsonObject { ["skill_id"] = skillId, ["skill_kind"] = "MACHINE_TEND_PICK_PLACE", ["q_knots_rad"] = qKnotsRad, ["digital_out_mask64"] = digitalOutMask64, ["external_axis_ignore_mask"] = externalAxisIgnoreMask, ["speed_scale"] = speedScale, ["auto_start"] = autoStart, ["use_time_blocks"] = segmentTimeBlockS is not null };
        if (segmentTimeBlockS is not null) pl["segment_time_block_s"] = segmentTimeBlockS.DeepClone();
        if (!TryCheckJsonByteCap(pl, out bool tooLarge)) { ReportClientValidationError(tooLarge ? "INVALID_PAYLOAD: tend_skill_payload_too_large" : "INVALID_PAYLOAD: invalid_tend_skill_json"); return false; }
        if (!CanExecuteTypedSkill) return false;
        EndAllJogHolds("execute_machine_tend_skill");
        return _runnerState == "IDLE" && ExecAndSyncScan("EXECUTE_TYPED_SKILL", pl);
    }

    public bool ExecuteLaserInspectSweepSkill(string skillId, JsonArray inspectKnotsMm, double[] inspectNormal, double inspectSpeedMmS = 45.0, double inspectStandoffMm = 40.0, bool autoStart = true)
    {
        if (!Wave8SupervisionFormatter.IsValidLaserSweepArgs(skillId, inspectKnotsMm, inspectNormal, inspectSpeedMmS, inspectStandoffMm))
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_laser_sweep_args"); return false; }
        var pl = new JsonObject { ["skill_id"] = skillId, ["skill_kind"] = "POSTWELD_LASER_INSPECT_SWEEP", ["inspect_knots_mm"] = inspectKnotsMm.DeepClone(), ["inspect_normal"] = new JsonArray(inspectNormal[0], inspectNormal[1], inspectNormal[2]), ["inspect_speed_mm_s"] = inspectSpeedMmS, ["inspect_standoff_mm"] = inspectStandoffMm, ["auto_start"] = autoStart };
        if (!TryCheckJsonByteCap(pl, out bool tooLarge)) { ReportClientValidationError(tooLarge ? "INVALID_PAYLOAD: sweep_skill_payload_too_large" : "INVALID_PAYLOAD: invalid_sweep_skill_json"); return false; }
        if (!CanExecuteTypedSkill) return false;
        EndAllJogHolds("execute_laser_sweep_skill");
        return _runnerState == "IDLE" && ExecAndSyncScan("EXECUTE_TYPED_SKILL", pl);
    }

    public bool ExecuteApprovedCapReworkSkill(string skillId = "rework_cap_01", double capWeaveAmplitudeMm = 1.2, bool autoStart = true)
    {
        if (!ScanSupervisionFormatter.IsSafeNonBaseId(skillId, false) || !double.IsFinite(capWeaveAmplitudeMm) || capWeaveAmplitudeMm is < 0.0 or > 8.0)
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_rework_skill_args"); return false; }
        if (!CanExecuteApprovedReworkSkill) return false;
        EndAllJogHolds("execute_rework_skill");
        return _runnerState == "IDLE" && ExecAndSyncScan("EXECUTE_TYPED_SKILL", new JsonObject { ["skill_id"] = skillId, ["skill_kind"] = "APPROVED_CAP_REWORK_PASS", ["cap_weave_amplitude_mm"] = capWeaveAmplitudeMm, ["auto_start"] = autoStart });
    }
}
