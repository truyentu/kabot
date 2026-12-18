using System.Text.Json.Nodes;

namespace RobotHmi.Protocol;

public sealed partial class PendantViewModel
{
    public bool HasValidWave7Cell => IsTelemetryFresh && _configured && !_wave7CellPollFailed && _hasValidWave7Cell && _wave7CellSnapshot is { Configured: true };
    public Wave7CellSplineStateDto? Wave7CellState => HasValidWave7Cell ? _wave7CellSnapshot : null;
    public string Wave7CellBadgeText => Wave7CellSplineSupervisionFormatter.FormatBadge(IsTelemetryFresh && _configured, Wave7CellState);
    public string Wave7PayloadBadgeText => Wave7CellSplineSupervisionFormatter.FormatPayloadBadge(IsTelemetryFresh && _configured, Wave7CellState);
    public string Wave7CellReadoutText => Wave7CellSplineSupervisionFormatter.FormatReadout(IsTelemetryFresh && _configured, Wave7CellState);
    private bool IsWeldIdleAndArcOff => WeldState is null || (!WeldState.ArcOn && !WeldState.ArcCmd && WeldState.WeldState == "IDLE");
    public bool CanConfigureToolPayloadInT1 => IsSystemSafeReady && !_wave7CellPollFailed && _isHomed && _operationMode == "MANUAL_T1" && _runnerState == "IDLE" && !IsJogActive && IsNoActiveAnyJob && Wave7CellState is not { PayloadCorrupt: true };
    public bool CanConfigureAutExtInT1 => IsSystemSafeReady && !_wave7CellPollFailed && _isHomed && _operationMode == "MANUAL_T1" && _runnerState == "IDLE" && !IsJogActive && IsNoActiveAnyJob;
    public bool CanAnalyzeCurvedGroove => IsSystemSafeReady && !_wave7CellPollFailed && _isHomed && _runnerState == "IDLE" && !IsJogActive && IsNoActiveAnyJob && Wave7CellState is { PerceptionConfigured: true, PayloadCorrupt: false, PayloadGateOk: true };
    public bool CanRejectCurvedGrooveProposal => IsSystemSafeReady && !_wave7CellPollFailed && _isHomed && _runnerState == "IDLE" && !IsJogActive && IsNoActiveAnyJob && Wave7CellState is { HasGrooveProposal: true, GrooveReviewStatus: "proposal", PayloadCorrupt: false };
    public bool CanAcceptCurvedGrooveProposal => CanRejectCurvedGrooveProposal && Wave7CellState is { PayloadGateOk: true, GroovePassCount: >= 1 } && (WeldState is null || WeldState.RecipeConfigured);
    public bool CanPlanSplineMultipassWeld => IsSystemSafeReady && !_wave7CellPollFailed && !_multiSeamZonePollFailed && !_extAxesPollFailed && _isHomed && _runnerState == "IDLE" && !IsJogActive && IsNoActiveAnyJob &&
        (ExternalAxisCount == 0 || ExternalAxesState is { CalibCorrupt: false, BaseCalibrated: true }) && MultiSeamZoneState is not { ZoneCorrupt: true } and not { HasCadProposal: true } &&
        Workcell6dState is not { HasPoseProposal: true } && ScanState is not { HasProposal: true } && (WeldState is null || WeldState.RecipeConfigured) &&
        Wave7CellState is { PayloadCorrupt: false, PayloadGateOk: true, HasGrooveProposal: false, GrooveReviewStatus: "accepted", GroovePassCount: >= 1 };
    public bool CanAckBackwardWarningInT1 => IsSystemSafeReady && !_wave7CellPollFailed && _isHomed && _operationMode == "MANUAL_T1" && _runnerState == "IDLE" && !IsJogActive && IsNoActiveAnyJob && IsWeldIdleAndArcOff &&
        Wave7CellState is { CanRetraceOrRestart: true, BackwardWarningAcked: false, PayloadCorrupt: false, PayloadGateOk: true, HasGrooveProposal: false };
    public bool CanStepBackwardOnPathInT1 => DeadmanEngaged && IsSystemSafeReady && !_wave7CellPollFailed && _isHomed && _operationMode == "MANUAL_T1" && _runnerState == "IDLE" && !IsJogActive && IsNoActiveAnyJob && IsWeldIdleAndArcOff &&
        Wave7CellState is { CanRetraceOrRestart: true, BackwardWarningAcked: true, PayloadCorrupt: false, PayloadGateOk: true, HasGrooveProposal: false };
    public bool CanPrepareSeamOverlapRestart => IsSystemSafeReady && !_wave7CellPollFailed && _isHomed && _runnerState == "IDLE" && !IsJogActive && IsNoActiveAnyJob && IsWeldIdleAndArcOff &&
        Wave7CellState is { CanRetraceOrRestart: true, PayloadCorrupt: false, PayloadGateOk: true, HasGrooveProposal: false };
    public bool CanExportSupportBundle => IsTelemetryFresh && _configured && !_wave7CellPollFailed && _runnerState is "IDLE" or "FAULT_LATCHED" && !IsJogActive;

    public bool ConfigureToolPayload(double massKg, double[] cogXyzMm, double[] principalInertiaKgm2, bool loadVerified,
        string? tcpId = null, double? ratedMassKg = null, double? maxStaticMomentNm = null, double? maxFlangeInertiaKgm2 = null)
    {
        if (!Wave7CellSplineSupervisionFormatter.IsValidToolPayloadArgs(tcpId, massKg, cogXyzMm, principalInertiaKgm2, ratedMassKg, maxStaticMomentNm, maxFlangeInertiaKgm2))
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_tool_payload_args"); return false; }
        if (!(IsSystemSafeReady && !_wave7CellPollFailed && _isHomed && _operationMode == "MANUAL_T1" && IsNoActiveAnyJob && Wave7CellState is not { PayloadCorrupt: true })) return false;
        var pl = new JsonObject { ["mass_kg"] = massKg, ["cog_xyz_mm"] = new JsonArray(cogXyzMm[0], cogXyzMm[1], cogXyzMm[2]), ["principal_inertia_kgm2"] = new JsonArray(principalInertiaKgm2[0], principalInertiaKgm2[1], principalInertiaKgm2[2]), ["load_verified"] = loadVerified };
        if (tcpId is not null) pl["tcp_id"] = tcpId;
        if (ratedMassKg is { } rm) pl["rated_mass_kg"] = rm;
        if (maxStaticMomentNm is { } mm) pl["max_static_moment_nm"] = mm;
        if (maxFlangeInertiaKgm2 is { } ri) pl["max_flange_inertia_kgm2"] = ri;
        EndAllJogHolds("configure_tool_payload");
        return _runnerState == "IDLE" && ExecAndSyncScan("CONFIGURE_TOOL_PAYLOAD", pl);
    }

    public bool ConfigureAutExtCell(bool? userSafClosed = null, bool? autExtEnabled = null, int? moveEnableInputIndex = null,
        bool? checkMoveEnable = null, string? pgnoType = null, int? pgnoLength = null, string? pgnoParity = null, JsonArray? allowlist = null)
    {
        if (!Wave7CellSplineSupervisionFormatter.IsValidAutExtArgs(userSafClosed, autExtEnabled, moveEnableInputIndex, checkMoveEnable, pgnoType, pgnoLength, pgnoParity, allowlist))
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_aut_ext_args"); return false; }
        var pl = new JsonObject();
        if (userSafClosed is { } us) pl["user_saf_closed"] = us;
        if (autExtEnabled is { } ae) pl["aut_ext_enabled"] = ae;
        if (moveEnableInputIndex is { } mi) pl["move_enable_input_index"] = mi;
        if (checkMoveEnable is { } cm) pl["check_move_enable"] = cm;
        if (pgnoType is not null) pl["pgno_type"] = pgnoType;
        if (pgnoLength is { } ln) pl["pgno_length"] = ln;
        if (pgnoParity is not null) pl["pgno_parity"] = pgnoParity;
        if (allowlist is not null) pl["allowlist"] = allowlist.DeepClone();
        if (!TryCheckJsonByteCap(pl, out bool tooLarge)) { ReportClientValidationError(tooLarge ? "INVALID_PAYLOAD: aut_ext_payload_too_large" : "INVALID_PAYLOAD: invalid_aut_ext_json"); return false; }
        if (!(IsSystemSafeReady && !_wave7CellPollFailed && _isHomed && _operationMode == "MANUAL_T1" && IsNoActiveAnyJob)) return false;
        EndAllJogHolds("configure_aut_ext");
        return _runnerState == "IDLE" && ExecAndSyncScan("CONFIGURE_AUT_EXT_CELL", pl);
    }

    public bool StepAutExtPlcIo(bool moveEnable, bool drivesOffN, bool drivesOn, bool confMess, bool pgnoValid, bool extStart,
        int pgnoBits, bool pgnoParityBit = false, bool? userSafClosed = null)
    {
        if (pgnoBits is < 0 or > 65535) { ReportClientValidationError("INVALID_PAYLOAD: invalid_pgno_bits"); return false; }
        if (!IsTelemetryFresh || !_configured || _wave7CellPollFailed) return false;
        var pl = new JsonObject { ["move_enable"] = moveEnable, ["drives_off_n"] = drivesOffN, ["drives_on"] = drivesOn, ["conf_mess"] = confMess, ["pgno_valid"] = pgnoValid, ["ext_start"] = extStart, ["pgno_bits"] = pgnoBits, ["pgno_parity_bit"] = pgnoParityBit };
        if (userSafClosed is { } us) pl["user_saf_closed"] = us;
        if (extStart) EndAllJogHolds("aut_ext_start");
        return ExecAndSyncScan("STEP_AUT_EXT_PLC_IO", pl);
    }

    public bool AnalyzeCurvedWeldGroove(string workpieceFrameId, string seamId = "curved_groove_01", string groovePreset = "curved_pipe_v_groove",
        int stationCount = 7, double radiusMm = 180.0, double sweepDeg = 45.0, double baseDepthMm = 8.0, double baseGapMm = 1.6, double nominalBeadAreaMm2 = 14.0, JsonArray? fixtureObstacles = null)
    {
        if (!Wave7CellSplineSupervisionFormatter.IsValidAnalyzeGrooveArgs(workpieceFrameId, seamId, groovePreset, stationCount, radiusMm, sweepDeg, baseDepthMm, baseGapMm, nominalBeadAreaMm2) || fixtureObstacles is { Count: > 64 })
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_analyze_groove_args"); return false; }
        var pl = new JsonObject { ["workpiece_frame_id"] = workpieceFrameId, ["seam_id"] = seamId, ["groove_preset"] = groovePreset, ["station_count"] = stationCount, ["radius_mm"] = radiusMm, ["sweep_deg"] = sweepDeg, ["base_depth_mm"] = baseDepthMm, ["base_gap_mm"] = baseGapMm, ["nominal_bead_area_mm2"] = nominalBeadAreaMm2 };
        if (fixtureObstacles is not null) pl["fixture_obstacles"] = fixtureObstacles.DeepClone();
        if (!TryCheckJsonByteCap(pl, out bool tooLarge)) { ReportClientValidationError(tooLarge ? "INVALID_PAYLOAD: groove_payload_too_large" : "INVALID_PAYLOAD: invalid_groove_json"); return false; }
        if (!(IsSystemSafeReady && !_wave7CellPollFailed && _isHomed && IsNoActiveAnyJob && Wave7CellState is { PerceptionConfigured: true, PayloadCorrupt: false, PayloadGateOk: true })) return false;
        EndAllJogHolds("analyze_curved_groove");
        return _runnerState == "IDLE" && ExecAndSyncScan("ANALYZE_CURVED_WELD_GROOVE", pl);
    }

    public bool AcceptCurvedGrooveProposal()
    {
        if (!CanAcceptCurvedGrooveProposal) return false;
        EndAllJogHolds("accept_curved_groove");
        return ExecAndSyncScan("REVIEW_CURVED_GROOVE_PROPOSAL", new JsonObject { ["proposal_id"] = _wave7CellSnapshot!.GrooveProposalId, ["decision"] = "accept" });
    }

    public bool RejectCurvedGrooveProposal()
    {
        if (!CanRejectCurvedGrooveProposal) return false;
        EndAllJogHolds("reject_curved_groove");
        return ExecAndSyncScan("REVIEW_CURVED_GROOVE_PROPOSAL", new JsonObject { ["proposal_id"] = _wave7CellSnapshot!.GrooveProposalId, ["decision"] = "reject" });
    }

    public bool PlanSplineMultipassWeldJob(string jobId, double standoffMm = 28.0, double bridgeClearanceMm = 75.0, int minInterpassBridgeSteps = 200,
        double? travelSpeedMmS = null, JsonArray? seamKnotsMm = null, double[]? seamNormal = null, JsonArray? passes = null)
    {
        if (!Wave7CellSplineSupervisionFormatter.IsValidSplinePlanArgs(jobId, standoffMm, bridgeClearanceMm, minInterpassBridgeSteps, travelSpeedMmS, seamKnotsMm, seamNormal, passes))
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_spline_plan_args"); return false; }
        var pl = new JsonObject { ["job_id"] = jobId, ["standoff_mm"] = standoffMm, ["bridge_clearance_mm"] = bridgeClearanceMm, ["min_interpass_bridge_steps"] = minInterpassBridgeSteps };
        if (travelSpeedMmS is { } ts) pl["travel_speed_mm_s"] = ts;
        if (seamKnotsMm is not null && seamNormal is not null) { pl["seam_knots_mm"] = seamKnotsMm.DeepClone(); pl["seam_normal"] = new JsonArray(seamNormal[0], seamNormal[1], seamNormal[2]); }
        if (passes is not null) pl["passes"] = passes.DeepClone();
        if (!TryCheckJsonByteCap(pl, out bool tooLarge)) { ReportClientValidationError(tooLarge ? "INVALID_PAYLOAD: spline_payload_too_large" : "INVALID_PAYLOAD: invalid_spline_json"); return false; }
        if (!(IsSystemSafeReady && !_wave7CellPollFailed && !_multiSeamZonePollFailed && !_extAxesPollFailed && _isHomed && IsNoActiveAnyJob &&
              (ExternalAxisCount == 0 || ExternalAxesState is { CalibCorrupt: false, BaseCalibrated: true }) && MultiSeamZoneState is not { ZoneCorrupt: true } and not { HasCadProposal: true } &&
              Workcell6dState is not { HasPoseProposal: true } && ScanState is not { HasProposal: true } && (WeldState is null || WeldState.RecipeConfigured) &&
              Wave7CellState is { PayloadCorrupt: false, PayloadGateOk: true, HasGrooveProposal: false } && (seamKnotsMm is not null || Wave7CellState is { GrooveReviewStatus: "accepted", GroovePassCount: >= 1 }))) return false;
        EndAllJogHolds("plan_spline_multipass");
        return _runnerState == "IDLE" && ExecAndSyncScan("PLAN_SPLINE_MULTIPASS_WELD_JOB", pl);
    }

    public bool AckBackwardWarning()
    {
        if (!CanAckBackwardWarningInT1) return false;
        EndAllJogHolds("ack_backward_warning");
        return ExecAndSyncScan("ACK_BACKWARD_WARNING", new JsonObject { ["operator_confirmed"] = true });
    }

    public bool StepBackwardOnPath(double retraceDistanceMm = 15.0, double t1RetraceSpeedMmS = 40.0)
    {
        if (!Wave7CellSplineSupervisionFormatter.IsValidStepBackwardArgs(retraceDistanceMm, t1RetraceSpeedMmS))
        { ReportClientValidationError("INVALID_PAYLOAD: invalid_step_backward_args"); return false; }
        if (!CanStepBackwardOnPathInT1) return false;
        var pl = new JsonObject { ["retrace_distance_mm"] = retraceDistanceMm, ["t1_retrace_speed_mm_s"] = t1RetraceSpeedMmS };
        IpcEnvelopeDto? resp;
        lock (_extJogSync)
        {
            if (_extJogActive || _coordJogActive || _jog.IsJogActive || !CurrentGate().PermitsNewJog(_jog.DeadmanPosition)) return false;
            resp = SendRaw("STEP_BACKWARD_ON_PATH", pl);
            if (resp is { Type: "BACKWARD_ON_PATH_STARTED", IsOk: true }) { _coordJogActive = true; _runnerState = "TRAJECTORY_ACTIVE"; }
        }
        bool ok = resp is { Type: "BACKWARD_ON_PATH_STARTED", IsOk: true };
        if (ok) _lastCommandError = "";
        else if (resp is not null) _lastCommandError = string.IsNullOrEmpty(resp.ErrorCode) ? resp.Type : $"{resp.ErrorCode}: {resp.ErrorDetail}";
        string savedErr = _lastCommandError; PollTelemetryCycle();
        if (!ok && !string.IsNullOrEmpty(savedErr)) { _lastCommandError = savedErr; NotifyAll(); }
        return ok;
    }

    public bool PrepareSeamOverlapRestart()
    {
        if (!CanPrepareSeamOverlapRestart) return false;
        EndAllJogHolds("prepare_overlap_restart");
        return ExecAndSyncScan("PREPARE_SEAM_OVERLAP_RESTART", new JsonObject());
    }

    public bool ExportSupportBundle(string bundleId = "bundle_01")
    {
        if (!IsSafeIdentifier(bundleId)) { ReportClientValidationError("INVALID_PAYLOAD: invalid_bundle_id"); return false; }
        if (!IsTelemetryFresh || !_configured || _wave7CellPollFailed) return false;
        EndAllJogHolds("export_support_bundle");
        return _runnerState is "IDLE" or "FAULT_LATCHED" && ExecAndSyncScan("EXPORT_SUPPORT_BUNDLE", new JsonObject { ["bundle_id"] = bundleId });
    }
}
