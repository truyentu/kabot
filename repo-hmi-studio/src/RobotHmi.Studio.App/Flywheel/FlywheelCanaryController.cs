using RobotHmi.Abstractions;
using RobotHmi.Protocol;
using RobotHmi.Studio.Bridge;
using RobotHmi.Studio.Replay;

namespace RobotHmi.Studio.Flywheel;

public sealed record FlywheelActionResult(
    bool Ok, string ErrorCode, string Detail,
    ModelRegistryStateDto? Registry = null, CanaryShadowModeDto? ShadowMode = null);

/// <summary>
/// Data Flywheel &amp; Shadow Canary governance controller for RobotHmi.Studio.
/// Enforces default SHADOW_CANARY mode on canary registration, Active vs Canary D9 divergence tracking,
/// and 2-step T1 Expert TOCTOU-safe confirmation for PROMOTE_CANARY_MODEL and ROLLBACK_MODEL.
/// </summary>
public sealed class FlywheelCanaryController
{
    public const bool ShadowCanaryDefaultEnabled = true;
    public const uint DefaultShadowBudgetMs = 120u;

    private volatile DataPlaneStateDto? _lastDataPlane;
    private volatile ModelRegistryStateDto? _lastRegistry;
    private volatile CanaryShadowModeDto? _lastShadowMode;
    private volatile ShadowCanaryDivergenceSummary _lastDivergence = new(0, 0, 0, 0, 0, 0, 0, 0, 0, 0);

    public DataPlaneStateDto? LastDataPlane { get => _lastDataPlane; private set => _lastDataPlane = value; }
    public ModelRegistryStateDto? LastRegistry { get => _lastRegistry; private set => _lastRegistry = value; }
    public CanaryShadowModeDto? LastShadowMode { get => _lastShadowMode; private set => _lastShadowMode = value; }
    public ShadowCanaryDivergenceSummary LastDivergence { get => _lastDivergence; private set => _lastDivergence = value; }

    public string FormatDataPlaneBadge(bool isConnected) =>
        DataFlywheelFormatter.FormatBadge(isConnected, LastDataPlane);

    public string FormatDataPlaneReadout(bool isConnected) =>
        DataFlywheelFormatter.FormatReadout(isConnected, LastDataPlane, LastRegistry);

    public string FormatShadowModeLabel() =>
        LastShadowMode is { } sm
            ? (sm.Enabled ? $"SHADOW_CANARY ACTIVE (budget {sm.BudgetMs} ms)" : $"SHADOW_CANARY DISABLED (budget {sm.BudgetMs} ms)")
            : "SHADOW_CANARY DEFAULT (pending sync)";

    public bool RefreshState(StudioDaemonSession session)
    {
        if (session is null || !session.IsConnected) { LastDataPlane = null; LastRegistry = null; LastShadowMode = null; return false; }
        var dpRes = session.SendCommand("GET_DATAPLANE_STATE");
        LastDataPlane = dpRes.Ok ? IpcCodec.TryReadDataPlaneState(dpRes.Envelope?.Payload) : null;
        LastRegistry = session.GetModelRegistry();
        if (dpRes.Ok && dpRes.Envelope?.Payload is { } pl && LastDataPlane is { } dp &&
            pl["canary_shadow_enabled"] is System.Text.Json.Nodes.JsonValue ev && ev.TryGetValue(out bool shEn))
        {
            uint shMs = DefaultShadowBudgetMs;
            if (pl["canary_shadow_budget_ms"] is System.Text.Json.Nodes.JsonValue mv)
            {
                ulong parsed = mv.TryGetValue(out uint u32) ? u32 : (mv.TryGetValue(out ulong u64) ? u64 : (mv.TryGetValue(out int i32) && i32 > 0 ? (ulong)i32 : (mv.TryGetValue(out long i64) && i64 > 0 ? (ulong)i64 : 0UL)));
                if (parsed is >= 10 and <= 450) shMs = (uint)parsed;
            }
            LastShadowMode = new CanaryShadowModeDto(shEn, shMs, dp.HasCanaryModel);
        }
        else if (LastDataPlane is null)
        {
            LastShadowMode = null;
        }
        return LastDataPlane is not null;
    }

    public ShadowCanaryDivergenceSummary UpdateDivergenceFromReplay(SessionReplayEngine replay)
    {
        LastDivergence = replay is null ? new(0, 0, 0, 0, 0, 0, 0, 0, 0, 0) : replay.ComputeShadowCanaryDivergence();
        return LastDivergence;
    }

    public FlywheelActionResult RegisterCanaryWithDefaultShadow(
        StudioDaemonSession session, CellOperatingMode currentMode, HmiUserRole currentRole,
        bool operatorConfirmed, string modelId, string modelVersion, string manifestSha256,
        string validationReportSha256, bool safetyRegressionPassed, double holdoutRmsMm,
        double holdoutInterventionRate, uint shadowBudgetMs = DefaultShadowBudgetMs)
    {
        if (session is null || !session.IsConnected || session.LastSafetyBanner.State != SafetyBannerState.SafeReady)
            return new(false, "SAFETY_NOT_READY", "disconnected_or_unsafe");
        if (currentMode != CellOperatingMode.ManualT1 || session.LastSnapshot.OperatingMode != CellOperatingMode.ManualT1 || currentRole < HmiUserRole.Expert)
            return new(false, "MODE_OR_ROLE_FORBIDDEN", "register_canary_requires_t1_expert");
        if (!operatorConfirmed || string.IsNullOrWhiteSpace(modelId) || string.IsNullOrWhiteSpace(modelVersion) ||
            !DataFlywheelFormatter.IsValidSha256(manifestSha256) || !DataFlywheelFormatter.IsValidSha256(validationReportSha256) ||
            !double.IsFinite(holdoutRmsMm) || holdoutRmsMm < 0.0 || !double.IsFinite(holdoutInterventionRate) ||
            holdoutInterventionRate is < 0.0 or > 1.0 || shadowBudgetMs is < 10 or > 450)
            return new(false, "INVALID_PAYLOAD", "invalid_canary_registration_args");

        var reg = session.RegisterCanaryModel(true, modelId, modelVersion, manifestSha256, validationReportSha256,
            safetyRegressionPassed, holdoutRmsMm, holdoutInterventionRate);
        if (reg is null || !reg.HasCanary)
            return new(false, "REGISTER_CANARY_FAILED", "daemon_rejected_canary");
        LastRegistry = reg;

        // Default lane: always activate SHADOW_CANARY (passive side-by-side logging to D9 without affecting live motion).
        var shadow = session.SetCanaryShadowMode(ShadowCanaryDefaultEnabled, shadowBudgetMs);
        if (shadow is null || !shadow.Enabled)
            return new(false, "SHADOW_MODE_FAILED", "default_shadow_canary_activation_failed", reg, shadow);
        LastShadowMode = shadow;
        return new(true, "", "canary_registered_in_shadow_mode", reg, shadow);
    }

    public FlywheelActionResult SetShadowMode(StudioDaemonSession session, bool enabled, uint budgetMs = DefaultShadowBudgetMs)
    {
        if (session is null || !session.IsConnected) return new(false, "DISCONNECTED", "not_connected");
        if (budgetMs is < 10 or > 450) return new(false, "INVALID_PAYLOAD", "budget_ms_out_of_range_10_450");
        var res = session.SetCanaryShadowMode(enabled, budgetMs);
        if (res is null) return new(false, "SHADOW_MODE_REJECTED", "daemon_rejected_shadow_mode");
        LastShadowMode = res;
        return new(true, "", "", LastRegistry, res);
    }

    public async Task<FlywheelActionResult> PromoteCanaryWithTwoStepGateAsync(
        StudioDaemonSession session, CellOperatingMode currentMode,
        Func<CellOperatingMode> liveModeProvider, Func<HmiUserRole> liveRoleProvider,
        Func<Task<bool>> step2ConfirmDialog, double maxHoldoutRmsMm = 0.5, double maxInterventionRate = 0.20)
    {
        if (session is null || !session.IsConnected || session.LastSafetyBanner.State != SafetyBannerState.SafeReady)
            return new(false, "SAFETY_NOT_READY", "disconnected_or_unsafe");
        if (currentMode != CellOperatingMode.ManualT1 || session.LastSnapshot.OperatingMode != CellOperatingMode.ManualT1 || liveModeProvider() != CellOperatingMode.ManualT1)
            return new(false, "MODE_FORBIDDEN", "promote_requires_manual_t1");
        if (liveRoleProvider() < HmiUserRole.Expert)
            return new(false, "ROLE_FORBIDDEN", "promote_requires_expert_role");
        if (!DataFlywheelFormatter.IsValidPromoteThresholds(maxHoldoutRmsMm, maxInterventionRate))
            return new(false, "INVALID_PAYLOAD", "invalid_promote_thresholds");

        var preReg = session.GetModelRegistry();
        if (preReg is null || !preReg.HasCanary)
            return new(false, "NO_CANARY", "no_canary_model_registered");
        ulong pinnedRev = preReg.Revision;
        string pinnedCanaryId = preReg.CanaryModelId;
        string pinnedCanaryVer = preReg.CanaryModelVersion;
        string pinnedCanarySha = preReg.CanarySha256;

        bool confirmed;
        try { confirmed = await step2ConfirmDialog().ConfigureAwait(false); } catch { confirmed = false; }
        if (!confirmed) return new(false, "OPERATOR_CANCELLED", "step2_promote_not_confirmed");

        // Post-await TOCTOU re-validation: actively poll live daemon to catch mode/safety/disconnect drift during dialog!
        var postSnap = session.PollNow();
        if (!session.IsConnected || session.LastSafetyBanner.State != SafetyBannerState.SafeReady ||
            postSnap.Freshness != ConnectionFreshnessState.ConnectedFresh || postSnap.OperatingMode != CellOperatingMode.ManualT1 ||
            liveModeProvider() != CellOperatingMode.ManualT1 || liveRoleProvider() < HmiUserRole.Expert)
            return new(false, "TOCTOU_STATE_DRIFT", "mode_role_or_safety_changed_during_confirm");
        var postReg = session.GetModelRegistry();
        if (postReg is null || postReg.Revision != pinnedRev || !postReg.HasCanary ||
            !string.Equals(postReg.CanaryModelId, pinnedCanaryId, StringComparison.Ordinal) ||
            !string.Equals(postReg.CanaryModelVersion, pinnedCanaryVer, StringComparison.Ordinal) ||
            !string.Equals(postReg.CanarySha256, pinnedCanarySha, StringComparison.Ordinal))
            return new(false, "TOCTOU_REGISTRY_DRIFT", "model_registry_changed_during_confirm");

        var promoted = session.PromoteCanaryModel(true, maxHoldoutRmsMm, maxInterventionRate);
        if (promoted is null) return new(false, "PROMOTE_FAILED", "daemon_rejected_promote");
        LastRegistry = promoted;
        return new(true, "", "canary_promoted", promoted, LastShadowMode);
    }

    public async Task<FlywheelActionResult> RollbackModelWithTwoStepGateAsync(
        StudioDaemonSession session, CellOperatingMode currentMode,
        Func<CellOperatingMode> liveModeProvider, Func<HmiUserRole> liveRoleProvider,
        Func<Task<bool>> step2ConfirmDialog)
    {
        if (session is null || !session.IsConnected || session.LastSafetyBanner.State != SafetyBannerState.SafeReady)
            return new(false, "SAFETY_NOT_READY", "disconnected_or_unsafe");
        if (currentMode != CellOperatingMode.ManualT1 || session.LastSnapshot.OperatingMode != CellOperatingMode.ManualT1 || liveModeProvider() != CellOperatingMode.ManualT1)
            return new(false, "MODE_FORBIDDEN", "rollback_requires_manual_t1");
        if (liveRoleProvider() < HmiUserRole.Expert)
            return new(false, "ROLE_FORBIDDEN", "rollback_requires_expert_role");

        var preReg = session.GetModelRegistry();
        if (preReg is null || !preReg.HasPrevious)
            return new(false, "NO_PREVIOUS_MODEL", "no_previous_model_available");
        ulong pinnedRev = preReg.Revision;
        string pinnedActiveSha = preReg.ActiveSha256;
        string pinnedPrevVer = preReg.PreviousModelVersion;
        string pinnedPrevSha = preReg.PreviousSha256;

        bool confirmed;
        try { confirmed = await step2ConfirmDialog().ConfigureAwait(false); } catch { confirmed = false; }
        if (!confirmed) return new(false, "OPERATOR_CANCELLED", "step2_rollback_not_confirmed");

        var postSnap = session.PollNow();
        if (!session.IsConnected || session.LastSafetyBanner.State != SafetyBannerState.SafeReady ||
            postSnap.Freshness != ConnectionFreshnessState.ConnectedFresh || postSnap.OperatingMode != CellOperatingMode.ManualT1 ||
            liveModeProvider() != CellOperatingMode.ManualT1 || liveRoleProvider() < HmiUserRole.Expert)
            return new(false, "TOCTOU_STATE_DRIFT", "mode_role_or_safety_changed_during_confirm");
        var postReg = session.GetModelRegistry();
        if (postReg is null || postReg.Revision != pinnedRev || !postReg.HasPrevious ||
            !string.Equals(postReg.ActiveSha256, pinnedActiveSha, StringComparison.Ordinal) ||
            !string.Equals(postReg.PreviousModelVersion, pinnedPrevVer, StringComparison.Ordinal) ||
            !string.Equals(postReg.PreviousSha256, pinnedPrevSha, StringComparison.Ordinal))
            return new(false, "TOCTOU_REGISTRY_DRIFT", "model_registry_changed_during_confirm");

        var rolled = session.RollbackModel(true);
        if (rolled is null) return new(false, "ROLLBACK_FAILED", "daemon_rejected_rollback");
        LastRegistry = rolled;
        return new(true, "", "model_rolled_back", rolled, LastShadowMode);
    }
}
