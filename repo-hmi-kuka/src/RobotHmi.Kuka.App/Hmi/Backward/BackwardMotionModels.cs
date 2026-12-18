using System.Text.Json;

namespace RobotController.UI.Hmi.Backward;

public enum BackwardMotionVariant
{
    Config,
    Warning,
    Boundary,
    SysVarsBco
}

public sealed record BackwardRuntimeTraceEntry(
    int Slot,
    int SourceLine,
    string MotionKind,
    string Label,
    bool HasAux = false,
    bool FwdStoppedAtAux = false,
    bool FullCoords = true);

public sealed record BackwardSysVarRow(string Name, string ValueContract)
{
    public static IReadOnlyList<BackwardSysVarRow> ComputeV836(bool enable, int movements, bool backwardWarning)
    {
        int clamped = Math.Clamp(movements, 0, 63);
        int bitmap = (enable ? 1 : 0) | (backwardWarning ? 2 : 0) | (clamped << 2);
        return
        [
            new("$BWD_INFO", $"0x{bitmap:X3} (read-only bitmap)"),
            new("$BWDSTART", "FALSE (writable no-op compatibility var)"),
            new("$VW_BACKWARD", enable ? "TRUE" : "FALSE"),
            new("$VW_CYCFLAG", "0 (read-only constant)"),
            new("$VW_MOVEMENT", movements.ToString(System.Globalization.CultureInfo.InvariantCulture)),
            new("$VW_RETRACE_AMF", "FALSE (read-only constant)"),
            new("$LOAD_BWINI", "FALSE (read-only constant)")
        ];
    }
}

public enum BackwardEditState
{
    Draft,
    Validated,
    Requested,
    Accepted,
    Complete,
    Rejected,
    Unknown
}

public sealed record BackwardValidationError(string Field, string Message);

public sealed record BackwardChoiceOption(string Code, string Label)
{
    public override string ToString() => Label;
}

public sealed record BackwardPolicySlot(
    bool Enable,
    int Movements,
    bool BackwardWarning,
    bool ExplicitOverridePresent,
    string KrcXmlPreview)
{
    public string EnableDisplay => Enable ? "TRUE" : "FALSE";
    public string WarningDisplay => BackwardWarning ? "TRUE" : "FALSE";
    public string SummaryDisplay => $"ENABLE={EnableDisplay} · MOVEMENTS={Movements} · WARNING={WarningDisplay}";
}

public sealed record BackwardCapabilitiesSnapshot(
    bool ConfigSimOnly,
    bool ColdStartReloadSimSupported,
    bool RuntimeBackwardExecutionSupported,
    bool LegacyExecutorBackwardBridged,
    bool TechPackageFaultReverseIncluded,
    bool CollisionDetectionDuringBackward,
    bool VendorKrcXmlTouched,
    string DeferredRuntimeGate);

public sealed record BackwardWarningDryRunSnapshot(
    bool ForwardCycleObserved,
    string WarningLatchState,
    string LastDryRunOutcome,
    string WarningMessage,
    string KssWarningText,
    long DryRunCount,
    long AckCount,
    bool MotionDispatched,
    bool ReplayedPriorPress);

public sealed record BackwardProgramEligibilitySnapshot(
    bool ProgramSelected,
    string LoadedProgramId,
    string ExecutionState,
    int EligibleMotionCount,
    int ExcludedNonMotionCount,
    int ApproxOrSplineOrCircCount,
    int EffectiveBufferCap,
    int LegacyUndoStackCapacity,
    bool LegacyExecutorCanBackward,
    bool RuntimeExecutionBlocked);

public sealed record BackwardFenceReasonRow(
    string Id,
    string Title,
    string SourceRef,
    string Detail,
    string Status)
{
    public bool IsBlockedUnsafe => Status == "BLOCKED_UNSAFE" || Status == "HARD_FENCED";
}

public sealed record BackwardConfigSnapshot(
    string Adapter,
    string StorageFile,
    string Error,
    long SavedVersion,
    string SavedRevision,
    long ReloadedVersion,
    string ReloadedRevision,
    bool PendingColdReload,
    string ActivationState,
    BackwardPolicySlot Saved,
    BackwardPolicySlot Reloaded,
    BackwardPolicySlot Defaults,
    BackwardPolicySlot Fig620Example,
    BackwardCapabilitiesSnapshot Capabilities,
    BackwardWarningDryRunSnapshot WarningDryRun,
    BackwardProgramEligibilitySnapshot ProgramEligibility,
    IReadOnlyList<BackwardFenceReasonRow> FenceReasons)
{
    private static BackwardPolicySlot ReadSlot(JsonElement el) => new(
        el.GetProperty("enable").GetBoolean(),
        el.GetProperty("movements").GetInt32(),
        el.GetProperty("backward_warning").GetBoolean(),
        el.TryGetProperty("explicit_override_present", out var eo) && eo.GetBoolean(),
        el.TryGetProperty("krc_xml_preview", out var xml) ? xml.GetString() ?? "" : "");

    public static BackwardConfigSnapshot? TryRead(JsonElement facts)
    {
        if (!facts.TryGetProperty("backward_config", out var root) || root.ValueKind != JsonValueKind.Object)
            return null;
        try
        {
            var sRev = root.GetProperty("saved_revision").GetString() ?? "";
            var rRev = root.GetProperty("reloaded_revision").GetString() ?? "";
            if (sRev.Length != 64 || !sRev.All(Uri.IsHexDigit) ||
                rRev.Length != 64 || !rRev.All(Uri.IsHexDigit))
                return null;

            var cap = root.GetProperty("capabilities");
            var capabilities = new BackwardCapabilitiesSnapshot(
                !cap.TryGetProperty("config_sim_only", out var cs) || cs.GetBoolean(),
                !cap.TryGetProperty("cold_start_reload_sim_supported", out var cr) || cr.GetBoolean(),
                cap.TryGetProperty("runtime_backward_execution_supported", out var rb) && rb.GetBoolean(),
                cap.TryGetProperty("legacy_executor_backward_bridged", out var lb) && lb.GetBoolean(),
                cap.TryGetProperty("tech_package_fault_reverse_included", out var tf) && tf.GetBoolean(),
                cap.TryGetProperty("collision_detection_during_backward", out var cd) && cd.GetBoolean(),
                cap.TryGetProperty("vendor_krc_xml_touched", out var vk) && vk.GetBoolean(),
                cap.TryGetProperty("deferred_runtime_gate", out var dg) ? dg.GetString() ?? "M15" : "M15");

            var wd = root.GetProperty("warning_dryrun");
            var warningDryRun = new BackwardWarningDryRunSnapshot(
                wd.GetProperty("forward_cycle_observed").GetBoolean(),
                wd.GetProperty("warning_latch_state").GetString() ?? "IDLE",
                wd.GetProperty("last_dryrun_outcome").GetString() ?? "NONE",
                wd.TryGetProperty("warning_message", out var wm) ? wm.GetString() ?? "" : "",
                wd.TryGetProperty("kss_warning_text", out var kw) ? kw.GetString() ?? "Caution! Robot is moving backwards." : "Caution! Robot is moving backwards.",
                wd.TryGetProperty("dryrun_count", out var dc) ? dc.GetInt64() : 0L,
                wd.TryGetProperty("ack_count", out var ac) ? ac.GetInt64() : 0L,
                wd.TryGetProperty("motion_dispatched", out var md) && md.GetBoolean(),
                wd.TryGetProperty("replayed_prior_press", out var rp) && rp.GetBoolean());

            var pe = root.GetProperty("program_eligibility");
            var progEligibility = new BackwardProgramEligibilitySnapshot(
                pe.GetProperty("program_selected").GetBoolean(),
                pe.TryGetProperty("loaded_program_id", out var lp) ? lp.GetString() ?? "" : "",
                pe.TryGetProperty("execution_state", out var es) ? es.GetString() ?? "IDLE" : "IDLE",
                pe.GetProperty("eligible_motion_count").GetInt32(),
                pe.GetProperty("excluded_non_motion_count").GetInt32(),
                pe.TryGetProperty("approx_or_spline_or_circ_count", out var ap) ? ap.GetInt32() : 0,
                pe.GetProperty("effective_buffer_cap").GetInt32(),
                pe.TryGetProperty("legacy_undo_stack_capacity", out var lu) ? lu.GetInt32() : 1000,
                pe.TryGetProperty("legacy_executor_can_backward", out var lc) && lc.GetBoolean(),
                !pe.TryGetProperty("runtime_execution_blocked", out var rb2) || rb2.GetBoolean());

            var fences = new List<BackwardFenceReasonRow>();
            foreach (var f in root.GetProperty("fence_reasons").EnumerateArray())
            {
                fences.Add(new BackwardFenceReasonRow(
                    f.GetProperty("id").GetString() ?? "",
                    f.GetProperty("title").GetString() ?? "",
                    f.GetProperty("source_ref").GetString() ?? "",
                    f.GetProperty("detail").GetString() ?? "",
                    f.GetProperty("status").GetString() ?? "M15_PENDING"));
            }

            return new BackwardConfigSnapshot(
                root.TryGetProperty("adapter", out var ad) ? ad.GetString() ?? "CONFIG_SIM" : "CONFIG_SIM",
                root.TryGetProperty("storage_file", out var sf) ? sf.GetString() ?? "HmiBackward/backward_config.yaml" : "HmiBackward/backward_config.yaml",
                root.TryGetProperty("error", out var err) ? err.GetString() ?? "" : "",
                root.GetProperty("saved_version").GetInt64(),
                sRev,
                root.GetProperty("reloaded_version").GetInt64(),
                rRev,
                root.GetProperty("pending_cold_reload").GetBoolean(),
                root.GetProperty("activation_state").GetString() ?? "IN_SYNC_COLD_BOOT",
                ReadSlot(root.GetProperty("saved")),
                ReadSlot(root.GetProperty("reloaded")),
                ReadSlot(root.GetProperty("defaults")),
                ReadSlot(root.GetProperty("fig_6_20_example")),
                capabilities,
                warningDryRun,
                progEligibility,
                fences);
        }
        catch (Exception ex) when (ex is KeyNotFoundException or InvalidOperationException or FormatException)
        {
            return null;
        }
    }
}
