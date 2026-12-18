using System.Security.Cryptography;
using System.Text;
using System.Text.Json.Nodes;
using RobotHmi.Abstractions;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;
using RobotHmi.Studio.Bridge;
using RobotHmi.Scene3D.Avalonia;

namespace RobotHmi.Studio.Autonomy;

public enum SkillTemplateGateStage { Empty = 0, DraftProposal = 1, Preview3DVerified = 2, Envelope64Verified = 3, ApprovedFrozen = 4 }

public sealed record FreezeGateOutcome(bool Ok, SkillTemplateRecordDto? FrozenRecord, string ErrorCode, string Detail);

/// <summary>
/// AI/LLM Skill Composer + ADR-010 Design-Time Human Gate:
/// DRAFT_PROPOSAL (strictly forbidden in AUTO/EXT) -> 3D Envelope Preview -> REGISTER_SKILL_TEMPLATE ->
/// VERIFY_SKILL_TEMPLATE_ENVELOPE (64 corners) -> 2-step T1 Expert TOCTOU-safe FREEZE_SKILL_TEMPLATE (SHA-256).
/// </summary>
public sealed class AiSkillComposerAndGateService
{
    private readonly object _sync = new();
    private string _templateId = "", _workpieceFrameId = "", _draftJson = "", _draftSha256 = "";
    private string _previewedDraftSha256 = "", _previewedWorkpieceFrameId = "";
    private string _registeredTemplateId = "", _registeredWorkpieceFrameId = "", _registeredDraftSha256 = "";
    private string _registeredCanonicalSha256 = "";
    private ulong _registeredSavedRevision;
    private string[]? _registeredApprovedHashes;
    private string _verifiedTemplateId = "", _verifiedWorkpieceFrameId = "", _verifiedDraftSha256 = "";
    private string _verifiedCanonicalSha256 = "", _frozenTemplateSha256 = "";
    private ulong _verifiedSavedRevision;
    private string[]? _verifiedApprovedHashes;
    private SkillPoseEnvelopeDto? _envelope, _previewedEnvelope, _registeredEnvelope, _verifiedEnvelope;
    private SkillTemplateContextPinDto? _verifiedContextPin;
    private SkillTemplateEnvelopeVerifyDto? _lastVerification;
    private SkillTemplateGateStage _stage = SkillTemplateGateStage.Empty;
    private ulong _sceneRev;

    public SkillTemplateGateStage Stage { get { lock (_sync) return _stage; } }
    public string TemplateId { get { lock (_sync) return _templateId; } }
    public string DraftSkillFlowJson { get { lock (_sync) return _draftJson; } }
    public string DraftSha256 { get { lock (_sync) return _draftSha256; } }
    public string FrozenTemplateSha256 { get { lock (_sync) return _frozenTemplateSha256; } }
    public SkillPoseEnvelopeDto? CurrentEnvelope { get { lock (_sync) return _envelope; } }
    public SkillTemplateEnvelopeVerifyDto? LastVerification { get { lock (_sync) return _lastVerification; } }
    public bool CanExecuteInAutoOrExt { get { lock (_sync) return _stage == SkillTemplateGateStage.ApprovedFrozen && DataFlywheelFormatter.IsValidSha256(_frozenTemplateSha256); } }

    public static bool IsValidEnvelope(SkillPoseEnvelopeDto? e) =>
        e is not null &&
        double.IsFinite(e.DxMaxMm) && e.DxMaxMm is >= 0.0 and <= 150.0 &&
        double.IsFinite(e.DyMaxMm) && e.DyMaxMm is >= 0.0 and <= 150.0 &&
        double.IsFinite(e.DzMaxMm) && e.DzMaxMm is >= 0.0 and <= 150.0 &&
        double.IsFinite(e.DrollMaxDeg) && e.DrollMaxDeg is >= 0.0 and <= 30.0 &&
        double.IsFinite(e.DpitchMaxDeg) && e.DpitchMaxDeg is >= 0.0 and <= 30.0 &&
        double.IsFinite(e.DyawMaxDeg) && e.DyawMaxDeg is >= 0.0 and <= 30.0;

    /// <summary>Deterministic AI/LLM composer generating a valid skill-flow/1.0 DRAFT_PROPOSAL from CAD seam waypoints.</summary>
    public string ComposeWeldSkillFlowDraft(
        string programId, string recipeId, IReadOnlyList<double[]> seamXyzRpyMmRad,
        double travelSpeedMmS = 75.0, double approachOffsetMm = 5.0)
    {
        if (!IsSafeId(programId) || !IsSafeId(recipeId) ||
            seamXyzRpyMmRad is null || seamXyzRpyMmRad.Count < 2 ||
            !double.IsFinite(travelSpeedMmS) || travelSpeedMmS is <= 0.0 or > 1e6 ||
            !double.IsFinite(approachOffsetMm) || Math.Abs(approachOffsetMm) > 1000.0)
            throw new ArgumentException("Invalid AI SkillFlow composer inputs.");
        foreach (var pt in seamXyzRpyMmRad)
            if (pt is not { Length: 6 } || !pt.All(v => double.IsFinite(v) && Math.Abs(v) <= 1e6))
                throw new ArgumentException("Each seam waypoint must have 6 finite values.");
        if (Math.Abs(seamXyzRpyMmRad[0][0] + approachOffsetMm) > 1e6)
            throw new ArgumentException("Approach waypoint exceeds 1e6 mm coordinate bound.");

        var nodes = new JsonArray();
        var p0 = seamXyzRpyMmRad[0];
        nodes.Add(MakeLinNode("ai_appr", [p0[0] + approachOffsetMm, p0[1], p0[2], p0[3], p0[4], p0[5]], Math.Max(travelSpeedMmS, 80.0)));
        nodes.Add(new JsonObject { ["type"] = "arc_start", ["node_id"] = "ai_arc_s", ["recipe_id"] = recipeId });
        for (int i = 1; i < seamXyzRpyMmRad.Count; i++)
            nodes.Add(MakeLinNode($"ai_seam_{i}", seamXyzRpyMmRad[i], travelSpeedMmS));
        nodes.Add(new JsonObject { ["type"] = "arc_end", ["node_id"] = "ai_arc_e" });

        var doc = new JsonObject
        {
            ["schema_version"] = "skill-flow/1.0",
            ["program_id"] = programId,
            ["module_name"] = "STUDIO_AI_DRAFT",
            ["nodes"] = nodes
        };
        string json = doc.ToJsonString();
        UpdateDraftSkillFlow(json);
        return json;
    }

    public void UpdateDraftSkillFlow(string skillFlowJson)
    {
        if (string.IsNullOrWhiteSpace(skillFlowJson)) throw new ArgumentException("SkillFlow JSON required.", nameof(skillFlowJson));
        string sha = ComputeSha256Hex(skillFlowJson);
        lock (_sync)
        {
            _draftJson = skillFlowJson;
            _draftSha256 = sha;
            InvalidateVerificationLocked();
        }
    }

    public void UpdatePoseEnvelope(SkillPoseEnvelopeDto envelope)
    {
        if (!IsValidEnvelope(envelope)) throw new ArgumentException("Pose envelope bounds must be finite and non-negative.", nameof(envelope));
        lock (_sync)
        {
            _envelope = envelope;
            if (_stage != SkillTemplateGateStage.Empty) InvalidateVerificationLocked();
        }
    }

    public (bool Allowed, string Reason) GuardAutoOrExtExecution(CellOperatingMode mode)
    {
        if (mode is CellOperatingMode.Auto or CellOperatingMode.AutExt)
            return CanExecuteInAutoOrExt ? (true, "APPROVED_FROZEN") : (false, "DRAFT_FORBIDDEN_IN_AUTO_EXT");
        return (true, "MANUAL_MODE");
    }

    public bool Render3DEnvelopePreview(Scene3DFrameBuilder sceneBuilder, AvaloniaScene3DViewportControl? viewport, Vec3d centerMm, SkillPoseEnvelopeDto envelope, IReadOnlyList<Vec3d>? nominalTrailMm = null)
    {
        ArgumentNullException.ThrowIfNull(sceneBuilder);
        if (!centerMm.IsFinite || !IsValidEnvelope(envelope)) return false;
        lock (_sync)
        {
            if (string.IsNullOrWhiteSpace(_draftJson)) return false;
            _envelope = envelope;
            var half = new Vec3d(Math.Max(1.0, envelope.DxMaxMm), Math.Max(1.0, envelope.DyMaxMm), Math.Max(1.0, envelope.DzMaxMm));
            var rpyRad = new Vec3d(HmiUnits.DegToRad(envelope.DrollMaxDeg), HmiUnits.DegToRad(envelope.DpitchMaxDeg), HmiUnits.DegToRad(envelope.DyawMaxDeg));
            sceneBuilder.AddAllowedPoseEnvelope(new AllowedPoseEnvelopeDto("studio_draft_env", string.IsNullOrEmpty(_workpieceFrameId) ? "workpiece" : _workpieceFrameId, centerMm, half, Mat3d.Identity, rpyRad));
            if (nominalTrailMm is { Count: >= 2 })
                sceneBuilder.AddWeldSeamTrail(new WeldSeamTrail3D("studio_draft_seam", "base", nominalTrailMm, ArcActive: false, SourceSpanNodeId: "ai_seam_1"));
            var snap = sceneBuilder.BuildDiffSnapshot(++_sceneRev, DateTimeOffset.UtcNow.ToUnixTimeMilliseconds());
            viewport?.SyncSceneGraph(in snap);
            ClearVerifiedStateLocked();
            _stage = SkillTemplateGateStage.Preview3DVerified;
            _previewedDraftSha256 = _draftSha256;
            _previewedWorkpieceFrameId = _workpieceFrameId;
            _previewedEnvelope = envelope;
            return true;
        }
    }

    public (bool Ok, SkillTemplateRecordDto? Record, string Error) RegisterDraft(StudioDaemonSession session, string templateId, string workpieceFrameId, IReadOnlyList<string>? approvedModelHashes = null)
    {
        ArgumentNullException.ThrowIfNull(session);
        if (!IsSafeId(templateId) || !IsSafeId(workpieceFrameId))
            return (false, null, "INVALID_TEMPLATE_OR_FRAME");
        string json, jsonSha; SkillPoseEnvelopeDto? env;
        lock (_sync) { json = _draftJson; jsonSha = _draftSha256; env = _envelope; }
        if (string.IsNullOrWhiteSpace(json) || !IsValidEnvelope(env))
            return (false, null, "DRAFT_OR_ENVELOPE_MISSING");

        var rec = session.RegisterSkillTemplate(templateId, json, workpieceFrameId, env, approvedModelHashes);
        if (rec is null || rec.Status != "DRAFT_PROPOSAL" ||
            !string.Equals(rec.TemplateId, templateId, StringComparison.Ordinal) ||
            !string.Equals(rec.WorkpieceFrameId, workpieceFrameId, StringComparison.Ordinal) ||
            rec.SavedRevision == 0UL || !DataFlywheelFormatter.IsValidSha256(rec.SkillFlowCanonicalSha256) ||
            !Equals(rec.Envelope, env) ||
            (approvedModelHashes is not null && !HashesEqual(rec.ApprovedPerceptionModelHashes, approvedModelHashes)))
            return (false, rec, "REGISTER_SKILL_TEMPLATE_FAILED");

        var state = session.GetSkillTemplateState(templateId, workpieceFrameId);
        var normalizedHashes = NormalizeHashes(rec.ApprovedPerceptionModelHashes);
        lock (_sync)
        {
            if (_draftSha256 != jsonSha || !Equals(_envelope, env))
                return (false, rec, "DRAFT_MODIFIED_DURING_REGISTER");

            ClearVerifiedStateLocked();
            _templateId = templateId;
            _workpieceFrameId = workpieceFrameId;
            _registeredTemplateId = rec.TemplateId;
            _registeredWorkpieceFrameId = rec.WorkpieceFrameId;
            _registeredDraftSha256 = jsonSha;
            _registeredCanonicalSha256 = rec.SkillFlowCanonicalSha256;
            _registeredSavedRevision = rec.SavedRevision;
            _registeredApprovedHashes = normalizedHashes;
            _registeredEnvelope = rec.Envelope;
            _verifiedContextPin = state?.ContextPin;

            bool previewMatches = _previewedDraftSha256 == jsonSha &&
                                  Equals(_previewedEnvelope, env) &&
                                  (string.IsNullOrEmpty(_previewedWorkpieceFrameId) ||
                                   string.Equals(_previewedWorkpieceFrameId, workpieceFrameId, StringComparison.Ordinal));
            _stage = previewMatches ? SkillTemplateGateStage.Preview3DVerified : SkillTemplateGateStage.DraftProposal;
            if (previewMatches && string.IsNullOrEmpty(_previewedWorkpieceFrameId))
                _previewedWorkpieceFrameId = workpieceFrameId;
        }
        return (true, rec, "");
    }

    public (bool Ok, SkillTemplateEnvelopeVerifyDto? Verification, string Error) VerifyEnvelope64Corners(StudioDaemonSession session)
    {
        ArgumentNullException.ThrowIfNull(session);
        string tid, curSha, wpf, regCanonSha; ulong regRev; string[]? regHashes; SkillPoseEnvelopeDto? curEnv;
        lock (_sync)
        {
            if (_stage < SkillTemplateGateStage.Preview3DVerified || string.IsNullOrWhiteSpace(_templateId) ||
                _draftSha256 != _previewedDraftSha256 || !Equals(_envelope, _previewedEnvelope) ||
                (!string.IsNullOrEmpty(_previewedWorkpieceFrameId) && !string.Equals(_previewedWorkpieceFrameId, _workpieceFrameId, StringComparison.Ordinal)))
                return (false, null, "PREVIEW_3D_REQUIRED_BEFORE_VERIFY");
            if (_templateId != _registeredTemplateId || _workpieceFrameId != _registeredWorkpieceFrameId ||
                _draftSha256 != _registeredDraftSha256 || !Equals(_envelope, _registeredEnvelope) ||
                _registeredSavedRevision == 0UL || !DataFlywheelFormatter.IsValidSha256(_registeredCanonicalSha256) ||
                _registeredApprovedHashes is null)
                return (false, null, "DRAFT_OR_ENVELOPE_NOT_REGISTERED");
            tid = _templateId; curSha = _draftSha256; curEnv = _envelope; wpf = _workpieceFrameId;
            regCanonSha = _registeredCanonicalSha256; regRev = _registeredSavedRevision; regHashes = _registeredApprovedHashes;
        }

        var (ok, ver, errCode, detail) = session.VerifySkillTemplateEnvelope(tid);
        if (!ok || ver is not { AllClear: true, NominalChecked: true, CornersChecked: 64, FailedCornerIndex: -1 })
        {
            lock (_sync) { ClearVerifiedStateLocked(); _lastVerification = ver; _stage = SkillTemplateGateStage.DraftProposal; }
            return (false, ver, string.IsNullOrEmpty(errCode) ? $"ENVELOPE_VERIFY_FAILED:{detail}" : errCode);
        }

        var st = session.GetSkillTemplateState(tid, wpf);
        var liveRec = FindTemplateRecord(st?.Templates, tid);
        if (st?.ContextPin is null || !st.ContextPin.PayloadVerified ||
            !string.Equals(st.ContextPin.WorkpieceFrameId, wpf, StringComparison.Ordinal) ||
            liveRec is null || liveRec.Status is not ("DRAFT_PROPOSAL" or "VERIFIED_OFFLINE") ||
            !MatchesPinnedRecord(liveRec, tid, wpf, regCanonSha, curEnv!, regRev, regHashes))
        {
            lock (_sync) { ClearVerifiedStateLocked(); _stage = SkillTemplateGateStage.DraftProposal; }
            return (false, ver, "CONTEXT_PIN_OR_TEMPLATE_MISMATCH");
        }

        lock (_sync)
        {
            if (_draftSha256 != curSha || !Equals(_envelope, curEnv) || _templateId != tid || _workpieceFrameId != wpf ||
                _registeredSavedRevision != regRev || _registeredCanonicalSha256 != regCanonSha)
                return (false, ver, "DRAFT_MODIFIED_DURING_VERIFY");
            _lastVerification = ver;
            _verifiedTemplateId = tid;
            _verifiedWorkpieceFrameId = wpf;
            _verifiedDraftSha256 = curSha;
            _verifiedCanonicalSha256 = regCanonSha;
            _verifiedSavedRevision = regRev;
            _verifiedApprovedHashes = regHashes;
            _verifiedEnvelope = curEnv;
            _verifiedContextPin = st.ContextPin;
            _stage = SkillTemplateGateStage.Envelope64Verified;
            return (true, ver, "");
        }
    }

    public async ValueTask<FreezeGateOutcome> FreezeWithTwoStepExpertGateAsync(
        StudioDaemonSession session, ITwoStepSafetyPrompt safetyPrompt, HmiUserRole currentRole,
        Func<HmiUserRole>? getLiveRole = null, CancellationToken ct = default)
    {
        ArgumentNullException.ThrowIfNull(session);
        ArgumentNullException.ThrowIfNull(safetyPrompt);

        string tid, snapSha, wpf, snapCanonSha; ulong snapRev; string[]? snapHashes;
        SkillPoseEnvelopeDto? snapEnv; SkillTemplateContextPinDto? snapPin;
        var preSnap = session.LastSnapshot;
        if (!session.IsConnected || session.LastSafetyBanner.MotionLocked)
            return new(false, null, "SAFETY_MOTION_LOCKED", session.LastSafetyBanner.Reason);
        if (preSnap.OperatingMode != CellOperatingMode.ManualT1)
            return new(false, null, "T1_MODE_REQUIRED", "Freezing ApprovedSkillTemplate requires MANUAL_T1.");
        if (currentRole < HmiUserRole.Expert)
            return new(false, null, "INSUFFICIENT_ROLE", "Freezing ApprovedSkillTemplate requires Expert or SafetyAdmin.");

        lock (_sync)
        {
            if (_stage != SkillTemplateGateStage.Envelope64Verified ||
                _templateId != _verifiedTemplateId || _templateId != _registeredTemplateId ||
                _workpieceFrameId != _verifiedWorkpieceFrameId || _workpieceFrameId != _registeredWorkpieceFrameId ||
                _draftSha256 != _verifiedDraftSha256 || _draftSha256 != _registeredDraftSha256 ||
                !Equals(_envelope, _verifiedEnvelope) || !Equals(_envelope, _registeredEnvelope) ||
                _verifiedSavedRevision == 0UL || _verifiedSavedRevision != _registeredSavedRevision ||
                _verifiedCanonicalSha256 != _registeredCanonicalSha256 ||
                _verifiedApprovedHashes is null || _verifiedContextPin is null)
                return new(false, null, "ENVELOPE_64_VERIFICATION_REQUIRED", "Complete 3D preview, registration, and 64-corner verification first.");
            tid = _templateId; wpf = _workpieceFrameId; snapSha = _draftSha256; snapEnv = _envelope;
            snapCanonSha = _verifiedCanonicalSha256; snapRev = _verifiedSavedRevision;
            snapHashes = _verifiedApprovedHashes; snapPin = _verifiedContextPin;
        }

        var req = new TwoStepSafetyPromptRequest("FREEZE_SKILL_TEMPLATE", $"Freeze Template '{tid}'",
            $"Confirm 3D envelope (64/64 corners clear) and bind SHA-256 for draft {snapSha[..12]}...",
            HmiUserRole.Expert, RequireT1Mode: true, RequireOperatorCheckmark: true);
        var promptRes = await safetyPrompt.RequestConfirmationAsync(req, preSnap.OperatingMode, currentRole, ct).ConfigureAwait(false);
        if (!promptRes.Approved || !promptRes.OperatorConfirmedCheckmark)
            return new(false, null, promptRes.Reason, "Two-step confirmation denied.");

        // Post-await TOCTOU re-verification (CRITICAL R3!)
        var postSnap = session.PollNow();
        var liveRole = getLiveRole is not null ? getLiveRole() : currentRole;
        if (!session.IsConnected || session.LastSafetyBanner.MotionLocked || postSnap.Freshness != ConnectionFreshnessState.ConnectedFresh)
            return new(false, null, "TOCTOU_CONNECTION_OR_SAFETY_DRIFT", "Session lost freshness or safety lockout during approval.");
        if (postSnap.OperatingMode != CellOperatingMode.ManualT1)
            return new(false, null, "TOCTOU_MODE_DRIFT", "Operating mode left MANUAL_T1 during approval.");
        if (liveRole < HmiUserRole.Expert || (getLiveRole is null && preSnap.BurstStatus is { } preBs && postSnap.BurstStatus is { } postBs && postBs.UserRole < preBs.UserRole))
            return new(false, null, "TOCTOU_ROLE_DRIFT", "User role downgraded during approval.");

        lock (_sync)
        {
            if (_stage != SkillTemplateGateStage.Envelope64Verified || _draftSha256 != snapSha ||
                !Equals(_envelope, snapEnv) || _templateId != tid || _workpieceFrameId != wpf ||
                _verifiedSavedRevision != snapRev || _verifiedCanonicalSha256 != snapCanonSha)
                return new(false, null, "TOCTOU_DRAFT_DRIFT", "SkillFlow draft or envelope changed during approval.");
        }

        var liveState = session.GetSkillTemplateState(tid, wpf);
        if (liveState?.ContextPin is null || !Equals(liveState.ContextPin, snapPin))
            return new(false, null, "TOCTOU_CONTEXT_PIN_DRIFT", "Calibration/payload/model context pin changed during approval.");
        var liveRec = FindTemplateRecord(liveState.Templates, tid);
        if (liveRec is null || liveRec.Status is not ("DRAFT_PROPOSAL" or "VERIFIED_OFFLINE") ||
            !MatchesPinnedRecord(liveRec, tid, wpf, snapCanonSha, snapEnv!, snapRev, snapHashes))
            return new(false, null, "TOCTOU_TEMPLATE_DRIFT", "Daemon template record drifted before freeze.");

        var frozen = session.FreezeSkillTemplate(tid, preview3dConfirmed: true, operatorFreezeConfirmed: true);
        if (frozen is null || frozen.Status != "APPROVED_FROZEN" || !DataFlywheelFormatter.IsValidSha256(frozen.TemplateSha256) ||
            !MatchesPinnedRecord(frozen, tid, wpf, snapCanonSha, snapEnv!, snapRev + 1UL, snapHashes))
            return new(false, frozen, "FREEZE_SKILL_TEMPLATE_REJECTED", "Daemon refused freeze or returned mismatched frozen record.");

        lock (_sync)
        {
            if (_stage != SkillTemplateGateStage.Envelope64Verified || _draftSha256 != snapSha ||
                !Equals(_envelope, snapEnv) || _templateId != tid || _workpieceFrameId != wpf ||
                _verifiedSavedRevision != snapRev || _verifiedCanonicalSha256 != snapCanonSha)
                return new(false, null, "TOCTOU_DRAFT_DRIFT", "SkillFlow draft or envelope changed while freeze RPC was in flight.");
            _frozenTemplateSha256 = frozen.TemplateSha256;
            _stage = SkillTemplateGateStage.ApprovedFrozen;
        }
        return new(true, frozen, "", "APPROVED_FROZEN");
    }

    public static bool IsSafeId(string? id)
    {
        if (string.IsNullOrWhiteSpace(id) || id.Length > 64) return false;
        foreach (char c in id) if (!(char.IsAsciiLetterOrDigit(c) || c is '_' or '-')) return false;
        return true;
    }

    public static string ComputeSha256Hex(string utf8Text) =>
        Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes(utf8Text))).ToLowerInvariant();

    private void ClearVerifiedStateLocked()
    {
        _verifiedTemplateId = "";
        _verifiedWorkpieceFrameId = "";
        _verifiedDraftSha256 = "";
        _verifiedCanonicalSha256 = "";
        _verifiedSavedRevision = 0UL;
        _verifiedApprovedHashes = null;
        _verifiedEnvelope = null;
        _verifiedContextPin = null;
        _lastVerification = null;
        _frozenTemplateSha256 = "";
    }

    private void InvalidateVerificationLocked()
    {
        _stage = SkillTemplateGateStage.DraftProposal;
        _previewedDraftSha256 = "";
        _previewedWorkpieceFrameId = "";
        _previewedEnvelope = null;
        ClearVerifiedStateLocked();
    }

    private static SkillTemplateRecordDto? FindTemplateRecord(IReadOnlyList<SkillTemplateRecordDto>? list, string tid)
    {
        if (list is null) return null;
        foreach (var r in list)
            if (string.Equals(r.TemplateId, tid, StringComparison.Ordinal)) return r;
        return null;
    }

    private static bool MatchesPinnedRecord(
        SkillTemplateRecordDto rec, string tid, string wpf, string canonicalSha,
        SkillPoseEnvelopeDto env, ulong expectedRev, string[] expectedHashes) =>
        string.Equals(rec.TemplateId, tid, StringComparison.Ordinal) &&
        string.Equals(rec.WorkpieceFrameId, wpf, StringComparison.Ordinal) &&
        string.Equals(rec.SkillFlowCanonicalSha256, canonicalSha, StringComparison.Ordinal) &&
        Equals(rec.Envelope, env) &&
        rec.SavedRevision == expectedRev &&
        HashesEqual(rec.ApprovedPerceptionModelHashes, expectedHashes);

    private static string[] NormalizeHashes(IReadOnlyList<string> hashes) =>
        [.. hashes.Distinct(StringComparer.Ordinal).OrderBy(h => h, StringComparer.Ordinal)];

    private static bool HashesEqual(IReadOnlyList<string>? a, IReadOnlyList<string>? b)
    {
        if (a is null || b is null) return false;
        var na = NormalizeHashes(a);
        var nb = NormalizeHashes(b);
        return na.Length == nb.Length && na.SequenceEqual(nb, StringComparer.Ordinal);
    }

    private static JsonObject MakeLinNode(string nodeId, double[] xyzRpy, double speedMmS) => new()
    {
        ["type"] = "lin", ["node_id"] = nodeId,
        ["target_xyz_rpy_mm_rad"] = new JsonArray(xyzRpy[0], xyzRpy[1], xyzRpy[2], xyzRpy[3], xyzRpy[4], xyzRpy[5]),
        ["speed_mm_s"] = speedMmS
    };
}
