# Plan: B22-U2-APP-SKILL-TEMPLATE-GATE

- **Trạng thái:** `DONE_ON_CONSOLIDATED_MAIN_DUAL_REVIEW_READY_PENDING_R3_SIGNOFF` (`2b3e78f4` → `fix1` `47866217` → `fix2` `ca4fe58d` → `fix3` `183c3676` → `fix4` `f7c8ba73` → `fix5` `349b498f` → `--no-ff` `repo-controller-app main` @ `1ca1671e`; Round-3 dual read-only review `5212e773` & `007db1e3` **`VERDICT: READY`**, `0 BLOCKER / 0 MAJOR`)
- **Last updated:** `2026-12-03`
- **Batch:** `B22-VISION-VLA-TWO-TIER-AUTONOMY-V4`
- **Risk Tier:** `R3` (Design-Time Human Gate `ApprovedSkillTemplateRegistry`, 64-Corner Offline Envelope Sweep & FIPS 180-4 SHA-256 Revision Pinning)
- **Target Repo / Branch:** `repo-controller-app` / `b22/app-skill-template-gate` (from `main` @ `3918a27cd35cc6d8fe7a75d2b6262c3a655c2c62`)
- **Worktree:** `debug_output/B22-VISION-VLA-TWO-TIER-AUTONOMY-V4/u2-app-skill-template-gate-wt`

## 1. Design & Safety Invariants (`ADR-010` §1, `04_VISION_VLA_TWO_TIER_AUTONOMY.md` §2)
1. **Strict `DRAFT_PROPOSAL` Fence:** Every new/edited `skill-flow/1.0` program starts as `DRAFT_PROPOSAL`, strictly forbidden in `AUTO` / `EXT`, permitted only for stepped `MANUAL_T1 <= 250 mm/s` trial.
2. **65-Point Offline Envelope Verification (`VerifyTemplateEnvelopeOffline`):**
   - Sweeps nominal pose + all $2^6 = 64$ extreme vertices `(±dx, ±dy, ±dz, ±droll, ±dpitch, ±dyaw)` of `AllowedPoseEnvelope` through `RunBurstPreflightPipeline`: continuous-branch IK (no branch flip vs nominal), `Capsule-OBB == CLEAR`, `WorkspaceZoneMonitor == CLEAR`, `SafetyShield` dry-run == `ACCEPT`, and `payload_verified == true`.
   - Enforces hard bounds: `max_online_trim_ratio <= 0.20` (`ADR-004`), `max_autonomous_rework_passes <= 1`, bounded `max_loop_iterations`.
3. **FIPS 180-4 SHA-256 Revision-Pinned Freeze (`skill-template/1.0`):**
   - Atomic persistence (`*.tmp -> rename`), signing canonical `skill_flow_canonical_sha256`, `robot_model_id`, `tcp_id + tcp_revision`, `workpiece_frame_id + workpiece_frame_revision`, `sensor_calibration_id + sensor_calib_revision`, `workspace_zones_revision`, `payload_id + payload_revision`, sorted `approved_perception_model_hashes`, `allowed_pose_envelope`, `max_loop_iterations`, `max_autonomous_rework_passes <= 1`.
   - Any 1-byte manifest tamper or any single positive revision increment fails closed immediately with `TEMPLATE_CONTEXT_DRIFT`.

## 2. Scope Fence (`PROD_DIFF <= 800`, headers `< 100`, `.cpp <= 500`, `0` edits to `CMakeLists.txt` or old tests, `0` bypass)
- **Allowed:** `include/robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp`, `src/planning/ApprovedSkillTemplateRegistry.cpp`, `tests/test_skill_template_gate_r3.cpp` (Unit / Property / Fuzz >= 10,000 / Timing).
- **Verification:** R3 4-group safety tests + full `repo-controller-app` CTest 100% PASS.
