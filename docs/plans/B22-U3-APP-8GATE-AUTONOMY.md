# Plan: B22-U3-APP-8GATE-AUTONOMY

- **Trạng thái:** `DONE_ON_CONSOLIDATED_MAIN_DUAL_REVIEW_READY_PENDING_R3_SIGNOFF` (`ab066885` → `fix1` `47866217` → `fix2` `ca4fe58d` → `fix3` `183c3676` → `fix4` `f7c8ba73` → `fix5` `349b498f` → `--no-ff` `repo-controller-app main` @ `1ca1671e`; Round-3 dual read-only review `5212e773` & `007db1e3` **`VERDICT: READY`**, `0 BLOCKER / 0 MAJOR`)
- **Last updated:** `2026-12-03`
- **Batch:** `B22-VISION-VLA-TWO-TIER-AUTONOMY-V4`
- **Risk Tier:** `R3` (Run-Time 8-Gate Bounded Autonomy Engine `G1..G8` integrated with `HybridBurstOrchestrator` & 1 kHz `SafetyShield`)
- **Target Repo / Branch:** `repo-controller-app` / `b22/app-8gate-autonomy` (from `b22/app-skill-template-gate`)
- **Worktree:** `debug_output/B22-VISION-VLA-TWO-TIER-AUTONOMY-V4/u3-app-8gate-autonomy-wt`

## 1. Design & Safety Invariants (`ADR-010` §2, `04_VISION_VLA_TWO_TIER_AUTONOMY.md` §3)
1. **8 Deterministic Interlocked Gates (`BoundedAutonomyGateEngine`, `AUTO` / `EXT` only):**
   - `G1`: SHA-256 template integrity, all pinned revisions (`TCP`, `Base`, `SensorCalib`, `Zones`, `Payload`), `payload_verified == true`, and active Vision model SHA-256 in `approved_perception_model_hashes` (`TEMPLATE_CONTEXT_DRIFT`).
   - `G2`: Proper $SE(3)$ verification (`||R^T R - I||_F <= 1e-4`, `det(R) == +1`) and 6-DOF pose delta within `AllowedPoseEnvelope` (`POSE_OUTSIDE_APPROVED_ENVELOPE`).
   - `G3`: `confidence >= min_confidence`, `inlier_ratio >= min_inlier_ratio`, `icp_rms_mm <= max_icp_rms_mm`, `scene_age_ms <= max_scene_age_ms`, IPC wall-clock `< 500 ms` (`F068`), retries `<= max_perception_retries`.
   - `G4`: `ADR-004` trim clamped in `[-0.20, +0.20]` with `trim_clamped` audit flag; Cartesian seam offset `<= ±5 mm` and joint correction `<= 0.35 rad` (revolute) / `<= 0.010 m` (prismatic).
   - `G5`: Live 6-stage `RunBurstPreflightPipeline` on actual workpiece pose -> fail yields `0` joint displacement (`LIVE_PREFLIGHT_BLOCKED`).
   - `G6`: ISO 5817 Bead QA & Single-Shot Rework `<= 1` pass/seam; `REJECT_DEFECT` or failed 2nd scan latches `bead_reject_latched_ = true`, blocking `AUTO`/`EXT` until 2-step confirmation in `MANUAL_T1`.
   - `G7`: `max_loop_iterations` & `wait_timeout_ms` budget (`EXECUTION_BUDGET_EXCEEDED` + immediate arc cut).
   - `G8`: 1 kHz `SafetyShield` veto via `HybridBurstOrchestrator -> MotionSimRunner -> RtCycle`, `0` bypass.
2. **Synchronous `< 1 ms` Audit Trail:** Writes `template_id`, `template_sha256`, `measured_pose_delta`, `G1..G8` verdicts, and intervention code into `StructuredLogbook` + `D7`/`D9`/`D10`.

## 2. Scope Fence (`PROD_DIFF <= 800`, headers `< 100`, `.cpp <= 500`, `0` edits to `CMakeLists.txt` or old tests, `0` bypass)
- **Allowed:** `include/robotcontroller/exec/BoundedAutonomyGateEngine.hpp`, `src/exec/BoundedAutonomyGateEngine.cpp`, `tests/test_bounded_autonomy_8gate_r3.cpp` (Unit / Property / Fuzz >= 10,000 / Timing + full adversarial matrix).
- **Verification:** R3 4-group safety tests + full `repo-controller-app` CTest 100% PASS.
