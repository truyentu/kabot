# Kế Hoạch Triển Khai Unit V6-U2A (`V6-U2A-FLYWHEEL-DP01-DP09-AND-PARITY`)

- **Trạng thái:** APPROVED — đang triển khai theo Antigravity V4 (`AGENTS.md` #11–#14)
- **Risk Tier:** `R2`
- **Ngày:** 2026-12-07
- **Worktree & Nhánh đích:**
  1. `debug_output/HYBRID-AI-V6-RND/v6-u2a-perception-dp-wt` (`v6/u2a-perception-dp`, parent `repo-perception-ai main @ 18544f2d6aaccfabb99199673446487743967723`)
  2. `debug_output/HYBRID-AI-V6-RND/v6-u2a-controller-dp-wt` (`v6/u2a-controller-dp`, parent `v6/u1-app-safety-dataplane @ cdbc1383cf15a7882b246d016d725f1b97dec15d`)
- **Quyết định mở đã chốt:** (1) Tách `V6-U2` → `V6-U2A` + `V6-U2B`; (2) cho phép 3 sửa tối giản trên `repo-controller-app` (`FlywheelIpcCoordinator.cpp`, `ScanToWeldCoordinator.cpp`, `SessionEventLogger.cpp`); (3) `V6-U2B` dùng `imageio_ffmpeg` (`ffv1 gray12le`, `libx264`) không cài thêm pip package.

## Phạm Vi Files Allowed (`PROD_DIFF <= 800` tổng 2 repo, `ShadowCanaryRunner.hpp < 100` dòng)
1. **`repo-perception-ai` worktree:**
   - `include/robotperception/policy/ShadowCanaryRunner.hpp` (`< 100` dòng)
   - `src/policy/ShadowCanaryRunner.cpp`
   - `src/policy/PerceptionDaemonHost.cpp`
   - `src/policy/ModelRegistry.cpp`
   - `flywheel/dataset_builder.py`
   - `flywheel/cli.py`
   - Tests: `tests/test_v6_u2a_dp_parity.py` (mới), `tests/test_shadow_canary_runner.cpp`, `tests/test_model_registry_rollout.cpp`
2. **`repo-controller-app` worktree:**
   - `src/ipc/FlywheelIpcCoordinator.cpp`
   - `src/ipc/ScanToWeldCoordinator.cpp`
   - `src/dataplane/SessionEventLogger.cpp`
   - Tests: `tests/test_v6_u2a_flywheel_parity.cpp` (mới)

## Thiết Kế 9 Hạng Mục (`DP-01..DP-09` + `V6-U1-DEBT-01` #1)
1. **`DP-09` Parity (`ModelRegistry.cpp`, `FlywheelIpcCoordinator.cpp`):**
   - Cấm ký tự `'|'` trong `IsPrintableVersion` (`ModelRegistry.cpp:32`) khớp `model_evaluator.py:39`.
   - Siết `can_rms <= 2.0` trong `FlywheelIpcCoordinator.cpp:296` khớp `ModelRegistry.cpp:176`.
2. **`DP-03` + `DP-05` + `DP-08` (`ShadowCanaryRunner.{hpp,cpp}`, `PerceptionDaemonHost.cpp`, `ScanToWeldCoordinator.cpp`):**
   - Đồng bộ mặc định `budget_ms = 120` trong `ShadowCanaryRunner.hpp` khớp `FlywheelIpcCoordinator` & `repo-hmi-studio`.
   - Giữ mở `std::ofstream d9_stream_` bền trong `ShadowCanaryRunner` (flush từng dòng, đóng an toàn trước `WithD9Lock` callback ngoài để tránh xung đột handle trên Windows, đóng trong `Stop()`/`Start()`).
   - Nhận optional `session_id` (validate `IsSafePerceptionId`, default `""` tương thích ngược) trên `PerceptionDaemonHost` và `ShadowPose6DJob`/`ShadowSeamJob`, ghi `"session_id"` vào D9 Active & `shadow_canary` khi khác rỗng; `ScanToWeldCoordinator::CallPerceptionIpc` tự gắn `session_id` phiên đang mở từ `logger_` nếu payload chưa có.
   - Cách ly hard-timeout trong `ShadowCanaryRunner`: chạy job với deadline `budget_ms` qua `shared_ptr<WaitHub>` không bắt `this`; khi quá hạn ghi ngay `TIMEOUT_BUDGET_EXCEEDED`, đẩy slot sang `in_flight_` giới hạn `kMaxInFlight = 4` để phục vụ job tiếp theo ngay lập tức, reap tự động và join sạch trong `Stop()`.
3. **`V6-U1-DEBT-01` #1 (`SessionEventLogger.cpp`):**
   - `ApplyRetention` ngoài 4 file tĩnh sẽ gom thêm toàn bộ `joint_states.part{k:03d}.jsonl` (đã validate định dạng tên file) vào `cold_archive/<session_id>/` và ghi nhận `retention_manifest.jsonl`, bảo toàn `100%` `safety_events.jsonl` & `critical_safety.jsonl`.
4. **`DP-01`, `DP-02`, `DP-03`, `DP-04`, `DP-05`, `DP-06`, `DP-07` (`flywheel/dataset_builder.py`, `flywheel/cli.py`):**
   - Đọc đa chunk `joint_states.jsonl` + `joint_states.part{k:03d}.jsonl` (kiểm đơn điệu xuyên chunk, bác gap/tên part hỏng, kiểm chéo `dataplane_health.json` nếu có).
   - Hỗ trợ đủ `joint-state-d1/0.1` (`num_joints==6` có hoặc không `q11/qd11/cmd_q11`) và `joint-state-d1/0.2` (`active_joints` `3..11`, `joint_kind_mask11`); xuất đủ `active_joints`, `joint_kind_mask11`, `q0..q10`, `qd0..qd10`, `cmd_q0..cmd_q10` (tương thích ngược `q0..q5` cũ).
   - Giữ đủ toàn bộ trường D3 (`gas_valve_on`, `weave_active`, `weave_amplitude_mm`, `requested.{current_a,voltage_v,wire_feed_mm_min}` — fallback mặc định cho fixture tối giản cũ, validate strict khi tồn tại).
   - Xuất **`ai_predictions.parquet`** (ZSTD, ghi vào `manifest["artifacts"]["ai_predictions"]`) lưu trọn bộ nội dung D9 (gồm `session_id`, `role`, `rollout_lane`, `model`, `model_version`, `model_sha256`, `proposal_id`, `delta_mm`, `delta_deg`, `canary_latency_ms`, `budget_exceeded`, `canary_status`, `confidence`, `inlier_ratio`, `rms_residual_mm`, `ood_energy_score`).
   - Tính động `missing_streams` theo file luồng thực tế hiện diện (`force_d2`, `camera_d4`, `imu_d5`, `audio_d6`).
   - Giữ mặc định strict `max_sync_skew_ns = 1_000_000` (bảo toàn 100% test fail-closed cũ) và thêm `adaptive_skew: bool = False` (`--adaptive-skew` trên CLI) dùng ngưỡng thích nghi theo `dataplane_health.json` (`d1_records_decimated` / `d1_shedding_active`) và khoảng cách bước `dt_d1`.
   - Chuẩn hóa `observed_intervention_rate` (loại bỏ sự kiện cấu hình như `canary_shadow_mode_updated`/`model_*` khỏi mẫu số quyết định tác vụ), đồng thời xuất thêm `intervention_rate_per_episode` và `intervention_rate_per_hour`.

## Tiêu Chí Kiểm Chứng (`R2`)
- `PROD_DIFF <= 800` dòng tổng 2 repo (`include/ + src/ + flywheel/`), `ShadowCanaryRunner.hpp < 100` dòng.
- Build MSVC Release `/W4 /WX` (`0W/0E`) + `100%` CTest trên `v6-u2a-perception-dp-wt` và các suite mục tiêu trên `v6-u2a-controller-dp-wt`.
- `100%` `pytest` PASS trên `v6-u2a-perception-dp-wt/tests/`.
- `./scripts/gate_local.sh --strict` PASS (`9/9` checksums, `0` token cấm RT/safety, `100%` CTest 3 repo lõi).
- Dual Read-Only Subagent Review (`brand-spec-reviewer` + `brand-code-reviewer`) đạt `2/2 VERDICT: READY`.
- `1` local commit sạch trên mỗi worktree đích (`0` merge `main`, `0` push remote, `9/9` code repos chính `dirty=0`).
