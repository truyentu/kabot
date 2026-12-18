# Checkpoint Unit V6-U2A (`V6-U2A-FLYWHEEL-DP01-DP09-AND-PARITY`)

- **Trạng thái:** `COMMITTED_LOCAL_READY` (`0` merge `main`, `0` push remote; giữ nguyên `PENDING_LINUX_HW`)
- **Ngày hoàn tất:** 2026-12-07
- **Risk Tier:** `R2` (Non-RT perception/flywheel/IPC — Antigravity V4 `AGENTS.md` #11–#14)
- **Kế hoạch liên quan:** [HYBRID-AI-V6-RND-MASTER-PLAN.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/plans/HYBRID-AI-V6-RND-MASTER-PLAN.md), [V6-U2A.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/plans/V6-U2A.md), [V6-U1-checkpoint.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/plans/V6-U1-checkpoint.md)

---

## 1. Thông Tin Git & Phạm Vi `V6-U2A` (2 Worktree, Tổng `PROD_DIFF = 733 <= 800`)

1. **`repo-perception-ai` worktree:** `debug_output/HYBRID-AI-V6-RND/v6-u2a-perception-dp-wt`
   - **Nhánh:** `v6/u2a-perception-dp`
   - **Local Commit SHA:** `5a390dc79ff54b879cc2cdf7e9c776d6ee853dfd` (`5a390dc7`)
   - **Parent SHA:** `18544f2d6aaccfabb99199673446487743967723` (`repo-perception-ai main`, giữ `dirty=0`)
   - **Diff (`9 files changed, 1041 insertions(+), 151 deletions(-)`):**
     - **6 file sản phẩm (`PROD_DIFF = 680`):**
       - `include/robotperception/policy/ShadowCanaryRunner.hpp` (`+17/-15`, **96 dòng `< 100`**)
       - `src/policy/ShadowCanaryRunner.cpp` (`+183/-88`)
       - `src/policy/PerceptionDaemonHost.cpp` (`+22/-4`)
       - `src/policy/ModelRegistry.cpp` (`+1/-1`)
       - `flywheel/dataset_builder.py` (`+304/-43`)
       - `flywheel/cli.py` (`+2/-0`)
     - **3 file test:** `tests/test_v6_u2a_dp_parity.py` (mới, `+405`), `tests/test_shadow_canary_runner.cpp` (`+92`), `tests/test_model_registry_rollout.cpp` (`+15`).
2. **`repo-controller-app` worktree:** `debug_output/HYBRID-AI-V6-RND/v6-u2a-controller-dp-wt`
   - **Nhánh:** `v6/u2a-controller-dp`
   - **Local Commit SHA:** `94ff6577f0dc3676fa8a8a351da15b898182ed9f` (`94ff6577`)
   - **Parent SHA:** `cdbc1383cf15a7882b246d016d725f1b97dec15d` (`v6/u1-app-safety-dataplane`; `repo-controller-app main @ 1ca1671e` giữ `dirty=0`)
   - **Diff (`4 files changed, 307 insertions(+), 7 deletions(-)`):**
     - **3 file sản phẩm (`PROD_DIFF = 53`):**
       - `src/dataplane/SessionEventLogger.cpp` (`+38/-5`)
       - `src/ipc/FlywheelIpcCoordinator.cpp` (`+2/-1`)
       - `src/ipc/ScanToWeldCoordinator.cpp` (`+6/-1`)
     - **1 file test:** `tests/test_v6_u2a_flywheel_parity.cpp` (mới, `+261`).
- **Tổng `PROD_DIFF` gộp 2 repo (`include/ + src/ + flywheel/`):** **`733 <= 800`** dòng (`680 + 53`). `0` dependency ngoài mới.

---

## 2. Tóm Tắt Hạng Mục Đã Đóng (`DP-01..DP-09` + `V6-U1-DEBT-01` #1)

- **`DP-01` & `DP-03` (`flywheel/dataset_builder.py`):** Đọc đa chunk `joint_states.jsonl` + `joint_states.part{k:03d}.jsonl` (siết chuẩn padding `{k:03d}`, kiểm đơn điệu xuyên chunk, bác gap, kiểm chéo `d1_chunk_files` & `d1_chunk_count` trong `dataplane_health.json`); hỗ trợ đủ `3..11` DOF trên cả `joint-state-d1/0.1` (cưỡng chế zero-tail cho cả nhánh không có `q11`) lẫn `joint-state-d1/0.2` của `V6-U1`; xuất đủ `active_joints`, `joint_kind_mask11`, `q0..q10`, `qd0..qd10`, `cmd_q0..cmd_q10`.
- **`DP-02` (`flywheel/dataset_builder.py`):** Suy diễn động `missing_streams` theo file luồng thực tế (`force_d2`, `camera_d4`, `imu_d5`, `audio_d6`, bác symlink).
- **`DP-03` + `DP-05` + `DP-08` (`ShadowCanaryRunner.{hpp,cpp}`, `PerceptionDaemonHost.cpp`, `ScanToWeldCoordinator.cpp`):**
  - Đồng bộ mặc định `budget_ms = 120 ms` khớp `FlywheelIpcCoordinator` & `repo-hmi-studio`.
  - Giữ mở `std::ofstream d9_stream_` bền (flush từng dòng, đóng an toàn trước callback `WithD9Lock` tránh xung đột handle Windows, đóng sạch trong `Stop()`/`Start()`).
  - Truyền & gắn `session_id` đầu-cuối: `ScanToWeldCoordinator::CallPerceptionIpc` tự gắn `session_id` phiên đang mở (không mutate caller); `PerceptionDaemonHost` validate `IsSafePerceptionId` fail-closed và gắn `"session_id"` xuống cả D9 Active lẫn `shadow_canary`.
  - Cách ly hard-timeout: `WaitHub` `wait_until(deadline)` không capture `this`, `in_flight_.reserve(kMaxInFlight)` (`kMaxInFlight = 4`) + `hook` trong `try` + `std::move(st->status)` + RAII `ThrGuard` chống `std::terminate()`, job chậm không chặn hàng đợi kế tiếp, join sạch trên `Stop()`.
- **`DP-04` (`flywheel/dataset_builder.py`, `flywheel/cli.py`):** Giữ mặc định strict `max_sync_skew_ns = 1_000_000` (`adaptive_skew=False`) bảo toàn `100%` test cũ; bổ sung `adaptive_skew=True` (`--adaptive-skew`) xử lý trọn vẹn cả 2 kịch bản disk-shedding thật của `JointStateLogger` (lỗ hổng giữa phiên đã hồi phục `dropped_d1_records > 0` và shedding đuôi kéo dài tới `meta.ended_ts_ns` với `d1_shedding_active == True`, giới hạn `<= 7 ngày`), đồng thời tiếp tục bác fail-closed sự kiện vượt `ended_ts_ns` và timestamp wall-clock.
- **`DP-05` (`flywheel/dataset_builder.py`):** Xuất **`ai_predictions.parquet`** (ZSTD, gắn vào `manifest["artifacts"]`) bảo toàn đủ dữ liệu Active/Canary D9 (`delta_mm`, `delta_deg`, `canary_latency_ms`, `budget_exceeded`, `canary_status`, `ood_energy_score`, ...) kèm lọc `session_id` trên tệp `--d9` dùng chung tránh rò rỉ chéo phiên.
- **`DP-06` (`flywheel/dataset_builder.py`):** Chuẩn hóa `observed_intervention_rate` chỉ chia theo `decision_events` (loại bỏ `canary_shadow_mode_updated`/`model_*` chống pha loãng giả), bổ sung `intervention_rate_per_episode` và `intervention_rate_per_hour`.
- **`DP-07` (`flywheel/dataset_builder.py`):** Giữ trọn `gas_valve_on`, `weave_active`, `weave_amplitude_mm`, `req_current_a`, `req_voltage_v`, `req_wire_feed_mm_min` trong `weld.parquet` (validate strict khi có mặt, fallback an toàn cho fixture tối giản cũ).
- **`DP-09` (`ModelRegistry.cpp`, `FlywheelIpcCoordinator.cpp`):** Cấm ký tự `'|'` trong `model_version` và siết `holdout_rms_mm <= 2.0` đồng nhất 3 phía (`FlywheelIpcCoordinator` ↔ `ModelRegistry` ↔ `model_evaluator.py`).
- **Đóng `V6-U1-DEBT-01` #1 (`SessionEventLogger.cpp`):** `ApplyRetention` chuyển đủ `joint_states.part{k:03d}.jsonl` vào `cold_archive/<session_id>/` (dùng `symlink_status` bác symlink fail-closed, `u8string()`, padding khớp `PartPath`, sort số học, ghi `retention_manifest.jsonl`) và bảo toàn nguyên vẹn `safety_events.jsonl` & `critical_safety.jsonl`.

---

## 3. Bằng Chứng Kiểm Chứng Sau Lần Sửa Cuối (`5a390dc7`, `94ff6577`)

| Hạng mục kiểm chứng | Kết quả | Chi tiết |
|---|---|---|
| **Build MSVC Release `/W4 /WX`** (cả 2 worktree) | **PASS (`0W / 0E`)** | Toàn bộ target `v6-u2a-perception-dp-wt` và 9 target kiểm thử/daemon `v6-u2a-controller-dp-wt`. |
| **`pytest` (`v6-u2a-perception-dp-wt/tests`)** | **`22/22` PASS (`12.80 s`)** | `19/19` test cũ giữ nguyên `0` sửa assertion + `3` tổ hợp mới trong `test_v6_u2a_dp_parity.py` phủ đủ `DP-01..DP-07`, `V6-U1`, Scenario A/B shedding thật & fail-closed matrix. |
| **CTest `v6-u2a-perception-dp-wt`** | **`9/9` PASS (`6.21 s`)** | Gồm `test_shadow_canary_runner` (`2.98 s`: `budget_ms=120`, `session_id`, hard-timeout isolation, `kMaxInFlight=4` saturation) & `test_model_registry_rollout` (`0.45 s`: reject `'|'`). |
| **CTest mục tiêu `v6-u2a-controller-dp-wt`** | **`8/8` PASS (`50.44 s`)** | `test_v6_u2a_flywheel_parity` (`0.36 s`), `test_v6_u1_safety_and_dataplane` (`1.01 s`), `test_b22_canary_autonomy_ipc` (`2.96 s`), `test_continuous_weld_daemon_ipc` (`32.17 s`), `test_dataplane_d1_disk_guard` (`0.25 s`), `test_dataplane_jsonl` (`0.34 s`), `test_flywheel_daemon_ipc` (`3.90 s`), `test_scan_to_weld_ipc` (`9.14 s`). |
| **`./scripts/gate_local.sh --strict`** (Git Bash, Win/MSVC) | **`LOCAL_GATE: PASS`** | `Protected checksums: 9/9 PASS`; `0` token cấm RT/safety; `repo-contracts: 2/2` (`0.07 s`), `repo-core-kernel: 35/35` (`21.52 s`), `repo-hardware: 4/4` (`0.22 s`). |
| **Round-2 Dual Read-Only Subagent Review** | **`2/2 VERDICT: READY`** | `brand-spec-reviewer` (`73761821`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR`); `brand-code-reviewer` (`3972d992`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR`). |
| **Vệ sinh Git & Sibling Repos** | **PASS (`9/9` clean)** | Cả 2 worktree tracked clean @ `5a390dc7` & `94ff6577`; `9/9` code repos chính `dirty=0`; `0` merge `main`, `0` push remote, `0` xóa file. |

---

## 4. Giới Hạn & Nợ Ghi Nhận

- **Giữ nguyên `PENDING_LINUX_HW`:** Kết quả Windows/MSVC không thay thế Linux `PREEMPT_RT` soak (`>= 60 s`) hay `gcovr` coverage thật.
- **`DEBT.md` cập nhật:** Đóng mục #1 của `V6-U1-DEBT-01` (`SessionEventLogger::ApplyRetention`), và ghi `V6-U2A-DEBT-01` (P3, phi-chặn) cho 3 đường D9 ngoài Files Allowed (`CurvedGrooveMultiPassExtractor.cpp`, `PostWeldBeadInspector.cpp`, `SeamTrackingIpcCoordinator.cpp`) + lưu ý ngữ nghĩa union của `missing_streams` qua đa phiên.
- **Bước kế tiếp:** Triển khai **`Unit V6-U2B`** (`R2`, 100% trong `repo-perception-ai` trên worktree nối tiếp `v6/u2a-perception-dp @ 5a390dc7`): xây `flywheel/lerobot_converter.py` (`LeRobotDataset v3.0`, ZSTD Parquet, `meta/info.json`, `meta/stats.json` `q01..q99`, `ffv1 gray12le [0.15, 2.50] m` + `libx264 yuv420p` qua `imageio_ffmpeg`, bộ lọc 4 tầng) + `evaluate_lerobot_dataset_gate` trong `flywheel/model_evaluator.py`, hoàn tất **Wave 1**.
