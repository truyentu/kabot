# Plan: Unit V6-U2B (`V6-U2B-LEROBOT-V3-CONVERTER-AND-DATASET-GATE`)

- **Trạng thái:** COMMITTED_LOCAL_READY (`v6/u2b-lerobot-v3 @ c1415ed172cc40614d495cb584df03ae8aa4ddc0`, `PROD_DIFF=779<=800`, `28/28` pytest, `9/9` CTest, `gate_local.sh --strict` PASS, Round-2 Dual Review `2/2 READY`; xem `docs/plans/V6-U2B-checkpoint.md`)
- **Risk Tier:** `R2` (Offline Data Flywheel converter & dataset evaluator — `0` chạm RT/Shield/contracts)
- **Worktree / Nhánh đích:** `debug_output/HYBRID-AI-V6-RND/v6-u2b-lerobot-v3-wt`, nhánh `v6/u2b-lerobot-v3`, parent `v6/u2a-perception-dp @ 5a390dc79ff54b879cc2cdf7e9c776d6ee853dfd` (`0` sửa `repo-perception-ai main @ 18544f2d`, `0` sửa 8 sibling code repo còn lại).
- **Trần diff:** `PROD_DIFF <= 800` dòng thêm+xóa trên `repo-perception-ai/flywheel/` (`0` cài thêm pip package — dùng `pyarrow`, `numpy`, `PIL`, `imageio_ffmpeg` sẵn có).

## 1. Phạm Vi File Được Phép
- `flywheel/lerobot_converter.py` (mới): bộ chuyển đổi GRC `D1..D10` → `LeRobotDataset v3.0`.
- `flywheel/model_evaluator.py`: bổ sung `evaluate_lerobot_dataset_gate(...)`.
- `flywheel/cli.py`: bổ sung subcommand `export-lerobot-v3` (hỗ trợ tùy chọn `--gate-report`).
- `flywheel/__init__.py`: export các hàm public mới.
- `tests/test_lerobot_converter_v3.py` (mới): bộ pytest kiểm chứng đầy đủ.
- Hồ sơ quản trị: `docs/plans/V6-U2B.md`, `docs/plans/V6-U2B-checkpoint.md`, cập nhật `HYBRID-AI-V6-RND-MASTER-PLAN.md`, `CURRENT_STATE.md`, `DEBT.md`.

## 2. Thiết Kế Kỹ Thuật Cốt Lõi
1. **Đọc phiên GRC (tái sử dụng validator đã kiểm duyệt từ `dataset_builder.py`):**
   - Đọc đa chunk `joint_states.jsonl` + `joint_states.part{k:03d}.jsonl` (`0.1` & `0.2`, `3..11` DOF SI theo `ADR-009`), kiểm chéo `dataplane_health.json`, khóa đồng nhất `(active_joints, joint_kind_mask11)` trong cùng 1 dataset.
   - Đọc `D3` (`weld_process.jsonl`), `D7` (`operator_events.jsonl`), `D8` (`ui_events.jsonl`), `D9` (`ai_predictions.jsonl` + `--d9` lọc `session_id`), `D10` (`safety_events.jsonl`).
   - Đọc tùy chọn `D2` (`wrench_ft.parquet` hoặc `force_d2.jsonl` schema `ft-wrench-d2/0.1`, fail-closed nếu mơ hồ cả 2 hoặc symlink/non-finite).
   - Đọc tùy chọn `D4` (`camera_d4_manifest.jsonl` schema `camera-d4/0.1` trỏ tới PNG/NPY RGB & `16UC1` depth nằm trong sandbox phiên; fail-closed rõ ràng khi gặp `camera.mcap` mà không có `mcap_reader` hoặc manifest; lưu `raw_mcap_sha256` nếu đi kèm `camera.mcap`).
2. **Resample, Latency Matching, Action & Information Hiding:**
   - `fps` mục tiêu ∈ `{15, 30, 50}` (mặc định `30 Hz`); cắt biên sub-episode tại khoảng trống disk-shedding (`adaptive_skew=True`).
   - Latency Matching (`camera_latency_ms`, `action_latency_ms`), `action_mode ∈ {"absolute", "relative"}`.
   - Tách cứng `observation.joint_vel` (`float32[N]`) và `observation.weld_state` (`float32[8]`) khỏi `observation.state` (`float32[N]` chỉ chứa `q`).
3. **Bộ lọc 4 tầng:**
   - Tầng 1 (Safety Quarantine): D10 / D1 `safety_verdict >= 2` → `episode_tier="quarantine_safety"`, `split="quarantine"` (D8 `REJECT_DEFECT` → `quarantine_defect`, tách khỏi `splits.train`).
   - Tầng 2 (Force-Aware No-Op): bỏ bước đứng yên (`||q_{t+1}-q_t||_inf < 1e-4` & không đổi `arc/gas/weave`), **miễn trừ** khi `||F_tcp||_2 > F_contact` (`3.0 N`).
   - Tầng 3 (Force Anomaly): loại vào `quarantine_force_anomaly` khi D2 có `SATURATED|OVERLOAD|FAULT` (hoặc bit lỗi) hoặc `std(||F_tcp||_2)` / thời lượng vượt `> 3σ` so với phân phối chuyên gia (robust MAD + LOO tránh che khuất mẫu nhỏ).
   - Tầng 4 (Deterministic Split & Stats): sắp xếp episode theo `(split_order, session_id, seg_idx)` để `meta/info.json["splits"]` là lát cắt `"start:end"` chuẩn `LeRobot v3.0`, SHA-256 70/15/15 theo `session_id`; `meta/stats.json` tính trên mẫu sạch (`non_quarantine`) đủ 10 khóa `min/max/mean/std/count/q01/q10/q50/q90/q99`.
4. **Xuất cây `LeRobotDataset v3.0` nguyên tử (`*.tmp -> replace`) & Mã hóa Video thật:**
   - `meta/info.json`, `meta/stats.json`, `meta/tasks.parquet`, `meta/episodes/chunk-000/file-000.parquet`, `data/chunk-000/file-000.parquet` (ZSTD), `dataset_provenance.json`.
   - Video RGB (`libx264 yuv420p` `.mp4`) & Depth (`ffv1 -level 3 gray12le` lossless `.mkv` với lượng tử log `[0.15, 2.50] m`, code `0 = invalid`, bước lượng tử `~0.3436 mm @ 0.5 m`, sai số tối đa `<= 0.172 mm`) qua `imageio_ffmpeg`.
5. **Dataset Gate (`evaluate_lerobot_dataset_gate`):**
   - Kiểm tra SHA-256 mọi artifact, finiteness Parquet, Information Hiding, `q01..q99` đơn điệu, `0` rò rỉ quarantine vào `splits.train`, tỷ lệ can thiệp, tỷ lệ quarantine, và OOD Energy Score trigger rate.

## 3. Tiêu Chí Nghiệm Thu (`R2`)
1. `PROD_DIFF <= 800` dòng trên `flywheel/`; `0` pip install mới; `0` sửa 9 file niêm phong.
2. `pytest` 100% PASS (toàn bộ 22 test cũ + suite mới `test_lerobot_converter_v3.py`), `repo-perception-ai` CTest `9/9` PASS, `./scripts/gate_local.sh --strict` PASS (`9/9` checksums, `100%` CTest).
3. Dual Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`) đạt `2/2 VERDICT: READY` (`0 BLOCKER / 0 MAJOR`) sau lần sửa cuối.
4. Local commit sạch trên `v6/u2b-lerobot-v3`, `9/9` code repos chính `dirty=0`, cập nhật `V6-U2B-checkpoint.md`, `HYBRID-AI-V6-RND-MASTER-PLAN.md`, `CURRENT_STATE.md`, `DEBT.md`.
