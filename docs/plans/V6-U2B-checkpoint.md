# Checkpoint Unit V6-U2B (`V6-U2B-LEROBOT-V3-CONVERTER-AND-DATASET-GATE`)

- **Trạng thái:** `COMMITTED_LOCAL_READY` — **HOÀN TẤT WAVE 1 (`V6-U0` + `V6-U1` + `V6-U2A` + `V6-U2B`)** (`0` merge `main`, `0` push remote; giữ nguyên `PENDING_LINUX_HW`)
- **Ngày hoàn tất:** 2026-12-07
- **Risk Tier:** `R2` (Offline Data Flywheel converter & dataset gate — Antigravity V4 `AGENTS.md` #11–#14)
- **Kế hoạch liên quan:** [HYBRID-AI-V6-RND-MASTER-PLAN.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/plans/HYBRID-AI-V6-RND-MASTER-PLAN.md), [V6-U2B.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/plans/V6-U2B.md), [V6-U2A-checkpoint.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/plans/V6-U2A-checkpoint.md), [ADR-011-hybrid-vla-rnd-bridge-and-flywheel-v3.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/repo-docs/decisions/ADR-011-hybrid-vla-rnd-bridge-and-flywheel-v3.md)

---

## 1. Thông Tin Git & Phạm Vi `V6-U2B` (`1` Repo, `PROD_DIFF = 779 <= 800`)

- **Worktree:** `debug_output/HYBRID-AI-V6-RND/v6-u2b-lerobot-v3-wt`
- **Nhánh:** `v6/u2b-lerobot-v3`
- **Local Commit SHA:** `c1415ed172cc40614d495cb584df03ae8aa4ddc0` (`c1415ed1`)
- **Parent SHA:** `5a390dc79ff54b879cc2cdf7e9c776d6ee853dfd` (`v6/u2a-perception-dp`; `repo-perception-ai main @ 18544f2d` giữ `dirty=0`; `8/8` sibling code repo còn lại giữ `dirty=0`)
- **Diff (`5 files changed, 1484 insertions(+), 2 deletions(-)`):**
  - **4 file sản phẩm (`PROD_DIFF = 779 <= 800` trên `flywheel/`):**
    - `flywheel/lerobot_converter.py` (mới, `+574 / -0`)
    - `flywheel/model_evaluator.py` (`+157 / -0`)
    - `flywheel/cli.py` (`+33 / -1`)
    - `flywheel/__init__.py` (`+13 / -1`)
  - **1 file test:** `tests/test_lerobot_converter_v3.py` (mới, `+707 / -0`).
- **Phụ thuộc:** `0` cài thêm pip package (sử dụng `pyarrow`, `numpy`, `PIL`, `imageio_ffmpeg` sẵn có).

---

## 2. Tóm Tắt Hạng Mục Đã Hoàn Thành

1. **Bộ chuyển đổi `LeRobotDataset v3.0` (`flywheel/lerobot_converter.py`):**
   - Đọc phiên GRC đa chunk `joint_states.jsonl` + `joint_states.part{k:03d}.jsonl` (cả `joint-state-d1/0.1` & `0.2`, `3..11`-DOF SI theo `ADR-009`), kiểm chéo `dataplane_health.json`, khóa đồng nhất `(active_joints, joint_kind_mask11)` và đồng nhất modality `D2`/`D4` xuyên phiên.
   - Đọc đầy đủ `D3` (`weld_process.jsonl`), `D7..D10`, `--d9` lọc theo `session_id` + kiểm skew, tùy chọn `D2` (`force_d2.jsonl` / `wrench_ft.parquet` schema `ft-wrench-d2/0.1`, bác mơ hồ/symlink/kiểu không phải số/mảng rỗng), tùy chọn `D4` (`camera_d4_manifest.jsonl` PNG/NPY RGB & `16UC1` depth qua sandbox `_sandbox_dataset_file` chống `..`/symlink/escape + fail-closed `mcap_decoder_unavailable` khi chỉ có `camera.mcap`, hỗ trợ tiêm `mcap_reader` chuẩn `depth_scale_m` & lưu `raw_mcap_sha256`).
   - Resample `15/30/50 Hz` (mặc định `30 Hz`), tách đoạn sub-episode tại lỗ hổng disk-shedding (fail-closed nếu có lỗ hổng khi `adaptive_skew=False`), **Latency Matching** (`camera_latency_ms`, `action_latency_ms`), **Relative Action (UMI) / Absolute Joint Target**, và cưỡng chế **Information Hiding** (tách cứng `observation.joint_vel` & `observation.weld_state` khỏi `observation.state`).
   - **Bộ lọc 4 tầng:** (1) Safety Quarantine (`D10`, `D1 safety_verdict >= 2` → `quarantine_safety`; `D8 any(REJECT_DEFECT)` → `quarantine_defect`, tách khỏi `splits.train` & `meta/stats.json`); (2) Force-Aware No-Op (miễn trừ giữ lại khi `||F_tcp||_2 > F_contact = 3.0 N`); (3) Force Anomaly (`FT_STATUS_*` / `SATURATED|OVERLOAD|FAULT` / `status_flags != 0` và robust MAD + LOO `> 3σ` trên `force_std` & `duration_s`); (4) Sắp xếp tất định theo `(split, session_id, seg_idx)` tạo lát cắt chuẩn LeRobot v3 `"start:end"`, SHA-256 70/15/15 theo `session_id`, `meta/stats.json` đủ 10 khóa `min/max/mean/std/count/q01/q10/q50/q90/q99` tính trên mẫu sạch `non_quarantine`.
   - **Xuất cây nguyên tử (`*.tmp -> replace`) + rollback sạch** và mã hóa video thật qua `imageio_ffmpeg`: RGB `libx264 yuv420p` (`.mp4`) và Depth lossless `ffv1 -level 3 gray12le` (`.mkv`, explicit `<u2`, lượng tử log `[0.15, 2.50] m`, code `0 = invalid`, bước lượng tử thực đo `~0.3436 mm @ 0.5 m`, sai số tối đa `<= 0.172 mm`).
2. **Dataset Gate & CLI (`flywheel/model_evaluator.py`, `flywheel/cli.py`, `flywheel/__init__.py`):**
   - Bổ sung `evaluate_lerobot_dataset_gate(...)` kiểm tra toàn vẹn SHA-256 khóa đúng đường dẫn chuẩn cho 5 artifact lõi và mọi feature `dtype == "video"` (qua sandbox `_sandbox_dataset_file`), finiteness trên toàn bộ cột lõi + `observation.wrench`/`wrench_history` (an toàn không crash `NaN`/`Inf` trên `ood_energy_score`), Information Hiding (`information_hiding_enforced` + bề rộng cột Parquet thực), tính đơn điệu `min <= q01..q99 <= max` & `count > 0` / `std >= 0`, cô lập tuyệt đối quarantine & độ phủ đủ trên mọi split `train`/`val`/`test`/`quarantine` + `safety_verdict < 2`, cùng ngưỡng tỷ lệ can thiệp, tỷ lệ quarantine và OOD Energy Score trigger rate.
   - Bổ sung lệnh CLI `export-lerobot-v3` (hỗ trợ tùy chọn `--gate-report`) và export public API trên `flywheel/__init__.py`.

---

## 3. Bằng Chứng Kiểm Chứng Hậu Sửa Cuối (`c1415ed1`)

| Hạng mục kiểm chứng | Kết quả | Chi tiết |
|---|---|---|
| **`PROD_DIFF` trên `flywheel/`** | **`779 <= 800` PASS** | `lerobot_converter.py` `574`, `model_evaluator.py` `157`, `cli.py` `34`, `__init__.py` `14`. |
| **`pytest` (`v6-u2b-lerobot-v3-wt/tests`)** | **`28/28` PASS (`25.83 s`)** | `22/22` test cũ giữ nguyên `0` sửa assertion + `6` tổ hợp mới trong `test_lerobot_converter_v3.py` (gồm roundtrip video thật `ffv1 gray12le` `.mkv` bit-exact & `libx264` `.mp4`, sai số depth `<= 0.18 mm @ 0.5 m`, 11-DOF SI, 4-stage filter, CLI, và toàn bộ hồi quy Round-1 `MAJOR-1..5` & `MINOR-1..9`). |
| **MSVC Release `/W4 /WX` & CTest (`v6-u2b-lerobot-v3-wt`)** | **`0W/0E`, `9/9` PASS (`4.19 s`)** | Build sạch toàn bộ target C++ perception & pass `9/9` CTest. |
| **`./scripts/gate_local.sh --strict`** (Git Bash, Win/MSVC) | **`LOCAL_GATE: PASS`** | `Protected checksums: 9/9 PASS`; `0` token cấm RT/safety; `repo-contracts: 2/2` (`0.07 s`), `repo-core-kernel: 35/35` (`14.95 s`), `repo-hardware: 4/4` (`0.16 s`). *(Ghi nhận trung thực: lượt chạy đầu gặp 1 jitter Non-RT Windows trên `test_boundary_s_and_lookahead` không chạm; chạy lại sạch 100% PASS.)* |
| **Round-2 Dual Read-Only Subagent Review (`R2`)** | **`2/2 VERDICT: READY`** | `brand-spec-reviewer` (`d14380f2`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 1 MINOR`); `brand-code-reviewer` (`c429d228`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 1 MINOR`). |
| **Vệ sinh Git & Sibling Repos** | **PASS (`9/9` clean)** | Worktree `v6-u2b-lerobot-v3-wt` tracked clean @ `c1415ed1`; `9/9` code repos chính `dirty=0`; `0` merge `main`, `0` push remote, `0` xóa file. |

---

## 4. Wave 1 Stop/Go Gate & Giới Hạn Còn Lại

- **Wave 1 Stop/Go Gate (`V6-U0` + `V6-U1` + `V6-U2A` + `V6-U2B`): ĐẠT ĐỦ ĐIỀU KIỆN `GO` SANG WAVE 2 (`V6-U3`)** trên mặt bằng kỹ thuật Windows/MSVC + Python:
  - `V6-U0`: `ADR-011` `Accepted`, `DATA_MODEL.md#L287` đã đính chính `Force-GELLO`.
  - `V6-U1` (`v6/u1-app-safety-dataplane @ cdbc1383`) → `V6-U2A` (`v6/u2a-controller-dp @ 94ff6577`): chuỗi `repo-controller-app` sạch, `2/2 READY`.
  - `V6-U2A` (`v6/u2a-perception-dp @ 5a390dc7`) → `V6-U2B` (`v6/u2b-lerobot-v3 @ c1415ed1`): chuỗi `repo-perception-ai` sạch, `2/2 READY`.
- **Giới hạn & nợ ghi nhận:**
  - Giữ nguyên **`PENDING_LINUX_HW`** (chưa có Linux `PREEMPT_RT` soak `>= 60 s` hay `gcovr` coverage thật; chưa có `mcap` / `lerobot` GPU runtime trên máy Windows).
  - Toàn bộ commit Wave 1 hiện nằm trên các nhánh worktree cục bộ (`0` merge `main`, `0` push remote).
  - Ghi nhận `V6-U2B-DEBT-01` (P3, phi-chặn) tại `DEBT.md` cho `MINOR-R2-1` (`_ensure_parent` yêu cầu `output_dir.parent` đã tồn tại).
