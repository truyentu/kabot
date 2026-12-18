# Checkpoint: Unit V6-U7B (`V6-U7B-DP3-MIT-CLOUD-GPU-TRAIN-AND-SHADOW-CANARY-EVAL`) + Part 1 Post-Merge `V6-U7A`

- **Trạng thái:** `COMMITTED_LOCAL_READY` *(Part 1 hợp nhất `--no-ff` `V6-U7A` [`acaaa5d1`] -> `repo-perception-ai main @ 9ccb2926f150be3da31a02fa6f50e96baefe8e32` & xác minh `44/44` pytest root `0` skip `LEAKED_DAEMONS=0` ĐÃ HOÀN TẤT; Part 2 `Unit V6-U7B` (`R2`) ĐÃ COMMIT LOCAL SẠCH tại `v6/u7b-dp3-mit-eval @ 2644091a4b2b919e531cbcf73546c1a34c31f014`, parent `9ccb2926f150be3da31a02fa6f50e96baefe8e32`, `TOTAL_PROD_DIFF = 793 <= 800`, Round-2 Dual Read-Only Review **`2/2 VERDICT: READY` (`0 BLOCKER / 0 MAJOR / 0 MINOR`)**, hậu-commit `49/49` pytest PASS `0` skip `LEAKED_DAEMONS=0`, `./scripts/gate_local.sh --strict` PASS `9/9` checksums, `9/9` root code repos `dirty = 0`, `0` merge `main` cho `V6-U7B`, `0` push remote, giữ nguyên **`PENDING_LINUX_HW`**)*
- **Ngày hoàn tất:** 2026-12-09
- **Risk Tier:** `R2` (Antigravity V4 `AGENTS.md` #11–#14)
- **Tài liệu liên quan:** [V6-U7B.md](V6-U7B.md), [V6-U7A-checkpoint.md](V6-U7A-checkpoint.md), [HYBRID-AI-V6-RND-MASTER-PLAN.md](HYBRID-AI-V6-RND-MASTER-PLAN.md), [ADR-011](../../repo-docs/decisions/ADR-011-hybrid-vla-rnd-bridge-and-flywheel-v3.md), [abi_vla_v1.h](../../repo-contracts/include/robotcontracts/abi_vla_v1.h)

---

## 1. Part 1 — Hợp Nhất `--no-ff` `V6-U7A` (`R2`) Vào `repo-perception-ai main`

- **Merge `--no-ff` sạch tại root:**
  - `repo-perception-ai main`: merge `v6/u7a-maniskill3-bridge @ acaaa5d104adab4826fe7d0827b1e6ce6d75b6bb` -> **`9ccb2926f150be3da31a02fa6f50e96baefe8e32`** (parents `759c6396 acaaa5d1`, `9 files changed, 1666 insertions(+)`, `0` xóa file, `0` push remote, `dirty = 0`).
- **Xác minh hậu hợp nhất trên root:**
  - `pytest -q repo-perception-ai/tests` trên `9ccb2926`: **`44 passed, 0 skipped, 0 failed` (`95.46 s`, `LEAKED_DAEMONS=0`)**.

---

## 2. Part 2 — Commit & Diff `Unit V6-U7B` (`R2`)

- **Worktree:** `debug_output/HYBRID-AI-V6-RND/v6-u7b-dp3-mit-wt` (`dirty = 0`)
- **Nhánh:** `v6/u7b-dp3-mit-eval`
- **Local Commit:** **`2644091a4b2b919e531cbcf73546c1a34c31f014`**
- **Parent:** `9ccb2926f150be3da31a02fa6f50e96baefe8e32` (`repo-perception-ai main`)
- **Subject:** `V6-U7B: Add DP3 (MIT) LeRobot v3 adapter, complete ManiSkill3 Vulkan/PhysX sensors & pin Cloud GPU runner (R2)`
- **Ngân sách `PROD_DIFF` (`793 <= 800` dòng trên 5 product files; `git diff --cached --check` `RC=0`; thuần LF trên đĩa & Git blob):**
  - `sim/maniskill3_grc_pickplace.py` (`+196/-33 = 229`): đóng **`V6-U7A-DEBT-01 #1`** — hoàn thiện nhánh `--backend maniskill3`: ánh sáng + 2 camera Vulkan thật (`wrist` có offset ngoài `compute_wrist_camera_extrinsics` không tự che khuất bởi link cổ tay trên cả 6R & 7R, `front`) đọc `Color` + `Position` (OpenGL `-z` -> `uint16` mm `[0.15, 2.50]` m + `get_model_matrix()` -> cropped world XYZ `0`-color dùng chung helper tất định `sample_cropped_xyz_fg_bg` `75% FG / 25% BG`), PD joint drive (`set_drive_property`/`set_drive_target`/`set_drive_velocity_target`) + `set_qvel(0)` + `_zero_actor_vel` hỗ trợ SAPIEN 3 ECS `PhysxRigidDynamicComponent` (bỏ qua `kinematic=True`) + re-sync hậu-substep trước Vulkan `update_render()`, khử xuyên thấu va chạm hình học (`_GRASP_DZ=0.058`, độ đóng ngón `0.003` khi `grasped=True` khớp khối `60 mm`, khay `table_z + 0.040`, chỉnh `ndof_cobot_7r` `seed_deg = [0, 17.5, 0, 74.7, 0, 87.8, 0]` tránh xuyên bàn/phôi), cảm biến lực/mô-men tiếp xúc PhysX thật `scene.get_contacts()` lọc riêng link đầu công cụ (`flange_link`, `tcp_link`, `gripper_*` + `steel_workpiece` chỉ khi `grasped=True`, loại bỏ contact nền/nội tiếp xúc & không đọc tồn dư trên `reset()`), và kiểm biên `0 < dt_s <= 1.0`.
  - `training/__init__.py` (`+4`): khởi tạo và export sạch API package `training`.
  - `training/dp3_grc_adapter.py` (`+446`): adapter huấn luyện, suy luận và đánh giá cho **DP3 (`MIT`, cropped XYZ point cloud `0` màu, `use_pc_color=False`)**:
    - `load_lerobot_v3_dp3_dataset`: nạp fail-closed `LeRobotDataset v3.0` (chống symlink/NTFS junction, kiểm SHA-256 mọi artifact lõi + video depth lossless `ffv1 gray12le` `.mkv`, chặn tuyệt đối `quarantine` / `quarantine_leak_in_clean_split` / `safety_verdict >= 2`, giải mã depth -> world/wrist cropped XYZ dùng chung `sample_cropped_xyz_fg_bg`).
    - `audit_dp3_mit_repo`: kiểm fail-closed commit ghim `47385d9d6f5bde3f2ebdf2400ecb8261cc9e6b97`, `git diff --quiet HEAD`, `MIT License` (bác `agpl`/`non-commercial`), và `_no_symlink` trên cả `.git`.
    - `train_dp3_policy` / `load_dp3_policy` / `Dp3GrcPolicy`: 2 backend chung hợp đồng checkpoint & `policy_sha256` (`dp3-mit-torch` gọi `model.set_normalizer(norm)` trước `model.to(dev)` và `model.to(dev)` sau `load_state_dict`, `torch.load(..., weights_only=True)`, bắt `horizon` chẵn `>= 2`, fail-closed `ImportError` khi thiếu `torch`/`diffusers` trên Máy 1; `smoke-knn` clean-room NumPy dùng `np.unique(ep_ids)`, bỏ `assert` an toàn `python -O`, ghi nguyên tử `_atomic_write_file` có dọn `.tmp`).
    - `compute_energy_score_joint` & `build_shadow_policy_d9_payload`: tính HIL-UMI Eq. 4–6 bằng cộng tuần tự `SortedSum` + scaled L2 đạt **0-ULP bit-exact (`diff == 0.0`)** so với `robotperception_daemon.exe` (`PolicyCanaryScorer.cpp`), khớp `kMaxJointAbs = 1e9`, chặn `bool`/nested-bool, kiểm giới hạn dây `<= 262_144 B` trên toàn envelope JSON.
    - `evaluate_dp3_digital_twin` & `run_dp3_live_bridge_eval` + CLI (`train` / `eval-sim` / `eval-bridge`): đánh giá Digital Twin Gate; đánh giá sống 2-daemon `SHADOW_CANARY` (`0` PUSH, `sync_controller_d1=True`, đo `q_delta_max` trên mọi chu kỳ qua `_obs_q` chống nuốt `NaN`) và `ACTIVE_LEAF_SKILL` (yêu cầu `operator_confirmed=True` & `obs_pc_provider is not None`, OOD fail-closed gate + đẩy `push_action_chunk` **trước** `submit_shadow_d9(..., sync_controller_d1=False)` bảo vệ `obs_ts_ns`/`lease_ns` qua WAN/SSH tunnel, hỗ trợ `--vla-pub-bind` & `--vla-pull-bind` qua `arm_extra_payload`).
  - `training/run_v6_u7b_gpu.sh` (`+90/-21 = 111`, thuần LF) & `training/requirements-gpu.txt` (`+3/-0 = 3`, thuần LF): đóng **`V6-U7A-DEBT-01 #3`** — ghim cứng `DP3_COMMIT_SHA="47385d9d6f5bde3f2ebdf2400ecb8261cc9e6b97"` (`git fetch --depth 1` + kiểm `HEAD` + `git diff --quiet HEAD` + `MIT License`), nối trọn pipeline `URDF -> Oracle (seed=42) -> LeRobot v3 -> DP3 train -> Digital Twin Gate (holdout seed=1042) -> Live SHADOW_CANARY / ACTIVE_LEAF_SKILL`, hỗ trợ `GRC_EVAL_BRIDGE_ONLY=1` + `GRC_VLA_PUB_BIND` / `GRC_VLA_PULL_BIND`, và bổ sung `torchvision`, `termcolor`, `zarr<3.0.0` (`100%` `MIT`/`Apache-2.0`/`BSD`, `0` vendor/weights/`AGPL`/`CC BY-NC`).
  - *(Ngoài trần `PROD_DIFF`)* `tests/test_v6_u7b_dp3_mit_and_maniskill3.py` (`+1170`): phủ đủ SAPIEN 3 Vulkan/PhysX/PD-drive/ECS/post-step re-sync/zero-penetration/FG-BG parity + `evaluate_dp3_digital_twin(..., sim_backend="maniskill3")` + `7R` zero-penetration, `LeRobot v3.0` quarantine/tamper/0-color/0-ULP Energy Score C++ live parity, `smoke-knn` holdout `seed=1042` & mocked CUDA `dp3-mit-torch`, Live 2-Daemon `SHADOW_CANARY` + `ACTIVE_LEAF_SKILL` + CLI `--vla-pub-bind`/`--vla-pull-bind` + push-before-D9 spy, `mklink /J` NTFS junction, và `bash -n` + `13/13` preflight + mocked `BRIDGE_ONLY=0/1` dry run.

---

## 3. Dual Independent Read-Only Review (`AGENTS.md` #12)

- **Round 1 (`NOT_READY` — `0 BLOCKER`, `4` `MAJOR` hợp nhất từ 2 reviewer độc lập):**
  - `brand-spec-reviewer` (`a09aec8c`): `0 BLOCKER / 2 MAJOR / 4 MINOR` (`MAJOR-1` thiếu `--vla-pub-bind`/`--vla-pull-bind` cho SSH tunnel/Tailscale; `MAJOR-2` lệch phân phối lấy mẫu point cloud `75% FG / 25% BG` vs uniform trên `maniskill3 eval-sim`).
  - `brand-code-reviewer` (`84b0dca2`): `0 BLOCKER / 4 MAJOR / 5 MINOR` (`MAJOR-1` thiếu PD drive + post-step re-sync + xuyên thấu 30–38 mm trên SAPIEN 3/PhysX 5; `MAJOR-2` trùng Spec `MAJOR-2`; `MAJOR-3` trùng Spec `MAJOR-1`; `MAJOR-4` gọi đồng bộ `submit_shadow_d9` trước `push_action_chunk` trong `ACTIVE_LEAF_SKILL` dễ làm hết hạn `obs_ts_ns`/`lease_ns` qua WAN).
- **Round 2 (sau khi đóng toàn bộ `4 MAJOR`, `MINOR-1..5` + 3 điểm hardening tự phát hiện: SAPIEN 3 ECS `_zero_actor_vel`, `7R` `seed_deg` chống xuyên bàn/phôi, và fail-closed `bool`/`.npz`/`python -O`/hậu-vòng `NaN`):**
  - `brand-spec-reviewer` (`a09aec8c`): **`VERDICT: READY`** (**`0 BLOCKER / 0 MAJOR / 0 MINOR`**).
  - `brand-code-reviewer` (`84b0dca2`): **`VERDICT: READY`** (**`0 BLOCKER / 0 MAJOR / 0 MINOR`**).

---

## 4. Bằng Chứng Kiểm Chứng Hậu-Commit (`2644091a`)

- **Full Worktree Pytest (`pytest -q debug_output/HYBRID-AI-V6-RND/v6-u7b-dp3-mit-wt/tests`):** **`49 passed, 0 skipped, 0 failed` (`169.24 s`, `PYTEST_RC=0`, `LEAKED_DAEMONS=0`)** — gồm trọn vẹn `44/44` test `V6-U7A` & cũ (`0` sửa đổi) + `5/5` cụm test toàn diện `V6-U7B` (Live 2-Daemon `SHADOW_CANARY` D9 0-ULP + `ACTIVE_LEAF_SKILL` `reject_ticks == 0` + CLI bind/override).
- **Bash Syntax, LF & Preflight (`training/run_v6_u7b_gpu.sh`, `training/requirements-gpu.txt`):** `bash -n` **`RC=0`**, `disk_crlf=False` & `blob_crlf=False` trên cả 2 file, `13/13` preflight + mocked `BRIDGE_ONLY=0/1` dry run PASS.
- **Strict Local Gate (`./scripts/gate_local.sh --strict`, Git Bash Windows/MSVC Release):** **`LOCAL_GATE: PASS (Windows results do not certify Linux RT/coverage)`** (`GATE_RC=0`, `Protected checksums: 9/9 PASS`, `0` token cấm RT/safety, `repo-contracts: 4/4 [0.11 s]`, `repo-core-kernel: 42/42 [21.01 s]`, `repo-hardware: 8/8 [2.92 s]`).
- **Trạng thái repo & ổ đĩa:** `9/9` root code repos **`dirty = 0`** (`repo-contracts 6be4158`, `repo-hardware fb76110`, `repo-core-kernel 23fb54b`, `repo-controller-app a32aff3`, `repo-perception-ai 9ccb292`, `repo-hmi 0ea5600`, `repo-hmi-kuka 545c8ef`, `repo-hmi-cobot f1d363b`, `repo-hmi-studio 671b787`); worktree `v6-u7b-dp3-mit-wt` **`dirty = 0`** (`HEAD = 2644091a`); `0` merge `main` cho `V6-U7B`; `0` push remote; `E:` trống **`3.22 GB`**; giữ nguyên **`PENDING_LINUX_HW`**.

---

## 5. Kịch Bản Cloud Linux GPU, Đóng Nợ & Bước Tiếp Theo (`V6-U8` `R3`)

- **Đóng nợ:** Đóng **`V6-U7A-DEBT-01 #1` và `#3`** (cập nhật `DEBT.md` sang `PARTIALLY_CLOSED_IN_V6_U7B`); giữ nguyên `V6-U7A-DEBT-01 #2` (cột gripper riêng trong `LeRobotDataset v3.0`) và `#4` OPEN đúng Scope OUT; `0` nợ mới phát sinh trong `V6-U7B`.
- **Thực nghiệm Cloud Linux GPU (Máy 2 `1× RTX 4090 / A10G` ↔ Máy 1 Windows):** Chạy trực tiếp theo 3 bước (Offline train/gate -> Live `SHADOW_CANARY` -> Live `ACTIVE_LEAF_SKILL`) với SSH tunnel hoặc Tailscale + `GRC_VLA_PUB_BIND` / `GRC_VLA_PULL_BIND` tại [V6-U7B.md §3](V6-U7B.md#L40-L87). *(Ghi chú giới hạn: nhánh CUDA `dp3-mit-torch` và SAPIEN 3 Vulkan/PhysX thật mới xác minh qua stub/mock trên Máy 1, chưa chạy thực tế trên GPU Linux hay Linux `PREEMPT_RT` — giữ `PENDING_LINUX_HW`.)*
- **Đề xuất Scope Fence tiếp theo (`Unit V6-U8` `R3` — `SmolVLA 450M` + Force Clean-Room + `RTC`):** Xem bảng đủ 9 mục `AGENTS.md` #10 tại [V6-U7B.md §4](V6-U7B.md#L91-L103) (chờ chủ dự án duyệt merge `--no-ff` `V6-U7B` và duyệt Scope Fence `V6-U8` ở New Thread).
