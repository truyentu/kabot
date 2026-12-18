# Kế Hoạch Triển Khai Unit V6-U7B (`V6-U7B-DP3-MIT-CLOUD-GPU-TRAIN-AND-SHADOW-CANARY-EVAL`)

- **Trạng thái:** `COMMITTED_LOCAL_READY` *(Part 1 hợp nhất `--no-ff` `V6-U7A` [`acaaa5d1`] -> `repo-perception-ai main @ 9ccb2926f150be3da31a02fa6f50e96baefe8e32` & xác minh `44/44` pytest root `0` skip `LEAKED_DAEMONS=0` ĐÃ HOÀN TẤT; Part 2 `Unit V6-U7B` (`R2`) ĐÃ COMMIT LOCAL SẠCH tại `v6/u7b-dp3-mit-eval @ 2644091a4b2b919e531cbcf73546c1a34c31f014` [parent `9ccb2926f150be3da31a02fa6f50e96baefe8e32`, worktree `debug_output/HYBRID-AI-V6-RND/v6-u7b-dp3-mit-wt` `dirty = 0`], `TOTAL_PROD_DIFF = 793 <= 800`, Round-2 Dual Read-Only Review **`2/2 VERDICT: READY`** [`brand-spec-reviewer` `a09aec8c` `0/0/0` & `brand-code-reviewer` `84b0dca2` `0/0/0`], hậu-commit `49/49` pytest PASS [`169.24 s`, `0` skip, `LEAKED_DAEMONS=0`], `bash -n` + `13/13` preflight PASS, `./scripts/gate_local.sh --strict` PASS `9/9` checksums, `9/9` root code repos `dirty = 0`, `0` merge `main` cho `V6-U7B`, `0` push remote, giữ nguyên **`PENDING_LINUX_HW`**)*
- **Last updated:** 2026-12-09
- **Risk Tier:** `R2` (Python DP3 MIT training/inference adapter, SAPIEN 3 Vulkan camera & PhysX contact sensor completion, Cloud Linux GPU pinned runner — Antigravity V4 `AGENTS.md` #11–#14)
- **Tài liệu nền:** [HYBRID-AI-V6-RND-MASTER-PLAN.md](HYBRID-AI-V6-RND-MASTER-PLAN.md), [V6-U7A-checkpoint.md](V6-U7A-checkpoint.md), [ADR-011](../../repo-docs/decisions/ADR-011-hybrid-vla-rnd-bridge-and-flywheel-v3.md), [abi_vla_v1.h](../../repo-contracts/include/robotcontracts/abi_vla_v1.h)

---

## 1. Phạm Vi, Nền Tách Nhánh & Ngân Sách Diff

- **Part 1 (Hoàn tất):** Hợp nhất `--no-ff` `v6/u7a-maniskill3-bridge @ acaaa5d104adab4826fe7d0827b1e6ce6d75b6bb` -> `repo-perception-ai main @ 9ccb2926f150be3da31a02fa6f50e96baefe8e32` (`44/44` pytest PASS, `0` skip, `LEAKED_DAEMONS=0`, `0` xóa file, `0` push remote).
- **Worktree `V6-U7B`:** `debug_output/HYBRID-AI-V6-RND/v6-u7b-dp3-mit-wt`, nhánh `v6/u7b-dp3-mit-eval` tách từ `repo-perception-ai main @ 9ccb2926`.
- **Files Allowed (`TOTAL_PROD_DIFF <= 800` chỉ trong `repo-perception-ai`):**
  1. `sim/maniskill3_grc_pickplace.py` — Hoàn thiện `--backend maniskill3` (đóng `V6-U7A-DEBT-01 #1`): cấu hình PD drive (`set_drive_property`/`set_drive_target`) + `set_qvel(0)` sau `set_qpos` + re-sync hậu-substep trước Vulkan `update_render()`, khử xuyên thấu hình học (`_GRASP_DZ=0.058`, độ đóng ngón `0.003` khớp phôi `60 mm`, đặt phôi trên đỉnh khay `table_z + 0.040`), lighting + 2 camera Vulkan thật (`wrist`, `front`) đọc `Color` + `Position` (OpenGL `-z` depth -> `uint16` mm `[0.15, 2.50]` m + `get_model_matrix()` -> cropped world XYZ point cloud `0` color dùng chung helper `sample_cropped_xyz_fg_bg` tất định `75% FG / 25% BG`), và đọc lực/mô-men tiếp xúc PhysX thật qua `scene.get_contacts()` (`sum(impulse) / (n_substeps * dt)`), fail-closed khi dữ liệu không hữu hạn hoặc `dt_s > 1.0`.
  2. `training/__init__.py` — Khởi tạo package `training`.
  3. `training/dp3_grc_adapter.py` — Adapter huấn luyện/suy luận & đánh giá cho **DP3 (`MIT`, cropped XYZ point cloud `0` màu, `use_pc_color=False`)**:
     - Nạp fail-closed `LeRobotDataset v3.0` (chống symlink/NTFS junction, chặn tuyệt đối rò rỉ `quarantine` và khung `safety_verdict >= 2`, giải mã lossless `ffv1 gray12le` depth `.mkv` -> cropped XYZ point cloud `0` màu dùng chung `sample_cropped_xyz_fg_bg`, cửa sổ `(To, H)` không vượt ranh giới episode).
     - Hỗ trợ 2 backend chung một hợp đồng checkpoint & `policy_sha256`: `dp3-mit-torch` (nạp `YanjieZe/3D-Diffusion-Policy` đã ghim SHA `47385d9d6f5bde3f2ebdf2400ecb8261cc9e6b97` + kiểm `MIT License`, fail-closed `ImportError` khi thiếu `torch`/`diffusers` trên Máy 1) và `smoke-knn` (clean-room NumPy stochastic policy học từ `LeRobotDataset v3.0`, tạo mẫu nhiễu hiệu chuẩn In-Distribution vs OOD phục vụ kiểm chứng E2E sống trên Máy 1 không cần GPU).
     - Tính chính xác HIL-UMI Eq. 4–6 Energy Score (0-ULP sequential `SortedSum` + scaled L2 khớp `PolicyCanaryScorer.cpp`), xuất payload `SUBMIT_SHADOW_POLICY_CHUNK` (kiểm giới hạn dây `<= 256 KiB` trên toàn envelope JSON), đánh giá vòng kín Digital Twin -> `evaluate_digital_twin_policy_gate`, và chạy đánh giá sống qua `VlaLanBridge` cho cả **`SHADOW_CANARY` (0-PUSH, D9-only, `sync_controller_d1=True`)** lẫn **`ACTIVE_LEAF_SKILL` (OOD fail-closed gate + đẩy `push_action_chunk` trước D9 với `sync_controller_d1=False` + `0` `SafetyShield v2` reject)** kèm CLI `train` / `eval-sim` / `eval-bridge` (hỗ trợ `--vla-pub-bind` / `--vla-pull-bind`).
  4. `training/run_v6_u7b_gpu.sh` & `training/requirements-gpu.txt` — Đóng `V6-U7A-DEBT-01 #3`: thuần LF (`0` CRLF), ghim cứng commit SHA đã kiểm toán **`47385d9d6f5bde3f2ebdf2400ecb8261cc9e6b97`** của `YanjieZe/3D-Diffusion-Policy.git` (`git fetch --depth 1` + kiểm `git rev-parse HEAD` + kiểm `MIT License`), nối trọn chuỗi `URDF -> Oracle (seed=42) -> LeRobot v3 -> DP3 train -> Digital Twin Gate (holdout seed=1042) -> (tùy chọn) Live VlaLanBridge SHADOW_CANARY / ACTIVE_LEAF_SKILL` kèm `GRC_VLA_PUB_BIND` / `GRC_VLA_PULL_BIND`, và bổ sung đủ phụ thuộc sạch bản quyền `MIT`/`BSD-3-Clause` mà upstream DP3 import (`torchvision`, `termcolor`, `zarr<3.0.0`).
  5. `tests/test_v6_u7b_dp3_mit_and_maniskill3.py` *(ngoài trần `PROD_DIFF`)* — Kiểm thử toàn diện: SAPIEN 3 full Vulkan/PhysX/PD-drive/`set_qvel(0)`/post-step re-sync/zero-penetration/FG-BG parity stub + `evaluate_dp3_digital_twin(..., sim_backend="maniskill3")`, `LeRobotDataset v3.0` loader + quarantine isolation + zero-color enforcement + 0-ULP Energy Score parity, `smoke-knn` train/load/Digital Twin Gate trên holdout seed `1042` + `dp3-mit-torch` fail-closed & mocked torch/DP3 repo path, Live 2-Daemon `SHADOW_CANARY` + `ACTIVE_LEAF_SKILL` (thứ tự push-before-D9 & CLI `--vla-pub-bind`/`--vla-pull-bind`/`--vla-pub-override`/`--vla-pull-override`), NTFS junction, và `run_v6_u7b_gpu.sh` `bash -n` + preflight.
- **Scope OUT:** `0` sửa 3 repo lõi (`repo-contracts`, `repo-hardware`, `repo-core-kernel`), `0` sửa `repo-controller-app`, `0` sửa 4 repo HMI, `0` sửa 9 file niêm phong / `ADR-001..011`, `0` sửa `flywheel/lerobot_converter.py` (do đó **`V6-U7A-DEBT-01 #2`** — cột gripper riêng trong `LeRobotDataset v3.0` & `joint_kind_mask11` — được **giữ OPEN đúng phạm vi** và chuyển sang `V6-U8` hoặc đợt Flywheel riêng), `0` vendor repo/weights trong repo, `0` `AGPL`/`CC BY-NC`, `0` merge `main` cho `V6-U7B`, `0` push remote, giữ **`PENDING_LINUX_HW`**.

---

## 2. Done Criteria

1. `PROD_DIFF <= 800` dòng trên `repo-perception-ai` (`0` file `.pt`/`.safetensors`/vendor repo trong repo, `0` `AGPL`/`CC BY-NC`, `0` sửa sibling repos).
2. Full worktree `pytest` đạt **100% PASS (`0` skip, `LEAKED_DAEMONS=0`)**, gồm toàn bộ `44/44` test cũ và test mới `V6-U7B`:
   - Full SAPIEN 3 Vulkan camera (`Color`/`Position`/`get_model_matrix`), `set_qvel(0)`, và PhysX `get_contacts()` force/torque sensor (đóng `V6-U7A-DEBT-01 #1`).
   - End-to-end `Oracle -> LeRobot v3.0 -> training/dp3_grc_adapter.py train (smoke-knn) -> eval-sim -> evaluate_digital_twin_policy_gate PASS`.
   - Live 2-Daemon (`robotcontroller_daemon.exe` + `robotperception_daemon.exe`) qua `run_dp3_live_bridge_eval`: `SHADOW_CANARY` (`0` PUSH, D9 Energy Score ID/OOD khớp `PolicyCanaryScorer`) + `ACTIVE_LEAF_SKILL` (chặn fail-closed chunk OOD + chấp nhận chunk ID an toàn `reject_ticks == 0`, dừng `IDLE`/`STANDSTILL`).
3. `bash -n training/run_v6_u7b_gpu.sh` PASS (thuần LF) & kiểm thử preflight âm/dương + xác nhận ghim cứng SHA `47385d9d6f5bde3f2ebdf2400ecb8261cc9e6b97` (đóng `V6-U7A-DEBT-01 #3`).
4. `./scripts/gate_local.sh --strict` PASS (`9/9` checksums, `0` token cấm RT/safety, `4/4 + 42/42 + 8/8` CTest); `9/9` root code repos `dirty = 0`.
5. Vượt **Dual Read-Only Review `2/2 VERDICT: READY`** (`brand-spec-reviewer` & `brand-code-reviewer`) trước khi tạo 1 local commit sạch trên nhánh `v6/u7b-dp3-mit-eval`.

---

## 3. Kịch Bản Chạy Thực Nghiệm Trực Tiếp Trên Cloud Linux GPU (Máy 2: 1× RTX 4090 / A10G ↔ Máy 1 Windows)

### Bước A — Chuẩn bị Máy 1 (Windows) & Đường Hầm SSH / Tailscale
1. Khởi chạy 2 daemon trên Máy 1 với địa chỉ `REP` cố định (ví dụ `robotcontroller_daemon` REP `tcp://127.0.0.1:5555` cho SSH tunnel hoặc `tcp://<M1_TAILSCALE_IP>:5555` cho Tailscale, và `robotperception_daemon` REP `5556`), home robot và đưa sang `AUTO` (`weld_arc_locked_off=true`).
   *(Lưu ý: `robotcontroller_daemon` KHÔNG có cờ CLI khởi động cố định cổng `vla_pub`/`vla_pull`; 2 socket ZMQ `PUB`/`PULL` được bind động khi nhận lệnh `ARM_VLA_STREAM` theo `pub_bind_endpoint` & `pull_bind_endpoint` [mặc định `tcp://127.0.0.1:0`], do đó Máy 2 truyền `GRC_VLA_PUB_BIND` và `GRC_VLA_PULL_BIND` qua `eval-bridge`.)*
2. Chọn 1 trong 2 phương án nối mạng Máy 2 ↔ Máy 1:
   - **Phương án 1 — SSH Local Port Forwarding (từ Cloud GPU về Máy 1):**
     ```bash
     ssh -N -L 15555:127.0.0.1:5555 -L 15556:127.0.0.1:5556 \
            -L 15560:127.0.0.1:5560 -L 15561:127.0.0.1:5561 user@<MACHINE1_IP>
     ```
     Đặt `GRC_VLA_PUB_BIND="tcp://127.0.0.1:5560"`, `GRC_VLA_PULL_BIND="tcp://127.0.0.1:5561"`, `GRC_VLA_PUB_OVERRIDE="tcp://127.0.0.1:15560"`, `GRC_VLA_PULL_OVERRIDE="tcp://127.0.0.1:15561"`.
   - **Phương án 2 — Tailscale LAN trực tiếp (không cần override cổng):**
     Khởi chạy daemon Máy 1 trên `<M1_TAILSCALE_IP>` (`5555`/`5556`), rồi đặt trên Máy 2: `GRC_CTRL_REP="tcp://<M1_TAILSCALE_IP>:5555"`, `GRC_PERC_REP="tcp://<M1_TAILSCALE_IP>:5556"`, `GRC_VLA_PUB_BIND="tcp://<M1_TAILSCALE_IP>:5560"`, `GRC_VLA_PULL_BIND="tcp://<M1_TAILSCALE_IP>:5561"`, `GRC_TUNNEL_HOST="<M1_TAILSCALE_IP>"`.

### Bước B — Chạy Trọn Chuỗi 1 Lệnh Trên Cloud Linux GPU (Máy 2)
```bash
export GRC_V6_U7B_WORK_DIR="$HOME/grc_v6_u7b_run"
export GRC_SIM_BACKEND="maniskill3"
export GRC_ORACLE_DEMOS="30"
export GRC_DP3_BACKEND="dp3-mit-torch"
export GRC_DP3_EPOCHS="120"
export GRC_EVAL_EPISODES="10"
export GRC_RUN_TAG="rtx4090_run01"

# 1) Offline: Clean-room URDF -> 30 ManiSkill3 Vulkan/PhysX demos (seed=42) -> LeRobot v3.0
#    -> Clone & audit DP3 MIT @ 47385d9d -> Train DP3 (0 color XYZ) -> Digital Twin Gate (holdout seed=1042)
bash repo-perception-ai/training/run_v6_u7b_gpu.sh

# 2) Live SHADOW_CANARY (bắt buộc chạy trước, 0 PUSH, chỉ ghi D9 Energy Score; ví dụ SSH tunnel):
export GRC_EVAL_BRIDGE_ONLY="1"
export GRC_CTRL_REP="tcp://127.0.0.1:15555"
export GRC_PERC_REP="tcp://127.0.0.1:15556"
export GRC_VLA_PUB_BIND="tcp://127.0.0.1:5560"
export GRC_VLA_PULL_BIND="tcp://127.0.0.1:5561"
export GRC_VLA_PUB_OVERRIDE="tcp://127.0.0.1:15560"
export GRC_VLA_PULL_OVERRIDE="tcp://127.0.0.1:15561"
export GRC_SESSION_ID="cloud_u7b_shadow_01"
bash repo-perception-ai/training/run_v6_u7b_gpu.sh

# 3) Live ACTIVE_LEAF_SKILL (chỉ bật sau khi SHADOW_CANARY PASS & operator xác nhận):
export GRC_EVAL_BRIDGE_ONLY="1"
export GRC_ENABLE_ACTIVE_EVAL="1"
export GRC_OPERATOR_CONFIRMED="1"
export GRC_SESSION_ID="cloud_u7b_active_01"
bash repo-perception-ai/training/run_v6_u7b_gpu.sh
```
*(Lưu ý an toàn: luôn chạy trên mô phỏng `robotcontroller_daemon` Windows/MSVC trước; giữ nguyên `PENDING_LINUX_HW`, cấm nối phần cứng servo thật.)*

---

## 4. Đề Xuất Scope Fence Tiếp Theo: `Unit V6-U8` (`R3` — `SmolVLA 450M` + Force Clean-Room + `RTC`, `AGENTS.md` #10)

| Mục (`AGENTS.md` #10) | Nội dung đề xuất cho `V6-U8` *(chờ chủ dự án phê duyệt ở New Thread)* |
|---|---|
| **Task ID** | `V6-U8-SMOLVLA-450M-FORCE-CLEANROOM-AND-RTC-EVAL` *(tách `V6-U8A` / `V6-U8B` nếu tổng product diff vượt trần `800` dòng)* |
| **Risk Tier** | **`R3`** (Bậc 2 North-Star Demo tiếp xúc lực Peg-in-Hole / Surface Wiping dưới trễ LAN `40–150 ms` + tiêm rớt gói -> `Lease Watchdog + RTC + Ruckig<11> + FDCC + OS-CBF + SafetyShield 1 kHz`; bắt buộc đủ 4 nhóm test `R3`, Dual Read-Only Review `2/2 READY` và Human Safety Review `R3 Simulation`) |
| **Goal** | (1) Xây dựng task tiếp xúc lực sạch bản quyền (`Peg-in-Hole` & `Surface Wiping`) dùng 100% URDF primitive GRC + PhysX contact wrench 6D (`0` `CC BY-NC`); (2) Triển khai adapter `SmolVLA 450M` (`Apache-2.0`) + nhánh điều biến lực clean-room (`observation.wrench` + `observation.wrench_history` `100 Hz`, xuất `VLA_COORD_HYBRID_COMPLIANCE` kèm `wrench_n_nm`/`force_axis_mask`/`wrench_frame`); (3) Triển khai bộ điều khiển `Real-Time Chunking (RTC)` bù trễ `est_delay_d` + trộn biên mượt dưới trễ mạng `40–150 ms` & tiêm rớt gói kiểm chứng `Lease Watchdog` -> `STOP 2 + HOLD`; (4) Quyết định đóng hoặc giữ `V6-U7A-DEBT-01 #2` (cột gripper riêng trong `LeRobotDataset v3.0`) có tương thích ngược 100%. |
| **Nhánh / Worktree đích** | `debug_output/HYBRID-AI-V6-RND/v6-u8-smolvla-rtc-wt`, nhánh `v6/u8-smolvla-force-rtc` tách từ `repo-perception-ai main` *(sau khi `V6-U7B` được duyệt hợp nhất `--no-ff`)* |
| **Files Allowed** | Chỉ trong `repo-perception-ai` (`PROD_DIFF <= 800` dòng/unit): `sim/maniskill3_grc_contact_tasks.py`, `sim/vla_rtc_controller.py`, `training/smolvla_force_adapter.py`, `training/run_v6_u8_gpu.sh`, `training/requirements-gpu.txt`, `training/__init__.py`, `tests/test_v6_u8_smolvla_force_rtc_r3.py` *(chỉ chạm `flywheel/lerobot_converter.py` nếu chủ dự án duyệt mở kèm `V6-U7A-DEBT-01 #2`)* |
| **Scope OUT** | `0` sửa 3 repo lõi (`repo-contracts`, `repo-hardware`, `repo-core-kernel`), `0` sửa `repo-controller-app`, `0` sửa 4 repo HMI, `0` sửa 9 file niêm phong / `ADR-001..011`, `0` vendor repo/weights trong git, `0` `AGPL`/`CC BY-NC`, `0` merge `main` khi chưa duyệt, `0` push remote, giữ **`PENDING_LINUX_HW`** |
| **Risks** | (1) Chattering / phân kỳ lực khi kết hợp `RTC` trễ mạng `40–150 ms` với `FDCC Admittance` + `ContactWallBench` cứng (`5e5 N/m`); (2) Quá hạn `max_obs_age_ms`/`lease_ns` trên WAN nếu `est_delay_d` ước lượng sai hoặc không tách luồng `D9`; (3) Tràn VRAM hoặc kéo nhầm dependency/asset `CC BY-NC` khi nạp `SmolVLA 450M` từ HuggingFace trên Máy 2; (4) Vượt ngân sách `800` dòng nếu gộp cả task tiếp xúc + `RTC` + adapter vào 1 unit (giảm thiểu bằng tách `V6-U8A`/`V6-U8B`). |
| **Done Criteria** | (1) `PROD_DIFF <= 800` dòng/unit, `0` weights/vendor/`AGPL`/`CC BY-NC`; (2) Đủ 4 nhóm test `R3` (Unit, Property, Fuzz `>= 10,000` ca, Timing/Latency injection `40–150 ms` + packet drop -> `0` đâm xuyên, `0` `SafetyShield v2` bypass, `STOP 2 + HOLD` sạch); (3) Live 2-Daemon `SHADOW_CANARY` + `ACTIVE_LEAF_SKILL` (`VLA_COORD_HYBRID_COMPLIANCE`) PASS `0` skip `LEAKED_DAEMONS=0`; (4) `./scripts/gate_local.sh --strict` PASS (`9/9` checksums); (5) Dual Read-Only Review `2/2 VERDICT: READY` + **Human Safety Review (`R3 Simulation`)** trước merge. |
| **Quyền local commit** | **CHƯA CẤP** — chờ chủ dự án phê duyệt Scope Fence & cấp quyền local commit trên nhánh/worktree đích ở New Thread (`0` merge `main`, `0` push remote). |
