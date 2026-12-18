# Checkpoint: Unit V6-U8 (`V6-U8-SMOLVLA-450M-FORCE-CLEANROOM-AND-RTC-EVAL`) + Part 1 Post-Merge `V6-U7B`

- **Trạng thái:** `CONSOLIDATED_R3_SIM_SIGNED_OFF` *(**Human Safety Review `R3 Simulation` ĐÃ KÝ DUYỆT (2026-12-09)**; hợp nhất `--no-ff` `v6/u8-smolvla-force-rtc @ 72a9ce2c6fe18e42c9d47617d18253d174bd6f98` -> **`repo-perception-ai main @ 9b538cacf4e4aab64533d4c95678050738eb7a0e`** [parents `8e701c6d` + `72a9ce2c`, `dirty = 0`, thuần LF & `bash -n` PASS]; hậu hợp nhất trực tiếp trên root **`55/55` pytest PASS [`404.26 s`, `0` skip, `LEAKED_DAEMONS=0`]** & `./scripts/gate_local.sh --strict` **`LOCAL_GATE: PASS`** [`9/9` checksums, `4/4 [0.26 s] + 42/42 [27.81 s] + 8/8 [5.42 s]`]; đã xóa đích danh thư mục tạm `debug_output/HYBRID-AI-V6-RND/v6-u8-pytest-tmp` [`113,416` tệp, `E:` `2.41 -> 2.74 GiB` trống, `0` xóa file/worktree khác]; đã xuất bản gói thực nghiệm Wave 3 Cloud Linux GPU & Scope Fence `V6-U8-DEBT-01` tại [V6-W3-CLOUD-GPU-RUNBOOK.md](V6-W3-CLOUD-GPU-RUNBOOK.md); `0` push remote; giữ nguyên **`PENDING_LINUX_HW`**)*
- **Ngày hoàn tất:** 2026-12-09
- **Risk Tier:** `R3` (Antigravity V4 `AGENTS.md` #11–#14 — bắt buộc 4 nhóm test `R3`, `./scripts/gate_local.sh --strict`, Dual Read-Only Review `2/2 READY` trước local commit, và **Human Safety Review `R3 Simulation`** trước merge)
- **Tài liệu liên quan:** [V6-U8.md](V6-U8.md), [V6-U7B-checkpoint.md](V6-U7B-checkpoint.md), [HYBRID-AI-V6-RND-MASTER-PLAN.md](HYBRID-AI-V6-RND-MASTER-PLAN.md), [ADR-011](../../repo-docs/decisions/ADR-011-hybrid-vla-rnd-bridge-and-flywheel-v3.md), [abi_vla_v1.h](../../repo-contracts/include/robotcontracts/abi_vla_v1.h)

---

## 1. Part 1 — Hợp Nhất `--no-ff` `V6-U7B` (`R2`) Vào `repo-perception-ai main`

- **Merge `--no-ff` sạch tại root:**
  - `repo-perception-ai main`: merge `v6/u7b-dp3-mit-eval @ 2644091a4b2b919e531cbcf73546c1a34c31f014` -> **`8e701c6d77f25e880d2d652e233a582ab1ad65a1`** (parents `9ccb2926 2644091a`, `0` xóa file, `0` push remote, `dirty = 0`).
- **Xác minh hậu hợp nhất trên root:**
  - `pytest -q --basetemp=debug_output/HYBRID-AI-V6-RND/v6-u8-pytest-tmp/root repo-perception-ai/tests`: **`49 passed, 0 skipped, 0 failed` (`241.81 s`, `ROOT_PYTEST_RC=0`, `LEAKED_DAEMONS=0`)**.

---

## 2. Part 2 — Commit & Diff `Unit V6-U8` (`R3`)

- **Quyết định chia unit:** Gói gọn trong **1 Review Unit `V6-U8` (`R3`)** với `TOTAL_PROD_DIFF = 800 <= 800` dòng chỉ trong `repo-perception-ai`; giữ `V6-U7A-DEBT-01 #2` (cột gripper trong `LeRobotDataset v3.0`) OPEN vì bài toán `Peg-in-Hole` & `Surface Wiping` dùng chốt/tấm gắn TCP không cần ngón kẹp, bảo toàn `0` diff trên `flywheel/lerobot_converter.py`.
- **Worktree:** `debug_output/HYBRID-AI-V6-RND/v6-u8-smolvla-rtc-wt` (`dirty = 0`)
- **Nhánh:** `v6/u8-smolvla-force-rtc`
- **Local Commit:** **`72a9ce2c6fe18e42c9d47617d18253d174bd6f98`**
- **Parent:** `8e701c6d77f25e880d2d652e233a582ab1ad65a1` (`repo-perception-ai main`)
- **Ngân sách `PROD_DIFF` (`800 <= 800` dòng trên 8 product files; `git diff --cached --check` `RC=0`; thuần LF trên đĩa & Git blob):**
  1. `sim/vla_lan_bridge.py` (`+2/-2 = 4`): mở rộng tương thích ngược `push_action_chunk(..., est_delay_d: int = 1, publish_offset_ns: int = 0)` đưa `est_delay_d` thật của RTC và `publish_offset_ns` lên POD `VlaChunkHeaderV1` (`20,608 B`, CRC-32C bit-exact).
  2. `sim/maniskill3_grc_contact_tasks.py` (`+223`): 2 tác vụ tiếp xúc sạch bản quyền `PegInHole-GRC-v0` & `SurfaceWiping-GRC-v0` (`0 <mesh>`, `0 CC BY-NC`, đọc `ee_coll_r = max(flange_radius_m, torch_radius_m) = 0.026 m` trực tiếp từ `robot_yaml` đã validate, căn khớp hình học `steel_wipe_plate` `tz+0.029`, kinematic `hole_floor` `tz+0.026` + 4 vách `hole_wall_*` khe `ee_coll_r+0.012=0.038 m` / rim `tz+0.050`, áp `comp_offset` qua `_solve_ik_zdown` ngay trong vòng substep `--backend maniskill3`, đệm lịch sử `100 Hz` F/T, overload latch fail-closed, Oracle -> `LeRobotDataset v3.0` -> 2 gates PASS cho cả 6R & 7R).
  3. `sim/vla_rtc_controller.py` (`+150`): Real-Time Chunking (`Black et al. 2025`) với đủ **6 bản vá Đợt 1**: Fix #1 tách Non-RT/Hard-RT qua `VlaChunkPacketV1`; Fix #2 `compute_rtc_soft_mask` đánh giá `i >= H - s -> 0` trước `i < d` & kẹp `d_eff = min(d, H - s)`; Fix #3 `rtc_pgdm_guidance_weight` cấm `tau >= 1.0`, nhánh `tau == 0 -> beta`, Euler `k = 0..n-1`; Fix #4 máy trạng thái 3 tầng `TIER1_NOMINAL -> TIER2_TAIL_COAST (pre-brake) -> TIER3_STOP2_HOLD` với kiểm `CLOCK_BACKWARD`/`STALE_OBSERVATION`/`OBSERVATION_TOO_OLD`/`LEASE_EXPIRED` trước ghi state & `DOF_MISMATCH`; Fix #5 kẹp slew khớp 2 chiều + kẹp slew lực & khóa trục unmasked về `0.0` sau slew; Fix #6 hybrid compliance `(q, wrench_d)` + `NetworkFaultInjector` tất định (`40–150 ms`, `spike_ms=None -> max(260, hi)`).
  4. `training/smolvla_force_adapter.py` (`+349`): `SmolVLA 450M` (`Apache-2.0`, `lerobot/smolvla_base`) + nhánh lực clean-room **sau VLM** (`force_fusion_stage == "post_vlm"`, FoAR `100 Hz` F/T + Contact Gate $\phi \in [0, 1]$ + CRAFT VIB curriculum $\mathcal{L}_{\text{VIB}}$):
     - `load_lerobot_v3_smolvla_force_dataset`: kiểm SHA-256 mọi artifact + video RGB, lọc `keep_idx` 1-1 cho `wrist_rgb`/`front_rgb` (`0` rò rỉ frame quarantine, đúng chỉ số trên mọi split `train`/`val`/`test`).
     - `smolvla-lerobot-torch`: nối `lerobot.policies.factory.make_pre_post_processors`, ánh xạ `config.image_features`, thích ứng `observation.state` & DOF (`6 -> 7R`), cấp `"task"` + fallback language tokens, đồng bộ toán học train-vs-infer (`dq_tgt = actions - base_q_all` với `base_model.eval()` đóng băng dưới `torch.no_grad()`, infer `mu_q = base_q + dq_np`), đồng bộ `vel_factory` & `_torch_vjp` trong `torch.enable_grad()`, hiệu chuẩn OOD `spread` (`ood_calib` plain float an toàn `weights_only=True`), và kiểm `np.isfinite` toàn bộ tensor `.pt` khi nạp.
     - `smoke-force-flow`: Flow Matching NumPy + local phase trust-region `[min(y_nb) - 0.02, max(y_nb) + 0.02]` + Contact Gate $\phi$ + VIB chạy sống trên Máy 1 (đạt `6/6 = 100%` holdout `seed=1042` dưới RTC `40–150 ms` cho cả `PegInHole` [`F_max = 67.2 N`] & `SurfaceWiping` [`F_max = 81.3 N`], `0` safety rejects).
     - `evaluate_smolvla_contact_digital_twin` & `run_smolvla_live_bridge_eval` + CLI: `record_delay=False, blend_prev_tail=False`, `now_ns = obs_ts + delay_ns`, `_num_ndarray(wh_ovr)`, đồng bộ `max_lease_ms=1000 / max_silence_ms=900 / max_obs_age_ms=900` khớp trần `VlaStreamIpcModule.cpp`, `SHADOW_CANARY` `0`-PUSH D9 0-ULP & `ACTIVE_LEAF_SKILL` `VLA_COORD_HYBRID_COMPLIANCE` (`BRANCH_5A`/`5B` + `HARD_STEEL` + tiêm rớt gói -> `LEASE_EXPIRED` -> `STOP 2 + HOLD`).
  5. `training/run_v6_u8_gpu.sh` (`+61`, thuần LF), `training/requirements-gpu.txt` (`+6/-2 = 8`, thuần LF, ghim `lerobot>=0.4.0,<0.5.0`), `training/__init__.py` (`+2/-1 = 3`), `.gitattributes` (`+2`, khóa `eol=lf` cho `.sh` & `requirements-gpu.txt`): phân giải `REPO_ABS`/`WORK_ABS` tại CWD gốc của caller chống bypass đường dẫn tương đối (`../scratch_inside`), `0` vendor/weights/`AGPL`/`CC BY-NC`.
  6. *(Ngoài trần `PROD_DIFF`)* `tests/test_v6_u8_smolvla_force_rtc_r3.py` (`+1235`): đủ 4 nhóm test `R3` (Unit, Property, Fuzz `12,000 >= 10,000`, Timing/Latency `40–150 ms` + packet drop + Live 2-Daemon `SHADOW_CANARY` 0-PUSH D9 0-ULP & `ACTIVE_LEAF_SKILL` `VLA_COORD_HYBRID_COMPLIANCE` `BRANCH_5A`/`5B` + `HARD_STEEL` + CLI bind/override + spy), NTFS junction `mklink /J`, stub SAPIEN 3 + mocked CUDA `lerobot>=0.4.0`, `bash -n` + preflight âm/dương (`../scratch_inside` từ `cwd=training/`).

---

## 3. Dual Independent Read-Only Review (`R3`, `AGENTS.md` #12)

- **Round 1 (`NOT_READY` — 2 BLOCKER, 4 MAJOR, 4 MINOR hợp nhất):**
  - `brand-spec-reviewer` (`a13beffd`): `0 BLOCKER / 2 MAJOR / 4 MINOR` (`MAJOR-1` lệch đích `train` vs `infer` của `smolvla-lerobot-torch`; `MAJOR-2` chưa lọc `wrist_rgb`/`front_rgb` theo split sạch & quarantine; `MINOR-1..4`).
  - `brand-code-reviewer` (`b95c0ae7`): `2 BLOCKER / 4 MAJOR / 4 MINOR` (`BLOCKER-1` toán & API `lerobot>=0.4.0` của `smolvla-lerobot-torch`; `BLOCKER-2` đâm xuyên hình học `26 mm/18 mm` URDF & thiếu `comp_offset` trong substep `--backend maniskill3`; `MAJOR-1` trùng Spec `MAJOR-2`; `MAJOR-2` `LEASE_EXPIRED`/`CLOCK_BACKWARD` & rò lực unmasked trên `RtcController`; `MAJOR-3` bypass đường dẫn tương đối `WORK_DIR` trên `run_v6_u8_gpu.sh`; `MAJOR-4` khoảng trống regression test `R3`).
- **Round 2 (sau khi đóng dứt điểm 100% BLOCKER/MAJOR & các MINOR + bổ sung toàn bộ regression test `R3`):**
  - `brand-spec-reviewer` (`a13beffd`): **`VERDICT: READY`** (**`0 BLOCKER / 0 MAJOR / 0 MINOR`**).
  - `brand-code-reviewer` (`b95c0ae7`): **`VERDICT: READY`** (**`0 BLOCKER / 0 MAJOR / 3 MINOR`** phi-chặn -> ghi nhận đầy đủ vào `DEBT.md` `V6-U8-DEBT-01`).

---

## 4. Bằng Chứng Kiểm Chứng Hậu-Commit (`72a9ce2c`)

- **Full Worktree Pytest (`pytest -q --basetemp=debug_output/HYBRID-AI-V6-RND/v6-u8-pytest-tmp/wt_postcommit .../v6-u8-smolvla-rtc-wt/tests`):** **`55 passed, 0 skipped, 0 failed` (`479.65 s`, `LEAKED_DAEMONS=0`)** — gồm `49/49` test nền (`0` sửa đổi) + `6/6` cụm `V6-U8 R3` (`12,000` fuzz trials, Live 2-Daemon `SHADOW_CANARY` 0-PUSH D9 0-ULP + `ACTIVE_LEAF_SKILL` `VLA_COORD_HYBRID_COMPLIANCE` `BRANCH_5A`/`5B` + `HARD_STEEL` + sudden packet drop -> `LEASE_EXPIRED` -> `STOP 2 + HOLD`).
- **Bash Syntax & LF Hygiene (`72a9ce2c`):** `bash -n training/run_v6_u8_gpu.sh` **`RC=0`**; `disk_crlf=False` & `blob_crlf=False` trên `training/run_v6_u8_gpu.sh`, `training/requirements-gpu.txt`, `.gitattributes`.
- **Strict Local Gate (`./scripts/gate_local.sh --strict`, Git Bash Windows/MSVC Release):** **`LOCAL_GATE: PASS (Windows results do not certify Linux RT/coverage)`** (`Protected checksums: 9/9 PASS`, `0` token cấm RT/safety, `repo-contracts: 4/4 [0.12 s]`, `repo-core-kernel: 42/42 [25.12 s]`, `repo-hardware: 8/8 [6.98 s]`). *(Ghi nhận: lần chạy trước đó gặp jitter CPU non-RT thoáng qua do tiến trình biên dịch/test workspace khác đang chạy song song; lần chạy sạch hậu-commit PASS 100%.)*
- **Trạng thái repo & ổ đĩa:** `9/9` root code repos **`dirty = 0`** (`repo-contracts 6be4158`, `repo-hardware fb76110`, `repo-core-kernel 23fb54b`, `repo-controller-app a32aff3`, `repo-perception-ai 8e701c6`, `repo-hmi 0ea5600`, `repo-hmi-kuka 545c8ef`, `repo-hmi-cobot f1d363b`, `repo-hmi-studio 671b787`); worktree `v6-u8-smolvla-rtc-wt` **`dirty = 0`** (`HEAD = 72a9ce2c`); `0` merge `main` cho `V6-U8`; `0` push remote; `C:` trống `16.44 GiB`, `E:` trống `2.43 GiB`; giữ nguyên **`PENDING_LINUX_HW`**.

---

## 5. Ký Duyệt `R3 Simulation`, Hợp Nhất `--no-ff` Root & Cổng Tiếp Theo (2026-12-09)

- **Human Safety Review (`R3 Simulation`):** Chủ dự án đã chính thức ký duyệt cho `Unit V6-U8` (`72a9ce2c`) và cấp quyền hợp nhất `--no-ff` vào `repo-perception-ai main` cùng xóa đích danh thư mục tạm `debug_output/HYBRID-AI-V6-RND/v6-u8-pytest-tmp`.
- **Merge `--no-ff` tại root:** `repo-perception-ai main` @ **`9b538cacf4e4aab64533d4c95678050738eb7a0e`** (parents `8e701c6d77f25e880d2d652e233a582ab1ad65a1` + `72a9ce2c6fe18e42c9d47617d18253d174bd6f98`, `9 files changed, 2030 insertions(+), 5 deletions(-)`, `dirty = 0`, `bash -n` PASS, thuần LF trên `run_v6_u8_gpu.sh`/`run_v6_u7b_gpu.sh`/`requirements-gpu.txt`, `0` push remote).
- **Xóa tạm được duyệt:** Đã kiểm tra `168` reparse point (`0` target ngoài thư mục) và xóa duy nhất `debug_output/HYBRID-AI-V6-RND/v6-u8-pytest-tmp` (`EXIT=0`, `EXISTS_AFTER=False`, ổ `E:` tăng từ `2.41 GiB` lên **`2.74 GiB`** trống; `0` xóa file/worktree khác).
- **Xác minh hậu hợp nhất trực tiếp trên root (`9b538cac`):**
  - `pytest -q --basetemp=%TEMP%\grc_v6_u8_root_pytest_20261209_154433 repo-perception-ai/tests`: **`55 passed, 0 skipped, 0 failed` (`404.26 s`, `ROOT_PYTEST_RC=0`, `LEAKED_DAEMONS=0`)**.
  - `./scripts/gate_local.sh --strict` (Git Bash Windows/MSVC Release): **`LOCAL_GATE: PASS (Windows results do not certify Linux RT/coverage)`** (`Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 [0.26 s]`, `repo-core-kernel: 42/42 [27.81 s]`, `repo-hardware: 8/8 [5.42 s]`, `GATE_LOCAL_RC=0`).
  - `9/9` root code repos `dirty = 0`; giữ nguyên **`PENDING_LINUX_HW`**.
- **Bước tiếp theo:**
  1. **Đóng `V6-U8-DEBT-01` (`V6-U8-DEBT01-SMOLVLA-GPU-HARDENING`, Scope Fence tại [V6-W3-CLOUD-GPU-RUNBOOK.md](V6-W3-CLOUD-GPU-RUNBOOK.md) §3):** Vá `bfloat16` `.float()` (6 vị trí, do `lerobot/smolvla_base` khai báo `"torch_dtype": "bfloat16"`), `ood_calib` non-dict fail-closed, và xử lý minh bạch `_load_smolvla_processors` + kiểm toán `num2words` (`LGPL-2.1`) trước khi chạy `V6-U8` thật trên GPU.
  2. **Wave 3 Cloud Linux GPU Run (`V6-U7B` sẵn sàng chạy ngay + `V6-U8` sau `V6-U8-DEBT-01`):** Thực hiện theo [V6-W3-CLOUD-GPU-RUNBOOK.md](V6-W3-CLOUD-GPU-RUNBOOK.md) §2 trên Máy 2 (`1× RTX 4090 / A10G`) ↔ Máy 1 Windows.
  3. **Wave 4 (`V6-U9` `R3` — `BLOCKED_HW` / `PENDING_LINUX_HW`):** Chỉ mở khi có máy Linux `PREEMPT_RT` + phần cứng thật (`>= 60 s` idle/loaded soak, `gcovr` Shield `100%` line+branch / Core `>= 85%`, `max < 300 µs`, Delta B3-E + Wrist F/T 1 kHz + Human Safety Review `R3` phần cứng thật).
