# Checkpoint: Unit V6-U7A (`V6-U7A-GRC-CLEANROOM-URDF-LAN-BRIDGE-MANISKILL3-ORACLE`) + Part 1 Post-Merge `V6-U6C`

- **Trạng thái:** `COMMITTED_LOCAL_READY` *(Part 1 hợp nhất `--no-ff` `V6-U6C` + rebuild/xác minh root + xóa đích danh `v6-u6c-ctrl-nvme-build` ĐÃ HOÀN TẤT; Part 2 `Unit V6-U7A` (`R2`) ĐÃ COMMIT LOCAL SẠCH tại `v6/u7a-maniskill3-bridge @ acaaa5d104adab4826fe7d0827b1e6ce6d75b6bb`, parent `759c6396cd472d98170d0ffd9e1cd3e82706edc6`, `TOTAL_PROD_DIFF = 790 <= 800`, Round-2 Dual Read-Only Review **`2/2 VERDICT: READY`** [`0 BLOCKER / 0 MAJOR`], `0` merge `main` cho `V6-U7A`, `0` push remote, `9/9` root code repos `dirty = 0`, giữ nguyên **`PENDING_LINUX_HW`**)*
- **Ngày hoàn tất:** 2026-12-09
- **Risk Tier:** `R2` (Antigravity V4 `AGENTS.md` #11–#14)
- **Tài liệu liên quan:** [V6-U7A.md](V6-U7A.md), [HYBRID-AI-V6-RND-MASTER-PLAN.md](HYBRID-AI-V6-RND-MASTER-PLAN.md), [V6-U6C-checkpoint.md](V6-U6C-checkpoint.md), [ADR-011](../../repo-docs/decisions/ADR-011-hybrid-vla-rnd-bridge-and-flywheel-v3.md), [abi_vla_v1.h](../../repo-contracts/include/robotcontracts/abi_vla_v1.h)

---

## 1. Part 1 — Hợp Nhất `--no-ff` `V6-U6C` (`R2`), Rebuild Root & Dọn Đích Danh Build Tạm

- **Merge `--no-ff` sạch tại root (đều đã vượt Round-2 Dual Review `2/2 READY` ở phiên trước):**
  - `repo-controller-app main`: merge `v6/u6c-controller-d2-logger @ 865987bc3920747e08c061957a8f8e0bfcd020cf` -> **`a32aff3662f9647720fce2caa24182bd5c1ab3f7`** (parents `e836486a 865987bc`, `dirty = 0`).
  - `repo-perception-ai main`: merge `v6/u6c-perception-d2-parity @ 08be6757b393831dd5d767bd5e8aa1a38b259f1f` -> **`759c6396cd472d98170d0ffd9e1cd3e82706edc6`** (parents `1226997a 08be6757`, `dirty = 0`).
- **Rebuild & xác minh hậu hợp nhất trên root:**
  - `repo-controller-app/build` MSVC Release `/W4 /WX` **`0W/0E`** (`50/50` targets), liên kết trực tiếp relocated Wave 2 SDK trên NVMe `E:` (`debug_output/HYBRID-AI-V6-RND/reloc_w2_consolidated/{contracts,hardware,core_kdl_on}`).
  - `test_v6_u6c_d2_ft_logger_and_cmd_q --gtest_repeat=2`: **`10/10 PASS`**; Wave 1+2+`V6-U6C` CTest: **`11/11 PASS (96.23 s)`**; `repo-perception-ai/build` CTest: **`10/10 PASS (7.67 s)`**; root `pytest -q repo-perception-ai/tests`: **`35 passed, 0 skipped (51.84 s, LEAKED_DAEMONS=0)`**; `./scripts/gate_local.sh --strict`: **`LOCAL_GATE: PASS`** (`9/9` checksums).
- **Xóa đích danh đúng 1 thư mục đã duyệt sau khi root PASS:**
  - Đã xóa duy nhất `debug_output/HYBRID-AI-V6-RND/v6-u6c-ctrl-nvme-build` (giải phóng ~`1.58 GB` trên `E:`, đưa `E:` trống lên **`~3.27 GB`**); giữ nguyên `reloc_w2_consolidated/`, toàn bộ worktrees và mọi tệp khác.

---

## 2. Part 2 — Commit & Diff `Unit V6-U7A` (`R2`)

- **Worktree:** `debug_output/HYBRID-AI-V6-RND/v6-u7a-maniskill3-bridge-wt` (`dirty = 0`)
- **Nhánh:** `v6/u7a-maniskill3-bridge`
- **Local Commit:** **`acaaa5d104adab4826fe7d0827b1e6ce6d75b6bb`**
- **Parent:** `759c6396cd472d98170d0ffd9e1cd3e82706edc6` (`repo-perception-ai main`)
- **Subject:** `V6-U7A: Add clean-room GRC URDF generator, 2-machine VLA LAN bridge, PickPlace Oracle->LeRobot v3, Digital Twin gate & GPU bootstrap (R2)`
- **Ngân sách `PROD_DIFF` (`790 <= 800` dòng trên 8 product files; `git diff --cached --check` sạch):**
  - `sim/__init__.py` (`+4`)
  - `sim/grc_urdf_generator.py` (`+252`): clean-room primitive/capsule URDF (`0` `<mesh>`, `0` `CC BY-NC`/`AGPL`), `_StrictYamlLoader` chặn trùng khóa YAML/NUL/`> 512 KiB`, đọc đúng lược đồ `collision.capsule_radii_mm` + mặc định `26.0/18.0/45.0 mm` khớp `CollisionPreflightChecker.{hpp,cpp}`, parity `urdf_ndof` khớp `UrdfPackageValidator.cpp` (`kinematics.urdf`, đơn vị `home_*`, trung điểm, bác `external_axes`), `<inertial><origin rpy>` xoay khớp hình trụ, `verify_urdf_cleanroom` (SPD + tam giác trị riêng + primitive dương), `parse_urdf_file` (bắt buộc `<limit>` hữu hạn), `compute_urdf_fk`, `compute_fk_pose_error` ($SO(3)$ `atan2`), `_no_symlink` chặn symlink + Windows NTFS junction (`is_junction` & `st_reparse_tag`).
  - `sim/vla_lan_bridge.py` (`+246`): `pack_vla_chunk_v1`/`unpack_and_verify_vla_chunk_v1` bit-exact `20,608 B` + Castagnoli CRC-32C khớp `abi_vla_v1.h` & `VlaRingBuffer.cpp` (`100_000..200_000_000 ns`, `lease_exp = t_pub + lease_ns`, hỗ trợ 2D `np.ndarray`/`np.float32` DP3, bác `bool`/`np.bool_`/`NaN`/`Inf`/tràn `uint64`/`float32`), `resolve_tunneled_endpoint` (LAN/Tailscale/SSH port-forward, `_validate_host` ASCII + bác TLD thuần số), `VlaLanBridge` (`lane` read-only, cách ly cứng `SHADOW_CANARY` `0` `zmq.PUSH` / `PermissionError`, `_req_rpc` Lazy-Pirate chống khóa `EFSM`, `arm()` hậu kiểm `session_epoch`/`trusted_authority_cap_pct`/`lane` + rollback `DISARM_VLA_STREAM`, `submit_shadow_d9` socket `REQ` riêng trong `_worker` bám 1 deadline tổng `dl` + fail-closed `TimeoutError`, `recv_latest_observation` chịu lỗi JSON & trần drain `256`).
  - `sim/maniskill3_grc_pickplace.py` (`+169`): `PickPlaceWorkpieceGrcEnv` (clean-room `PickPlaceWorkpiece-GRC-v0` cho 6R `generic_6axis_e2` & 7R `ndof_cobot_7r`, `--backend kinematic-cpu` & `--backend maniskill3` SAPIEN 3 `initial_pose`/`build_static`/`build_kinematic` fail-closed `ImportError` khi thiếu), `collect_oracle_demos_to_sessions` chụp đúng pha MDP `(s_t=obs_in, a_t=q_{t+1})` bảo toàn $s_0$ (khắc phục `action == state`), đồng bộ `ev_ok = bool(last_ok and rej_cnt == 0)`, chặn NTFS junction tới từng PNG & output pipeline, `run_oracle_to_lerobot_pipeline` -> `LeRobotDataset v3.0` + 2 gates.
  - `flywheel/__init__.py` (`+2`) & `flywheel/model_evaluator.py` (`+57`): thêm `_no_reparse` & `evaluate_digital_twin_policy_gate` fail-closed kiểm identity, SHA-256, license allowlist (`MIT`/`Apache-2.0`/`BSD-*`/`GRC-Clean-Room`) + `dependency_licenses`, `0` SafetyShield reject, `0` SHADOW_CANARY push, `0` non-commercial assets, FK parity `<= 1e-4 m`, OOD Energy Score, lực tiếp xúc, tỷ lệ thành công, chống overwrite/junction.
  - `training/requirements-gpu.txt` (`+16`) & `training/run_v6_u7b_gpu.sh` (`+44`): `100%` `MIT`/`Apache-2.0`/`BSD` (`sapien` `Apache-2.0`, `mani-skill` engine only, `0` `AGPL`/`FastSAM`/`SAM-6D`/`CC BY-NC`/vendored weights), preflight chặn `GRC_V6_U7B_WORK_DIR` nằm trong repo, regex `^0{0,4}[1-9][0-9]{0,2}$` chống tràn 64-bit, `GRC_RUN_TAG` & `ROBOT_STEM` an toàn, audit `MIT License` của `DP3`.
  - *(Ngoài trần `PROD_DIFF`)* `tests/test_v6_u7a_urdf_bridge_and_oracle.py` (`+876`): phủ đủ URDF clean-room & YAML parity, Live FK parity `< 1e-4 m` & `< 1e-4 rad` vs `robotcontroller_daemon.exe` (6R & 7R), ABI `20,608 B` CRC-32C + Lazy-Pirate + timeout budget + `arm()` rollback, Live 2-Daemon `VlaLanBridge` (`SHADOW_CANARY` `0`-PUSH D9-only + `ACTIVE_LEAF_SKILL` qua override mô phỏng SSH tunnel), `20`-demo Oracle -> `LeRobotDataset v3.0` (`action != state` + `action_mode="relative"` phi-không) -> cả 2 gates PASS, stub SAPIEN 3 + `ImportError` fail-closed, `mklink /J` NTFS junction thật, và kiểm tra bản quyền tĩnh.

---

## 3. Dual Independent Read-Only Review (`AGENTS.md` #12)

- **Round 1 (`NOT_READY` — 4 `MAJOR` độc lập):**
  - `brand-spec-reviewer` (`742b6ddc`): `0 BLOCKER / 2 MAJOR / 4 MINOR` (`MAJOR-1` lệch pha MDP `action == state` trên `maniskill3_grc_pickplace.py`; `MAJOR-2` sai khóa YAML `link_radii_mm` vs `capsule_radii_mm` trên `grc_urdf_generator.py`).
  - `brand-code-reviewer` (`dffcddb6`): `0 BLOCKER / 3 MAJOR / 6 MINOR` (`MAJOR-1` trùng Spec `MAJOR-1`; `MAJOR-2` fail-open timeout & cross-thread `_perc_req` trên `submit_shadow_d9`; `MAJOR-3` NTFS junction & `tmp_p` symlink trên `_no_symlink`/`model_evaluator.py`).
- **Round 2 (sau khi đóng toàn bộ 4 `MAJOR` + 7 lỗi biên tự phát hiện + chạy lại kiểm chứng):**
  - `brand-spec-reviewer` (`742b6ddc`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 2 MINOR` phi-chặn).
  - `brand-code-reviewer` (`dffcddb6`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 3 MINOR` phi-chặn).
  - Các `MINOR` phi-chặn được ghi nhận đầy đủ tại `DEBT.md` (`V6-U7A-DEBT-01`) để hoàn thiện trong `V6-U7B` trên Cloud Linux GPU.

---

## 4. Bằng Chứng Kiểm Chứng Sau Commit (`acaaa5d1`)

- **Full Worktree Pytest (`pytest -q debug_output/HYBRID-AI-V6-RND/v6-u7a-maniskill3-bridge-wt/tests`, binary root thật, không env override):** **`44 passed, 0 skipped, 0 failed`**, **`LEAKED_DAEMONS=0`**.
- **Bash Preflight (`training/run_v6_u7b_gpu.sh`, Git Bash):** `bash -n` `RC=0`, `7/7` ca âm tính fail-closed `RC=1` (kể cả tràn 64-bit `18446744073709551617`), `GRC_ORACLE_DEMOS=08` & `GRC_RUN_TAG=good_run-1.0` PASS.
- **Strict Local Gate (`./scripts/gate_local.sh --strict`, Git Bash):** **`LOCAL_GATE: PASS (Windows results do not certify Linux RT/coverage)`** — `Protected checksums: 9/9 PASS`, `0` token cấm RT/safety, `repo-contracts: 4/4`, `repo-core-kernel: 42/42`, `repo-hardware: 8/8`.
- **Trạng thái repo:** `9/9` root code repos `dirty = 0`; worktree `v6-u7a-maniskill3-bridge-wt` `dirty = 0`; `0` merge `main` cho `V6-U7A`; `0` push remote; giữ nguyên **`PENDING_LINUX_HW`**.

---

## 5. Giới Hạn & Bước Tiếp Theo (`V6-U7B` trên Cloud Linux GPU)

- **Chưa chạy thực tế (thuộc `V6-U7B` / `V6-U9`):** SAPIEN 3 Vulkan camera & PhysX tiếp xúc thật trên Linux NVIDIA GPU (`1x RTX 4090 / A10G`), huấn luyện `DP3` (`MIT`) thật trên `20–40` demos, truyền `VlaLanBridge` xuyên mạng LAN/Tailscale/SSH 2 máy thật, và chứng nhận Linux `PREEMPT_RT` + `gcovr` (`PENDING_LINUX_HW`).
- **Scope Fence đề xuất `V6-U7B` (`R2`, chờ người dùng duyệt ở New Thread):** tùy chọn hợp nhất `--no-ff` `V6-U7A` (`acaaa5d1`) vào `repo-perception-ai main`, tạo worktree `v6/u7b-dp3-mit-eval`, gắn camera Vulkan + PhysX contact thật cho `--backend maniskill3`, thêm `training/dp3_grc_adapter.py` (train/infer `DP3 MIT` trên cropped XYZ point cloud `0` màu), ghim commit SHA cố định cho `DP3 MIT` trong `training/run_v6_u7b_gpu.sh`, và chạy vòng khép kín 2-máy (`SHADOW_CANARY` D9 Energy Score + `ACTIVE_LEAF_SKILL` `0` `SafetyShield v2` reject) qua SSH tunnel / Tailscale về Máy 1 Windows (`PROD_DIFF <= 800`, `0` vendor weights/code, giữ `PENDING_LINUX_HW`).
