# Checkpoint Unit V6-U6B (`V6-U6B-PERCEPTION-SHADOW-POLICY-ENERGY-SCORE-AND-W2-E2E`)

- **Trạng thái:** `COMMITTED_LOCAL_READY` *(PENDING **Human Safety Review `R3 Simulation`** trước merge/HW; `0` merge `main`, `0` push remote; giữ nguyên `PENDING_LINUX_HW`)*
- **Ngày hoàn tất:** 2026-12-08
- **Risk Tier:** `R3` (`SHADOW_CANARY` async Policy Energy Score OOD scorer + D9 audit writer + Compile-Time SHM Isolation + Live 2-Daemon Wave 2 E2E — Antigravity V4 `AGENTS.md` #11–#14)
- **Kế hoạch liên quan:** [HYBRID-AI-V6-RND-MASTER-PLAN.md](HYBRID-AI-V6-RND-MASTER-PLAN.md), [V6-U6B.md](V6-U6B.md), [V6-U6A-checkpoint.md](V6-U6A-checkpoint.md), [V6-U2B-checkpoint.md](V6-U2B-checkpoint.md), [ADR-004](../../repo-docs/decisions/ADR-004-safety-shield.md), [ADR-009](../../repo-docs/decisions/ADR-009-ndof-mixed-revolute-prismatic-units.md), [ADR-010](../../repo-docs/decisions/ADR-010-two-tier-bounded-autonomy.md), [ADR-011](../../repo-docs/decisions/ADR-011-hybrid-vla-rnd-bridge-and-flywheel-v3.md)

---

## 1. Thông Tin Git & Phạm Vi `V6-U6B` (`repo-perception-ai`, `PROD_DIFF = 684 <= 800`)

- **Worktree:** `debug_output/HYBRID-AI-V6-RND/v6-u6b-perception-canary-wt`
- **Nhánh:** `v6/u6b-perception-policy-canary`
- **Local Commit SHA:** `a0ab6c26a952bf06f95b502177903f6526595b44` (`a0ab6c2`)
- **Parent SHA:** `c1415ed172cc40614d495cb584df03ae8aa4ddc0` (`v6/u2b-lerobot-v3`; `repo-perception-ai main @ 18544f2d` giữ `dirty = 0`)
- **Build staging:** `F:\grc_tmp\v6-u6b-build` (`Visual Studio 17 2022`, MSVC Release `/W4 /WX /utf-8`, `0W/0E`); đối chứng E2E với `debug_output/HYBRID-AI-V6-RND/v6-u6a-nvme-build/Release/robotcontroller_daemon.exe` (`V6-U6A @ 65047ff0`).
- **Cách ly compile-time (`0` liên kết SHM / RT):** `CMakeLists.txt` `0` diff; `F:\grc_tmp\v6-u6b-build\CMakeCache.txt` có `0` tham chiếu `robotcontracts`, `robot_hardware_sim`, `robotcore_kernel`, `abi_vla_v1`, `VlaRingBuffer`; khẳng định thêm bằng `#if __has_include(...)` trong `test_shadow_policy_energy_score_r3.cpp`.
- **Tổng diff (`7 files changed, 2988 insertions(+), 62 deletions(-)`):**
  1. **Mã sản phẩm (`PROD_DIFF = 684 <= 800` trên `include/ + src/`; `2/2` public headers `< 100 L`, `2/2` `.cpp <= 500 L`, `PerceptionDaemonHost.cpp +6 <= +8 L`):**
     - `include/robotperception/policy/PolicyCanaryScorer.hpp` (`92 < 100 L`) & `src/policy/PolicyCanaryScorer.cpp` (`435 <= 500 L`): `D7=A` validate độc lập không sửa `ModelRegistry.*` (`policy_id`, `policy_version <= 64`, `policy_sha256` 64-hex, `proposal_id`, `session_id` + bác `session_id_mismatch`, `workpiece_frame_id` bác `""`, `SHADOW_CANARY_DISABLED` fail-closed); `D8=A` Energy Score `HIL-UMI Eq. 4–6` `noexcept` chuẩn hóa theo horizon $H \in [1, 64]$, mẫu $N \in [1, 16]$ (wire-cap `<= 256 KiB` của `PerceptionDaemonHost.cpp:169`), `SortedSum` trên mảng stack cố định (`16`/`120`) đạt **bất biến hoán vị bit-exact (`0` ULP)**, Joint `3..11`-DOF (`ADR-009`) kiểm cứng zero-tail & trọng số `joint_weights` `(0, 1e6]`, $SE(3)$ xác minh `VerifyRigidTransformSE3` (`mm`/`m`, chấp nhận `active_joints: 0` hoặc `3..11` hoặc lược bỏ) dùng trắc địa $SO(3)$ $\theta = \operatorname{atan2}(\|\operatorname{skew}(R_a^T R_b)\|_2, \operatorname{tr}(R_a^T R_b) - 1)$ đảm bảo $d(A,A) = 0$ bit-exact ở biên `1e-6` và tránh khuếch đại $\arccos$ tại $0/\pi$; `PolicyExecState::status` dùng `const char*` `0`-heap `noexcept`, kiểm trần `kMaxThreshold` trong `BuildShadowPolicyD9Line`.
     - `include/robotperception/policy/ShadowCanaryRunner.hpp` (`99 < 100 L`, `+4/-1`, net `+3`) & `src/policy/ShadowCanaryRunner.cpp` (`491 <= 500 L`, `+85/-61`, net `+24`): `SubmitPolicyChunk(ShadowPolicyChunkJob)` & `ExecutePolicyChunk(...)`, dùng chung `WaitBoundedAndTrack` (`WaitHub` / `budget_ms` `< 500 ms` / `ThrGuard` / `kMaxInFlight = 4` / `test_hook_`), pre-alloc hàng đợi `EnqueueShadowTask`, ghi D9 `ai_predictions.jsonl` qua `WriteD9LineLocked(line, true)` bảo đảm `ts_ns` đơn điệu theo `steady_clock` đồng bộ với `robotcontroller_daemon`.
     - `src/policy/PerceptionDaemonHost.cpp` (`520 L`, `+6/-0 <= +8 L`): include `PolicyCanaryScorer.hpp` và route `"SUBMIT_SHADOW_POLICY_CHUNK"` sang `HandleSubmitShadowPolicyChunkIpc(...)`.
  2. **Bộ kiểm thử `R3` & Wave 2 Live 2-Daemon E2E mới:**
     - `tests/test_shadow_policy_energy_score_r3.cpp` (`1150 L`): đủ 4 nhóm `R3` (Unit / Property / Fuzz `11,000` ca `0` crash-throw / Timing & Hard-Timeout Isolation `< 500 ms` dưới `test_hook` ngủ `650 ms` & `throw` + `kMaxInFlight = 4` saturation) + compile-time `#if __has_include(...)` isolation.
     - `tests/test_v6_u6_wave2_e2e.py` (`1216 L`, `0` `pytest.skip`, strict fail-closed env override): `4` kịch bản Live 2-Daemon E2E kết nối thật `robotcontroller_daemon.exe` (`V6-U6A @ 65047ff0`) + `robotperception_daemon.exe` (`V6-U6B @ a0ab6c26`) gồm: (1) `SHADOW_CANARY` isolation (`blocked_shadow_writes > 0`, `pushed_chunks == 0`, `IDLE`) + D9 ID/OOD; (2) Active `SERVO_STREAM_VLA` (`VlaChunkPacketV1` `20,608 B` CRC-32C thật, chuyển động thật `> 0.01 rad`, `DISARM_VLA_STREAM` -> `STOP 2` -> `IDLE`, `last_reject_reason == "NONE"`, `last_stop_reason == "ipc_vla_disarm"`, `reject_ticks == 0`, D1–D9 sync skew `< 1 ms`) → `dataset_builder.py` + `lerobot_converter.py` (`--d9`, `action_mode="absolute"`, kiểm trực tiếp `ai_predictions.parquet`) + `evaluate_lerobot_dataset_gate` PASS `100%`; (3) LAN drop `LEASE_EXPIRED` -> `STOP 2` -> `STANDSTILL` -> `IDLE` + OOD gate `ood_trigger_rate_exceeded` + gộp `4` phiên sạch `"train"` + `1` phiên fault/safety D10 thật (`estop_assert`) → `quarantine_safety` tách khỏi `splits.train` & `meta/stats.json`, `quarantine_ratio = 0.20 <= 0.25` vượt gate; (4) `test_live_daemon_cleanup_zero_leaks_on_startup_and_teardown_errors` chứng minh `0` rò tiến trình / handle NTFS dưới lỗi khởi động & tắt.
  3. **Scope OUT (`0` diff):** `CMakeLists.txt`, `ModelRegistry.{hpp,cpp}`, `PerceptionDaemonHost.hpp`, `flywheel/*.py`, `9/9` file niêm phong, `ADR-001..011`, và `9/9` root code repos (`dirty = 0`).

---

## 2. Bằng Chứng Kiểm Chứng Hậu Sửa Cuối (`a0ab6c26`)

| Hạng mục kiểm chứng | Kết quả | Chi tiết |
|---|---|---|
| **Trần `PROD_DIFF` & Kích thước file** | **PASS (`684 <= 800`)** | `include/+src/ = 684`; `2/2` headers `< 100 L` (`92 / 99`); `2/2` `.cpp <= 500 L` (`435 / 491`); `PerceptionDaemonHost.cpp +6 <= +8 L`; `0` diff `CMakeLists.txt` / `ModelRegistry.*` / `flywheel/*.py`. |
| **MSVC Release `/W4 /WX` & Compile Isolation** | **`0W / 0E` (`0/5` link)** | `F:\grc_tmp\v6-u6b-build` sạch `0W/0E`; `CMakeCache.txt` có `0` tham chiếu `robotcontracts`/`robot_hardware_sim`/`robotcore_kernel`/`abi_vla_v1`/`VlaRingBuffer`; `#if __has_include` isolation PASS. |
| **CTest `repo-perception-ai` (`F:\grc_tmp\v6-u6b-build`)** | **`10/10` PASS** | `test_shadow_policy_energy_score_r3` `--gtest_repeat=2` (`12/12` PASS, `11,000` fuzz `0` crash, `[V6_U6B_ES_16x64_US] joint_p99=626.6–1092.9 us, se3_p99=1417.5–2526.2 us`, Active `< 500 ms` dưới `650 ms` hook/`throw`); `test_shadow_canary_runner` `--gtest_repeat=3` (`18/18` PASS). |
| **Live 2-Daemon Wave 2 E2E (`test_v6_u6_wave2_e2e.py`)** | **`6/6` lượt liên tiếp (`24/24` PASS)** | 5 lượt stress liên tiếp (`20.73s / 21.97s / 20.67s / 19.04s / 18.07s`) + lượt 6 trong full pytest: `0` skip, `0` flake, **`LEAKED_DAEMONS=0`** mọi lượt, D1–D9 sync skew `< 1 ms` nghiêm ngặt, `LeRobotDataset v3.0` + `evaluate_lerobot_dataset_gate` PASS. |
| **Full Pytest Suite (`repo-perception-ai/tests/`)** | **`32/32` PASS (`0` skip)** | `28/28` test Flywheel/LeRobot v3.0 hiện hữu + `4/4` Live 2-Daemon Wave 2 E2E (`0` regression, `0` flake). |
| **`./scripts/gate_local.sh --strict`** (Git Bash, Win/MSVC) | **`LOCAL_GATE: PASS`** | `Protected checksums: 9/9 PASS`; `0` token cấm RT/safety; `repo-contracts: 2/2 [0.07 s]`, `repo-core-kernel: 35/35 [17.77 s]`, `repo-hardware: 4/4 [0.19 s]` PASS. |
| **Round-2 + Delta Dual Independent Read-Only Review (`R3`)** | **`2/2 VERDICT: READY`** | `brand-code-reviewer` (`43147dbb`): **`READY`** (`0 BLOCKER / 0 MAJOR / 0 MINOR` trên exact final bytes, đóng `MINOR-1` Round-2); `brand-spec-reviewer` (`cea2fdf2`): **`READY`** (`0 BLOCKER / 0 MAJOR`, `0` nới tolerance, ghi chú `MINOR` phi-chặn tại `V6-U6B-DEBT-01`). |
| **Vệ sinh Git & Sibling Repos** | **PASS (`9/9` clean)** | `git diff --cached --check` exit `0`; worktree sạch tại `a0ab6c26a952bf06f95b502177903f6526595b44` (parent `c1415ed172cc40614d495cb584df03ae8aa4ddc0`); `v6-u6a-controller-vla-wt` sạch tại `65047ff0`; `9/9` root code repos `dirty = 0`; `0` merge, `0` push, `0` xóa file. |

---

## 3. Wave 2 Stop/Go Gate, Cổng Còn Hiệu Lực & Bước Tiếp Theo

- **Trạng thái Wave 2 (`V6-U3`..`V6-U6B`):** **100% mã nguồn + kiểm chứng simulation/bench trên Machine 1 (Windows/MSVC) đã hoàn tất và `COMMITTED_LOCAL_READY` trên các worktree độc lập** (đủ 4 nhóm `R3` Unit / Property / Fuzz `>= 10,000` / Timing + bẫy `0`-heap + `sizeof(SafetyConfig)==792` & `25 offsetof` + `abi_rt_v1.h` bit-identical + cấm `SHADOW_CANARY` ghi SHM cả runtime lẫn compile-time + Live 2-Daemon E2E → `LeRobotDataset v3.0` gate PASS + `2/2 READY` Dual Read-Only Review cho từng unit).
- **Cổng bắt buộc còn hiệu lực trước merge/Wave 3:**
  1. **Human Safety Review (`R3 Simulation`)** cho chuỗi Wave 2 `R3`: `V6-U4A` (`75daf99f`), `V6-U4B` (`be3fd0d6`), `V6-U5A` (`454454b8`), `V6-U5B` (`d341e73a`), `V6-U6A` (`65047ff0`), `V6-U6B` (`a0ab6c26`) (kèm `V6-U3` `R2` `4ba2e491` / `4e89d29d` và Wave 1 `V6-U1..V6-U2B` nếu gộp merge về `main`).
  2. Giữ nguyên **`PENDING_LINUX_HW`** tới Wave 4 (`V6-U9`: Linux `PREEMPT_RT` >= 60 s idle/loaded, `TSan`/`ASan`, GCC/`gcovr` coverage thật `Shield 100%` / `Core >= 85%`, và thử phần cứng thật).
- **Nợ phi-chặn:** Ghi nhận `V6-U6B-DEBT-01` (`P3`) trong `DEBT.md`; giữ `V6-U6A-DEBT-01` (`P2`, `D6=A` đồng bộ `D2` `force_d2.jsonl` + cờ `FT_STATUS_VALID` trước khi bật thu/train có F/T đầu Wave 3).
- **Bước tiếp theo khuyến nghị:** Mở **New Thread** thực hiện **Human Safety Review (`R3 Simulation`) & quyết định merge nhánh Wave 1 + Wave 2**, sau đó khởi động **Wave 3 (`V6-U7`: `ManiSkill3` URDF/CAD GRC → `LeRobotDataset v3.0` → `DP3 MIT` qua `SERVO_STREAM_VLA` `SHADOW_CANARY` & Active Leaf Skill)**.
