# Kế Hoạch Triển Khai Unit V6-U6B (`V6-U6B-PERCEPTION-SHADOW-POLICY-ENERGY-SCORE-AND-W2-E2E`)

- **Trạng thái:** `COMMITTED_LOCAL_READY` @ `a0ab6c26a952bf06f95b502177903f6526595b44` *(Đã vượt Round-2 + Delta Dual Independent Read-Only Review `2/2 VERDICT: READY` [`0 BLOCKER / 0 MAJOR`], local commit sạch trên worktree `v6-u6b-perception-canary-wt` nhánh `v6/u6b-perception-policy-canary`; PENDING **Human Safety Review `R3 Simulation`** trước merge/HW; giữ `PENDING_LINUX_HW`, `0` merge `main`, `0` push remote)*
- **Last updated:** 2026-12-08
- **Risk Tier:** `R3` (`SHADOW_CANARY` async Policy Energy Score OOD scorer + D9 audit writer + Live 2-Daemon Wave 2 E2E — Antigravity V4 `AGENTS.md` #11–#14; bắt buộc 4 nhóm test `R3` Unit / Property / Fuzz `>= 10,000` / Timing + compile-time isolation + live 2-daemon pytest `0` skip >= 2 lượt `0` flake + `./scripts/gate_local.sh --strict` PASS + Dual Read-Only Review `2/2 READY` + **Human Safety Review `R3` Sim** trước merge/HW)
- **Tài liệu nền:** [HYBRID-AI-V6-RND-MASTER-PLAN.md](HYBRID-AI-V6-RND-MASTER-PLAN.md), [V6-U6A-checkpoint.md](V6-U6A-checkpoint.md), [V6-U2B-checkpoint.md](V6-U2B-checkpoint.md), [ADR-004](../../repo-docs/decisions/ADR-004-safety-shield.md), [ADR-009](../../repo-docs/decisions/ADR-009-ndof-mixed-revolute-prismatic-units.md), [ADR-010](../../repo-docs/decisions/ADR-010-two-tier-bounded-autonomy.md), [ADR-011](../../repo-docs/decisions/ADR-011-hybrid-vla-rnd-bridge-and-flywheel-v3.md)

---

## 1. Worktree, Nền Xếp Chồng & Scope Fence

- **Worktree đích:** `debug_output/HYBRID-AI-V6-RND/v6-u6b-perception-canary-wt`
- **Nhánh đích:** `v6/u6b-perception-policy-canary` xếp chồng từ `v6/u2b-lerobot-v3 @ c1415ed172cc40614d495cb584df03ae8aa4ddc0` (tạo từ `repo-perception-ai`; giữ `9/9` root code repos `dirty = 0`).
- **Build tạm:** `F:\grc_tmp\v6-u6b-build` (`Visual Studio 17 2022`, MSVC Release `/W4 /WX /utf-8`, `CMAKE_TOOLCHAIN_FILE=C:/vcpkg/scripts/buildsystems/vcpkg.cmake`).
- **Daemon `V6-U6A` đối chứng E2E:** `debug_output/HYBRID-AI-V6-RND/v6-u6a-nvme-build/Release/robotcontroller_daemon.exe` (fallback `F:\grc_tmp\v6-u6a-build\Release\robotcontroller_daemon.exe` hoặc env `GRC_V6_U6A_CONTROLLER_DAEMON_EXE`).
- **Files Allowed (`PROD_DIFF <= 800` trên `repo-perception-ai/{include,src}/`, mọi public header `< 100 L`, mọi `.cpp` mới/sửa `<= 500 L`, `PerceptionDaemonHost.cpp` `+<= 8 L`):**
  1. `repo-perception-ai/include/robotperception/policy/PolicyCanaryScorer.hpp` (mới, `< 100 L`)
  2. `repo-perception-ai/src/policy/PolicyCanaryScorer.cpp` (mới, `<= 500 L`)
  3. `repo-perception-ai/include/robotperception/policy/ShadowCanaryRunner.hpp` (`+<= 3` dòng ròng -> `<= 99 < 100 L`)
  4. `repo-perception-ai/src/policy/ShadowCanaryRunner.cpp` (`+<= 25` dòng ròng -> `<= 492 <= 500 L`)
  5. `repo-perception-ai/src/policy/PerceptionDaemonHost.cpp` (`+<= 8 L`: route `"SUBMIT_SHADOW_POLICY_CHUNK"`)
  6. `repo-perception-ai/tests/test_shadow_policy_energy_score_r3.cpp` (mới, 4 nhóm `R3` + compile-time isolation)
  7. `repo-perception-ai/tests/test_v6_u6_wave2_e2e.py` (mới, Live 2-Daemon Wave 2 E2E, `0` silent skip)
- **Scope OUT (`0` diff):** `CMakeLists.txt` (`0` link `robotcontracts`/`robot_hardware_sim`/`robotcore_kernel`), `ModelRegistry.{hpp,cpp}`, `PerceptionDaemonHost.hpp`, `flywheel/*.py`, `9/9` file niêm phong, `ADR-001..011`, `CURRENT_STATE.md`, `DEBT.md`, `HYBRID-AI-V6-RND-MASTER-PLAN.md`, và `9/9` root code repos (`dirty = 0`).

---

## 2. Thiết Kế Kỹ Thuật (`D7=A`, `D8=A`)

### 2.1. `PolicyCanaryScorer` (`include/robotperception/policy/PolicyCanaryScorer.hpp`, `src/policy/PolicyCanaryScorer.cpp`)
- **Giới hạn cứng (Wire-cap `<= 256 KiB` của `PerceptionDaemonHost.cpp:169`):**
  - `kMaxPolicySamples = 16`, `kMaxPolicyHorizon = 64`, `kMinPolicyJoints = 3`, `kMaxPolicyJoints = 11`, `kDefaultOodEnergyThreshold = 5.0`.
- **Xác thực danh tính độc lập `D7=A` (`0` sửa `ModelRegistry.*`):**
  - `policy_id`: `contracts::IsSafePerceptionId`
  - `policy_version`: `contracts::IsSafePerceptionId` và `size() <= 64` (cấm `'|'`, ký tự điều khiển, DOS reserved)
  - `policy_sha256`: `ModelRegistry::IsValidSha256Hex` (`64` hex thường)
  - `proposal_id`: `contracts::IsSafePerceptionId`
  - `session_id`: tùy chọn; nếu có key thì phải là chuỗi hợp lệ `contracts::IsSafePerceptionId` và gắn xuống bản ghi D9
  - `workpiece_frame_id`: tùy chọn (mặc định `"base"`), bắt buộc vượt `IsSafePerceptionId` (từ chối chuỗi rỗng tường minh `""`)
  - Nếu cả `pl["session_id"]` và `req_session_id` đều khác rỗng thì bắt buộc khớp nhau (`session_id_mismatch` fail-closed)
  - Kiểm `shadow_runner_.IsEnabled()` fail-closed -> trả `ERROR` với `error_code = "SHADOW_CANARY_DISABLED"`.
- **Toán học Energy Score `HIL-UMI Eq. 4–6` (`D8=A`, `noexcept`):**
  - Chuẩn hóa trung bình theo horizon: $\rho(A, B) = \frac{1}{H}\sum_{t=0}^{H-1} d(a_t, b_t)$ để ngưỡng $\tau_P = 5.0$ bất biến theo $H \in [1, 64]$.
  - Có `eval_chunk`: $E = \max\!\left(0,\; \frac{1}{N}\sum_{i=1}^N \rho(A_{\text{eval}}, A^{(i)}) - \frac{1}{2N(N-1)}\sum_{i\ne j}\rho(A^{(i)}, A^{(j)})\right)$ ($N=1 \Rightarrow \text{spread}=0,\; E = \rho(A_{\text{eval}}, A^{(1)})$).
  - Không có `eval_chunk`: $E = \frac{1}{2N(N-1)}\sum_{i\ne j}\rho(A^{(i)}, A^{(j)})$ ($N=1 \Rightarrow E = 0.0$), trùng đại số với leave-one-out Energy Score.
  - Sắp xếp mảng khoảng cách cố định trên stack (`16` / `120` double) trước khi cộng để đạt **bất biến hoán vị chính xác bit-for-bit** (`0` ULP).
  - **Joint-space (`3..11`-DOF, `ADR-009`):** nhận mảng độ dài `active_joints` hoặc `11` (nếu `11` thì kiểm cứng zero-tail `[active_joints..10] == 0.0` fail-closed); khoảng cách weighted $L_2$ chống tràn `max_s * sqrt(sum((w_k * dq_k / max_s)^2))` với `w_k` hữu hạn dương trong `(0, 1e6]` (mặc định `1.0`).
  - **SE(3)-space:** mỗi bước là ma trận 4×4 (`16` double row-major) xác minh qua `scene_graph::VerifyRigidTransformSE3`; kết hợp tịnh tiến `m` (`mm * 1e-3` khi `position_unit == "mm"` mặc định, `m` khi `"m"`) và trọng số quay × góc trắc địa $SO(3)$ `rad` tính bằng $\theta = \operatorname{atan2}(\|\operatorname{skew}(R_a^T R_b)\|_2,\; \operatorname{tr}(R_a^T R_b) - 1)$ (tránh khuếch đại $O(\sqrt{\varepsilon})$ của $\arccos$ quanh $0/\pi$, bảo toàn $d(A, A) = 0$ bit-exact trên mọi ma trận hợp lệ kể cả sát biên `1e-6` của `VerifyRigidTransformSE3`, đối xứng bit-exact và bất biến trái $SE(3)$) theo chuẩn tích $d = \operatorname{hypot}(d_t, w_R \theta)$ (thỏa bất đẳng thức tam giác nên $E \ge 0$ luôn đúng).

### 2.2. Tích Hợp Bất Đồng Bộ Trong `ShadowCanaryRunner` & `PerceptionDaemonHost`
- `ShadowCanaryRunner.hpp` (`+3` dòng ròng -> `99 < 100 L`): forward-declare `ShadowPolicyChunkJob`, thêm `SubmitPolicyChunk(ShadowPolicyChunkJob)` và `ExecutePolicyChunk(const ShadowPolicyChunkJob&)`, mở rộng `QueuedTask` với `uint8_t kind` + `std::shared_ptr<ShadowPolicyChunkJob> policy`.
- `ShadowCanaryRunner.cpp` (`+<= 25` dòng ròng -> `<= 492 <= 500 L`): dùng chung bộ chờ có chặn `WaitBoundedAndTrack` (tái sử dụng `WaitHub` / `budget_ms` `< 500 ms` / `ThrGuard` / `kMaxInFlight = 4` / `test_hook_`), ghi D9 `ai_predictions.jsonl` qua `WriteD9LineLocked(line, true)` bảo đảm `ts_ns` đơn điệu nghiêm ngặt theo `steady_clock` (cùng đồng hồ với `robotcontroller_daemon`).
- `PerceptionDaemonHost.cpp` (`+6 <= +8 L`): include `PolicyCanaryScorer.hpp` và route `"SUBMIT_SHADOW_POLICY_CHUNK"` sang `HandleSubmitShadowPolicyChunkIpc(...)`.

---

## 3. Kế Hoạch Kiểm Chứng `R3` (Dừng Trước `git commit` Chờ Dual Review)

1. **Giới hạn diff & vệ sinh mã:** `PROD_DIFF <= 800`, header `< 100 L`, `.cpp <= 500 L`, `PerceptionDaemonHost.cpp +<= 8 L`, `0` sửa `CMakeLists.txt`/`ModelRegistry.*`/`flywheel/*.py`, `git diff --check` sạch, `9/9` root code repos `dirty = 0`.
2. **Build MSVC Release `/W4 /WX` (`0W/0E`):** tại `F:\grc_tmp\v6-u6b-build`.
3. **10/10 CTest PASS** gồm `test_shadow_policy_energy_score_r3` đủ 4 nhóm `R3` + compile-time isolation `__has_include` (`0` phụ thuộc `robotcontracts`/`robot_hardware_sim`/`robotcore_kernel`):
   - **Unit:** Joint 3..11-DOF zero-tail, SE(3) `VerifyRigidTransformSE3` (`mm`/`m`, det=-1, shear, NaN), $N=1$, `16x64` wire-cap `<= 256 KiB` & từ chối `17`/`65`/`>256 KiB`, `D7=A` (`IsSafePerceptionId`, cấm `'|'`, `IsValidSha256Hex`, `SHADOW_CANARY_DISABLED`).
   - **Property:** bất biến hoán vị, bất biến biến đổi cứng $SE(3)$ ($G \cdot T$), properness $E_{\text{OOD}} \gg E_{\text{ID}}$ trên cả `eval_chunk` lẫn ensemble đa đỉnh, bất biến horizon $H \in \{1, 4, 16, 32, 64\}$, không âm $E \ge 0$.
   - **Fuzz:** `>= 10,000` payload biến dạng / ngẫu nhiên qua cả `ComputePolicyEnergyScore` lẫn `HandleSubmitShadowPolicyChunkIpc` (`0` crash, `0` throw, fail-closed `100%`).
   - **Timing & Hard-Timeout Isolation:** `SUBMIT_SHADOW_POLICY_CHUNK` + Active `SCAN_EXTRACT_SEAM` `< 500 ms` ngay cả khi `test_hook` ngủ `650 ms` hoặc `throw`, kiểm `kMaxInFlight` saturation (`4` slot) không rò luồng, đo latency `16x64` Joint/SE(3).
4. **100% pytest PASS (`28/28` cũ + `test_v6_u6_wave2_e2e.py`, `0` skip, lặp `test_v6_u6_wave2_e2e.py` `>= 2` lượt `0` flake):**
   - (1) Live `SHADOW_CANARY` isolation (`blocked_shadow_writes > 0`, `pushed_chunks == 0`, `IDLE`) + D9 Energy Score ID/OOD (`ai-d9/0.1`, `shadow_canary`, `session_id`, monotonic `ts_ns`, `policy_id/version/sha256`).
   - (2) Live Active `SERVO_STREAM_VLA` sạch (`assign_deterministic_split == "train"`, `VlaChunkPacketV1` `20,608 B` Castagnoli CRC-32C thật, chuyển động thật, ID `SUBMIT_SHADOW_POLICY_CHUNK` skew `< 1 ms`, `DISARM_VLA_STREAM` -> `STOP 2` -> `IDLE`, `0` D10) -> `dataset_builder.py` + `lerobot_converter.py` (`action_mode="absolute"`, `--d9`) + `evaluate_lerobot_dataset_gate` **PASS 100%**.
   - (3) Live Fail-Closed LAN Drop `LEASE_EXPIRED` -> `STOP 2` -> `STANDSTILL` -> `IDLE` (`0` Shield reject) + phiên OOD (`ood_energy_score > 5.0` -> `is_ood_trigger == True`, gate phát hiện `ood_trigger_rate_exceeded`) + tập gộp `4` phiên sạch `"train"` + `1` phiên fault/safety D10 thật (`estop_assert`) -> `quarantine_safety` tách khỏi `splits.train` & `meta/stats.json`, `quarantine_ratio = 0.20 <= 0.25` vượt gate!
5. **`./scripts/gate_local.sh --strict` PASS** (`LOCAL_GATE: PASS`).

---

## 4. Kết Quả Kiểm Chứng Thực Tế (Hậu Sửa Cuối — `COMMITTED_LOCAL_READY` @ `a0ab6c26`)

- **Diff & Kích thước Product (`repo-perception-ai/{include,src}/`):**
  - `include/robotperception/policy/PolicyCanaryScorer.hpp`: `92 L` (`< 100 L`, `PolicyExecState::status` dùng `const char*` 0-heap `noexcept`)
  - `src/policy/PolicyCanaryScorer.cpp`: `435 L` (`<= 500 L`; chấp nhận `active_joints: 0` trên SE(3) khớp D9 cũng như lược bỏ hoặc `3..11`, bác bool/âm/float/`1..2`/`>11`)
  - `include/robotperception/policy/ShadowCanaryRunner.hpp`: `99 L` (`+4/-1`, `+3` net `<= +3`, `< 100 L`)
  - `src/policy/ShadowCanaryRunner.cpp`: `491 L` (`+85/-61`, `+24` net `<= +25`, `<= 492 <= 500 L`)
  - `src/policy/PerceptionDaemonHost.cpp`: `520 L` (`+6/-0 <= +8 L`)
  - **Tổng `PROD_DIFF` (thêm + xóa + mới):** `684 <= 800 L`.
  - **Scope OUT (`0` diff):** `CMakeLists.txt`, `ModelRegistry.{hpp,cpp}`, `PerceptionDaemonHost.hpp`, `flywheel/*.py`, `9/9` file niêm phong, `CURRENT_STATE.md`, `DEBT.md`, `HYBRID-AI-V6-RND-MASTER-PLAN.md`, `9/9` root code repos (`dirty = 0`). `git diff --check` sạch; `CMakeCache.txt` có `0` tham chiếu `robotcontracts`/`robot_hardware_sim`/`robotcore_kernel`.
- **Tests mới:**
  - `tests/test_shadow_policy_energy_score_r3.cpp` (`1150 L`; bổ sung phủ IPC `active_joints: 0`/`6` trên SE(3), biên `ParseU8Range` gồm bool `true`/`false`, `null`, `"6"`, `-1`/`INT64_MIN`, `0.0`/`6.0`, `1`/`2`/`12`/`256`/`UINT64_MAX` trên cả `joint` lẫn `se3`, `joint_weights` hợp lệ 6 & 11 phần tử zero-tail, bác `non_zero_joint_weights_tail`, bool/âm/`> 1e6`)
  - `tests/test_v6_u6_wave2_e2e.py` (`1216 L`, `0` `pytest.skip`, strict fail nếu env override trỏ file không tồn tại; sửa dứt điểm `MAJOR-1` leak tiến trình/file handle trên mọi nhánh lỗi/startup/teardown — gồm `zctx.destroy(linger=0)` chống deadlock `zctx.term()`, `_force_kill_and_reap` chống race `PermissionError` khi `kill()`, retry `PermissionError` NTFS tạm thời trên `ready_file`, bác non-object `ready_file`, `winmm.timeBeginPeriod(1)`/`timeEndPeriod(1)` + tight-loop `GET_VLA_STREAM_STATE` + tail `2.5 ms` + `if cancel.is_set(): return` giữ skew nghiêm ngặt `< 1 ms` trên Windows non-RT, `min_chunks`/`max_chunks = 60` bảo đảm biên chuyển động `> 0.01 rad` dưới tải cao, `d_perm_fail.start(timeout_s=1.5)` — + unit test chứng minh `0` leak, và `MINOR-5` khóa tường minh `last_reject_reason == "NONE"` & `last_stop_reason == "ipc_vla_disarm"` trên mọi phiên sạch)
- **MSVC Release `/W4 /WX` & CTest (`F:\grc_tmp\v6-u6b-build`):**
  - Build: `0W / 0E`.
  - `ctest -C Release --output-on-failure`: **`10/10` PASS (`13.09 s`)**.
  - `test_shadow_policy_energy_score_r3.exe --gtest_repeat=2`: **`12/12` PASS (`0` flake)**, compile-time `#if __has_include(...)` isolation PASS, `11,000` fuzz cases (`0` crash/throw), `[V6_U6B_ES_16x64_US] joint_p99=626.6–1092.9 us, se3_p99=1417.5–2526.2 us`, Active `SCAN_EXTRACT_SEAM` `< 500 ms` dưới `test_hook` ngủ `650 ms` & `throw` + `kMaxInFlight=4` saturation + `SHADOW_QUEUE_FULL` IPC backpressure + regression $d(M_\varepsilon, M_\varepsilon) = 0.0$ / $\theta = 180.0^\circ$ / `workpiece_frame_id=""` / `session_id_mismatch` / SE(3) `active_joints: 0` / biên `ParseU8Range` / `joint_weights` IPC.
  - `test_shadow_canary_runner.exe --gtest_repeat=3`: **`18/18` PASS (`0` flake)**.
- **Live 2-Daemon Wave 2 E2E & Full Pytest (`repo-perception-ai/tests/`):**
  - `test_v6_u6_wave2_e2e.py` **`5/5` lượt stress liên tiếp hậu sửa cuối**: `4/4` PASS mỗi lượt (`20.73 s / 21.97 s / 20.67 s / 19.04 s / 18.07 s`, **`LEAKED_DAEMONS=0`** mọi lượt).
  - Toàn bộ suite `tests/` (lượt `6` liên tiếp của `test_v6_u6_wave2_e2e.py`): **`32/32` PASS (`0` skip, `0` flake — tổng `6/6` lượt E2E liên tiếp = `24/24` PASS, `0` leaked daemon processes)**.
  - Mọi phiên sạch Active VLA (`E2E #2` + `4` phiên sạch trong `E2E #3`) đều dừng tường minh bởi `DISARM_VLA_STREAM` (`last_reject_reason == "NONE"`, `last_stop_reason == "ipc_vla_disarm"`, `reject_ticks == 0`).
- **Lưu ý thực nghiệm ổ đĩa trên host Windows:** Ổ `C:` trên host kiểm thử đầy `98.3%`, nên harness `test_v6_u6_wave2_e2e.py` sử dụng cơ chế `--sim-pin-dir` (`sim_disk_probe = 1 TB / 500 GB`) có sẵn trong `robotcontroller_daemon_main.cpp:56-89` để tránh host `C:` kích hoạt `d1_shedding_active=true` ngoài ý muốn.
- **Cổng `gate_local.sh --strict`, Dual Read-Only Review & Local Commit:**
  - `./scripts/gate_local.sh --strict`: **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `CTEST repo-contracts: 2/2 PASS [0.07 s]`, `CTEST repo-core-kernel: 35/35 PASS [17.77 s]`, `CTEST repo-hardware: 4/4 PASS [0.19 s]`).
  - **Round-2 + Delta Dual Independent Read-Only Review (`R3`):** **`2/2 VERDICT: READY`** (`brand-code-reviewer` `43147dbb` `0/0/0` & `brand-spec-reviewer` `cea2fdf2` `0/0` + ghi chú `MINOR` phi-chặn tại `V6-U6B-DEBT-01`).
  - **Local Commit:** `a0ab6c26a952bf06f95b502177903f6526595b44` trên nhánh `v6/u6b-perception-policy-canary` (parent `c1415ed172cc40614d495cb584df03ae8aa4ddc0`); `9/9` root code repos `dirty = 0`; xem [V6-U6B-checkpoint.md](V6-U6B-checkpoint.md).
