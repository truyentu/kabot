# Checkpoint Unit V6-U3 (`V6-U3-VLA-ABI-SHM-RING-AND-CONTACT-BENCH`)

- **Trạng thái:** `COMMITTED_LOCAL_READY` — **HOÀN TẤT UNIT ĐẦU TIÊN CỦA WAVE 2 (`V6-U3`)** (`0` merge `main`/`m1/simulator`, `0` push remote; giữ nguyên `PENDING_LINUX_HW`)
- **Ngày hoàn tất:** 2026-12-07
- **Risk Tier:** `R2` (Contracts C11/C++17 POD ABI, CMake `0.1.1` relocatable packaging, lock-free SPSC SHM ring buffer + Lease Watchdog, deterministic 1 kHz contact-wall bench — Antigravity V4 `AGENTS.md` #11–#14)
- **Kế hoạch liên quan:** [HYBRID-AI-V6-RND-MASTER-PLAN.md](HYBRID-AI-V6-RND-MASTER-PLAN.md), [V6-U3.md](V6-U3.md), [ADR-006](../../repo-docs/decisions/ADR-006-hard-rt-pod-v1.md), [ADR-009](../../repo-docs/decisions/ADR-009-ndof-mixed-revolute-prismatic-units.md), [ADR-011](../../repo-docs/decisions/ADR-011-hybrid-vla-rnd-bridge-and-flywheel-v3.md)

---

## 1. Thông Tin Git & Phạm Vi `V6-U3` (`2` Repo, `PROD_DIFF = 743 <= 800`, `3/3` Public Header `< 100` Dòng)

1. **`repo-contracts` (`0.1.0 -> 0.1.1`, `SameMinorVersion`, `ARCH_INDEPENDENT`):**
   - **Worktree:** `debug_output/HYBRID-AI-V6-RND/v6-u3-contracts-vla-wt`
   - **Nhánh:** `v6/u3-contracts-vla`
   - **Local Commit SHA:** `4ba2e49196101738b65a50cbeec89f7b5b636394` (`4ba2e491`)
   - **Parent SHA:** `80cc42a45f5cb08687f0bd5183ec8e6f141ef3d7` (`repo-contracts main`, giữ `dirty=0`)
   - **Diff (`8 files changed, 266 insertions(+), 8 deletions(-)`):**
     - `include/robotcontracts/abi_rt_v1.h`: **0 thay đổi** — Git blob `5da11ad8c7aeb1208ca830d6beb9ed69f984f26e` bit-identical 100%.
     - `include/robotcontracts/abi_vla_v1.h` *(mới, **`84 < 100` dòng**)*: thuần C11/C++17 POD (`0` atomic, `0` STL), `VlaActionWaypointV1` (`320 B`), `VlaChunkHeaderV1` (`128 B`), `VlaChunkPacketV1` (`20,608 B`), `FtWrenchFeedbackV1` (`128 B`), đều `alignas(64)` / `_Alignas(64)`, `0` implicit padding, hằng ISO C11 chuẩn (`UINT32_C(1..16)`, `VLA_COORD_*`, `VLA_FRAME_*`, `FT_STATUS_*`).
     - `CMakeLists.txt` (`+6/-2`), `README.md` (`+10/-6`), `tests/vla_layout_checks.h` (`+72`), `tests/test_abi_vla_c.c` (`+41`), `tests/test_abi_vla_cpp.cpp` (`+15`), `tests/consumer/{main.c,main.cpp}` (`+23/-1`, `+17/-1`).
2. **`repo-hardware` (`0.1.0 -> 0.1.1`, `SameMinorVersion`, `find_dependency(robotcontracts 0.1.1 CONFIG)`):**
   - **Worktree:** `debug_output/HYBRID-AI-V6-RND/v6-u3-hardware-vla-wt`
   - **Nhánh:** `v6/u3-hardware-vla`
   - **Local Commit SHA:** `4e89d29dbaf44239a5930254334c25ad49d874b2` (`4e89d29d`)
   - **Parent SHA:** `00080f746222876eb8ca3aa3b7a0eaf1f50b884a` (`repo-hardware m1/simulator`, giữ `dirty=0`)
   - **Diff (`9 files changed, 1445 insertions(+), 5 deletions(-)`):**
     - `include/simulator/VlaRingBuffer.hpp` *(mới, **`83 < 100` dòng**)* & `src/VlaRingBuffer.cpp` *(mới, `275` dòng)*: `namespace simulator`, `VlaShmRingBufferV1` (`sizeof == 82,624`, `alignof == 64`, đệm rõ 60/60/56B không C4324, `is_always_lock_free`, lock-free SPSC `TryPush`/`TryPopLatest` với `RingPopStatus::{Empty, Ok, CorruptedIndices}`), Castagnoli CRC-32C (`0x82F63B78` trên `[0..75] + [80..20607]`), validator 5 nhóm fail-closed (`ValidateVlaChunkPacket` & `ValidateFtWrenchFeedback`), và `VlaLeaseWatchdog` (member `scratch_` tránh zero-init 20.6 KiB trên stack ở tick rỗng 1 kHz, kẹp trần saturating `effective_expiry_ns`, kiểm lệch `ring.SessionEpoch()` bên ngoài tức thời, kiểm clock đơn điệu, tăng `active_session_epoch` & reset `last_chunk_id = 0` khi dừng an toàn).
     - `include/simulator/ContactWallBench.hpp` *(mới, **`79 < 100` dòng**)* & `src/ContactWallBench.cpp` *(mới, `222` dòng)*: `namespace simulator`, mô hình tiếp xúc tường cứng đơn phương Kelvin-Voigt 1 kHz + hàng đợi trễ cố định `delay_ticks in [0..16]` ms + mô-men $\boldsymbol{\tau} = \mathbf{r}_{\text{sensor}\to\text{tcp}} \times \mathbf{f}$ + bù trọng lực / tare / nhiễu Gaussian xorshift64* tất định theo seed + `FT_STATUS_*` & latch `OVERLOAD` + chốt fail-closed tràn `Norm3(wall_normal) == +Inf` & tràn lực `-1e308`; cung cấp sẵn 3 preset `CompliantPad (1e4)`, `HardSteel (1e5)`, `RigidFixture (5e5 N/m)`; `0` phụ thuộc `repo-core-kernel`.
     - `CMakeLists.txt` (`+15/-4`), `cmake/robot_hardware_sim-config.cmake.in` (`+1/-1`), `tests/test_vla_ring_buffer.cpp` (`+474`), `tests/test_contact_wall_bench.cpp` (`+252`), `tests/consumer/main.cpp` (`+44`).
     - `PosixChannel.hpp`, `hardware_sim.cpp`, `Mailbox.hpp`, `SimulatedDrive.{hpp,cpp}`: **0 thay đổi**.

---

## 2. Bằng Chứng Kiểm Chứng Hậu Sửa Cuối (`4ba2e491`, `4e89d29d`)

| Hạng mục kiểm chứng | Kết quả | Chi tiết |
|---|---|---|
| **Trần `PROD_DIFF` & Public Headers** | **PASS (`743 <= 800`, `3/3 < 100`)** | `abi_vla_v1.h=84`, `VlaRingBuffer.hpp=83`, `ContactWallBench.hpp=79`, `VlaRingBuffer.cpp=275`, `ContactWallBench.cpp=222` (`743` dòng `include/+src/`; tính cả toàn bộ CMake & README = `784 <= 800`). |
| **`abi_rt_v1.h` Bit-Identical** | **PASS (`0` diff)** | Git blob `HEAD:include/robotcontracts/abi_rt_v1.h` = `5da11ad8c7aeb1208ca830d6beb9ed69f984f26e` trùng khớp 100% `repo-contracts main @ 80cc42a4`. |
| **MSVC Release `/W4 /WX` & CTest (`repo-contracts`)** | **`0W/0E`, `4/4` PASS (`0.57 s`)** | `test_abi_c`, `test_abi_cpp`, `test_abi_vla_c`, `test_abi_vla_cpp` PASS 100% (C11 `C_EXTENSIONS OFF` + C++17). |
| **MSVC Release `/W4 /WX` & CTest (`repo-hardware`)** | **`0W/0E`, `8/8` PASS (`3.57 s`)** | `test_simulator` (`9`), `test_mailbox` (`2`), `test_vla_ring_buffer` (`8`: 50k 2-thread SPSC `0` torn read, `0`-heap trap, `uint32_t` wraparound, RFC 3720 CRC-32C KAT + tamper, Lease `UINT64_MAX` clamping, epoch bump, backward clock, `out_pkt` immutability, `11`-DOF), `test_contact_wall_bench` (`4`: 3 độ cứng `1e4/1e5/5e5`, `delay_ticks=16`, tare, torque sat, `wall_normal=1e200` & `-1e308` fail-closed, `0`-heap, `[CONTACT_WALL_1KHZ_NS] ticks=100000 p50=100 p99=100 max=49400`), và `4/4` ABI tests. |
| **Relocated Split-Prefix Consumer & Negatives** | **`15/15` PASS (`0` `.pdb`, `0` leak)** | Bằng chứng [v6_u3_reloc_checks.json](../../debug_output/HYBRID-AI-V6-RND/v6-u3-reloc-20261207_163321/v6_u3_reloc_checks.json): cài đặt & di dời độc lập `robotcontracts 0.1.1` (`5` files) + `robot_hardware_sim 0.1.1` (`9` files); consumer `0.1` & `0.1.1` đều PASS; toàn bộ negative (`0.2`, `1.0`, `0.1.2`, `0.0`, `COMPONENTS NonExistent`, ghép `hardware 0.1.1` vs `contracts 0.1.0`) đều `FAIL_CLOSED_PASS`; `pdb_count=0`, `leak_count=0`. |
| **`./scripts/gate_local.sh --strict`** (Git Bash, Win/MSVC) | **`LOCAL_GATE: PASS`** | `Protected checksums: 9/9 PASS`; `0` token cấm RT/safety; `repo-contracts: 2/2` (`0.12 s`), `repo-core-kernel: 35/35` (`18.61 s`), `repo-hardware: 4/4` (`0.33 s`). |
| **Round-2 Dual Read-Only Subagent Review (`R2`)** | **`2/2 VERDICT: READY`** | `brand-spec-reviewer` (`480050c8`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 0 MINOR`); `brand-code-reviewer` (`f2fd6acc`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 0 MINOR`). *(Vòng 1 phát hiện `3 MAJOR` + `MINOR` đã xử lý dứt điểm 100% và tái kiểm chứng toàn bộ.)* |
| **Vệ sinh Git & Sibling Repos** | **PASS (`9/9` clean)** | Cả 2 worktree sạch sau commit, `git diff --cached --check` sạch; `9/9` code repos chính tại root `dirty=0`; `0` merge, `0` push, `0` xóa file. |

---

## 3. Giới Hạn Còn Lại & Bước Tiếp Theo
- **Giới hạn:** Giữ nguyên **`PENDING_LINUX_HW`** (`PosixChannel` `shm_open`/`mmap`/`fstat`/`mlock` Linux `PREEMPT_RT` >=60s & `gcovr` coverage thuộc `V6-U9`); 2 commit `V6-U3` nằm trên worktree cục bộ (`0` merge `main`/`m1/simulator`, `0` push).
- **Nợ kỹ thuật mới:** **`0`** (không phát sinh mục mới trong `DEBT.md`).
- **Bước tiếp theo:** Khảo sát chỉ đọc & lập Scope Fence cho **`Unit V6-U4` (`R3`, `repo-core-kernel`)**: vendor `Ruckig<11>` Community (`MIT`, `-fno-exceptions`, `0`-heap, kẹp $a_f$ có dấu) + `SafetyDynamicLimitsPod` (`j_max[11]`, giữ `sizeof(SafetyConfig) == 792`) + `FDCC / Deviation Admittance + Energy Tank` + rollback `q_virt`/`Ruckig` trên cả `CLAMP` lẫn `REJECT` (`RtCycle.cpp`).
