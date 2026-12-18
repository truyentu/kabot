# Checkpoint Hợp Nhất Wave 1 + Wave 2 & Ký Duyệt `R3 Simulation` (`V6-W2-CONSOLIDATION-R3-SIGNOFF`)

- **Trạng thái:** `CONSOLIDATED_ON_MAIN_R3_SIM_SIGNED_OFF` *(Chủ dự án đã chính thức ký duyệt **Human Safety Review `R3 Simulation`** cho toàn chuỗi Wave 2 `V6-U4A..V6-U6B` và hợp nhất `--no-ff` sạch 5 repo tại root; `0` push remote; giữ nguyên **`PENDING_LINUX_HW`** tới hết `V6-U9`)*
- **Ngày hoàn tất:** 2026-12-08
- **Phê duyệt nguồn:** Phiên `/grill-me` 6/6 quyết định với Chủ dự án (2026-12-08):
  - **Q1:** Ký duyệt `R3 Simulation` Wave 2 + cấp quyền `git merge --no-ff` cục bộ 5 repo theo thứ tự `contracts -> hardware -> core-kernel -> controller-app -> perception-ai` (`0` push remote, giữ `PENDING_LINUX_HW`).
  - **Q2:** Cấp quyền xóa đích danh đúng 3 thư mục build MSVC thuần (`v6-u6a-nvme-build`, `v6-u1-app-safety-dataplane-wt/build`, `v6-u2a-controller-dp-wt/build`, giữ nguyên 100% git/worktrees/`*.json`/`.audit/`) + cài relocated SDK Wave 2 ngay trên NVMe `E:`.
  - **Q3:** Tách tiểu-unit **`V6-U6C` (`R2`)** đóng trọn `V6-U6A-DEBT-01` (`ForceTorqueLogger D2` + `LastCommandedJointPositions11` + sửa bitmask `FT_STATUS_VALID` trong `lerobot_converter.py`) ngay trên Máy 1 trước `V6-U7A` → `V6-U7B`.
  - **Q4:** Hoàn thiện & kiểm chứng 100% mã nguồn trên Máy 1 (`V6-U6C` → `V6-U7A` kèm script bootstrap 1-lệnh Linux GPU + mock LAN E2E), rồi chạy `V6-U7B` trên Cloud GPU thuê theo giờ (`1x RTX 4090 / A10G` qua SSH tunnel / Tailscale).
  - **Q5:** Dùng `generic_6axis` (`robot_package_valid.yaml`) làm tay máy chính cho bài toán Pick-and-Place phôi kim loại trên `ManiSkill3` + sinh thêm URDF phụ cho `ndof_cobot_7r` (`0` assets `CC BY-NC`, đối chiếu FK `< 1e-4 m`).
  - **Q6:** Đóng gói sạch không vendor repo lớn (`requirements-gpu.txt` cho Máy 2), thực thi Bước 0 hợp nhất ngay và trình Scope Fence `V6-U6C` (`R2`) cho New Thread.

---

## 1. Ma Trận 5 Repo Đã Hợp Nhất `--no-ff` Tại Root (`9/9` Root Code Repos `dirty = 0`)

| Thứ tự | Repo | Nhánh chính tại root | Merge Commit SHA (`--no-ff`) | Parents (`base` + `feature tip`) | Gói / Mốc đã gộp |
|---:|---|---|---|---|---|
| **1** | `repo-contracts` | `main` | `6be4158cabb360e5c036577ca621a0b3c162ee76` (`6be4158c`) | `80cc42a4` + `4ba2e491` (`v6/u3-contracts-vla`) | `robotcontracts 0.1.1` (`abi_vla_v1.h`, `abi_rt_v1.h` bit-identical) |
| **2** | `repo-hardware` | `m1/simulator` | `fb76110e6cb8d7e4c27bb58c0e812e159f900b2a` (`fb76110e`) | `00080f74` + `4e89d29d` (`v6/u3-hardware-vla`) | `robot_hardware_sim 0.1.1` (`VlaRingBuffer`, `ContactWallBench`) |
| **3** | `repo-core-kernel` | `m2/m2-03-geometric-jacobian` | `23fb54ba458d3d88b38385e70d2b3c1b7a5634e9` (`23fb54ba`) | `fb14ba0e` + `d341e73a` (`v6/u5b-core-cbf-qp11`) | `robotcore_kernel 0.13.0` (`V6-U4A..V6-U5B`: `Ruckig<11>` MIT, `FdccAdmittance`, `SafetyShield v2` / `RtCycle v2`, `NdofCbfQp11`) |
| **4** | `repo-controller-app` | `main` | `e836486ae05f22d707330501cf21513c8a2fe4a8` (`e836486a`) | `1ca1671e` + `65047ff0` (`v6/u6a-controller-vla-stream`) | `V6-U1` + `V6-U2A` + `V6-U6A` (`SERVO_STREAM_VLA` 1 kHz + Watchdog + ZMQ LAN Proxy) |
| **5** | `repo-perception-ai` | `main` | `1226997a6b4c2beab3cd1988f2922ecb40fb9a41` (`1226997a`) | `18544f2d` + `a0ab6c26` (`v6/u6b-perception-policy-canary`) | `V6-U2A` + `V6-U2B` + `V6-U6B` (`LeRobotDataset v3.0` + `PolicyCanaryScorer` D9 + Live 2-Daemon E2E) |

- **4 repo HMI giữ nguyên bất biến (`dirty = 0`):** `repo-hmi @ 0ea5600b`, `repo-hmi-kuka @ 545c8efe`, `repo-hmi-studio @ 671b7878`, `repo-hmi-cobot @ f1d363b7`.
- **Relocated Wave 2 SDK trên NVMe `E:`:** `debug_output/HYBRID-AI-V6-RND/reloc_w2_consolidated/{contracts,hardware,core_kdl_on}` — **`5.27 MB`**, **`35` public `.hpp`**, **`0` `.pdb`**, **`0` header Ruckig bên thứ 3**, **`0` path leaks** (trỏ cố định cho `repo-controller-app/build`, không phụ thuộc USB tháo rời `F:`).
- **Dung lượng đĩa sau dọn 3 thư mục build thuần đã duyệt & rebuild root:** `E:` trống **`3.59 GB`** (tăng từ `1.23 GB`), `F:` trống **`6.57 GB`**.

---

## 2. Bằng Chứng Kiểm Chứng Sau Hợp Nhất Tại Root

| Hạng mục kiểm chứng | Kết quả | Chi tiết xác minh trực tiếp |
|---|---|---|
| **`./scripts/gate_local.sh --strict`** (Git Bash, Win/MSVC Release) | **`LOCAL_GATE: PASS`** | `Protected checksums: 9/9 PASS`; `0` token cấm RT/safety trên `src/rt` & `src/safety` mới của `0.13.0`; **`repo-contracts: 4/4 PASS`**, **`repo-core-kernel: 42/42 PASS` (`26.38 s`)**, **`repo-hardware: 8/8 PASS` (`4.12 s`)**. *(Ghi nhận trung thực: 2 lượt chạy trước gặp jitter micro-timing `< 3/25 µs` khi tiến trình ngoài trên host kéo CPU lên `94%–99.7%`; ngay khi CPU hạ nhiệt đã PASS 100% không sửa bất kỳ tolerance nào.)* |
| **`repo-perception-ai` Root Build & CTest (`1226997a`)** | **`0W/0E`, `10/10` PASS (`6.65 s`)** | `CMakeCache.txt` có **`0/5` liên kết cấm** (`robotcontracts`/`robot_hardware`/`robotcore_kernel`/`abi_vla_v1`/`VlaRingBuffer`); toàn bộ `10/10` CTest PASS gồm `test_shadow_canary_runner` (`2.83 s`) & `test_shadow_policy_energy_score_r3` (`2.02 s`). |
| **`repo-perception-ai` Root Pytest + Live 2-Daemon E2E** | **`32/32` PASS (`67.03 s`, `0` skip)** | Trỏ tường minh `GRC_V6_U6A_CONTROLLER_DAEMON_EXE=repo-controller-app/build/Release/robotcontroller_daemon.exe` & `GRC_V6_U6B_PERCEPTION_DAEMON_EXE=repo-perception-ai/build/Release/robotperception_daemon.exe` vừa hợp nhất tại root — vượt trọn `SHADOW_CANARY` isolation, Active `SERVO_STREAM_VLA` → `LeRobotDataset v3.0` gate, LAN drop `LEASE_EXPIRED` + `4+1` quarantine, `LEAKED_DAEMONS=0`. |
| **`repo-controller-app` Root Build & Wave 1+2 CTest (`e836486a`)** | **`0W/0E` (`48` targets), `10/10` PASS (`87.99 s`)** | Liên kết `reloc_w2_consolidated` trên NVMe `E:`; PASS 100%: `test_v6_u6a_servo_stream_vla_r3` (`6.84 s`), `test_v6_u2a_flywheel_parity` (`0.38 s`), `test_v6_u1_safety_and_dataplane` (`1.09 s`), `test_b22_canary_autonomy_ipc` (`3.74 s`), `test_bounded_autonomy_8gate_r3` (`23.00 s`), `test_continuous_weld_daemon_ipc` (`34.45 s`), `test_d3_clock_sync` (`9.15 s`), `test_dataplane_d1_disk_guard` (`0.29 s`), `test_flywheel_daemon_ipc` (`3.69 s`), `test_ndof_plan_and_d1` (`4.88 s`). |
| **Vệ sinh Git & Governance** | **`9/9` clean (`dirty = 0`)** | Toàn bộ 9 root code repos `dirty = 0`; `9/9` file niêm phong nguyên vẹn; `0` push remote; giữ nguyên **`PENDING_LINUX_HW`**. |

---

## 3. Cổng Còn Hiệu Lực & Bước Tiếp Theo (`V6-U6C` → `V6-U7A` → `V6-U7B`)

- **Cổng bắt buộc còn hiệu lực:** Giữ nguyên **`PENDING_LINUX_HW`** (cấm vận hành phần cứng thật tới Wave 4 `V6-U9`: Linux `PREEMPT_RT` soak 2-process `>= 60 s` idle/loaded, `TSan`/`ASan`, GCC/`gcovr` `Shield 100% line+branch` / `Core >= 85%`, và Human Safety Review `R3` HW).
- **Bước tiếp theo ngay:** Trình phê duyệt Scope Fence **`Unit V6-U6C` (`R2`)** ở **New Thread** để đóng trọn `V6-U6A-DEBT-01` (`ForceTorqueLogger` `force_d2.jsonl`, `LastCommandedJointPositions11()`, sửa bitmask `FT_STATUS_VALID` trên `lerobot_converter.py`, và thêm fallback root daemon vào `test_v6_u6_wave2_e2e.py`), sau đó bước vào **`V6-U7A` (`R2`)** (Clean-Room GRC URDF + LAN 2-Máy Bridge + `ManiSkill3` env & Oracle Collector + 1-lệnh Linux GPU bootstrap).
