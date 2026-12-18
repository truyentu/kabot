# Master Plan: HYBRID-AI-V6-RND (`SERVO_STREAM_VLA` + `LeRobotDataset v3.0` + Full-Loop Simulation/Bench E2E)

- **Trạng thái:** WAVE_1_WAVE_2_WAVE_3_CODE_AND_U8_DEBT01_CONSOLIDATED_R3_SIM_SIGNED_OFF_READY_CLOUD_GPU *(Wave 1 + Wave 2 + `V6-U6C` + `V6-U7A` + `V6-U7B` + **`V6-U8` (`R3 Simulation Signed Off`)** + **`V6-U8-DEBT01` (`R2`, đóng `#1/#2/#4/#5`)** ĐÃ hợp nhất `--no-ff` sạch trọn vẹn tại root [`repo-controller-app @ a32aff36`, `repo-perception-ai @ ac0dc88b`, `56/56` root pytest PASS `353.67 s` `0` skip `LEAKED_DAEMONS=0`, `gate_local.sh --strict` PASS `9/9`, `9/9` root code repos `dirty=0`]; **cả `V6-U7B` lẫn `V6-U8` sẵn sàng chạy thực nghiệm Cloud Linux GPU ngay** theo [V6-W3-CLOUD-GPU-RUNBOOK.md](V6-W3-CLOUD-GPU-RUNBOOK.md); giữ nguyên **`PENDING_LINUX_HW`** tới Wave 4 `V6-U9`)*
- **Last updated:** 2026-12-09
- **Workflow:** Antigravity V4 ([AGENTS.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/AGENTS.md) sau `ORCH-11`, trần `<= 800` dòng product diff/unit trên `src/`, `0` sửa 9 file niêm phong)
- **Tài liệu nền & bằng chứng (`80/80` PDF):**
  - Master Synthesis: [00_SYNTHESIS_HYBRID_AI_ARCHITECTURE_FOR_GRC.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/research/deep_dives/00_SYNTHESIS_HYBRID_AI_ARCHITECTURE_FOR_GRC.md)
  - 4 tập Deep Dive: [01_RT_BRIDGE_COMPLIANCE_AND_CBF_SAFETY.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/research/deep_dives/01_RT_BRIDGE_COMPLIANCE_AND_CBF_SAFETY.md), [02_INTRINSIC_SKILL_LLM_AND_3D_PERCEPTION.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/research/deep_dives/02_INTRINSIC_SKILL_LLM_AND_3D_PERCEPTION.md), [03_VLA_3D_POLICY_AND_DATA_FLYWHEEL.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/research/deep_dives/03_VLA_3D_POLICY_AND_DATA_FLYWHEEL.md), [04_DATA_TELEOP_SIM_AND_FLYWHEEL.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/research/deep_dives/04_DATA_TELEOP_SIM_AND_FLYWHEEL.md)
  - ADR đi kèm: [ADR-011-hybrid-vla-rnd-bridge-and-flywheel-v3.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/repo-docs/decisions/ADR-011-hybrid-vla-rnd-bridge-and-flywheel-v3.md) *(trạng thái `Accepted`, không sửa `ADR-001..010`)*
  - Kế hoạch thực thi tham chiếu (không tạo ROADMAP song song): [controller-execution-roadmap.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/roadmap/controller-execution-roadmap.md), [CURRENT_STATE.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/CURRENT_STATE.md), [DEBT.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/DEBT.md)

---

## 0. Bảng 9 Quyết Định Đã Chốt Qua `/grill-me` (2026-12-07)

| # | Nhánh quyết định | Quyết định đã chốt với Chủ dự án |
|---:|---|---|
| **Q1** | **Mục tiêu ưu tiên 6–12 tháng** | Ưu tiên xây **Prototype R&D tích hợp thử nhanh VLA / 3D Policy (`DP3`/`SmolVLA`/Force) trên simulation/bench trước**, chưa đặt nặng thương mại hóa Hàn ngay |
| **Q2** | **Mốc nghiệm thu (North-Star Demo)** | **Full-Loop Simulation/Bench E2E:** Thu dữ liệu (`D1+D2+D4`) → `LeRobotDataset v3.0` → chạy `DP3`/`SmolVLA` (+ Force) qua **`SERVO_STREAM_VLA` (`SHM + RTC + Ruckig<11> + FDCC + OS-CBF + SafetyShield 1 kHz`)** → chứng minh cả `SHADOW_CANARY` lẫn Active Leaf Skill an toàn |
| **Q3** | **Hạ tầng Compute & OS** | **Tách 2 máy / 2 môi trường:** Máy 1 (Windows/MSVC hiện tại — `0` GPU NVIDIA): code & kiểm chứng `100%` lõi C++ Hard-RT, Bridge, Flywheel & contact bench xác định; Máy 2 (Linux GPU Workstation / Cloud GPU): chạy `ManiSkill3`/`Isaac Lab` + `DP3`/`SmolVLA` + `RTC` nối qua LAN/IPC |
| **Q4** | **Thang Policy & Task chủ lực** | **Thang 2 bậc sạch bản quyền:** (1) **`DP3` (`MIT`, `10–40` demo)** cho gắp/tiếp cận 3D trên `ManiSkill3` → (2) **`SmolVLA 450M` (`Apache-2.0`, native `LeRobot v3.0`) + nhánh Force clean-room** (`100 Hz` F/T + cổng tiếp xúc $\phi$ / `CRAFT VIB`) cho **Peg-in-Hole / Surface Wiping** qua `FDCC + OS-CBF + SafetyShield 1 kHz` |
| **Q5** | **Phạm vi xử lý nợ cũ** | **Cắt gọn thông minh:** Chỉ gom lỗi chạm trực tiếp vòng E2E R&D (`DP-01..DP-09` Flywheel, `3` khoảng trống RT/Safety `repo-core-kernel`, sửa `if/else` seam `SkillFlowFrontendCompiler#L193` + hardcode capsule radii `6R/11-DOF` + `B21-DEBT-01`); giữ tách `LaserSeamTracker`, `AiSkillComposer`, `CI-U10`, `B24/B25` sang làn riêng |
| **Q6** | **Chiến lược thư viện lõi C++17** | **Vendor `Ruckig` Community (`MIT`, `-fno-exceptions`, `0`-heap)** cho Type-V S-curve + **viết clean-room C++17 `0`-heap `NdofCbfQp11`** (`n<=11, M<=128`, dual active-set Goldfarb-Idnani / ADMM) theo đúng phong cách `NdofSolverInternal.cpp` (`0` phụ thuộc ngoài) |
| **Q7** | **Kỷ luật bản quyền `LICENSE`** | **Commercial-Clean là đường chính** (`DP3 MIT`, `SmolVLA Apache-2.0`, `Ruckig MIT`, `LeRobot Apache-2.0`, `cuRobo`/`SAM 2 Apache-2.0`, URDF/CAD riêng GRC) + cho phép thư mục `research_eval/` cách ly (không vào release) để so chuẩn `GR00T-N1-2B`/`FoundationPose`; **cấm tuyệt đối `AGPL-3.0` (`FastSAM`) & mã không `LICENSE` (`SAM-6D`)** |
| **Q8** | **Lưu trữ `D1/D2/D3` ở C++** | **Giữ C++ `0`-thư-viện-nặng (không cài Arrow C++ trên Windows/MSVC):** C++ ghi luồng xoay vòng (`<= 64 MB`/chunk, bỏ lặp 6+11 khớp) → Python `flywheel/lerobot_converter.py` (`pyarrow` sẵn có) nén trực tiếp sang **ZSTD Parquet `LeRobotDataset v3.0`** |
| **Q9** | **Đầu ra điều phối ngay** | Xuất bản đồng thời: (1) Master Plan này, (2) dự thảo `ADR-011` (`Proposed`), và (3) Scope Fence chi tiết cho **`Unit V6-U1` (`R2`)** sẵn sàng phê duyệt code ở New Thread |

---

## 1. Bảng Master Tracker (1 Nguồn Theo Dõi Duy Nhất Cho Mọi New Thread)

> **Quy tắc bất biến toàn chương trình:** `sizeof(SafetyConfig) == 792` (`25 offsetof`), [abi_rt_v1.h](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/repo-contracts/include/robotcontracts/abi_rt_v1.h) thuần C11 (`0` atomic), `SafetyShield` 1 kHz không bypass (`ADR-004`), `9/9` protected checksums PASS, giữ `PENDING_LINUX_HW` tới hết Wave 3, mỗi Unit `PROD_DIFF <= 800` dòng trên `src/`.

| Unit ID | Wave | Risk | Môi trường | Repo đích chính | Trạng thái | Commit / Nhánh | Checkpoint & Gate ra |
|---|---|---|---|---|---|---|---|
| **`V6-U0`** | W0 | `R1` | Docs | `repo-docs` | `ACCEPTED` | `ADR-011 Accepted` | Đã chốt `ADR-011` (`Accepted`), cập nhật `decisions/README.md` & đính chính `DATA_MODEL.md#L287` (`Force-GELLO` thay `UMI` cho hàn) |
| **`V6-U1`** | W1 | `R2` | Win/MSVC | `repo-controller-app` | `CONSOLIDATED_ON_MAIN` | `cdbc1383` → merged `main @ e836486a` | `PROD_DIFF=798<=800` · `gate_local.sh --strict` PASS (`9/9`) · Dual Review `2/2 READY` · Xem [V6-U1-checkpoint.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/plans/V6-U1-checkpoint.md) |
| **`V6-U2A`** | W1 | `R2` | Win/MSVC+Py | `repo-perception-ai`, `repo-controller-app` | `CONSOLIDATED_ON_MAIN` | `5a390dc7`/`94ff6577` → merged `1226997a`/`e836486a` | Vá trọn `DP-01..DP-09` + đóng `V6-U1-DEBT-01` #1 (`PROD_DIFF=733<=800`, `22/22` pytest, `9/9 + 8/8` CTest, `gate_local --strict` PASS, Dual Review `2/2 READY`) · Xem [V6-U2A-checkpoint.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/plans/V6-U2A-checkpoint.md) |
| **`V6-U2B`** | W1 | `R2` | Win/Python | `repo-perception-ai` | `CONSOLIDATED_ON_MAIN` | `c1415ed1` → merged `main @ 1226997a` | `flywheel/lerobot_converter.py` `LeRobotDataset v3.0` (`ZSTD Parquet`, `meta/info.json`, `meta/stats.json` `q01..q99`, `ffv1 gray12le [0.15, 2.50] m` `.mkv` + `libx264` `.mp4`, bộ lọc 4 tầng) + `evaluate_lerobot_dataset_gate` (`PROD_DIFF=779<=800`, `28/28` pytest, `9/9` CTest, `gate_local --strict` PASS, Dual Review `2/2 READY`) · Xem [V6-U2B-checkpoint.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/plans/V6-U2B-checkpoint.md) |
| **`V6-U3`** | W2 | `R2` | Win/MSVC | `repo-contracts`, `repo-hardware` | `CONSOLIDATED_ON_MAIN` | `4ba2e491`/`4e89d29d` → merged `6be4158c`/`fb76110e` | `abi_vla_v1.h` (`320/128/20,608/128 B`, `0` atomic, `abi_rt_v1.h` bit-identical) + `VlaRingBuffer` (`82,624 B`, CRC-32C, Lease Watchdog) + `ContactWallBench` 1 kHz (`1e4/1e5/5e5`, `p50=p99=100 ns`, `0`-heap) · `PROD_DIFF=743<=800`, `15/15` relocated (`0` PDB/leak), `gate_local --strict` PASS, Dual Review `2/2 READY (0/0/0)` · Xem [V6-U3-checkpoint.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/plans/V6-U3-checkpoint.md) |
| **`V6-U4A`** | W2 | **`R3`** | Win/MSVC | `repo-core-kernel` | `CONSOLIDATED_R3_SIM_SIGNED_OFF` | `75daf99f` → merged `23fb54ba` *(SDK `0.12.0`)* | Vendor `pantor/ruckig v0.15.3` MIT (`28` files, SHA-512, `37/37 RUCKIG_THROW`, hidden `OBJECT` lib) + `SafetyDynamicLimitsPod` (`104 B`, full-`(v0,a0)` stopping envelope) + `0`-heap/`0`-`<chrono>` `VlaRuckigAdapter` (`40 KiB`, look-ahead, Catmull-Rom, 2-sided ULP `af` clamp, STOP 2 `PositionInterface`, `SyncFromFeedback`) · `PROD_DIFF=798<=800`, `38/38` CTest, `11/11` R3 suite, `31/31` probes, no-except smoke PASS, relocated `KDL=ON/OFF` `0` leak (`8/8` neg), `gate_local --strict` PASS, Round-2 Dual Review `2/2 READY (0/0/0)` · Xem [V6-U4A-checkpoint.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/plans/V6-U4A-checkpoint.md) |
| **`V6-U4B`** | W2 | **`R3`** | Win/MSVC | `repo-core-kernel` | `CONSOLIDATED_R3_SIM_SIGNED_OFF` | `be3fd0d6` → merged `23fb54ba` *(SDK `0.12.1`)* | `FdccAdmittance` **Backward Euler A-stable** (`5A` 6D Cartesian + `5B` 11-DOF Joint, `4 KiB` POD, `0` `<algorithm>`/`<new>`/`<chrono>`, `XYZ_TOOL_AXIS_5DOF` đẳng hướng + `ScaleAngularUniform`, `ComputeStableFdccParams`) + Energy Tank 2-Pass (`harvest=0.8`, 2-chiều rollback $T=\min(T_{\text{pre}},T_{\text{post}})$) + Series-PC tùy chọn + `RtCycle.cpp:83` `CLAMP` rollback & `RtRollbackEventPod` (`376 B`, `0` VLA trong `RtCycle.hpp`) · `PROD_DIFF=686<=800`, `40/40` CTest, `12/12` R3 + `54/54` ContactWallBench 1 kHz (`0` overload), `noexcept` & `/showIncludes` `0/0`, relocated `KDL=ON/OFF` `5/5` pos / `10/10` neg / `0` leak, `gate_local --strict` PASS, Round-2 Dual Review `2/2 READY (0/0/0)` · Xem [V6-U4B-checkpoint.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/plans/V6-U4B-checkpoint.md) |
| **`V6-U5A`** | W2 | **`R3`** | Win/MSVC | `repo-core-kernel` | `CONSOLIDATED_R3_SIM_SIGNED_OFF` | `454454b8` → merged `23fb54ba` *(SDK `0.12.2`)* | `SafetyShield::Verify v2` (`SafetyShieldV2Types.hpp` `69 L`, `2432 B` opaque companion, `0`-bypass delegation `ADR-004`, secant `j_max` + tập phanh $\Omega$ safeguarded Illinois/bisection + 0-tolerance ULP guard, `WorkspaceZoneMonitor` độc lập luôn `REJECT`) + `RtCycle v2` theo dõi gia tốc cát tuyến fail-closed (`sizeof(SafetyConfig)==792` & `RtRollbackEventPod==376 B` nguyên vẹn) · `PROD_DIFF=782<=800`, `41/41` CTest, `10/10` R3 (`p50=2.2..4.0 / p99=3.7..6.8 µs`), `noexcept` & `/showIncludes` `0/0/0`, relocated `KDL=ON/OFF` `6/6` pos / `10/10` neg / `0` leak, `gate_local --strict` PASS, Dual Review `2/2 READY` (`0/0/3` -> `V6-U5A-DEBT-01`) · Xem [V6-U5A-checkpoint.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/plans/V6-U5A-checkpoint.md) |
| **`V6-U5B`** | W2 | **`R3`** | Win/MSVC | `repo-core-kernel` | `CONSOLIDATED_R3_SIM_SIGNED_OFF` | `d341e73a` → merged `23fb54ba` *(SDK `0.13.0`)* | Clean-room C++17 `0`-heap `NdofCbfQp11` (`84 L` forward-decl, 4 POD `72/272/1616/312 B`, `GoldfarbIdnaniQp11` `209 L` khử biến ghim + `2n<=22` cận hộp ngầm giữ trọn `M=128` dòng CBF + `(J,R)` KKT refinement, `NdofCbfQp11.cpp` `483 L` 2 chế độ mục tiêu + 3 Jacobian tách bạch + 5 họ rào chắn + soft TEB đối xứng hành lang hẹp + `0`-slack discrete jerk-limited `BACKUP_BRAKING`) · `PROD_DIFF=796<=800` (`0` sửa file cũ), `42/42` CTest, `9/9` R3 + 1 kHz closed-loop `5A`/`5B` (`0` Shield v2 CLAMP/REJECT trên 10,500 mẫu), `noexcept` & `/showIncludes` `0/0/0/0`, relocated `KDL=ON/OFF` `4/4` pos / `11/11` neg / `0` leak, `gate_local --strict` PASS, Round-2 Dual Review `2/2 READY` (`Code 0/0/0`, `Spec 0/0/1` -> `V6-U5B-DEBT-01`) · Xem [V6-U5B-checkpoint.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/plans/V6-U5B-checkpoint.md) |
| **`V6-U6A`** | W2 | **`R3`** | Win/MSVC | `repo-controller-app` | `CONSOLIDATED_R3_SIM_SIGNED_OFF` | `65047ff0` → merged `main @ e836486a` | `SERVO_STREAM_VLA` 1 kHz (`VlaRingWriterGate` Dekker `seq_cst` cấm `SHADOW_CANARY` ghi SHM + `VlaLeaseWatchdog` CRC-32C/`first_chunk_timeout_ns` + `Ruckig<11>` + `FDCC` 5A/5B + 9-DOF frame + `NdofCbfQp11` + `RtCycle v2` `0`-bypass + decoupled OTG anti-windup + `WELD_ARC_START` lockout + ZMQ `PULL`/`PUB` proxy) · `PROD_DIFF=792<=800`, `18/18` R3 (`kdl_on`/`kdl_off`), `46/48` CTest (`0` reg), `gate_local --strict` PASS, Round-2 Dual Review `2/2 READY` (`bbe23d7c` & `62efd10e`) · Xem [V6-U6A-checkpoint.md](V6-U6A-checkpoint.md) |
| **`V6-U6B`** | W2 | **`R3`** | Win/MSVC+Py | `repo-perception-ai` | `CONSOLIDATED_R3_SIM_SIGNED_OFF` | `a0ab6c26` → merged `main @ 1226997a` | `PolicyCanaryScorer` (`D7=A` độc lập `0` sửa `ModelRegistry`, `D8=A` Energy Score `HIL-UMI Eq. 4–6` chuẩn hóa $H \in [1,64]$, `SortedSum` bit-exact, Joint 3..11-DOF zero-tail & $SE(3)$ `atan2` $SO(3)$ geodesic, trần `<=256 KiB` `16x64`) + `ShadowCanaryRunner` async `< 500 ms` ghi D9 + Live 2-Daemon Wave 2 E2E (`V6-U6A` + `V6-U6B` → `LeRobotDataset v3.0` gate) · `PROD_DIFF=684<=800`, `0/5` SHM link, `10/10` CTest, `6/6` E2E (`24/24` PASS, `LEAKED=0`), `32/32` pytest (`0` skip), `gate_local --strict` PASS, Round-2+Delta Dual Review `2/2 READY` (`43147dbb` & `cea2fdf2`) · Hợp nhất tại [V6-W2-CONSOLIDATION-R3-SIGNOFF-checkpoint.md](V6-W2-CONSOLIDATION-R3-SIGNOFF-checkpoint.md) |
| **`V6-U6C`** | W2→W3 | `R2` | Win/MSVC+Py | `repo-controller-app`, `repo-perception-ai` | `CONSOLIDATED_ON_MAIN` | `865987bc`/`08be6757` → merged `a32aff36`/`759c6396` | Đóng `V6-U6A-DEBT-01` (#1..#3) + `V6-U6B-DEBT-01` (#5, #6): `ForceTorqueLogger` (`force_d2.jsonl`, `FtWrenchFrameName()`, disk-shedding `>90%`, stateful FDCC `FT_STALE` + `VALID\|OVERLOAD` fault propagation, NTFS junction fail-closed) + `LastCommandedJointPositions11()` + archive `force_d2.jsonl` + parity bitmask `FT_STATUS_VALID` trên `lerobot_converter.py` + Live 2-Daemon `D1+D2+D9` E2E · Đã hợp nhất `--no-ff` root (`a32aff36`/`759c6396`), rebuild liên kết `reloc_w2_consolidated` (`50/50` targets `0W/0E`, `11/11 + 10/10` CTest, `35/35` pytest `0` skip), xóa đích danh `v6-u6c-ctrl-nvme-build` · Xem [V6-U6C-checkpoint.md](V6-U6C-checkpoint.md) |
| **`V6-U7A`** | W3 | `R2` | Win/Py (sẵn Linux GPU) | `repo-perception-ai` | `CONSOLIDATED_ON_MAIN` | `acaaa5d1` → merged `main @ 9ccb2926` | **Nền North-Star Bậc 1 (sạch bản quyền `0` assets `CC BY-NC`):** `sim/grc_urdf_generator.py` (`generic_6axis_e2` chính + `ndof_cobot_7r` phụ, `_StrictYamlLoader`, `collision.capsule_radii_mm` & `urdf_ndof` parity, Live FK `< 1e-4 m` vs daemon) + `sim/vla_lan_bridge.py` (`20,608 B` CRC-32C neo `obs_ts_ns`, Lazy-Pirate `REQ`, Tailscale/SSH tunnel, cách ly cứng `SHADOW_CANARY` `0`-PUSH D9-only & `ACTIVE_LEAF_SKILL`) + `sim/maniskill3_grc_pickplace.py` (`PickPlaceWorkpiece-GRC-v0` + Oracle `(s_t,a_t)` -> `LeRobotDataset v3.0`) + `evaluate_digital_twin_policy_gate` + `training/{requirements-gpu.txt,run_v6_u7b_gpu.sh}` · Đã hợp nhất `--no-ff` root `9ccb2926` (`44/44` root pytest PASS `0` skip `LEAKED_DAEMONS=0`) · Xem [V6-U7A-checkpoint.md](V6-U7A-checkpoint.md) |
| **`V6-U7B`** | W3 | `R2` | Cloud Linux GPU ↔ Win | `repo-perception-ai` | `CONSOLIDATED_ON_MAIN` | `2644091a` → merged `main @ 8e701c6d` | **North-Star Bậc 1 (`DP3 MIT`, đóng `V6-U7A-DEBT-01` #1 & #3):** `training/dp3_grc_adapter.py` (`LeRobotDataset v3.0` `0`-quarantine, `0`-color XYZ dùng chung `sample_cropped_xyz_fg_bg`, `dp3-mit-torch` & `smoke-knn`, 0-ULP C++ Energy Score parity, Digital Twin Gate holdout `seed=1042`, Live `VlaLanBridge` `SHADOW_CANARY` D9 + `ACTIVE_LEAF_SKILL` push-before-D9 + `--vla-pub-bind`/`--vla-pull-bind`) + hoàn thiện `--backend maniskill3` (Vulkan RGB/Depth/PC + PD drive + `set_qvel(0)` + SAPIEN 3 ECS + post-step re-sync + zero-penetration 6R/7R + PhysX `get_contacts()`) + `run_v6_u7b_gpu.sh` ghim SHA `47385d9d` & `GRC_EVAL_BRIDGE_ONLY=1` · Đã hợp nhất `--no-ff` root `8e701c6d` (`49/49` root pytest PASS `241.81 s`, `0` skip, `LEAKED_DAEMONS=0`) · Xem [V6-U7B-checkpoint.md](V6-U7B-checkpoint.md) |
| **`V6-U8`** | W3 | **`R3`** | Linux GPU ↔ Win | `repo-perception-ai` | `CONSOLIDATED_R3_SIM_SIGNED_OFF` | `72a9ce2c` → `9b538cac` → `ded2ee36` (`DEBT01`) → `main @ ac0dc88b` | **North-Star Bậc 2 (`SmolVLA 450M Apache-2.0 + Force Clean-Room + RTC 6 bản vá` + `V6-U8-DEBT01` GPU Hardening):** `sim/maniskill3_grc_contact_tasks.py` (`PegInHole-GRC-v0` & `SurfaceWiping-GRC-v0`, `ee_coll_r=0.026 m` từ `robot_yaml`, `100 Hz` F/T -> `LeRobot v3.0`) + `sim/vla_rtc_controller.py` (đủ 6 bản vá RTC + 3-tier guard + `NetworkFaultInjector` `40–150 ms`) + `training/smolvla_force_adapter.py` (post-VLM FoAR $\phi$ + CRAFT VIB, train-vs-infer residual parity `lerobot>=0.4.0`, `keep_idx` quarantine isolation, `bfloat16` `.float()` 6/6 + `ood_calib`/`force_head_state_dict` fail-closed + `AutoTokenizer` sạch `Apache-2.0` + `audit-env` `num2words`/`LGPL-2.1`, Live 2-Daemon `SHADOW_CANARY` D9 0-ULP + `ACTIVE_LEAF_SKILL` `VLA_COORD_HYBRID_COMPLIANCE` `BRANCH_5A`/`5B` + `HARD_STEEL` + sudden drop -> `LEASE_EXPIRED` -> `STOP 2 + HOLD`) + `run_v6_u8_gpu.sh` + `.gitattributes` · **Đã ký duyệt `R3 Simulation` & hợp nhất `--no-ff` trọn vẹn root `ac0dc88b`** (`56/56` root pytest PASS `353.67 s` `0` skip `LEAKED_DAEMONS=0`, `gate_local --strict` PASS `9/9`, sẵn sàng chạy Cloud Linux GPU ngay theo [V6-W3-CLOUD-GPU-RUNBOOK.md](V6-W3-CLOUD-GPU-RUNBOOK.md)) · Xem [V6-U8-checkpoint.md](V6-U8-checkpoint.md) & [V6-U8-DEBT01-checkpoint.md](V6-U8-DEBT01-checkpoint.md) |
| **`V6-U9`** | W4 | **`R3`** | Linux `PREEMPT_RT` | `repo-hardware`, `repo-core-kernel` | `BLOCKED_HW` | `PENDING_LINUX_HW` | Soak 2-process `>= 60 s` + `gcovr` (`Shield 100%`, `Core >= 85%`) + `max < 300 µs` + thử chạm thép cứng Delta B3-E + 6-axis Wrist F/T + **Human Safety Review `R3` HW** |

*(Làn tách riêng không chặn Master Plan R&D: `CI-U10` Human Safety & Golden Screen sign-off trên `repo-hmi-cobot`, `LaserSeamTracker` 2D Steger, `AiSkillComposerAndGateService#L76`, `SessionReplayEngine` Parquet, `B24/B25` debt.)*

---

## 2. Sơ Đồ Kiến Trúc 2-Máy & Luồng Phụ Thuộc 4 Wave

```mermaid
flowchart LR
    subgraph W1["Wave 1 — Machine 1 Win/MSVC (R2)"]
        U1["V6-U1: Va an toan + B21-DEBT-01\n+ Rotating D1/D3 <= 64 MB"] --> U2["V6-U2: Va DP-01..09\n+ flywheel/lerobot_converter.py v3.0"]
    end

    subgraph W2["Wave 2 — Machine 1 Win/MSVC (R2/R3)"]
        U3["V6-U3: abi_vla_v1.h + SHM Ring\n+ Contact-Wall 1 kHz Bench"] --> U4["V6-U4: Ruckig<11> MIT + FDCC\n+ Energy Tank + CLAMP Rollback"]
        U4 --> U5["V6-U5: Clean-Room NdofCbfQp11\n+ SafetyShield v2 (sizeof==792)"]
        U5 --> U6["V6-U6: SERVO_STREAM_VLA Lease\n+ LAN Proxy + Shadow ES OOD"]
    end

    subgraph W3["Wave 3 — Machine 2 Linux GPU <-> Machine 1 (R2/R3)"]
        U7["V6-U7: ManiSkill3 (GRC URDF)\n-> LeRobot v3 -> DP3 (MIT) E2E"] --> U8["V6-U8: SmolVLA 450M + Force\n+ RTC -> FDCC/OSCBF/Shield E2E"]
    end

    subgraph W4["Wave 4 — Linux 6.12 PREEMPT_RT Hardware Gate (R3)"]
        U9["V6-U9: Soak >=60s + gcovr\n+ Delta B3-E + Wrist F/T 1 kHz"]
    end

    U2 -->|"Gate W1: gate_local --strict PASS"| U3
    U6 -->|"Gate W2: R3 4-test + Human Sim Sign-off"| U7
    U8 -->|"Gate W3: Full-Loop E2E + SHADOW_CANARY PASS"| U9
```

---

## 3. Cổng Stop/Go & Kỷ Luật Thực Thi Theo Từng Wave

1. **Wave 1 Stop/Go Gate (kết thúc `V6-U2`):**
   - `gate_local.sh --strict` PASS (`9/9` checksums, `100%` CTest Windows/MSVC Release), pytest `repo-perception-ai/flywheel/` PASS (`100%` kiểm thử bộ chuyển đổi `LeRobotDataset v3.0`: `11`-DOF SI, `meta/info.json`, `meta/stats.json` đủ `q01..q99`, `ffv1 gray12le [0.15, 2.50] m`, bộ lọc 4 tầng Quarantine/No-Op/Force Anomaly/Energy Score).
   - Dual Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`) đạt `2/2 READY` (`0 BLOCKER / 0 MAJOR`).
2. **Wave 2 Stop/Go Gate (kết thúc `V6-U6`):**
   - **Bắt buộc `R3` 4 nhóm test** (Unit / Property / Fuzz `>= 10,000` / Timing) cho `V6-U4`, `V6-U5`, `V6-U6`, kèm test chặn `operator new` chứng minh `0` heap allocation trong `Ruckig<11>`, `FDCC`, `NdofCbfQp11`, và `SafetyShield v2`.
   - Khẳng định `sizeof(SafetyConfig) == 792`, `25 offsetof` PASS, `abi_rt_v1.h` bit-identical, `SHADOW_CANARY` bị chặn mở ghi SHM, và vượt **Human Safety Review (`R3 Simulation`)**.
3. **Wave 3 Stop/Go Gate (kết thúc `V6-U8` — Đạt North-Star Demo R&D):**
   - **Bậc 1 (`DP3`):** Chứng minh trên `ManiSkill3` (chỉ dùng URDF/CAD riêng GRC) vòng khép kín `thu 20–40 demo → LeRobotDataset v3.0 → train DP3 → chạy SHADOW_CANARY ghi Energy Score vào D9 → chạy Active Leaf Skill qua SERVO_STREAM_VLA với 0 vi phạm SafetyShield`.
   - **Bậc 2 (`SmolVLA 450M + Force + RTC`):** Chứng minh vòng tiếp xúc lực trên bài **Peg-in-Hole / Surface Wiping** dưới độ trễ mạng LAN (`40–150 ms` + tiêm rớt gói/timeout) rằng `Lease Watchdog + RTC + Ruckig<11> + FDCC + OS-CBF + SafetyShield 1 kHz` giữ lực tiếp xúc hữu hạn và dừng an toàn `STOP 2 + HOLD` khi đứt gói (`0` đâm xuyên, `0` chattering phân kỳ).
   - Kiểm tra license manifest của nhánh chính đạt **`0` phụ thuộc `AGPL-3.0` / All Rights Reserved / Non-Commercial**.
4. **Wave 4 Stop/Go Gate (`V6-U9` — Chỉ mở khi có máy Linux `PREEMPT_RT` + phần cứng thật):**
   - Gỡ `PENDING_LINUX_HW` chỉ khi có bằng chứng soak 2-process `>= 60 s` (idle & loaded), `gcovr` (`Shield 100% line+branch`, `Core >= 85%`), `worst-case max < 300 µs`, và **Human Safety Review `R3` phần cứng thật**.

---

## 4. Scope Fence Đã Hoàn Tất Cho `Unit V6-U1` (`R2`) *(Đã duyệt & commit local @ `cdbc1383` — xem [V6-U1-checkpoint.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/plans/V6-U1-checkpoint.md))*

- **Task ID:** `V6-U1-APP-SAFETY-HYGIENE-AND-ROTATING-DATAPLANE`
- **Risk Tier:** `R2` (Core planning / Non-RT Data Plane — cần regression tests + `./scripts/gate_local.sh --strict` + Dual Read-Only Subagent Review `brand-spec-reviewer` & `brand-code-reviewer` trước local commit).
- **Goal:** Vá 3 lỗi an toàn/cấu hình nền trong `repo-controller-app` ảnh hưởng trực tiếp tới vòng thực thi E2E R&D + đóng `B21-DEBT-01` + nâng cấp `JointStateLogger`/`WeldProcessLogger` ghi gọn không lặp 6+11 khớp kèm xoay vòng chunk `<= 64 MB` (`0` thêm dependency C++ ngoài):
  1. Vá [SkillFlowFrontendCompiler.cpp#L193](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/repo-controller-app/src/exec/SkillFlowFrontendCompiler.cpp#L193): từ chối compile fail-closed khi 2 nhánh `if`/`else` lệch trạng thái `inside_seam` hoặc `weave_on` (`then_seam != else_seam` → lỗi tĩnh thay vì dùng `||`).
  2. Vá [CollisionPreflightChecker.cpp#L103-L110](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/repo-controller-app/src/planning/CollisionPreflightChecker.cpp#L103-L110) và [NdofCellSupport.cpp#L169-L175](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/repo-controller-app/src/planning/NdofCellSupport.cpp#L169-L175): đọc mảng bán kính capsule theo cấu hình `RobotPackage` (trường optional có kiểm biên dương hữu hạn + fallback an toàn rõ ràng cho gói cũ chưa khai báo trường bán kính, không còn hardcode bất biến) và thêm kiểm bước dịch chuyển TCP tối đa / swept segment guard chống tunneling.
  3. Đóng `B21-DEBT-01` phần `D3`: nối phát bản ghi `WeldProcessLogger` trên luồng thực thi Burst (`ControllerDaemonHost.cpp`) và giữ mở stream file trong [WeldProcessLogger.cpp#L55](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/repo-controller-app/src/dataplane/WeldProcessLogger.cpp#L55) (bỏ mở/đóng `std::ofstream` từng dòng).
  4. Bổ sung chế độ xoay vòng file chunk (`<= 64 MB`/part, giữ tên mặc định `joint_states.jsonl` cho part 0 để tương thích ngược `100%` với toàn bộ test cũ) + chế độ ghi gọn không lặp trùng mảng `q/qd/cmd_q` khi `active_joints > 6` trên [JointStateLogger.hpp](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/repo-controller-app/include/robotcontroller/dataplane/JointStateLogger.hpp) / [JointStateLogger.cpp](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/repo-controller-app/src/dataplane/JointStateLogger.cpp).
- **Nhánh / Worktree đích:** Tạo worktree mới trong `debug_output/HYBRID-AI-V6-RND/v6-u1-app-safety-dataplane-wt` từ `repo-controller-app main @ 1ca1671`, nhánh `v6/u1-app-safety-dataplane` (`0` sửa trực tiếp `main`).
- **Files Allowed (giữ `PROD_DIFF <= 800` dòng trên `src/` + `include/`):**
  - `repo-controller-app/src/exec/SkillFlowFrontendCompiler.cpp`
  - `repo-controller-app/src/planning/CollisionPreflightChecker.cpp`
  - `repo-controller-app/src/planning/NdofCellSupport.cpp`
  - `repo-controller-app/include/robotcontroller/dataplane/{JointStateLogger,WeldProcessLogger}.hpp`
  - `repo-controller-app/src/dataplane/{JointStateLogger,WeldProcessLogger}.cpp`
  - `repo-controller-app/src/ipc/ControllerDaemonHost.cpp` *(chỉ điểm nối ghi D3 trên Burst)*
  - Các file test hồi quy tương ứng trong `repo-controller-app/tests/`
  - Checkpoint sau khi hoàn tất: `docs/plans/V6-U1-checkpoint.md`, cập nhật bảng Tracker trong `docs/plans/HYBRID-AI-V6-RND-MASTER-PLAN.md`, `CURRENT_STATE.md`, `DEBT.md`
- **Scope OUT:**
  - `0` sửa 8 sibling code repo còn lại (`repo-contracts`, `repo-core-kernel`, `repo-hardware`, `repo-perception-ai`, `repo-hmi*`).
  - `0` sửa `9/9` file niêm phong, `0` sửa `ADR-001..010`, `0` thêm thư viện Arrow/Parquet C++.
  - `0` đụng `LaserSeamTracker.cpp`, `AiSkillComposerAndGateService.cs`, `dataset_builder.py` (thuộc `V6-U2`).
  - `0` push remote, `0` merge `main`, `0` chạy phần cứng thật (`PENDING_LINUX_HW`).
- **Risks:**
  - Thay đổi kiểm `if/else` seam có thể làm một test `SkillFlow` cũ (nếu cố tình viết nhánh lệch seam) báo lỗi compile → cần rà toàn bộ test `SkillFlow` để chắc chắn mọi chương trình hợp lệ đều đóng mở cân xứng.
  - Xoay vòng file `joint_states` nếu đổi tên part 0 sẽ gãy các consumer cũ đọc `joint_states.jsonl` → khóa quy ước part 0 = `joint_states.jsonl`, part `k >= 1` = `joint_states.part{k:03d}.jsonl` kèm `dataplane_health.json` liệt kê parts.
- **Done Criteria:**
  1. `PROD_DIFF <= 800` dòng thêm+xóa trên `repo-controller-app/{include,src}/`.
  2. Unit + regression tests mới phủ đủ: (a) lệch `arc_start/weave` trong `if/else` bị từ chối fail-closed, (b) đọc bán kính capsule từ config + bác bán kính `<= 0` / `NaN` + swept step guard, (c) Burst ghi đủ bản ghi `D3` monotonic, (d) xoay vòng chunk `<= 64 MB` đọc lại trọn vẹn `0` mất mẫu.
  3. `./scripts/gate_local.sh --strict` PASS trên Windows/MSVC Release (`9/9` checksums, `100%` CTest PASS, `0` token cấm RT/safety).
  4. `brand-spec-reviewer` và `brand-code-reviewer` cùng đạt `VERDICT: READY` (`0 BLOCKER / 0 MAJOR`) sau lần sửa cuối; `8/8` sibling code repos `dirty=0`.
- **Quyền Local Commit:** Xin duyệt quyền tạo **1 local commit sạch trên nhánh worktree `v6/u1-app-safety-dataplane`** sau khi đạt đủ Done Criteria (`0` merge `main`, `0` push remote).
