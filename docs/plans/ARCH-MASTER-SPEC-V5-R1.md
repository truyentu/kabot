# Plan: ARCH-MASTER-SPEC-V5-R1 — Bộ Đặc tả Kiến trúc Tổng thể V5 & ADR-007..010

**Trạng thái:** COMPLETED — Đã hoàn tất đặc tả Master Spec V5 (`00..06`), `ADR-007..010` & vượt cổng `gate_local.sh --strict` PASS
**Last updated:** 2026-11-29
**Task ID:** `ARCH-MASTER-SPEC-V5-R1`
**Risk Tier:** `R1` (Đặc tả Kiến trúc Master Spec & ADR; bảo toàn 9/9 file niêm phong và 6 file `ADR-001..006`)
**Chế độ thực thi:** `Normal` (Solo Routine — tiếp nối trực tiếp kết quả khảo sát sâu `/boost` đã xác minh ở Bước 1)

---

## 1. Mục tiêu & Phạm vi Đã Duyệt (`Scope Fence`)

Thiết kế bộ **Master Spec Kiến trúc V5** dưới `docs/architecture/` (`7` file chuyên đề, mỗi file nghiêm ngặt `<= 280` dòng) và ban hành **4 ADR mới (`ADR-007..010`)** dưới `repo-docs/decisions/` theo đúng 6 quyết định kiến trúc từ `/grill-me`, kèm bảng chỉ dẫn chế độ thực thi (`Normal` vs `/boost` vs `/goal`) cho từng Review Unit trong lộ trình `B20..B25`:

1. **Quyết định 1a & 1b (`01_HMI_SDK_AND_MULTI_REPO_BOUNDARY.md` + `ADR-007`):**
   - `repo-hmi` (nội bộ sở hữu) xuất 4 gói `.nupkg` `net8.0` (`RobotHmi.Protocol` 0-NuGet, `RobotHmi.Scene3D.Core` headless URDF/STL/OBB/WorldSnapshot, `RobotHmi.Abstractions` `ITechPack`/`IShellHost`, `RobotHmi.MockServer` `ipc/1.x`) + giữ `RobotHmi.App` (`EngineeringConsole`) cho E2E nội bộ.
   - 3 Git repo giao diện độc lập chỉ tiêu thụ `.nupkg` + schema assets: `repo-hmi-kuka` (WPF `net8.0-windows`, cắt `EngineeringWorkspace*`/`ViewportService`/`NetMQ`, nối `GenericDaemonIpcAdapter : IIpcClientService` trên nền `59/76` baselines `UI07 B02` + `66` routes Nabot `PendelWelding 1.0.3`), `repo-hmi-cobot` (Avalonia Linux IPC/Tablet OmniCore + PolyScope + `ITechPack`), và `repo-hmi-studio` (Avalonia PC Digital Twin CAD `.stl`, Scan-to-Plan, AI Skill Composer, Data Flywheel / Canary Rollout).
2. **Quyết định 2 (`02_HYBRID_BURST_IR_EXECUTION.md` + `ADR-008`):**
   - Hạ `F034` KRL (`.src/.dat` + Nabot Weld/Weave) và `C08` `skill-flow/1.0` về `burst-ir/1.0` điều phối bởi một `HybridBurstOrchestrator` Non-RT duy nhất (`IF/WHILE` hữu hạn, `WAIT FOR $IN`, `INTERRUPT BRAKE` `STOP 2` + `KRL_ISR_RESUME` unwind cắt lửa vs `IPC_RESUME_JOB`), gom `MotionBurst` chạy Whole-Burst Preflight trước khi đẩy xuống `BurstStepTrackerN` → 1 kHz `RtCycle` → `RtSeamCorrector` → `SafetyShield`, gắn `SourceSpan` + `BackwardTraceRingBuffer` cho `#BSTEP` và block highlight.
3. **Quyết định 3 (`03_NDOF_ROBOT_MORPHOLOGY_3_TO_11.md` + `ADR-009`):**
   - Hình thái nối tiếp hỗn hợp `3..11` trục (`Revolute rad` + `Prismatic SI m` nội bộ, `deg`/`mm` tại biên YAML/HMI), `SafetyKinematicsModelPod` (`UrdfChain11Pod`, `arm_dof + ext_dof ∈ [3, 11]`, 4 mặt nạ `TaskSpaceMask`: `XYZ_3DOF`, `XYZ_YAW_4DOF`, `XYZ_TOOL_AXIS_5DOF` cho Gantry `PPPRR`, `SE3_6DOF`), đồng nhất thứ nguyên FK/Jacobian & SVD tĩnh `0`-heap bảo toàn `sizeof(SafetyConfig)==792` (`25 offsetof`, `30 !IsComplete`), mở rộng `WorkspaceZoneMonitor`, `RtSeamCorrector` (`0.010 m` prismatic cap), `JointPtpN`/`Spline` (`min=3`), `D1` `JointStateLogger` 11 slot (`0` sửa `repo-hardware`; hoãn Delta & Dual-Arm `>11` sang `M6`).
4. **Quyết định 4 (`04_VISION_VLA_TWO_TIER_AUTONOMY.md` + `ADR-010`):**
   - Tầng 1 Design-Time 3D Preview Human Gate đóng băng `ApprovedSkillTemplate` (SHA-256 ghim cả `revision` của TCP/Base/SensorCalib/Zones + `AllowedPoseEnvelope`); Tầng 2 Run-Time 8-Gate Bounded Autonomy trong `AUTO`/`AUT EXT` (`<= ±20%` `ADR-004`, single-shot rework `<= 1`, Canary Shadow Mode, `SafetyShield` 1 kHz tối hậu, `D9`/`D10` audit).
5. **Quyết định 5a & 5b (`05_KUKA_BRIDGE_1TO1_MAPPING.md` + `06_BATCH_EXECUTION_ROADMAP_B20_B25.md`):**
   - Đối chiếu 1-1 chính xác `125` thành phần `IIpcClientService` (`11` điểm chạm trực tiếp) / `136` tiểu lệnh `HMI_SIM` (`13` file C++) / `66` routes ↔ `94` lệnh `ipc/1.0` (`B19`) + mở rộng `ipc/1.1` (gồm `REGISTER_CANARY_MODEL`), gỡ 3 khóa cứng trong `Hmi/Foundation`; lập lộ trình `B20..B25` chia nhỏ tới từng Review Unit `U1..U6` (`<= 800` dòng diff/unit, tách `B21-U1` refactor phẳng chuỗi coordinator 5 tầng) kèm cột chế độ `Normal` / `/boost` / `/goal`.

---

## 2. Danh mục 17 File Trong Phạm vi (`Files Allowed`)

1. `docs/architecture/00_MASTER_SPEC_INDEX.md` (`<= 280` dòng)
2. `docs/architecture/01_HMI_SDK_AND_MULTI_REPO_BOUNDARY.md` (`<= 280` dòng)
3. `docs/architecture/02_HYBRID_BURST_IR_EXECUTION.md` (`<= 280` dòng)
4. `docs/architecture/03_NDOF_ROBOT_MORPHOLOGY_3_TO_11.md` (`<= 280` dòng)
5. `docs/architecture/04_VISION_VLA_TWO_TIER_AUTONOMY.md` (`<= 280` dòng)
6. `docs/architecture/05_KUKA_BRIDGE_1TO1_MAPPING.md` (`<= 280` dòng)
7. `docs/architecture/06_BATCH_EXECUTION_ROADMAP_B20_B25.md` (`<= 280` dòng)
8. `repo-docs/decisions/ADR-007-hmi-sdk-and-three-ui-repos.md` (`<= 280` dòng)
9. `repo-docs/decisions/ADR-008-hybrid-burst-ir-execution.md` (`<= 280` dòng)
10. `repo-docs/decisions/ADR-009-ndof-mixed-revolute-prismatic-units.md` (`<= 280` dòng)
11. `repo-docs/decisions/ADR-010-two-tier-bounded-autonomy.md` (`<= 280` dòng)
12. `repo-docs/decisions/README.md` (`<= 280` dòng)
13. `repo-docs/00_INDEX.md` (`<= 280` dòng)
14. `docs/plans/ARCH-MASTER-SPEC-V5-R1.md` (`<= 280` dòng)
15. `docs/plans/ARCH-MASTER-SPEC-V5-R1-checkpoint.md` (`<= 280` dòng)
16. `CURRENT_STATE.md` (cập nhật đầu mục snapshot `R1`)
17. `debug_output/ARCH-MASTER-SPEC-V5-R1/verification.json`

---

## 3. Các Bước Triển khai & Cổng Kiểm chứng Bắt buộc

- **Bước 1:** Tạo nhánh `r1/arch-master-spec-v5` tại `repo-docs` và ghi Plan này.
- **Bước 2:** Soạn thảo `docs/architecture/00..06_*.md` tuân thủ Quy tắc R1 (`Trạng thái` + `Last updated`, tách hẳn mục `[CURRENT]` và `[TARGET]`, mỗi file `<= 280` dòng).
- **Bước 3:** Soạn thảo `ADR-007..010` (`Accepted by owner /grill-me decision, 2026-11-29`, giữ nguyên bit-identical `ADR-001..006`), cập nhật `repo-docs/decisions/README.md` và thêm 1 dòng điều hướng ở `repo-docs/00_INDEX.md`.
- **Bước 4:** Kiểm tra tự động bằng script: (a) `line_count <= 280` trên mọi file Spec/ADR/Index/Plan; (b) `100%` liên kết tương đối Markdown tồn tại thật; (c) SHA-256 `9/9` file niêm phong + `6/6` file `ADR-001..006` không đổi; (d) `./scripts/gate_local.sh --strict` qua Git Bash đạt PASS tuyệt đối (`9/9`, `0` prohibited tokens, `100%` CTest); (e) `6` repo sản phẩm + `Robot_controller` sạch `100%`.
- **Bước 5:** Commit đích danh 6 file trên `r1/arch-master-spec-v5`, merge `--no-ff` vào `repo-docs` `main` (không push remote), xuất `verification.json`, checkpoint và cập nhật `CURRENT_STATE.md`.
