# Checkpoint: ARCH-MASTER-SPEC-V5-R1 — Bộ Đặc tả Kiến trúc Tổng thể V5 & ADR-007..010

**Trạng thái:** COMPLETED (`R1` — `0` sửa mã nguồn sản phẩm, `9/9` file niêm phong nguyên vẹn, `6/6` `ADR-001..006` bit-identical, `LOCAL_GATE: PASS`)
**Last updated:** 2026-11-29
**Task ID:** `ARCH-MASTER-SPEC-V5-R1`
**Plan gốc:** [ARCH-MASTER-SPEC-V5-R1.md](ARCH-MASTER-SPEC-V5-R1.md)

---

## 1. Kết quả Bàn giao (`17/17` File Trong Scope Fence, `100% <= 280` Dòng)

| # | File | Số dòng | Trạng thái / Vai trò |
|---|---|---|---|
| 1 | [00_MASTER_SPEC_INDEX.md](../architecture/00_MASTER_SPEC_INDEX.md) | `114` | Entry point Master Spec V5, tách `[CURRENT]` (`B19` / SDK `0.10.0`) vs `[TARGET]`, ma trận `Decisions ↔ Modules ↔ Boundaries` & 10 bất biến. |
| 2 | [01_HMI_SDK_AND_MULTI_REPO_BOUNDARY.md](../architecture/01_HMI_SDK_AND_MULTI_REPO_BOUNDARY.md) | `94` | `repo-hmi` `.NET 8` SDK (`Protocol` `0`-NuGet, `Scene3D.Core` headless, `Abstractions` `ITechPack`/`IShellHost`, `MockServer`) + 3 Git repo UI độc lập (`kuka` WPF cắt `EngineeringWorkspace*`/`ViewportService`/`NetMQ`, `cobot` Avalonia, `studio` Avalonia). |
| 3 | [02_HYBRID_BURST_IR_EXECUTION.md](../architecture/02_HYBRID_BURST_IR_EXECUTION.md) | `107` | `burst-ir/1.0`, `SourceSpan` (`48B` POD), `KrlFrontendCompiler` & `SkillFlowFrontendCompiler`, `HybridBurstOrchestrator` (`KRL_ISR_RESUME` unwind cắt lửa vs `IPC_RESUME_JOB`), `BurstStepTrackerN` (`3..11` trục, `C05 <= 256` mẫu, `STOP 2`) & `#BSTEP` `BackwardTraceRingBuffer`. |
| 4 | [03_NDOF_ROBOT_MORPHOLOGY_3_TO_11.md](../architecture/03_NDOF_ROBOT_MORPHOLOGY_3_TO_11.md) | `96` | Chuẩn hóa SI `rad` + `m` nội bộ (`deg`/`mm` biên YAML/HMI, khoanh 5 điểm nghẽn `6R`), `SafetyKinematicsModelPod` (`3..11` trục, 4 mặt nạ `TaskSpaceMask` `3D/4D/5D/6D` cho cả Gantry `PPPRR`), Gramian tĩnh `0`-heap bảo toàn `sizeof(SafetyConfig)==792`, `RtSeamCorrector` (`0.010 m` cap), `D1` 11 slot (`0` sửa `repo-contracts`/`repo-hardware`). |
| 5 | [04_VISION_VLA_TWO_TIER_AUTONOMY.md](../architecture/04_VISION_VLA_TWO_TIER_AUTONOMY.md) | `95` | Tầng 1 Design-Time 3D Preview Human Gate ký SHA-256 `ApprovedSkillTemplate` (ghim chặt `revision` của TCP/Base/SensorCalib/Zones/Payload) & Tầng 2 Run-Time 8-Gate Bounded Autonomy (`G1..G8`, `<= ±20%` `ADR-004`, rework `<= 1`, `SHADOW_CANARY`). |
| 6 | [05_KUKA_BRIDGE_1TO1_MAPPING.md](../architecture/05_KUKA_BRIDGE_1TO1_MAPPING.md) | `71` | Đối chiếu 1-1 `125` thành phần `IIpcClientService` (`10` điểm chạm sạch) / `136` tiểu lệnh `HMI_SIM` / `66` routes ↔ `94` lệnh `ipc/1.0` + mở rộng `ipc/1.1` (gồm `REGISTER_CANARY_MODEL`), gỡ 3 khóa cứng tại `Hmi/Foundation`. |
| 7 | [06_BATCH_EXECUTION_ROADMAP_B20_B25.md](../architecture/06_BATCH_EXECUTION_ROADMAP_B20_B25.md) | `98` | Kế hoạch thực thi Master `B20..B25` chia nhỏ tới từng Review Unit (`PROD_DIFF <= 800`, mở đầu `B21` bằng Refactor `B21-U1` làm phẳng 5 tầng coordinator) kèm chỉ dẫn **`Normal` vs `/boost` vs `/goal` theo từng Unit**. |
| 8 | [ADR-007](../../repo-docs/decisions/ADR-007-hmi-sdk-and-three-ui-repos.md) | `77` | `Accepted` (`Extends: ADR-003`): `.NET 8` HMI SDK & 3 Git repo giao diện thương mại độc lập. |
| 9 | [ADR-008](../../repo-docs/decisions/ADR-008-hybrid-burst-ir-execution.md) | `70` | `Accepted` (`Extends: ADR-002, 004, 006`): Thực thi thống nhất KRL & SkillFlow qua Non-RT Hybrid Burst IR. |
| 10 | [ADR-009](../../repo-docs/decisions/ADR-009-ndof-mixed-revolute-prismatic-units.md) | `77` | `Accepted` (`Extends: ADR-005, 006`): Hình thái nối tiếp `3..11` trục & đơn vị khớp hỗn hợp `rad` + `SI m`. |
| 11 | [ADR-010](../../repo-docs/decisions/ADR-010-two-tier-bounded-autonomy.md) | `76` | `Accepted` (`Extends: ADR-004`): Quyền tự chủ có biên 2 tầng & chính sách `SHADOW_CANARY`. |
| 12 | [decisions/README.md](../../repo-docs/decisions/README.md) | `92` | Đăng ký `ADR-006..010`, đánh số lại Backlog `ADR-011..014`, khóa quy tắc bất biến không sửa file ADR đã `Accepted`. |
| 13 | [00_INDEX.md](../../repo-docs/00_INDEX.md) | `124` | Bổ sung 1 dòng điều hướng sang `00_MASTER_SPEC_INDEX.md` theo Quy tắc `R5` single entry point. |
| 14 | [ARCH-MASTER-SPEC-V5-R1.md](ARCH-MASTER-SPEC-V5-R1.md) | `57` | Plan đợt `R1` đã hoàn tất. |
| 15 | `ARCH-MASTER-SPEC-V5-R1-checkpoint.md` | *(file này)* | Biên bản nghiệm thu bàn giao đợt `R1`. |
| 16 | [CURRENT_STATE.md](../../CURRENT_STATE.md) | Cập nhật | Ghi nhận mốc `ARCH-MASTER-SPEC-V5-R1`, giữ nguyên cổng `PENDING_R3_SIGNOFF` của `B19` & `PENDING_LINUX_HW`. |
| 17 | `debug_output/ARCH-MASTER-SPEC-V5-R1/verification.json` | Manifest | Lưu toàn bộ bằng chứng kiểm chứng tự động (line counts, links, SHA-256, repo heads, strict gate). |

---

## 2. Bằng chứng Kiểm chứng & Local Commit

- **Local Commit & Merge trên `repo-docs` (`dirty = 0`, không push remote):**
  - Nhánh `r1/arch-master-spec-v5` (parent `969fe79`): commit **`ab8dbe31b79ae547ecc83e228628f270277c9b37`** (`6 files changed, 343 insertions(+), 37 deletions(-)`, `git diff --cached --check` sạch).
  - Hợp nhất `--no-ff` vào `repo-docs` `main`: commit **`caa01181056c9a37340972780ac563cf86ac22e6`**.
- **6 Repo Sản phẩm & Kho Tham chiếu `Robot_controller` (`0` ghi, `0` diff, `0` đổi `HEAD`):**
  - `repo-contracts` (`80cc42a`), `repo-core-kernel` (`3b9c03e`), `repo-controller-app` (`8b00529`), `repo-perception-ai` (`fbda89d`), `repo-hardware` (`00080f7`), `repo-hmi` (`3968489`) đều `dirty = 0`; `E:/DEV_CONTEXT_PROJECTs/Robot_controller` giữ nguyên `HEAD = 7ef036f`.
- **Cổng Kiểm chứng Nghiêm ngặt (`./scripts/gate_local.sh --strict` trên Windows/MSVC Release):**
  - Lượt ấm đạt **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `repo-contracts: 2/2 PASS`, `repo-core-kernel: 33/33 PASS`, `repo-hardware: 4/4 PASS`; lượt đầu lạnh cache MSBuild ghi nhận 1 nhiễu lịch trình OS Windows Non-RT trên `lookahead16_p99` không sửa ngưỡng test, tương tự `STRUCT-DEBT-02`).
  - `6/6` file `ADR-001..006` khớp `100%` SHA-256 trước và sau khi thực hiện.
- **Giới hạn Bảo lưu Trung thực:**
  - `5` commit `R3` của `B19` vẫn chờ **Human Safety Review (`R3`) sign-off** trước khi mở nhánh code `B20`; giữ nguyên `PENDING_LINUX_HW`, `STRUCT-DEBT-02` `OPEN`, `F038`/`F039` `DEFER`, và tiêu chí FlatBuffers `M1` `F2/F4` mở theo `ADR-006`.
