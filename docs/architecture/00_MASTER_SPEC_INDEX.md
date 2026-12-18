# 00 — BỘ ĐẶC TẢ KIẾN TRÚC TỔNG THỂ V5 (MASTER SPEC INDEX)

**Trạng thái:** TARGET_MASTER_SPEC_V5 — Chốt từ 6 quyết định `/grill-me` trên nền Wave 8 (`B19` / SDK `0.10.0`)
**Last updated:** 2026-11-29
**Phân tầng:** `R1` (Đặc tả Kiến trúc & ADR — không thay thế bằng chứng nghiệm thu trong `CURRENT_STATE.md`)

---

## 1. [CURRENT] Nền tảng Hiện trạng Có Bằng chứng (Baseline tới hết Batch `B19`)

Toàn bộ các con số và trạng thái dưới đây phản ánh đúng thực tế mã nguồn đã kiểm chứng tới hết Wave 8 (`B19`):

- **Bảy Git repo hiện hữu trong `generic_robot_control` (`dirty = 0`):**
  - `repo-contracts` (`main` @ `80cc42a`, gói `0.1.0`): C11/C++17 POD ABI 1 (`RtCommandV1 = 256B`, `RtFeedbackV1 = 320B`, `RT_MAX_JOINTS = 11`).
  - `repo-core-kernel` (`m2/m2-03-geometric-jacobian` @ `3b9c03e`, SDK `0.10.0`): `33/33` CTest PASS, `34` installed files, `30` `!IsComplete` compile-time decoupling checks, `sizeof(SafetyConfig) == 792` (`25 offsetof`), hỗ trợ `6R` + `0..5` trục ngoài `ROTARY` (`rad`), `CartesianSplineInterpolator`, `JointSplinePlannerN` (`STOP 2`), `WorkspaceZoneMonitor`, `PayloadAndCycleTiming`, `RtPlatformQualification` (`PENDING_LINUX_HW`).
  - `repo-perception-ai` (`main` @ `fbda89d`): `8/8` CTest + `18/18` pytest PASS, `15` lệnh `perception-ipc/0.1` (`WorkpiecePoseEstimator6D`, `CadMeshSeamExtractor`, `CurvedGrooveMultiPassExtractor`, `PostWeldBeadInspector` ISO 5817, `ModelRegistry`).
  - `repo-controller-app` (`main` @ `8b00529`): `36/36` CTest PASS, `94` lệnh nghiệp vụ `ipc/1.0` (+ 1 bẫy âm tính `OVERRIDE_SAFETY`), chuỗi coordinator lồng 5 tầng Wave 4–8, Data Plane `D1..D10` đồng bộ `< 1 ms`.
  - `repo-hardware` (`m1/simulator` @ `00080f7`): `4/4` CTest PASS, `SimulatedDrive` hỗ trợ sẵn `1..11` khớp trung lập đơn vị.
  - `repo-hmi` (`main` @ `3968489`): `RobotHmi.Protocol` (`net8.0`, `0` NuGet ZMTP 3.0 `REQ`/`SUB`, `F059 = 0`) + `RobotHmi.App` (`EngineeringConsole` WPF Wave 1–8) + E2E 3 tiến trình thật.
  - `repo-docs` (`main` @ `969fe79`): `ADR-001..006` (`Accepted`), tài liệu hiện trạng sống tại `repo-docs/architecture/*.md`.
- **Kho tham chiếu giao diện cũ `E:/DEV_CONTEXT_PROJECTs/Robot_controller` (chỉ đọc `100%`):**
  - `HEAD = 7ef036f` hoàn tất backend Welding v2 Wave W1/W2 (**Nabot `PendelWelding 1.0.3`**, `1..99` recipes/weaves, `Type 0/1/2` weave, `ISR BRAKE/RESUME` cắt lửa), `66` routes trong `ApprovedRoutes.json`, `59` active baselines (`UI07-*-R10` nâng lên `B02` = `76` all trên working tree song song).
- **Các cổng kiểm soát & giới hạn còn mở (giữ nguyên trung thực):**
  - 5 commit `R3` của Batch `B19` đang chờ **Human Safety Review (`R3`) sign-off** trước khi mở nhánh thực thi `R3` mới.
  - Giữ nguyên `PENDING_LINUX_HW` (chờ benchmark Linux `PREEMPT_RT` 2 tiến trình `>= 60 s` & GCC `gcovr`), `STRUCT-DEBT-02` `OPEN`, kinesthetic freedrive `F038`/`F039` `DEFER`, và tiêu chí FlatBuffers gốc `F2/F4` trong `M1_ACCEPTANCE.md` vẫn mở theo `ADR-006`.

---

## 2. [TARGET] Danh mục 7 File Chuyên đề Master Spec V5 & 4 ADR Mới

Bộ Master Spec V5 được đặt tại `docs/architecture/` để tách bạch hoàn toàn kiến trúc đích giai đoạn `B20..B25` khỏi các tài liệu mô tả hiện trạng trong `repo-docs/architecture/` (tuân thủ Quy tắc `R1` & `R2` của [00_INDEX.md](../../repo-docs/00_INDEX.md)):

| # | Tài liệu Chuyên đề (`<= 280` dòng/file) | Quyết định `/grill-me` | ADR Liên kết |
|---|---|---|---|
| `00` | [00_MASTER_SPEC_INDEX.md](00_MASTER_SPEC_INDEX.md) *(file này)* | Tổng quan, bất biến & ma trận truy vết toàn cục | `ADR-001..010` |
| `01` | [01_HMI_SDK_AND_MULTI_REPO_BOUNDARY.md](01_HMI_SDK_AND_MULTI_REPO_BOUNDARY.md) | **Q1a & Q1b:** `repo-hmi` `.NET 8` SDK/`.nupkg` + 3 Git repo UI độc lập (`kuka`, `cobot`, `studio`) & hợp đồng `ITechPack` | [ADR-007](../../repo-docs/decisions/ADR-007-hmi-sdk-and-three-ui-repos.md) *(Extends `ADR-003`)* |
| `02` | [02_HYBRID_BURST_IR_EXECUTION.md](02_HYBRID_BURST_IR_EXECUTION.md) | **Q2:** Thực thi thống nhất KRL (`F034`) & SkillFlow (`C08`) qua `burst-ir/1.0`, `HybridBurstOrchestrator`, `BurstStepTrackerN` & `#BSTEP` | [ADR-008](../../repo-docs/decisions/ADR-008-hybrid-burst-ir-execution.md) *(Extends `ADR-002, 004, 006`)* |
| `03` | [03_NDOF_ROBOT_MORPHOLOGY_3_TO_11.md](03_NDOF_ROBOT_MORPHOLOGY_3_TO_11.md) | **Q3:** Hình thái nối tiếp `3..11` trục (`Revolute rad` + `Prismatic SI m`), 4 mặt nạ `TaskSpaceMask` (`3D/4D/5D/6D`) & bảo toàn ABI | [ADR-009](../../repo-docs/decisions/ADR-009-ndof-mixed-revolute-prismatic-units.md) *(Extends `ADR-005, 006`)* |
| `04` | [04_VISION_VLA_TWO_TIER_AUTONOMY.md](04_VISION_VLA_TWO_TIER_AUTONOMY.md) | **Q4:** Quyền tự chủ có biên 2 tầng (Design-Time SHA-256 + Revision Gate & Run-Time 8-Gate Bounded Autonomy) | [ADR-010](../../repo-docs/decisions/ADR-010-two-tier-bounded-autonomy.md) *(Extends `ADR-004`)* |
| `05` | [05_KUKA_BRIDGE_1TO1_MAPPING.md](05_KUKA_BRIDGE_1TO1_MAPPING.md) | **Q5a:** Đối chiếu 1-1 `125` thành phần `IIpcClientService` / `136` op `HMI_SIM` / `66` routes ↔ `ipc/1.0` & `ipc/1.1` | `ADR-007`, `ADR-008` |
| `06` | [06_BATCH_EXECUTION_ROADMAP_B20_B25.md](06_BATCH_EXECUTION_ROADMAP_B20_B25.md) | **Q5b:** Kế hoạch thực thi `B20..B25` chia theo Review Unit (`<= 800` dòng diff) kèm chỉ dẫn `Normal` vs `/boost` vs `/goal` | `ADR-007..010` |

---

## 3. [TARGET] Ma trận Ánh xạ Kiến trúc (`Decisions ↔ Modules ↔ Boundaries ↔ Batches`)

Bảng dưới liên kết trực tiếp 6 quyết định kiến trúc với 18 module logic và 8 boundary trong [controller-module-map.md](../roadmap/controller-module-map.md):

| Trụ cột Kiến trúc | Module Sở hữu Chính (`M-*`) | Hợp đồng Biên (`C01..C08`) | Kho Mã Nguồn Tác động | Batch Triển khai |
|---|---|---|---|---|
| **1a. `repo-hmi` Platform SDK (`.nupkg`)** | `M-HMI`, `M-SDK`, `M-WORLD` (view) | `C02` (`ipc/1.1`), `C07` (`world-snapshot/0.1`) | `repo-hmi` (`Protocol`, `Scene3D.Core`, `Abstractions`, `MockServer`) | `B23` |
| **1b. 3 Git Repo UI (`kuka`, `cobot`, `studio`)** | `M-HMI`, `M-OPS` | `C02`, `C06`, `C07`, `C08` (chỉ qua `.nupkg`) | `repo-hmi-kuka`, `repo-hmi-cobot`, `repo-hmi-studio` *(tạo mới ở `B24/B25`)* | `B24`, `B25` |
| **2. Hybrid Burst IR (`KRL` + `SkillFlow`)** | `M-EXEC`, `M-APP`, `M-PLAN`, `M-WELD`, `M-TRJ` | `C05` (`<= 256` POD window), `C06`, `C08`, giữ nguyên `C01` | `repo-controller-app` (+ `BurstStepTrackerN` nối `repo-core-kernel`) | `B21` |
| **3. Hình thái `3..11` Trục (`Rev` + `Pris`)** | `M-CFG`, `M-KIN`, `M-TRJ`, `M-SAFE`, `M-RT`, `M-DATA` | `C01` (`256B/320B` không đổi), `C03` (`RobotPackage`), `C04` (`SDK 0.11.0`) | `repo-core-kernel`, `repo-controller-app` (`0` sửa `repo-contracts` & `repo-hardware`) | `B20` |
| **4. Tự chủ 2 Tầng Vision + LLM/VLA** | `M-EXEC`, `M-PER`, `M-WORLD`, `M-PLAN`, `M-DATA` | `C07` (`perception-ipc/0.2`), `C08` (`skill-template/1.0`) | `repo-perception-ai`, `repo-controller-app`, `repo-hmi-studio`/`cobot` | `B22`, `B25` |
| **5a & 5b. KUKA Bridge & Lộ trình `B20..B25`** | `M-APP`, `M-ADAPT`, `M-HMI` | `C02` (`ipc/1.0` $\rightarrow$ `ipc/1.1` tương thích ngược) | `repo-controller-app` (làm phẳng coordinator ở `B21-U1`), `repo-hmi-kuka` | `B20` $\rightarrow$ `B25` |

---

## 4. [TARGET] Sơ đồ Kiến trúc Tổng thể V5 (4 Tầng + SDK Ranh giới IP)

```mermaid
flowchart TB
    subgraph UI_REPOS["3 Standalone UI Git Repos (Consume Compiled .nupkg Only — 0 Core Source)"]
        KUKA["repo-hmi-kuka\n(.NET 8 WPF + AvalonEdit + HelixToolkit)\n66 KSS Routes + Nabot Weld + TechPack Menu"]
        COBOT["repo-hmi-cobot\n(.NET 8 Avalonia Linux/Tablet + OpenGL)\nOmniCore Launcher + PolyScope Skill Tree"]
        STUDIO["repo-hmi-studio\n(.NET 8 Avalonia PC + OpenGL Digital Twin)\nCAD .stl OLP + AI Composer + Flywheel/Canary"]
    end

    subgraph HMI_SDK["repo-hmi (Owner-Only SDK Producer + Private EngineeringConsole)"]
        SDK_PKGS["Compiled .nupkg (net8.0):\nRobotHmi.Protocol (0-NuGet ZMTP) | Scene3D.Core (Headless)\nRobotHmi.Abstractions (ITechPack) | RobotHmi.MockServer"]
    end

    subgraph APP_LAYER["repo-controller-app (C++17 Non-RT Daemon — CellSharedContext + ipc/1.1)"]
        COMP["KrlFrontendCompiler (.src/.dat + Nabot)\n& SkillFlowFrontendCompiler (skill-flow/1.0)"]
        ORCH["HybridBurstOrchestrator\n(8-Gate Bounded Autonomy + Whole-Burst Preflight + #BSTEP Trace)"]
        TRACK["BurstStepTrackerN (3..11 Axes, C05 POD Window, STOP 2 Brake)"]
        DP["Data Plane D1..D10 (< 1 ms Sync, 11-Slot JointStateLogger)"]
    end

    subgraph PER_LAYER["repo-perception-ai (Isolated Process — perception-ipc/0.2)"]
        PER["6D Pose / CAD Seam / Groove / ISO 5817 Bead QA / Canary Registry"]
    end

    subgraph CORE_RT["repo-core-kernel (Binary SDK 0.11+ — 1 kHz Hard-RT, 0-Heap)"]
        RT["RtCycle -> RtSeamCorrector (rad / 0.010m) -> SafetyShield (3D/4D/5D/6D SVD < 50us)"]
    end

    HW["repo-hardware (abi_rt_v1.h 256B/320B — SimulatedDrive / CiA-402 EtherCAT)"]

    KUKA & COBOT & STUDIO --> SDK_PKGS
    SDK_PKGS <-->|"ZeroMQ REQ/REP + PUB/SUB (ipc/1.1, deg/mm at UI edge)"| ORCH
    COMP --> ORCH
    ORCH <-->|"Timeout < 500ms (F068)"| PER
    ORCH --> TRACK
    ORCH --> DP
    TRACK -->|"1 Setpoint/ms POD (rad + SI m)"| RT
    RT <-->|"C01 POD"| HW
```

---

## 5. Mười Bất biến Thiết kế Không Thể Thương lượng (Non-Negotiable Invariants)

1. **Không bypass `SafetyShield` hoặc E-stop (`ADR-004`):** Mọi lệnh từ KRL, SkillFlow, Jog hay bù đường hàn đều phải đi qua `SafetyShield::Verify()` ở 1 kHz; verdict `REJECT` giữ vị trí an toàn theo phản hồi tươi.
2. **Bảo toàn tuyệt đối Hard-RT C POD (`ADR-006`):** `sizeof(RtCommandV1) == 256`, `sizeof(RtFeedbackV1) == 320`, `sizeof(SafetyConfig) == 792` (`25 offsetof` không đổi); tuyệt đối không đưa JSON, chuỗi, cấp phát động hay point cloud xuống vòng lặp 1 kHz.
3. **Chuẩn đơn vị SI nội bộ nhất quán (`ADR-009`):** Nội bộ Core/RT/IPC/D1 dùng `rad` cho khớp `REVOLUTE` và **SI mét (`m`)** cho khớp `PRISMATIC` (tọa độ Cartesian khung/TCP/OBB giữ `mm`); chuyển đổi `deg`/`mm` chỉ diễn ra tại biên YAML và `RobotHmi.Protocol.HmiUnits` (`F059 = 0`).
4. **Quyền tự chủ luôn có biên cứng (`ADR-010`):** Cây kỹ năng do AI/VLM đề xuất bắt buộc qua cổng duyệt 3D của con người tại Design-Time (ký SHA-256 kèm `revision` khung/hiệu chuẩn); Run-Time tự động chạy chỉ trong hộp `AllowedPoseEnvelope` và trần bù `<= ±20%`.
5. **Cô lập IP bằng nhị phân (`ADR-003`, `ADR-007`):** Nhà thầu giao diện chỉ nhận `.nupkg` từ `repo-hmi` + schema assets và chạy kiểm thử trên `RobotHmi.MockServer`; không truy cập `repo-core-kernel`, không chéo mã nguồn giữa `kuka`, `cobot` và `studio`.
6. **Chống hiển thị giả (`F058`):** Mất kết nối, quá hạn mẫu (`stale`), chưa xác minh tải trọng hoặc đang chờ duyệt đề xuất AI phải hiển thị `UNKNOWN`/`BLOCKED` tường minh và cắt jog tức thì qua `JOG_STOP`.
7. **Không sửa tài liệu đã niêm phong & ADR đã `Accepted`:** Bảo toàn `9/9` file niêm phong và `ADR-001..006`; mọi mở rộng ghi qua ADR mới có trường `Extends:` hoặc `Supersedes:`.
8. **Tách biệt Feature và Refactor (`AGENTS.md` Mục 4 & 5):** Mỗi Review Unit giữ trần `PROD_DIFF <= 800` dòng, `2–5` file, public header `< 100` dòng; làm phẳng nợ coordinator bằng unit Refactor riêng trước khi thêm tính năng.
9. **Trung thực về phần cứng RT (`AGENTS.md` Mục 8):** Giữ `PENDING_LINUX_HW` trên mọi báo cáo/telemetry Windows cho tới khi có bằng chứng thực nghiệm trên máy công nghiệp Linux `PREEMPT_RT`.
10. **An toàn thu hồi khi ngắt hàn:** Mọi nhánh `PAUSE`, `STOP 2`, `E-STOP`, mất kết nối hoặc `KRL_ISR_RESUME` đều phải dập tắt hồ quang tức thì và bảo toàn chu trình xả khí bảo vệ `PostFlow`.
