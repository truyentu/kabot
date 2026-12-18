# 06 — KẾ HOẠCH THỰC THI MASTER (`B20..B25`) & CHỈ DẪN CHẾ ĐỘ `Normal` / `/boost` / `/goal`

**Trạng thái:** TARGET_EXECUTION_ROADMAP — Master Implementation Plan cho giai đoạn sau Wave 8 (`B19`)
**Last updated:** 2026-11-29
**Quy chiếu quản trị:** [AGENTS.md](../../AGENTS.md) Mục 4–5 & 10–14 | **Trần cứng:** `PROD_DIFF <= 800` dòng/unit, public header `< 100` dòng

---

## 1. [CURRENT] Điều kiện Tiên quyết Trước Khi Mở Nhánh Thi công `B20`

1. **Cổng Sign-off `R3` Bắt buộc cho Batch `B19`:**
   - Cây mã hiện tại đã hợp nhất cục bộ tới SDK `0.10.0` (`repo-core-kernel` @ `3b9c03e`, `repo-perception-ai` @ `fbda89d`, `repo-controller-app` @ `8b00529`, `repo-hmi` @ `3968489`), nhưng **5 commit cấp `R3` của `B19` (`46ce61c4`, `9a10d978`, `0d253be3`, `0b779b26`, `e56d227b`) bắt buộc được Chủ dự án xác nhận Human Safety Review (`R3`) sign-off** trước khi khởi tạo nhánh `B20-U1`.
2. **Nợ Kiến trúc Chuỗi Coordinator 5 Tầng (`friend class`) trong `repo-controller-app`:**
   - Từ Wave 4 đến Wave 8, các bộ điều phối IPC đang lồng nhau 5 cấp (`ScanToWeldCoordinator` $\rightarrow$ `WorkcellPoseCalibCoordinator` $\rightarrow$ `MultiSeamCadZoneCoordinator` $\rightarrow$ `SplineMultipassCellCoordinator` $\rightarrow$ `Wave8CellOpsCoordinator`). Theo [AGENTS.md](../../AGENTS.md) Mục 4 (*"Feature và refactor là review unit riêng"*), Batch `B21` bắt buộc mở màn bằng **1 unit Refactor độc lập (`B21-U1`)** làm phẳng chuỗi này sang `CellSharedContext` + `IIpcCommandModule` trước khi gắn `ipc/1.1` và `HybridBurstOrchestrator`.

---

## 2. [TARGET] Quy tắc Lựa chọn Chế độ Chạy (`Normal` vs `/boost` vs `/goal`) Theo Từng Unit

Mỗi Review Unit dưới đây đều được gắn nhãn chế độ thực thi chuẩn để Chủ dự án sử dụng ngay khi mở Thread mới, vừa bảo đảm độ sâu toán học/an toàn tối đa ở chỗ khó, vừa tiết kiệm thời gian và quota ở các khâu đóng gói chuẩn hóa:

| Nhãn Chế độ trong Bảng | Khi nào áp dụng | Cơ chế Kiểm soát Chất lượng Đi Kèm |
|---|---|---|
| **`/boost`** | Các Unit `R3` hoặc `R2` phức tạp cao: thứ nguyên vật lý `rad`/`SI m`, `SafetyShield` 1 kHz `0`-heap, refactor phẳng 5 tầng coordinator, compiler KRL/SkillFlow, ngắt `INTERRUPT` cắt lửa, cổng tự chủ 8-Gate SHA-256, cầu nối `GenericDaemonIpcAdapter`. | Điều phối subagent chuyên sâu + thẩm định độc lập chéo + dual review (`brand-spec-reviewer` & `brand-code-reviewer`) + `./scripts/gate_local.sh --strict`. |
| **`Normal`** *(Không gõ `/boost`)* | Các Unit theo khuôn mẫu lặp lại đã chuẩn hóa: đóng gói CMake SDK (`0.11.0`), xuất gói `.nupkg`, nối lệnh IPC/UI CRUD trên contract đã chốt cứng, hoặc cập nhật tài liệu `R1` (nhanh gấp ~3 lần). | Thực thi trực tiếp + dual review độc lập (`brand-spec-reviewer` & `brand-code-reviewer` cho mọi `R2`/`R3`) + `./scripts/gate_local.sh --strict` + relocated consumer / E2E tests. |
| **`/goal`** *(hoặc **`/goal /boost`**)* | Khi Chủ dự án duyệt Scope Fence cho **trọn 1 Batch nhiều Unit (`U1 -> U5`)** và muốn hệ thống chạy xuyên suốt không dừng giữa chừng tới khi hoàn tất hợp nhất cả Batch. | Dùng `/goal /boost` cho các Batch nặng về lõi an toàn (`B20`, `B21`, `B22`); dùng `/goal` cho Batch đóng gói SDK (`B23`). |

---

## 3. [TARGET] Phân rã Chi tiết 6 Batch (`B20..B25`) Theo Từng Review Unit (`<= 800` Dòng Diff)

### Batch `B20` — Hình thái Nối tiếp `3..11` Trục (`Revolute + Prismatic`) & Core SDK `0.11.0`
*(Chạy cả Batch liên hoàn: khuyến nghị `/goal /boost` sau khi sign-off `R3` cho `B19`; `0` sửa `repo-contracts` & `repo-hardware`)*

| Unit ID | Repo Đích | Tier | Chế độ Chạy | Phạm vi Kỹ thuật Cốt lõi (`PROD_DIFF <= 800`, `2–5` files) | Cổng Kiểm chứng Bắt buộc |
|---|---|---|---|---|---|
| `B20-U1-CORE-NDOF-KIN-TRJ` | `repo-core-kernel` | `R3` | **`/boost`** | `UrdfChain11Pod`, sửa chú thích `KinematicsTypes.hpp:171`, FK/Jacobian vô thứ nguyên (`rad` + `SI m`), 4 mặt nạ `TaskSpaceMask` (`3D/4D/5D/6D` cho cả Gantry `PPPRR`), IK/QP dispatch (`SCARA 4D`, `Gantry 3..5D`, `Cobot 7R`, `Linear Track`), hạ `MIN_JOINTS = 3` cho `JointPtpN` & `JointSplinePlannerN`. | Golden/roundtrip FK-IK cả 6 họ robot, `0` heap dưới `EIGEN_NO_MALLOC`, strict gate PASS. |
| `B20-U2-CORE-SHIELD-SEAM-ZONES` | `repo-core-kernel` | `R3` | **`/boost`** | `SafetyKinematicsModelPod`, `SafetyShield` Gramian tĩnh `0`-heap `< 50 µs` (giữ nguyên `sizeof(SafetyConfig)==792` & `25 offsetof`), `RtSeamCorrector` tách trần `0.35 rad` vs `0.010 m`, `WorkspaceZoneMonitor` `3..11` trục, `RobotPackageLoader` quy đổi `mm -> m`. | Đủ 4 nhóm test Safety (Unit / Property / Fuzz `10k` / Timing `p99 < 50 µs`), `sizeof == 792`. |
| `B20-U3-CORE-SDK-0110-PKG` | `repo-core-kernel` | `R2` | **`Normal`** | Nâng `VERSION 0.11.0`, xuất headers mới, cập nhật kiểm tra `!IsComplete` và hợp nhất nhánh gốc `repo-core-kernel`. | True relocated split-prefix consumer (`KDL=ON/OFF`, `6/6` negative version checks, `0` leaks). |
| `B20-U4-APP-NDOF-PLAN-D1` | `repo-controller-app` | `R3` | **`/boost`** | Nâng `find_package(robotcore_kernel 0.11)`, mở rộng `CollisionPreflightChecker` & `D1` `JointStateLogger` lên 11 slot + `joint_kind_mask11`, thêm gói cấu hình mẫu `SCARA`, `Gantry_PPPRR`, `Cobot_7R`, `6R+Track+Pos`. | CTest App 100% PASS, kiểm đồng bộ `D1..D10 < 1 ms` đủ 11 khớp không rơi trục `7..11`. |
| `B20-U5-HMI-MIXED-UNITS-E2E` | `repo-hmi` | `R2` | **`Normal`** | Nâng `RobotHmi.Protocol.HmiUnits` chuyển đổi theo `joint_kind_mask11` (`deg <-> rad` & `mm <-> m`, `F059 = 0`) + kiểm định trên `EngineeringConsole`. | E2E 3 tiến trình thật chạy cả gói `Gantry_PPPRR` (`mm`) & `6R+Track` PASS, `LEAKED_PROCESSES=0`. |

### Batch `B21` — Làm phẳng IPC Router, `ipc/1.1` & Thực thi Thống nhất `HybridBurstOrchestrator`
*(Chạy cả Batch liên hoàn: khuyến nghị `/goal /boost`)*

| Unit ID | Repo Đích | Tier | Chế độ Chạy | Phạm vi Kỹ thuật Cốt lõi (`PROD_DIFF <= 800`, `2–5` files) | Cổng Kiểm chứng Bắt buộc |
|---|---|---|---|---|---|
| `B21-U1-APP-IPC-ROUTER-REFACTOR` | `repo-controller-app` | `R2` | **`/boost`** | **Unit Refactor thuần túy (0 đổi hành vi):** Xóa chuỗi lồng 5 tầng `friend class` (`Wave7Access`/`Wave8Bridge`), rút trạng thái chung về `CellSharedContext` và đăng ký module qua `IIpcCommandModule`. | Bảo toàn `100%` `94` lệnh `ipc/1.0` & toàn bộ CTest Wave 1–8 PASS không sửa ngưỡng test. |
| `B21-U2-APP-BURST-IR-COMPILERS` | `repo-controller-app` | `R2` | **`/boost`** | Định nghĩa POD `SourceSpan` (`48B`), `BurstProgramIr` (`burst-ir/1.0`), `KrlFrontendCompiler` (`.src/.dat` + Nabot `ArcStart/Switch/End/Weave`) & `SkillFlowFrontendCompiler` (`skill-flow/1.0`). | Unit test đối xứng ngữ nghĩa: cùng bài toán viết bằng KRL và SkillFlow sinh cùng chuỗi `MotionBurst`. |
| `B21-U3-APP-BURST-TRACKER-BSTEP` | `repo-controller-app` | `R3` | **`/boost`** | `BurstStepTrackerN` (`3..11` trục, thời gian ảo $\tau(t)$, cửa sổ `C05 <= 256` mẫu, `STOP 2` $u(t)$) + `BackwardTraceRingBuffer` (`#BSTEP` `T1 <= 250 mm/s`, lease `250 ms`, khóa BCO sau `PTP_REL`/`LIN_REL`, không hoàn tác `$OUT`). | Kiểm thử gián đoạn Deadman `> 250 ms` dừng tức thì, kiểm bất biến `$OUT` và khóa `LIN_REL`. |
| `B21-U4-APP-HYBRID-ORCH-ISR` | `repo-controller-app` | `R3` | **`/boost`** | `HybridBurstOrchestrator`: `IF/WHILE` có trần, `WAIT FOR $IN` quét lỗi `5 ms`, Whole-Burst Preflight 6 bước (`0` chuyển động nếu fail), `INTERRUPT BRAKE` + `KRL_ISR_RESUME` unwind dập tắt hồ quang chống rò lửa vs `IPC_RESUME_JOB`. | Adversarial tests: rò hồ quang khi `ISR RESUME` = `0`, lỗi mẫu cuối burst = `0` dịch chuyển khớp. |
| `B21-U5-APP-IPC-V11-MODULES` | `repo-controller-app` | `R3` | **`Normal`** | Mở các module `ipc/1.1` Nhóm B1–B4 (`PROGRAM_CATALOG_*`, `SELECT_PROGRAM_BCO`, `BLOCK_SELECT_LINE`, Nabot `1..99` recipes/weaves CAS CRUD, `WELD_ACK_INTERRUPT`, `GET/SET_DIGITAL_IO_SAFE`, `AUTH_SWITCH_USER_ROLE`, `BACKUP/RESTORE`). | Hồi quy tương thích ngược `100%` client `ipc/1.0` + full suite `ipc/1.1` CTest PASS. |

### Batch `B22` — Quyền Tự chủ Có Biên 2 Tầng Vision/VLA & Canary Governance
*(Chạy cả Batch liên hoàn: khuyến nghị `/goal /boost`)*

| Unit ID | Repo Đích | Tier | Chế độ Chạy | Phạm vi Kỹ thuật Cốt lõi (`PROD_DIFF <= 800`, `2–5` files) | Cổng Kiểm chứng Bắt buộc |
|---|---|---|---|---|---|
| `B22-U1-PER-SHADOW-CANARY` | `repo-perception-ai` | `R2` | **`/boost`** | Mở rộng chỉ số chất lượng (`inlier_ratio`, `icp_rms_mm`) + chạy song song không chặn `SHADOW_CANARY` ghi đối chiếu sang `D9` (`ai_predictions.jsonl`). | CTest + pytest PASS; lỗi/chậm ở nhánh Canary `0` ảnh hưởng latency `< 500 ms` của nhánh Active. |
| `B22-U2-APP-SKILL-TEMPLATE-GATE` | `repo-controller-app` | `R3` | **`/boost`** | `ApprovedSkillTemplateRegistry`: quét tiền kiểm 3D trên `2^6` đỉnh `AllowedPoseEnvelope` (`VerifyTemplateEnvelopeOffline`) và ký băm FIPS 180-4 SHA-256 ghim chặt mọi `revision` (`TCP`, `Base`, `SensorCalib`, `Zones`, `Payload`). | Sửa 1 byte `Base` hoặc tăng `tcp_revision` lập tức bị phát hiện lệch chữ ký `TEMPLATE_CONTEXT_DRIFT`. |
| `B22-U3-APP-8GATE-AUTONOMY` | `repo-controller-app` | `R3` | **`/boost`** | Thực thi 8 cổng giao `G1..G8` trong `AUTO`/`AUT EXT` (`<= ±20%` `ADR-004`, single-shot rework `<= 1`, cô lập sập Vision `< 500 ms` `F068`, ghi kiểm toán `StructuredLogbook` + `D9`/`D10`). | Test bơm phôi vượt hộp Envelope (`G2`), sập daemon Vision (`G3`), và lỗi mối hàn lần 2 (`G6` chốt cứng `T1`). |
| `B22-U4-APP-CANARY-IPC-E2E` | `repo-controller-app`, `repo-hmi` | `R2` | **`Normal`** | Mở `REGISTER_CANARY_MODEL`, `SET_CANARY_SHADOW_MODE`, `PROMOTE_CANARY_MODEL`, `ROLLBACK_MODEL` trên `FlywheelIpcCoordinator` + kiểm chứng E2E tự chủ đa phôi. | E2E 3 tiến trình + Python Flywheel CLI xác nhận chu kỳ `AUTO` nhiều phôi liên tiếp không cần bấm tay. |

### Batch `B23` — Nền tảng SDK `repo-hmi` (`.NET 8`) & Xuất Gói `.nupkg` Cô lập IP
*(Chạy theo từng Unit hoặc `/goal`; chỉ `B23-U2` cần `/boost`)*

| Unit ID | Repo Đích | Tier | Chế độ Chạy | Phạm vi Kỹ thuật Cốt lõi (`PROD_DIFF <= 800`) | Cổng Kiểm chứng Bắt buộc |
|---|---|---|---|---|---|
| `B23-U1-HMI-PROTOCOL-V11-MOCK` | `repo-hmi` | `R2` | **`Normal`** | Nâng `RobotHmi.Protocol` lên `ipc/1.1` (`0` NuGet) + xây dựng `RobotHmi.MockServer` tất định có kịch bản bơm lỗi (`stale`, `disconnect`, `zone_violation`, `bead_reject`). | `dotnet test` `100%` PASS, `0` gói NuGet phụ thuộc trên `RobotHmi.Protocol`. |
| `B23-U2-HMI-SCENE3D-HEADLESS` | `repo-hmi` | `R2` | **`/boost`** | Xây dựng `RobotHmi.Scene3D.Core` (`net8.0`, `System.Numerics`, nạp URDF + `.stl` `<= 65.536` tam giác an toàn đường dẫn, FK hỗn hợp `3..11` trục, OBB `WorkspaceZone` & `world-snapshot/0.1`). | Đối chiếu sai số vị trí hiển thị FK C# vs golden C++ `< 1e-3 mm` trên cả `6R`, `SCARA`, `Gantry`. |
| `B23-U3-HMI-ABSTRACTIONS-PACK` | `repo-hmi` | `R2` | **`Normal`** | Xây dựng `RobotHmi.Abstractions` (`IShellHost`, `ITechPack`, `IScene3DViewportAdapter`, `SafetyBannerGuard` `F058`) + script xuất 4 gói `.nupkg` sạch (`ContinuousIntegrationBuild=true`, `0` `.pdb`/path leak). | Kiểm chứng `NuGetConsumerIsolationTest` ở thư mục tách rời (**`0` C++ Core checkout**) build & test PASS. |

### Batch `B24` & `B25` — Ba Git Repo Giao diện Độc lập (Có Thể Thi công Song song Sau `B23`)
*(Điều kiện tiên quyết riêng cho `B24`: phiên làm việc tại `Robot_controller` đã commit sạch mốc `UI07 B02`)*

| Unit ID | Repo Đích *(Mới)* | Tier | Chế độ Chạy | Phạm vi Kỹ thuật Cốt lõi (`PROD_DIFF <= 800`) | Cổng Kiểm chứng Bắt buộc |
|---|---|---|---|---|---|
| `B24-U1-KUKA-INIT-CLEAN-CUT` | `repo-hmi-kuka` | `R2` | **`Normal`** | Khởi tạo repo WPF `net8.0-windows` chỉ dùng `.nupkg` + `AvalonEdit` + `HelixToolkit.Wpf` (`0 NetMQ`); nhập `20/22` thư mục sạch của `Hmi/` (`66` routes), cắt bỏ `EngineeringWorkspace*` & `ViewportService`. | Build `0 Error(s)`, quét tự động xác nhận `0` tham chiếu `NetMQ` / `ViewportService` / `repo-core-kernel`. |
| `B24-U2-KUKA-DAEMON-BRIDGE` | `repo-hmi-kuka` | `R3` | **`/boost`** | Cài đặt `GenericDaemonIpcAdapter : IIpcClientService` + `HmiSimOpTranslator` + gỡ 3 khóa cứng tại `Hmi/Foundation` (`backend_kind`, `T2/AUT_EXT`, `joints[3..11]` + `ProjectKuka8DisplayView`). | Toàn bộ suite xUnit SmartHMI/Welding/Backward chạy xanh `100%` trên `RobotHmi.MockServer`. |
| `B24-U3-KUKA-3D-TECHPACKS-E2E` | `repo-hmi-kuka` | `R2` | **`Normal`** | Gắn `HelixScene3DViewportAdapter` + 3 gói `ITechPack` (`AI Vision 6D`, `CAD Weld`, `Bead QA`) + chạy cổng E2E 3 tiến trình thật với `robotcontroller_daemon`. | STA WPF Smoke + 3-process E2E PASS (`F058`, `F059 = 0`, `#BSTEP` 4 mũi tên đỏ, `LEAKED_PROCESSES=0`). |
| `B25-U1-COBOT-AVALONIA-SHELL` | `repo-hmi-cobot` | `R2` | **`Normal`** | Khởi tạo repo Avalonia `net8.0` (Linux Touchscreen / Windows Tablet) + `AvaloniaOpenGlViewportAdapter` + sảnh OmniCore Launcher & thanh an toàn `F058`. | Headless Avalonia UI tests PASS trên cả cấu hình mục tiêu `win-x64` và `linux-x64`. |
| `B25-U2-COBOT-POLYSCOPE-TREE` | `repo-hmi-cobot` | `R3` | **`/boost`** | Trình soạn thảo kéo-thả cây `SkillFlow` kiểu PolyScope (tô sáng `SourceSpan.node_id`, 3D Move/Jog giám sát Deadman `< 50 ms`) + nạp động `ITechPack` (Welding, Machine Tending, Vision). | E2E chạy thực tế cả bài toán Hàn lẫn `MACHINE_TEND_PICK_PLACE` (`ArcOn == false`), rớt cảm ứng cắt `JOG_STOP`. |
| `B25-U3-STUDIO-OLP-COMPOSER` | `repo-hmi-studio` | `R3` | **`/boost`** | Khởi tạo repo Avalonia PC + OpenGL Digital Twin `.stl` CAD-to-Seam + AI/LLM Skill Composer tích hợp cổng duyệt 3D **Design-Time Human Gate** ký SHA-256 `ApprovedSkillTemplate`. | Kiểm chứng luồng đầy đủ: nạp `.stl` $\rightarrow$ trích mối hàn $\rightarrow$ quét hộp Envelope $\rightarrow$ đóng băng SHA-256. |
| `B25-U4-STUDIO-FLYWHEEL-CANARY` | `repo-hmi-studio` | `R2` | **`Normal`** | Bảng điều hành Data Flywheel `D1..D10` tua lại 11 trục đồng bộ `< 1 ms` + quản trị vòng đời `SHADOW_CANARY` / `PROMOTE` / `ROLLBACK` + E2E toàn cục. | E2E xác nhận đăng ký Canary chạy Shadow ghi `D9`, thăng cấp có kiểm soát và Rollback tức thì PASS. |

---

## 4. [TARGET] Sơ đồ Đường Găng & Khả năng Thi công Song song

```mermaid
flowchart LR
    SIGN["Human R3 Sign-Off\ncho Batch B19"] --> B20["B20: N-DOF 3..11\nRev+Pris & SDK 0.11\n(/goal /boost)"]
    B20 --> B21["B21: Flat IPC + ipc/1.1\n& HybridBurstOrchestrator\n(/goal /boost)"]
    B21 --> B22["B22: 2-Tier Bounded\nAutonomy & Shadow Canary\n(/goal /boost)"]
    B21 --> B23["B23: repo-hmi .NET 8 SDK\n4x .nupkg + MockServer\n(Normal + U2 /boost)"]
    B22 & B23 --> B24["B24: repo-hmi-kuka\nWPF SmartHMI + TechPacks"]
    B22 & B23 --> B25["B25: repo-hmi-cobot &\nrepo-hmi-studio (Avalonia)"]
```
