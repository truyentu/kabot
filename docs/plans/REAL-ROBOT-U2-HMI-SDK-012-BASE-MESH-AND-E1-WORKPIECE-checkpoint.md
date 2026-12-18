# Checkpoint: REAL-ROBOT-U2-HMI-SDK-012-BASE-MESH-AND-E1-WORKPIECE (R2)

Trạng thái: CONSOLIDATED_MAIN — đã hợp nhất `--no-ff` `feat/real-robot-u2-hmi-sdk-012 @ 111d6edd` vào `repo-hmi main @ 0bead549`, kiểm chứng toàn phần trên root & xuất 4/4 gói chính thức `nupkg_012_main` khớp SHA `0bead549`, `0` xóa file, `0` push remote, giữ `PENDING_LINUX_HW`
Last updated: 2026-12-11

## 1. Local Feature Commit (CHƯA merge `main`, CHƯA push)
- **Worktree & Branch:** `debug_output/REAL-ROBOT/hmi-u2-wt`, nhánh `feat/real-robot-u2-hmi-sdk-012`
- **Commit:** `111d6edd5f1834c5517be3efd5426567e1a4fe07` (`111d6edd`)
- **Parent:** `0df849c1f2816354a2c3423e25b12940649d2ba3` (`0df849c1`, `repo-hmi main`)
- **Scope & Diff (`7` files `+526/-19`, **`STAGED_PROD_DIFF = 140 / 180 L`**, `git diff --cached --check = 0`, `WT_DIRTY = 0`):**
  1. `Directory.Build.props` (`+2/-2 = 4 L`): nâng `<Version>` & `<PackageVersion>` `0.1.1 -> 0.1.2`.
  2. `scripts/pack_hmi_sdk.ps1` (`+1/-1 = 2 L`): nâng mặc định `$Version = "0.1.2"`.
  3. `src/RobotHmi.Scene3D.Core/Scene3DModels.cs` (`+5/-1 = 6 L`): giữ nguyên tuyệt đối `.ctor` 11 tham số & `Deconstruct` 11 tham số của `RobotKinematicsModel3D` (bảo toàn 100% IL Binary ABI `0.1.0`/`0.1.1`), thêm `public string? BaseMeshPath { get; init; }` và `public enum WorkpieceAttachmentFrame { WorldBase, PositionerFaceplate }`.
  4. `src/RobotHmi.Scene3D.Core/RobotPackageAndMeshLoader.cs` (`+39/-7 = 46 L`):
     - `ParseRobotYaml` hỗ trợ `base_mesh` / `base_visual_mesh` (cả top-level lẫn `kinematics:`, reset `topSec = ""` trên khóa thụt lề 0); `ParseRosUrdf` đọc `<visual><geometry><mesh filename="..."/>` trên root `<link>`.
     - `SanitizeMeshPath(raw, unquote)` kiểm tra ký tự điều khiển `< 0x20 || == 0x7F` trước khi trim/unquote và áp dụng thống nhất cho cả `BaseMeshPath` lẫn joint `VisualMeshPath` (YAML & URDF).
     - `IsUncOrDevicePath` chặn đủ 4 tiền tố UNC/Win32-device (`\\`, `//`, `\/`, `/\`) + control/DEL trên cả `rootDir` và `candidatePath`.
     - Thêm `LoadRobotVisualMeshes(string rootDir, RobotKinematicsModel3D model)` fail-closed (kiểm `model.Joints is null || model.Joints.Any(j => j is null)` trước mọi I/O đĩa, chặn reparse/junction & path traversal, deduplicate khóa trùng, trả `AsReadOnly()`).
  5. `src/RobotHmi.Scene3D.Core/SceneGraphAndOverlayBuilder.cs` (`+74/-8 = 82 L`):
     - `SetRobotState` nguyên tử tuyệt đối: kiểm `null`, trùng/rỗng tên khớp, `IsValidRigidTransform` (`IsFinite && R.IsOrthonormal(1e-4) && P.Length <= 1e6`) trên `WorldWorkpiece`/`WorldFlange`/`WorldTcp`/toàn bộ `JointFrames`, đối chiếu `trackFound == model.ExtTrackCount`, chuẩn bị toàn bộ node robot (`robot:base` ở `Identity` khi cố định hoặc khung `lastTrack` khi `ExtTrackCount > 0`, `robot:joint:*`, `robot:flange`, `robot:tcp`, `robot:workpiece`) và tính trước pose thế giới của mọi phôi gắn `PositionerFaceplate` trước khi ghi vào `_current`/`_lastWorkpieceFramePose`.
     - Thêm `SetAttachedWorkpiece` (chặn `nodeId` reserved `robot:`/`obb:`/`seam:`/`env:`, kiểm `IsValidRigidTransform` & `HalfExtentsMm ∈ [0, 1e6]`, bảo toàn qua `ClearOverlays()`, tách quản lý khi gọi `UpsertNode`/`RemoveNode`) và `ClearAttachedWorkpiece` (chỉ xóa `_current[nodeId]` khi `_attachedWorkpieces.Remove(nodeId)` thành công, không bao giờ xóa nhầm safety overlay hay node đã tách).
  6. `tests/RobotHmi.SdkTests/Program.cs` (`+1/-0 = 1 L`) & `tests/RobotHmi.SdkTests/RealRobotSdk012Tests.cs` (`+404/-0 = 404 L`): 7 nhóm kiểm chứng IL Binary ABI `0.1.0`/`0.1.1` qua reflection, nạp thật 3 YAML + 21 Binary STL từ root `repo-controller-app/config/robots/` (7/7 mesh/robot), URDF/YAML fail-closed loader & UNC/null guards, đế trượt 1-track & 2-track, bàn xoay E1 & E1+E2 360° (`< 1e-9 mm`) + reset về robot không có positioner, tính nguyên tử `SetRobotState` & cô lập `ClearAttachedWorkpiece`, và hồi quy `generic_6axis_e2`.
- **0 sửa ngoài phạm vi:** `0` sửa `RobotHmi.App`, `RobotHmi.Protocol`, `RobotHmi.MockServer`, `RobotHmi.Abstractions`, 8 sibling repos, 9 file niêm phong, `ADR-001..011`; `0` xóa file; `0` push remote.

## 2. Frozen Decisions
- **D1 = A:** Tập trung gọn trong `RobotHmi.Scene3D.Core` + nâng SDK `0.1.1 -> 0.1.2` (`140 / 180 L`); giữ `HMI-SDK-011-DEBT-01` cho đợt hygiene riêng.
- **D2 = A:** Chỉ producer `repo-hmi` trong U2; chưa nâng 3 repo UI consumer (`repo-hmi-studio`, `repo-hmi-kuka`, `repo-hmi-cobot`) — thực hiện ở `REAL-ROBOT-U3` và `REAL-ROBOT-U4`.

## 3. Verification Evidence (hậu lần sửa cuối trước commit `111d6edd`)
- **Non-incremental Release build (`dotnet build RobotHmi.sln -c Release --no-incremental /p:TreatWarningsAsErrors=true`):** **`0 Warning(s), 0 Error(s)`** (`11.32 s`).
- **`RobotHmi.SdkTests.exe` (nối root `robotcontroller_daemon.exe @ aa5d591d` & root `repo-controller-app/config/robots/`):** **`[B23-SDK-TESTS] ALL PASSED`**:
  - `[B23-U1] Protocol v1.1 tests PASSED`, `[B23-U2] MockServer v1.1 offline tests PASSED`
  - `[B23-U3] Live C# vs C++ FK parity (< 1e-3 mm) ALL 6+1 FIXTURES PASSED` (`max_pos_err = 0.000E+000 mm`)
  - `[B23-U3] Scene3D.Core headless tests PASSED`, `[B23-U4] Abstractions & SafetyBannerGuard tests PASSED`
  - `[HMI-SDK-011] Hardening tests PASSED (6/6)`
  - `[HMI-SDK-012] Scene3D base_mesh & E1 workpiece tests PASSED (7/7)`
- **`RobotHmi.Tests.exe --b22-only` (nối 2 daemon root `aa5d591d` & `ac0dc88b`):** **`[B22_AUTONOMY_E2E_PASS]`** (`multipass_auto=4 live_bead_qa=ok user_saf_block=ok shadow_canary_d9_rows=5 sess_d9_audit_rows=10 g1_drift=ok g2_env=ok g4_trim=ok g6_latch_t1=ok f059=0 d10_protected=true`).
- **`scripts/pack_hmi_sdk.ps1 -OutputDir debug_output/REAL-ROBOT/nupkg_012 -Version 0.1.2 -RunIsolationGate`:** **PASS (`4/4` `.0.1.2.nupkg`, Gate 1/2/4 + Odd UTF-16LE probe `1741`):**
  - `RobotHmi.Abstractions.0.1.2.nupkg` (`16,733 B`, SHA-256 `55131F6F7A0CCE8B22DCA9C4FF5178C74FA317E08B2EFF8DA55E7292E27A507E`)
  - `RobotHmi.MockServer.0.1.2.nupkg` (`36,615 B`, SHA-256 `20026C7E2DC3B4430532F78078E916F809CC16255C919D181AD4CDFDC0B24CCA`)
  - `RobotHmi.Protocol.0.1.2.nupkg` (`176,473 B`, SHA-256 `999FC9F069DB90ADA61CE1F083C7FA34EAFE8FA5F4A322F43FC1C2FE0193181D`)
  - `RobotHmi.Scene3D.Core.0.1.2.nupkg` (`45,089 B`, SHA-256 `C1C10E8500B070920A8CC133601C5CDC088FF1F033DA3C921BEC1D9E7DE06F51`)
  - `[GATE2_ZERO_PATH_SOURCE_LEAK] PASS`, `[GATE2_NEGATIVE_ODD_UTF16_PROBE] PASS`, `[CONSUMER1_KUKA_SIM] PASS (F058=2 ms)`, `[CONSUMER2_COBOT_SIM] PASS (F058=0 ms)`, `[GATE1_ZERO_CORE_CHECKOUT] PASS`, `[GATE4_ANTI_FAKE_TELEMETRY_F058] PASS`.
- **Root `./scripts/gate_local.sh --strict` (Git Bash, inherited `High` priority):** **`LOCAL_GATE: PASS`** (`85.43 s`, `Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 [0.11 s]`, `repo-core-kernel: 43/43 [26.62 s]`, `repo-hardware: 8/8 [3.36 s]`; ghi nhận 2 lượt trước gặp nhiễu Windows Defender trên timing `test_rt_seam_correction` / `test_boundary_s_and_lookahead` / `test_urdf_fk_7robot_verify` nguyên trạng trước khi kế thừa `High` từ shell cha).
- **Trạng thái 9/9 Root Code Repos (`dirty = 0`):** `repo-contracts @ 6be4158c`, `repo-core-kernel @ 96dbb2af`, `repo-hardware @ fb76110e`, `repo-controller-app @ aa5d591d`, `repo-perception-ai @ ac0dc88b`, `repo-hmi @ 0df849c1`, `repo-hmi-studio @ 90716f66`, `repo-hmi-kuka @ 6ae88de2`, `repo-hmi-cobot @ 0d227276`; `9/9` protected checksums `OK`; `WORKSPACE_LEAKED_PROCS = 0`; `C: 3.08 GiB`, `E: 3.49 GiB`.

## 4. Dual Independent Read-Only Review Record (`AGENTS.md` #12)
- **Round 1:** `brand-spec-reviewer` (`063d35ff`): `VERDICT: READY` (`0/0/4`); `brand-code-reviewer` (`40531943`): `VERDICT: NOT_READY` (`0 BLOCKER`, `3 MAJOR`, `2 MINOR`) → đã đóng triệt để 100% `MAJOR-1..3` & `MINOR-1..2` và kiểm chứng lại toàn phần.
- **Round 2 (trước commit `111d6edd`):**
  - `brand-spec-reviewer` (`063d35ff-036f-40c3-a87e-3a0733037740`): **`VERDICT: READY`** (`0 BLOCKER`, `0 MAJOR`, `1 MINOR` ghi chú linh hoạt YAML `kinematics.base_mesh` phi-chặn tại `DEBT.md` `REAL-ROBOT-U2-DEBT-01`).
  - `brand-code-reviewer` (`40531943-d803-4b51-aa1a-1fc78073c906`): **`VERDICT: READY`** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).

## 5. Hợp nhất `--no-ff` & Kiểm chứng Hậu Hợp nhất Trực tiếp trên Root (`2026-12-11`)
- **Root Merge Commit (`0` xung đột, `TREE_EQUAL = True` khớp 100% `111d6edd`, `DIFF_CHECK_RC = 0`, `dirty = 0`, `0` xóa file, `0` push remote):**
  - **Repo & Branch:** `repo-hmi` (`main`)
  - **Merge Commit:** **`0bead5494c3c2572539db4e12d1bdaecf5946536`** (`0bead549`)
  - **Parents:** `0df849c1f2816354a2c3423e25b12940649d2ba3` (`0df849c1`) + `111d6edd5f1834c5517be3efd5426567e1a4fe07` (`111d6edd`)
  - **Diff hợp nhất:** `7` files `+526/-19` (**`MERGED_PROD_DIFF = 140 / 180 L`**).
- **Non-incremental Release Build trực tiếp trên root (`dotnet build repo-hmi\RobotHmi.sln -c Release --no-incremental /p:TreatWarningsAsErrors=true`):** **`0 Warning(s), 0 Error(s)`** (`13.57 s`, `BUILD_RC = 0`).
- **Root `RobotHmi.SdkTests.exe` (`ROBOTHMI_DAEMON_EXE` nối root `aa5d591d` & `ROBOTHMI_REPO_ROOT`):** **`[B23-SDK-TESTS] ALL PASSED`** (`11.69 s`, `SDK_TESTS_RC = 0`):
  - `[B23-U1]` Protocol v1.1 PASS, `[B23-U2]` MockServer v1.1 PASS, `[B23-U3]` Live C# vs C++ FK parity 6+1 fixtures **`0.000E+000 mm`** (rot `<= 2.107E-008 rad`), `[B23-U3]` Scene3D.Core PASS, `[B23-U4]` Abstractions & SafetyBannerGuard PASS, `[HMI-SDK-011]` `6/6` PASS, `[HMI-SDK-012]` `7/7` PASS.
- **Root `RobotHmi.Tests.exe --b22-only` (nối 2 daemon root `aa5d591d` & `ac0dc88b`):** **`[B22_AUTONOMY_E2E_PASS]`** (`2.82 s`, `B22_TESTS_RC = 0`, `multipass_auto=4 live_bead_qa=ok user_saf_block=ok shadow_canary_d9_rows=5 sess_d9_audit_rows=10 g1_drift=ok g2_env=ok g4_trim=ok g6_latch_t1=ok f059=0 d10_protected=true`).
- **Root `scripts/pack_hmi_sdk.ps1 -OutputDir debug_output/REAL-ROBOT/nupkg_012_main -Version 0.1.2 -RunIsolationGate`:** **PASS (`29.47 s`, `PACK_GATE_RC = 0`, Gate 1/2/4 + Odd UTF-16LE probe `1741` + `4/4` `.nuspec` `<repository commit="0bead5494c3c2572539db4e12d1bdaecf5946536">` `commit_match=True`):**
  - `RobotHmi.Abstractions.0.1.2.nupkg` (`16,733 B`, SHA-256 `BC7C15D3B04C958045A6549052852E13D0BDF439CAEE0A2BECB8F49E10A41ECA`)
  - `RobotHmi.MockServer.0.1.2.nupkg` (`36,616 B`, SHA-256 `1E86292CAC07848E9B1BAA909A34DF93504DD03264F04EABE049AEA5EE9EB5FC`)
  - `RobotHmi.Protocol.0.1.2.nupkg` (`176,471 B`, SHA-256 `CAE3F8984869E0C16C856513A0723B31C01E30F28DDBEC6723A419A38DD61D33`)
  - `RobotHmi.Scene3D.Core.0.1.2.nupkg` (`45,089 B`, SHA-256 `AD6E7473800B05635453C113E23086513CE0484B4765E7308C370B0F7D0A3FA6`)
  - `[GATE2_ZERO_PATH_SOURCE_LEAK] PASS`, `[GATE2_NEGATIVE_ODD_UTF16_PROBE] PASS (odd-offset=1741)`, `[CONSUMER1_KUKA_SIM] PASS (F058=2 ms)`, `[CONSUMER2_COBOT_SIM] PASS (F058=1 ms)`, `[GATE1_ZERO_CORE_CHECKOUT] PASS`, `[GATE4_ANTI_FAKE_TELEMETRY_F058] PASS`.
- **Root `./scripts/gate_local.sh --strict` (Git Bash, inherited `High` priority):** **`LOCAL_GATE: PASS`** (`118.02 s`, `GATE_LOCAL_RC = 0`, `Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 [0.27 s]`, `repo-core-kernel: 43/43 [33.22 s]`, `repo-hardware: 8/8 [3.44 s]`).
- **Trạng thái 9/9 Root Code Repos (`dirty = 0`):** `repo-contracts @ 6be4158c`, `repo-core-kernel @ 96dbb2af`, `repo-hardware @ fb76110e`, `repo-controller-app @ aa5d591d`, `repo-perception-ai @ ac0dc88b`, **`repo-hmi @ 0bead549`**, `repo-hmi-studio @ 90716f66`, `repo-hmi-kuka @ 6ae88de2`, `repo-hmi-cobot @ 0d227276`; `WORKSPACE_LEAKED_PROCS = 0`; `C: 2.20 GiB`, `E: 3.12 GiB`.

## 6. Bước tiếp theo & Giới hạn
- **Bước kế tiếp đã khảo sát chỉ-đọc (`0` sửa mã):** Đề xuất Scope Fence **`REAL-ROBOT-U3`** (`R2` trên `repo-hmi-studio`, kèm quyết định đồng bộ `CROSS_REPO_3UI` cho gói `0.1.2` trên 3 repo UI để giữ sạch Gate 1–4): nâng HMI SDK `0.1.2` (`nupkg_012_main`), dựng hình đầy đủ `7/7` STL robot thật (`base_link` + 6 khâu) với màu vật liệu công nghiệp cho `yaskawa_ma2010` / `kuka_kr10r1420` / `yaskawa_gp110`, gắn phôi `cad:workpiece` động lên bàn xoay E1 (`WorkpieceAttachmentFrame.PositionerFaceplate`), và chọn/nạp gói robot thật trong Studio 3D viewport.
- Giữ nguyên **`PENDING_LINUX_HW`**, `hardware_validated=false`, `live_arc_execution_authorized=false`, `0` xóa file, `0` push remote.
