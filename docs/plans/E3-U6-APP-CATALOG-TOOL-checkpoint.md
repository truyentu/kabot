# E3-U6-APP-CATALOG-TOOL checkpoint — Robot Package Catalog, Staged Tool Registry & Authoritative FK Readout

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; SUBAGENT_REVIEW_PASS; PENDING_HUMAN_SAFETY_REVIEW_R3; PENDING_LINUX_HW
Last updated: 2026-11-23

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B7 (`E3-HMI-B7-V4`), Unit 1/5, `local_commit: true`, `0` sửa `CMakeLists.txt`, `0` xóa file.
- **Risk:** `R3` (biên khám phá danh mục Robot Package, lưu trữ bền vững `ToolFrameSnapshot` và thẩm quyền hình học TCP đồng bộ `SafetyConfig` / preflight `JobManager`; bắt buộc human safety review trước merge/hardware).
- **Repo / Worktree / Branch:** `repo-controller-app` tại `debug_output/E3-HMI-B7-V4/u6-app-catalog-wt/repo-controller-app`, nhánh `e3/app-catalog-tool`.
- **Parent commit:** `2085b5dc4ba77165743c7630549cf4af7b7553df` (`e3/app-ipc-commissioning`).
- **Local commit:** `634441e52c3e94e2adc39f177ce59b06e017993a` (`local_commit: true`, không push/merge/hardware).
- **Relocated SDK Producers (read-only):** `robotcontracts 0.1.0` @ `be960cf7`, `robotcore_kernel 0.2.1` @ `f1fd53cf`, `robot_hardware_sim 0.1.0` @ `0c37156c`.

## Files & Diff Summary (5 files, +719/-6 = 725 lines <= 800, 0 sửa CMakeLists.txt, 0 xóa file)
1. `include/robotcontroller/planning/ToolCatalogRegistry.hpp` *(69 dòng < 100)*: khai báo `CatalogStatus`, `RobotCatalogEntry`, `ToolEntry`, `MatchesCertifiedSafetyTcp`, `ComputeAuthoritativeTcpPose`, và `ToolCatalogRegistry`.
2. `src/planning/ToolCatalogRegistry.cpp` *(313 dòng < 500)*: quét chỉ đọc `packages_dir/*.yaml` (an toàn `PathUtf8`, lọc stem hợp lệ), lưu trữ bền vững append-only `tool-registry/0.1` (`registry_rev_NNNNNN.json.tmp -> rename`, nhảy an toàn qua `.tmp` mồ côi sau crash, `0` xóa/ghi đè, chặn trần 12 chữ số), precheck `VerifyPersistedToolMatchesPackage`, và trích xuất FK ZYX (`Rz(yaw)*Ry(pitch)*Rx(roll)`, chính xác cả tại suy biến gimbal lock $\text{pitch} = \pm\pi/2$).
3. `include/robotcontroller/ipc/IpcEnvelope.hpp` *(60 dòng < 100)*: bổ sung `tools_dir` tương thích ngược vào `IpcWorkspaceConfig` và thành viên `ToolCatalogRegistry`.
4. `src/ipc/IpcDispatcher.cpp` *(487 dòng < 500)*: bổ sung `GET_ROBOT_CATALOG` → `ROBOT_CATALOG`, `GET_TOOL_LIST` → `TOOL_LIST`, `UPSERT_TOOL` → `TOOL_SAVED`, `SELECT_ACTIVE_TOOL` → `ACTIVE_TOOL_SELECTED` (sau bước probe E-stop khi `IDLE`, hủy `PREFLIGHT_OK` cũ khi đổi tool hợp lệ, chặn `PREFLIGHT_FAILED` khi lệch `SafetyConfig` kể cả trong `SELECT_ROBOT_MODEL`), và thêm FK chuẩn `tcp_xyz_mm`/`tcp_rpy_rad` vào `JOINT_POSITIONS`.
5. `tests/test_catalog_tool_ipc.cpp` *(246 dòng < 500)*: kiểm chứng đủ 4 khía cạnh R3 (Unit catalog/staged persistence/crash `registry_rev_000001.json.tmp` recovery/corrupt JSON/E-stop IDLE/preflight invalidation/D7 log, Property 500 poses kèm 2 cực gimbal lock $\pm\pi/2$ sai số `< 1e-11` + so khớp số học `JOINT_POSITIONS`, Fuzz 1.000 vòng + DOS/traversal/`quiet_NaN`/`1e309`, Timing `p50 = 35.8 µs, p99 = 43.9 µs`).

## Verification Evidence (Windows/MSVC Release `/W4 /WX`, VS 17 2022 x64, MSVC 19.40)
- **Clean Rebuild & CTest (`u6_clean_build.log`, `u6_ctest.log`):** `--clean-first` 0 warning / 0 error; **7/7 CTest PASS**.
- **Strict Local Gate (`u6_gate_strict.log`):** `./scripts/gate_local.sh --strict` **PASS** (`Protected checksums: 9/9 PASS`, `2/2 + 18/18 + 4/4` PASS).
- **Zero-Leak Audit (`u6_checks.json`):** **`0` path leaks** trên **160 build files**.
- **Native Subagent Cross-Review (Read-Only):**
  - Vòng 1: `brand-spec-reviewer` FAIL (`0/3/2`); `brand-code-reviewer` FAIL (`1/3/2`).
  - Vòng 2 (sau khi đóng triệt để toàn bộ findings & re-verify): `brand-spec-reviewer` **PASS** (`0/0/0`), `brand-code-reviewer` **PASS** (`0/0/0`).

## Limits
- Bắt buộc **human safety review (`R3`)** trước merge/hardware; giữ nguyên `PENDING_LINUX_HW`.
