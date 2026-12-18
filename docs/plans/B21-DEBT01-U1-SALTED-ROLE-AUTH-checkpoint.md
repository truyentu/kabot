# Checkpoint `B21-DEBT01-U1-SALTED-ROLE-AUTH` (`R2` — Consolidated `--no-ff` on `repo-controller-app main @ b63cb525`)

- **Ngày cập nhật:** 2026-12-09
- **Task ID:** `B21-DEBT01-U1-SALTED-ROLE-AUTH` (`R2` — Feature Security Hardening, đóng `B21-DEBT-01` mục `#3b`)
- **Trạng thái:** `CONSOLIDATED_ON_MAIN` *(đã hợp nhất `--no-ff` vào `repo-controller-app main @ b63cb525` và xác minh trọn vẹn trực tiếp trên root; `0` xóa file, `0` push remote, giữ nguyên `PENDING_LINUX_HW`)*
- **Worktree đích (bảo toàn chỉ-đọc):** `debug_output/B21-DEBT01-SALTED-AUTH/app-salted-auth-wt`
- **Nhánh / Commit / Merge:**
  - Feature branch commit: `debt/b21-salted-role-auth` @ **`231c1678ef0e5c0553073494a6b773f3dff09c57`** (`231c1678`, parent `a32aff3662f9647720fce2caa24182bd5c1ab3f7`)
  - Consolidated root merge (`--no-ff`): **`repo-controller-app main @ b63cb52594f242d14e78f12550b11739c430c8f6`** (`b63cb525`, parents `a32aff36` + `231c1678`, `5 files changed, 938 insertions(+), 5 deletions(-)`, `DIFF_CHECK_RC = 0`, `dirty = 0`)

## 1. Phạm vi tệp & Số liệu Diff (`PROD_DIFF = 367 <= 450 << 800`, `0` sửa `CMakeLists.txt`)

| File (`repo-controller-app`) | Trạng thái | Tổng dòng | Diff (`+ / -`) | Giới hạn |
|---|---|---:|---:|---|
| `include/robotcontroller/ipc/RoleAuthStore.hpp` | Added | `62 L` | `+62 / -0` | `< 70 L < 100 L` PASS |
| `src/ipc/RoleAuthStore.cpp` | Added | `279 L` | `+279 / -0` | `<= 280 L <= 500 L` PASS |
| `include/robotcontroller/ipc/NabotWeldAndDiagIpcModule.hpp` | Modified | `56 L` | `+4 / -0` | `< 65 L < 100 L` PASS |
| `src/ipc/NabotWeldAndDiagIpcModule.cpp` | Modified | `388 L` | `+17 / -5` (`22 L`) | `<= 415 L <= 500 L` PASS |
| `tests/test_role_auth_salted_r2.cpp` | Added | `576 L` | `+576 / -0` | Test file mới |

- **Scope OUT bảo toàn 100%:** `0` sửa `CMakeLists.txt`, `MotionSimRunner.*`, `IpcDispatcher.*`, `ControllerDaemonHost.*`, `HybridBurstOrchestrator.*`, `BurstPreflightPipeline.*`, `tests/test_ipc_v11_modules_and_compat.cpp`, 8 sibling code repos, 9 file niêm phong governance và `ADR-001..011`.

## 2. Nội dung đã triển khai

1. **`RoleAuthStore.{hpp,cpp}` (clean-room C++17, `0` thư viện ngoài):**
   - `Sha256Ctx` + `DerivePbkdf2HmacSha256` chuẩn FIPS 180-4 / RFC 2104 / RFC 8018 với tối ưu midstate `ipad`/`opad` (`0` heap trong vòng lặp), xóa nhạy cảm `SecureZero`/`ZeroGuard` & `WipeString`, so sánh hằng thời gian `ConstantTimeEquals32`, bảo vệ tràn `HexEncode`.
   - Đọc chặt `<tools_root>/auth/auth_roles.json` (`role-auth-config/1.0`, nằm trong thư mục con `auth/` cùng chuẩn `nabot/`/`backups/`/`programs/` để không xung đột `ToolCatalogRegistry::LoadToolsFromDisk()`): chặn đủ 4 biến thể UNC (`\\`, `//`, `\/`, `/\`), drive-relative (`E:`, `E:tools`), NTFS ADS `:`, NUL, `..`, symlink/dangling symlink/NTFS junction dọc từng tiền tố, UTF-8 BOM, embedded NUL, `> 64 KiB`, thiếu/hỏng trường, `algorithm != pbkdf2-hmac-sha256`, `iterations ∉ [100000, 2000000]` (chặn float/bool/string/âm), `salt ∉ [16..64]` byte, trùng salt giữa `EXPERT`/`ADMIN` (kể cả khác hoa/thường), `hash != 32` byte; dùng `.get_ref<const std::string&>()` không cấp phát/không throw trong `ParseRoleEntry noexcept`.
   - Chính sách Policy A đã duyệt: `OPERATOR` downgrade luôn thành công (`auth_source = "none"`); tồn tại `auth_roles.json` chỉ xác thực theo file (`auth_source = "configured"`, lỗi trả `CONFIG_CORRUPT` không fallback); thiếu `auth_roles.json` khi strict (`SetRequireConfiguredAuth(true)` hoặc `GRC_REQUIRE_AUTH_CONFIG` khác `""`/`"0"`, `_dupenv_s` fail-closed `rc != 0 -> true`) trả `CONFIG_REQUIRED_MISSING`; ngược lại dùng digest PBKDF2-HMAC-SHA256 salted dựng sẵn (`100,000` vòng, `0` chuỗi plaintext) trả `auth_source = "sim_default"`.
2. **`NabotWeldAndDiagIpcModule.{hpp,cpp}`:** gỡ bỏ hoàn toàn `"kuka_expert"` / `"kuka_admin"`, ủy thác `AUTH_SWITCH_USER_ROLE` sang `RoleAuthStore::VerifyRolePasscode` kèm RAII `PasscodeWiper`, giữ nguyên `user_role_` khi lỗi, không echo passcode, thêm trường additive `"auth_source"`.

## 3. Bằng chứng Kiểm chứng hậu lần sửa cuối (`231c1678`)

1. **MSVC Release `/W4 /WX` build (liên kết `reloc_w2_consolidated`):** **`0W/0E`**, `0` sửa `CMakeLists.txt`.
2. **Quét chuỗi plaintext (`kuka_expert` / `kuka_admin`):** `PLAINTEXT_SRC_HITS = 0` trên toàn bộ `include/` + `src/`; `BIN_SCAN[robotcore_controller.lib] = -1/-1` và `BIN_SCAN[robotcontroller_daemon.exe] = -1/-1`.
3. **`test_role_auth_salted_r2 --gtest_repeat=3`:** **`18/18 PASS`** (`0` fail, `0` flake — phủ 11 vector RFC 6070 + biên padding SHA-256 `64/65/119/120/128 × 51/52/60/64/0`, Policy A unset/`"0"`/`"1"`/`"true"`/`"yes"`/API, configured + `SELECT_ROBOT_MODEL` + `GET_TOOL_LIST` + `RESTORE_CONTROLLER_BACKUP` + live rotation, 26+ case corrupt/weak/UNC/drive-relative/ADS/NUL/BOM, Windows live/intermediate/auth-subdir/dangling NTFS junctions `mklink /J`, nhánh `#else` POSIX symlink, fuzz 300 vòng).
4. **`test_ipc_v11_modules_and_compat` (`0` sửa test cũ):** **`5/5 PASS`** (`19.18 s << 60 s`, gồm fuzz 10,200 yêu cầu & timing `ipc_p50=45.1 µs`).
5. **Full worktree CTest (`50` test targets):** **`48/50 PASS`** (`47/50` lượt gộp + `test_offline_rtcp_dp_optimizer` `4/4 PASS` độc lập; chỉ còn 2 ca nợ nền có sẵn ngoài phạm vi: `V6-U1-DEBT-01 #3` `test_positioner_calib_and_rtcp_plan` & `B21-DEBT-02` `test_spline_cell_ipc_and_debt01`; **`0` regression**).
6. **Workspace Strict Gate (`./scripts/gate_local.sh --strict`):** **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `repo-contracts: 4/4`, `repo-core-kernel: 42/42 [27.39 s]`, `repo-hardware: 8/8 [4.03 s]`, `GATE_LOCAL_RC=0`).
7. **Round-2 Dual Independent Read-Only Review (`R2`):** **`2/2 VERDICT: READY`** sau khi đóng sạch 2 `MAJOR` + 4 `MINOR` của vòng 1:
   - `brand-spec-reviewer` (`eda357ce`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 0 MINOR`).
   - `brand-code-reviewer` (`cc86bbe8`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 2 MINOR` phi-chặn: `nlohmann::json::parse` `last-key-wins` & cửa sổ TOCTOU nhỏ của `std::ifstream` thuần C++17 — ghi nhận trong `DEBT.md`).
8. **Toàn vẹn workspace:** `9/9` protected checksums OK, `9/9` root code repos `dirty = 0` (`repo-controller-app main` giữ nguyên `a32aff36`), `LEAKED_PROCS = 0`, ổ `E:` trống **`14.78 GiB`**.

## 4. Bằng chứng Hậu hợp nhất trực tiếp trên Root (`b63cb525`, 2026-12-09)

1. **Root CMake & MSVC Release `/W4 /WX` build (`repo-controller-app/build` liên kết `debug_output/HYBRID-AI-V6-RND/reloc_w2_consolidated`):** **`0W/0E`** trên toàn bộ `50` test targets + `robotcore_controller.lib` + `robotcontroller_daemon.exe` (`0` sửa `CMakeLists.txt`).
2. **Root Plaintext Scan (`kuka_expert` / `kuka_admin`):** `ROOT_PLAINTEXT_SRC_HITS = 0`, `ROOT_BIN_SCAN[robotcore_controller.lib] = -1/-1`, `ROOT_BIN_SCAN[robotcontroller_daemon.exe] = -1/-1`.
3. **Root `test_role_auth_salted_r2 --gtest_repeat=3`:** **`18/18 PASS`** (`11.52 s`, `RC=0`, `0` flake).
4. **Root `test_ipc_v11_modules_and_compat`:** **`5/5 PASS`** (`18.68 s`, `RC=0`, `ipc_p50=32.2 µs`, `ipc_p99=91.9 µs`, `tick_p50=6.0 µs`, `tick_p99=14.3 µs`).
5. **Root `./scripts/gate_local.sh --strict`:** **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 [0.15 s]`, `repo-core-kernel: 42/42 [23.71 s]`, `repo-hardware: 8/8 [3.71 s]`, `GATE_LOCAL_RC=0`).
6. **Toàn vẹn workspace sau hợp nhất:** `9/9` root code repos `dirty = 0` (`repo-controller-app main @ b63cb525`), `LEAKED_PROCS = 0`, ổ `E:` trống **`14.76 GiB`**, `0` xóa file, `0` push remote, giữ nguyên **`PENDING_LINUX_HW`**.

## 5. Bước kế tiếp & Giới hạn

- **Đóng mục `#3b` trên `main`:** `B21-DEBT-01 #3b` đã đóng trọn vẹn trên nhánh chính (`b63cb525`); đề xuất unit kế tiếp là `B21-DEBT-02` (`R3`: `BuildSeamOverlapRestartPlan` adaptive `h_ramp` / cubic Hermite / rate-bounded `DoubleSScalar` fallback + ổn định `test_spline_cell_ipc_and_debt01.cpp`, chờ phê duyệt Scope Fence trước khi sửa mã).
- **Giới hạn bảo lưu:** giữ nguyên `PENDING_LINUX_HW`, `0` push remote, `0` xóa file.
