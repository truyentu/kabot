# Plan: `B21-DEBT01-U1-SALTED-ROLE-AUTH` (`R2` — Feature Security Hardening)

- **Trạng thái:** `CONSOLIDATED_ON_MAIN` (`debt/b21-salted-role-auth @ 231c1678ef0e5c0553073494a6b773f3dff09c57` đã hợp nhất `--no-ff` vào **`repo-controller-app main @ b63cb52594f242d14e78f12550b11739c430c8f6`**, parents `a32aff36` + `231c1678`, `PROD_DIFF = 367 <= 450 L`; root rebuild `0W/0E` liên kết `reloc_w2_consolidated`, `0` plaintext source/binary, root `test_role_auth_salted_r2 --gtest_repeat=3` `18/18 PASS` [`11.52 s`], root `test_ipc_v11_modules_and_compat` `5/5 PASS` [`18.68 s`], `./scripts/gate_local.sh --strict` `LOCAL_GATE: PASS` [`9/9` checksums, `4/4 + 42/42 + 8/8`], Round-2 Dual Review `2/2 READY` [`eda357ce` `0/0/0` & `cc86bbe8` `0/0/2`], `0` xóa file, `0` push remote, giữ `PENDING_LINUX_HW`)
- **Last updated:** 2026-12-09
- **Risk Tier:** `R2` (Non-RT IPC Security Hardening; `0` chạm RT `1 kHz` / `SafetyShield` / `repo-contracts` / `repo-core-kernel` / `repo-hardware`)
- **Mục nợ đóng:** `B21-DEBT-01` mục `#3b` (thay mật khẩu simulation hardcoded `"kuka_expert"` / `"kuka_admin"` tại `NabotWeldAndDiagIpcModule.cpp:340-341` bằng cơ chế cấu hình băm salted PBKDF2-HMAC-SHA256 + fail-closed)
- **Base Commit:** `repo-controller-app main @ a32aff3662f9647720fce2caa24182bd5c1ab3f7`
- **Target Worktree / Branch:** `debug_output/B21-DEBT01-SALTED-AUTH/app-salted-auth-wt` (`debt/b21-salted-role-auth`)

## 1. Thiết kế kỹ thuật (Policy A — Fail-Closed + Sim-Default Digest Fallback)

1. **`RoleAuthStore.{hpp,cpp}` (clean-room C++17, `0` dependency mới):**
   - Triển khai nội bộ `Sha256Raw`, `HmacSha256` và `Pbkdf2HmacSha256` (tối ưu midstate `ipad`/`opad` chuẩn FIPS 180-4 / RFC 2104 / RFC 8018, `0` heap alloc trong vòng lặp `100,000` iterations, `SecureZero` xóa buffer nhạy cảm trên stack).
   - So sánh digest 32-byte bằng `ConstantTimeEqual` (`volatile uint8_t diff`, không thoát sớm).
   - Chuẩn cấu hình `<tools_root>/auth/auth_roles.json` (`schema_version: "role-auth-config/1.0"`, tùy chọn cờ boolean `"require_configured_auth"`, đặt trong thư mục con `auth/` cùng chuẩn `nabot/`/`backups/`/`programs/` để không xung đột `ToolCatalogRegistry::LoadToolsFromDisk()` vốn quét tệp `registry_rev_*.json` ở cấp gốc `tools_root`):
     - Chỉ chấp nhận `algorithm == "pbkdf2-hmac-sha256"`, `iterations ∈ [100000, 2000000]`, `salt_hex` độ dài chẵn `[32..128]` hex (`16..64` bytes), `hash_hex` đúng `64` hex (`32` bytes), bắt buộc đủ cả 2 khóa `"EXPERT"` và `"ADMIN"` (bác khóa lạ / thiếu vai trò / salt trùng lặp yếu / JSON lỗi / `> 64 KiB` / byte `NUL`).
     - Tiền kiểm `symlink_status` dọc `tools_root` và `auth_roles.json` chặn symlink, dangling symlink, Windows NTFS junction (`mklink /J`), non-regular file -> fail-closed `CONFIG_CORRUPT` (tuyệt đối không fallback `sim_default` khi file cấu hình tồn tại nhưng hỏng hoặc đường dẫn có reparse point).
   - Chính sách fallback tường minh (Policy A đã duyệt):
     - Downgrade sang `OPERATOR`: luôn cho phép (`auth_source = "none"`), kể cả khi `auth_roles.json` thiếu/hỏng.
     - Nếu `auth_roles.json` tồn tại: chỉ xác thực theo file cấu hình (`auth_source = "configured"`), lỗi cấu hình trả `CONFIG_CORRUPT` (`PREFLIGHT_FAILED`, `"auth_config_corrupt"`).
     - Nếu `auth_roles.json` không tồn tại (`file_type::not_found`) và không bật strict mode (`!require_configured_auth_` && `GRC_REQUIRE_AUTH_CONFIG` chưa đặt hoặc `"0"`): đối chiếu qua digest PBKDF2-HMAC-SHA256 salted dựng sẵn (`100,000` vòng, `0` chuỗi plaintext trong source/binary) và trả `"auth_source": "sim_default"`.
     - Nếu bật strict mode (`SetRequireConfiguredAuth(true)` hoặc `GRC_REQUIRE_AUTH_CONFIG != "0"`): thiếu `auth_roles.json` fail-closed `CONFIG_REQUIRED_MISSING` (`PREFLIGHT_FAILED`, `"auth_config_required"`).
   - Passcode đầu vào cho `EXPERT`/`ADMIN`: dài `1..256` byte, không `NUL`, không echo passcode trong log hay error message.
2. **`NabotWeldAndDiagIpcModule.{hpp,cpp}`:**
   - Gỡ bỏ hoàn toàn so sánh plaintext `"kuka_expert"` / `"kuka_admin"`.
   - Ủy thác `AUTH_SWITCH_USER_ROLE` (nhánh `EXPERT`/`ADMIN`) sang `RoleAuthStore::VerifyRolePasscode(ctx_.ToolsRoot(), target, pc, auth_src)` (nhánh hạ quyền `OPERATOR` xử lý trực tiếp luôn thành công với `auth_source = "none"`); giữ nguyên mã lỗi `INVALID_PAYLOAD` / `MODE_FORBIDDEN` (`"invalid_role_credentials"`) và thêm fail-closed `PREFLIGHT_FAILED` (`"auth_config_corrupt"` / `"auth_config_required"`), giữ nguyên `user_role_` cũ khi từ chối; bổ sung trường additive `"auth_source"` trên `USER_ROLE_SWITCHED`.
   - Bổ sung `RoleAuthStore& AuthStore() noexcept` cho kiểm thử strict mode sạch mà không cần sửa `CMakeLists.txt` hay `ControllerDaemonHost.*`.

## 2. Files Allowed (`PROD_DIFF <= 450 <= 800`, `0` sửa `CMakeLists.txt`)

1. `include/robotcontroller/ipc/RoleAuthStore.hpp` *(new, `< 70 L < 100 L`)*
2. `src/ipc/RoleAuthStore.cpp` *(new, `<= 280 L <= 500 L`)*
3. `include/robotcontroller/ipc/NabotWeldAndDiagIpcModule.hpp` *(modify `<= +10 L`, tổng `< 65 L < 100 L`)*
4. `src/ipc/NabotWeldAndDiagIpcModule.cpp` *(modify `<= 45 L`, tổng `<= 415 L <= 500 L`)*
5. `tests/test_role_auth_salted_r2.cpp` *(new)*
6. Docs: `docs/plans/B21-DEBT01-U1-SALTED-ROLE-AUTH.md`, `docs/plans/B21-DEBT01-U1-SALTED-ROLE-AUTH-checkpoint.md`, `CURRENT_STATE.md`, `DEBT.md`.

## 3. Verification & Done Criteria

- MSVC Release `/W4 /WX` **`0W/0E`** (link `debug_output/HYBRID-AI-V6-RND/reloc_w2_consolidated`), `0` sửa `CMakeLists.txt`.
- `test_role_auth_salted_r2` (`--gtest_repeat=3`: RFC 6070 vectors, constant-time, `auth_roles.json` hợp lệ, negative corrupt/weak-salt/low-iter/high-iter/extra-keys/missing-role/symlink/`mklink /J` NTFS junction, strict mode `GRC_REQUIRE_AUTH_CONFIG=1` & API, IPC `AUTH_SWITCH_USER_ROLE` + `RESTORE_CONTROLLER_BACKUP`, fuzz) PASS.
- `test_ipc_v11_modules_and_compat` PASS (`0` sửa assertion cũ, đo rõ thời gian chạy fuzz 10k) + toàn bộ CTest `repo-controller-app` PASS (`0` regression).
- Quét tĩnh `0` chuỗi plaintext `"kuka_expert"` / `"kuka_admin"` trong `repo-controller-app/{include,src}/` và binary build.
- `./scripts/gate_local.sh --strict` **`LOCAL_GATE: PASS`** (`9/9` checksums, `4/4 + 42/42 + 8/8` CTest).
- Dual Independent Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`): **`2/2 VERDICT: READY`** (`0 BLOCKER / 0 MAJOR`).
- 1 local commit sạch trên nhánh `debt/b21-salted-role-auth` (`0` merge `main`, `0` push remote, `9/9` root code repos `dirty = 0`, giữ `PENDING_LINUX_HW`).
