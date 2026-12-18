# E4-U1-CORE-UNICODE-LOADER checkpoint — UTF-8/Unicode `RobotPackageLoader` (`E3-DEBT-02`) & SDK `0.2.2`

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; SUBAGENT_REVIEW_PASS; PENDING_HUMAN_SAFETY_REVIEW_R3; PENDING_LINUX_HW
Last updated: 2026-11-23

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B8 (`E4-WELD-B8-V4`), Unit 1/6, `local_commit: true`, đóng **`E3-DEBT-02`**, `0` xóa file.
- **Risk:** `R3` (biên nạp cấu hình `RobotPackageLoader.cpp` xuất bản `SafetyConfig`; đủ 4 nhóm test safety R3, relocated split-prefix consumer `KDL=ON` & `KDL=OFF`, bắt buộc human safety review trước merge/hardware).
- **Repo / Worktree / Branch:** `repo-core-kernel` tại `debug_output/E4-WELD-B8-V4/u1-core-unicode-wt/repo-core-kernel`, nhánh `e4/core-unicode-loader`.
- **Parent commit:** `f1fd53cff9a54c6515cf8beb43924d13d2fd4072` (`e3/rt-live-override`).
- **Local commit:** `e5d1187d015bb68f0f939519787e6ab4f246b70e` (`local_commit: true`, không push/merge/hardware).
- **Relocated SDK Prefixes (`0.2.2`):**
  - `debug_output/E4-WELD-B8-V4/sdk-core-022-r3-v2-relocated` (`KDL=ON`, `17` files, `12` `.hpp`, `10` `.obj`, `0` `.pdb`, `0` leaks)
  - `debug_output/E4-WELD-B8-V4/sdk-core-022-nokdl-v2-relocated` (`KDL=OFF`, `17` files, `12` `.hpp`, `10` `.obj`, `0` `.pdb`, `0` leaks)

## Files & Diff Summary (4 files, +355/-19 = 374 lines <= 800, 1-line CMake VERSION exception, 0 xóa file)
1. `src/config/RobotPackageLoader.cpp` *(373 dòng < 380)*: bổ sung `IsValidUtf8NoNul` kiểm chuẩn RFC 3629 (từ chối rỗng, NUL, overlong, UTF-16 surrogates, `> U+10FFFF`, chuỗi cụt), mở đường dẫn rộng qua `std::filesystem::u8path`, kiểm tra `is_regular_file` & trần `<= 1 MiB` (`1,048,576` B), đọc nhị phân `std::ifstream` kèm hậu kiểm TOCTOU `stream.peek() == eof()`, bóc UTF-8 BOM tùy chọn rồi `Parse(YAML::Load(content), out)` trong khối `noexcept` fail-closed giữ nguyên `out`.
2. `tests/test_robot_package_unicode.cpp` *(296 dòng < 300)*: đủ 4 nhóm R3 (Unit tiếng Việt `xưởng_hàn_việt`/CJK/BOM/biên đúng `1 MiB` vs `> 1 MiB`/`0 B`/chỉ BOM/NUL/directory, Property `100` đường dẫn đa ngữ + non-BMP 4-byte UTF-8 đối chiếu trọn bộ trường `RobotPackage` & `MAX_JOINTS=11` `SafetyConfig`, Fuzz `2,000` mẫu + bẫy overlong `'/'`/chuỗi cụt cuối/WTF-8 `U+FFFD` trên đĩa thật, Timing `500` lượt `p50 = 1134.7 µs, p99 = 1440.4 µs`).
3. `CMakeLists.txt` *(+1/-1 dòng)*: nâng `project(robotcore_kernel VERSION 0.2.2)` giữ tương thích `SameMinorVersion` với `0.2` / `0.2.1`.
4. `README.md` *(+10/-10 dòng)*: cập nhật version `0.2.2` và bảng kiểm kê thực nghiệm.

## Verification Evidence (Windows/MSVC Release `/W4 /WX`, VS 17 2022 x64, MSVC 19.40)
- **TDD RED (`u1_tdd_red.log`):** xác nhận thất bại `cannot read RobotPackage file` trên đường dẫn tiếng Việt trước khi sửa.
- **Clean Rebuild & CTest (`u1_clean_build.log`, `u1_ctest.log`):** `--clean-first` `0` warning / `0` error; **19/19 CTest PASS**.
- **Strict Local Gate (`u1_gate_strict.log`):** `./scripts/gate_local.sh --strict` **PASS** (`Protected checksums: 9/9 PASS`, `2/2 + 19/19 + 4/4` PASS).
- **Relocated Split-Prefix Consumer & Zero-Leak (`u1_checks.json`):** cả `KDL=ON` & `KDL=OFF` đều `17` files, `3/3` consumer CTest PASS cho `0.2` / `0.2.1` / `0.2.2`, `6/6` negative checks (`0.1`, `0.2.3`, `0.3`, `1.0`, `0.0`, `NonExistent`) `exit = 1`, **`0` path leaks** trên **152 files**.
- **Native Subagent Cross-Review (Read-Only):**
  - Vòng 1: `brand-spec-reviewer` FAIL (`0/3/1`); `brand-code-reviewer` FAIL (`0/2/2`).
  - Vòng 2 (sau khi đóng toàn bộ findings & re-verify): `brand-spec-reviewer` **PASS** (`0/0/0`), `brand-code-reviewer` **PASS** (`0/0/0`).

## Limits
- Đóng **`E3-DEBT-02`** trên chuỗi nhánh isolated và mở khóa SDK `0.2.2` cho `E4-U2..U6`.
- Bắt buộc **human safety review (`R3`)** trước merge/hardware; giữ nguyên `PENDING_LINUX_HW`.
