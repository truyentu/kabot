# Plan: E4-U1-CORE-UNICODE-LOADER — UTF-8/Unicode `RobotPackageLoader` (`E3-DEBT-02`) & SDK `0.2.2`

Trạng thái: APPROVED_IN_EXECUTION — Batch B8 (`E4-WELD-B8-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-23

## Scope & Governance
- **Task ID:** `E4-U1-CORE-UNICODE-LOADER` (Unit 1/6 của Batch B8 `E4-WELD-B8-V4`, đóng **`E3-DEBT-02`**)
- **Risk:** `R3` (sửa `RobotPackageLoader.cpp` trong `repo-core-kernel` liên quan nạp `SafetyConfig`; bắt buộc đủ 4 nhóm test safety Unit/Property/Fuzz/Timing, `./scripts/gate_local.sh --strict` PASS, relocated SDK `0.2.2` consumer `KDL=ON` & `KDL=OFF` + zero-leak audit PASS, soát chéo read-only `brand-spec-reviewer` & `brand-code-reviewer` PASS `0 BLOCKER / 0 MAJOR`, gắn `PENDING_HUMAN_SAFETY_REVIEW_R3`).
- **Repo / Parent / Branch:** `repo-core-kernel`, parent `f1fd53cff9a54c6515cf8beb43924d13d2fd4072` (`e3/rt-live-override`) → nhánh `e4/core-unicode-loader` tại `debug_output/E4-WELD-B8-V4/u1-core-unicode-wt/repo-core-kernel` (`local_commit: true`, `0` xóa file, không push/merge/hardware).
- **Files Allowed (4 files kèm ngoại lệ hẹp 1 dòng `VERSION 0.2.2` trong `CMakeLists.txt`, tổng diff <= 800 dòng):**
  1. `src/config/RobotPackageLoader.cpp` *(< 380 dòng — giải mã UTF-8 chuẩn RFC 3629 sang `std::filesystem::u8path`, kiểm tra regular file & trần kích thước `<= 1 MiB`, đọc nhị phân `std::ifstream` + xử lý BOM UTF-8 tùy chọn rồi `YAML::Load`, fail-closed giữ nguyên `out`)*
  2. `tests/test_robot_package_unicode.cpp` *(mới, < 300 dòng, auto-discovered)*
  3. `CMakeLists.txt` *(đúng 1 dòng ngoại lệ đã duyệt: `VERSION 0.2.1` → `VERSION 0.2.2`)*
  4. `README.md` *(cập nhật version `0.2.2` & ví dụ negative version `0.2.3`)*
- **Scope OUT:** Không sửa `include/robotcore/**` (ABI/API header giữ nguyên 100%), không sửa `SafetyShield`, `RtCycle`, `RtTrajectoryTracker`, `test_robot_package_loader.cpp` (493 dòng), 9 file niêm phong hay 6 repo gốc; giữ nguyên `PENDING_LINUX_HW`.

## Verification Plan
1. TDD Red → Green trên `tests/test_robot_package_unicode.cpp` phủ đủ 4 nhóm R3:
   - **Unit:** nạp YAML từ đường dẫn tiếng Việt (`xưởng_hàn_việt/gói_robot_6_trục.yaml`), CJK (`溶接ロボット/構成.yaml`), UTF-8 BOM, đường dẫn rỗng / chứa NUL / thư mục / không tồn tại trả `LoadError::IO`.
   - **Property:** 100 đường dẫn Unicode đa ngữ (kể cả ký tự ngoài BMP surrogate pair UTF-8 4-byte) cho kết quả `RobotPackage` khớp từng trường số học với bản nạp ASCII; mọi lỗi nạp giữ nguyên `out` ban đầu.
   - **Fuzz:** 2.000 ca chuỗi UTF-8 hỏng (overlong, surrogate lẻ, cụt byte, NUL) & nội dung YAML ngẫu nhiên -> `0` crash, `0` throw lọt ra ngoài `noexcept`, `out` bất biến khi fail.
   - **Timing:** 500 lượt nạp từ đường dẫn Unicode ghi nhận `p50`/`p99`.
2. Clean build `--clean-first` MSVC Release `/W4 /WX`, `19/19` in-tree CTest PASS, xuất relocated split-prefix `robotcore_kernel 0.2.2` (`KDL=ON` & `KDL=OFF`, `17` files, `12` `.hpp`, `10` `.obj`, `0` `.pdb`, `3/3` consumer PASS cho cả `0.2`, `0.2.1`, `0.2.2`, `6/6` negative checks `0.1`, `0.2.3`, `0.3`, `1.0`, `0.0`, `NonExistent` exit `1`, `0` leaks), `./scripts/gate_local.sh --strict` PASS và dual subagent review PASS trước local commit.
