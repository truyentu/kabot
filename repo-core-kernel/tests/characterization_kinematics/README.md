# Standalone Kinematics/IK Characterization Harness (`RF05-KIN-CHAR`)

Trạng thái: STANDALONE_CHARACTERIZATION_HARNESS (0 sửa đổi production `CMakeLists.txt`/`src/`/`include/`)
Last updated: 2026-11-22

## Mục đích
Kiểm chứng độc lập 3 chiều (**Independent Analytic Standard-DH Oracle** ↔ **Core mới `ComputeForwardKinematics`/`ComputeGeometricJacobian`** ↔ **Legacy `AnalyticalKinematics`**) nhằm chốt quyết định `KEEP` / `ADAPT` / `BUILD` / `DEFER` cho Batch B3 (`RF06` home/workspace và `RF07` 6-DOF IK) mà không sao chép hay sửa mã nguồn controller cũ.

## Nguồn cũ khóa cứng SHA-256 (chỉ đọc, bắt buộc khớp tại configure-time)
- `AnalyticalKinematics.hpp`: `99aa84219d42eebbb22744e9cff2e51a7a5368e5e4b6b440f82e7aaeed23f136`
- `AnalyticalKinematics.cpp`: `d5cbc43365bf2006c76a6dfa4fab36f1dae4310fc85105813bc7175cd08fd29c`

## Cách chạy (Windows / MSVC 2022 x64 Release)
```powershell
cmake -S tests/characterization_kinematics -B <build-dir> -G "Visual Studio 17 2022" -A x64 `
  -DCMAKE_TOOLCHAIN_FILE=C:/vcpkg/scripts/buildsystems/vcpkg.cmake `
  -DVCPKG_MANIFEST_MODE=OFF -DVCPKG_MANIFEST_INSTALL=OFF `
  -DLEGACY_KINEMATICS_DIR="E:/DEV_CONTEXT_PROJECTs/Robot_controller/src/core/src/kinematics"
cmake --build <build-dir> --config Release --parallel 4
ctest --test-dir <build-dir> -C Release --output-on-failure --no-tests=error
```
Thiếu `-DLEGACY_KINEMATICS_DIR` hoặc sai SHA-256 sẽ **fail-closed** (`FATAL_ERROR`) ngay ở bước configure.

## Quy ước & Ngân sách sai số cố định
- **Đơn vị & khung:** vị trí/DH `a, d`/TCP `xyz` bằng `mm`; góc khớp/DH `alpha, theta_offset`/TCP `rpy` bằng `rad`; Standard-DH $T_i = R_z(\text{sign}\cdot q + \theta_0) T_z(d) T_x(a) R_x(\alpha)$; TCP rotation theo ZYX ($R_z(\text{yaw}) R_y(\text{pitch}) R_x(\text{roll})$); Jacobian hình học `[linear mm/rad; angular rad/rad]`.
- **Budgets:** `EPS_POS_FK = 1e-9 mm`, `EPS_ROT_FK = 1e-12`, `EPS_JAC = 1e-9`, `EPS_JAC_FD = 1e-5`, `EPS_IK_POS = 1e-6 mm`, `EPS_IK_ORI = 1e-9 rad`.
- **Bảo vệ an toàn harness:** Không truyền `±Inf` trực tiếp vào legacy `AnalyticalKinematics::computeIK` vì `normalizeAngle()` (`AnalyticalKinematics.cpp:118-122`) dùng vòng `while (a > PI) a -= 2*PI` gây treo vô hạn; khiếm khuyết này được ghi nhận tĩnh trong báo cáo kết quả `docs/surveys/RF05-KIN-CHAR-results.md`.

## Giới hạn
- Không compile `KDLKinematics.cpp` (kéo `Logger.hpp`, mở file `ik_debug.txt`, dùng URDF) và `AnalyticalIK.hpp` (deprecated Modified DH); cả hai được khóa SHA-256 và đánh giá tĩnh trong `docs/surveys/RF05-KIN-CHAR-results.md`.
- Giữ nguyên `license/provenance: UNVERIFIED` cho nguồn controller cũ và `PENDING_LINUX_HW`.
