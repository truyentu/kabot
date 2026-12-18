# RF05-KIN-CHAR — Kết quả Thực nghiệm Kinematics/IK & Quyết định cho Batch B3 (`RF06` + `RF07`)

Trạng thái: EXECUTABLE_CHARACTERIZATION_COMPLETE; DECISION_BUILD_CLEAN_ROOM_FOR_RF06_RF07; PENDING_LINUX_HW
Last updated: 2026-11-22

## 1. Nguồn cũ kiểm chứng & Khóa SHA-256 (bất biến, xác minh trước/trong/sau)
- **Nguồn biên dịch thực nghiệm (tự chứa, chỉ phụ thuộc `Eigen3` + STL, không sửa/sao chép):**
  - `E:/DEV_CONTEXT_PROJECTs/Robot_controller/src/core/src/kinematics/AnalyticalKinematics.hpp`: `99aa84219d42eebbb22744e9cff2e51a7a5368e5e4b6b440f82e7aaeed23f136`
  - `E:/DEV_CONTEXT_PROJECTs/Robot_controller/src/core/src/kinematics/AnalyticalKinematics.cpp`: `d5cbc43365bf2006c76a6dfa4fab36f1dae4310fc85105813bc7175cd08fd29c`
- **Nguồn kiểm toán tĩnh (khóa SHA-256, không biên dịch vào harness):**
  - `KDLKinematics.hpp`: `9f9265ee2782a012c78095465f9f65454f08f0b202e1f1a67d2b3bab9a6d521f`
  - `KDLKinematics.cpp`: `85427b703ca96937a4e4b861459a2b7db268c63c394e56541121ab46db56df30` *(kiểm toán tĩnh: mở static `std::ofstream("ik_debug.txt")` ghi đĩa mọi lời gọi `computeIK` và cấp phát `KDL::JntArray` tại dòng `173-186` — xác nhận `ASSET-D03`; kéo `../logging/Logger.hpp`; dùng chuỗi URDF thay vì Standard-DH; vòng `while` chuẩn hóa góc tại dòng `222-223, 240-241` tiềm ẩn treo vô hạn trên `±Inf` và điều kiện `<`/`>` tại `237-238` bỏ lọt `NaN`; lưu ý đoạn dòng `230-254` dù comment ghi "Clamp to joint limits" nhưng thực thi thực tế từ chối nghiệm bằng `sol.isValid = false`, còn hành vi silent-clamp thực sự nằm ở **wrist-spin clamp (`J4-J6`) tại dòng `348-372`** ghi đè góc khớp sau khi đã kiểm giới hạn và kiểm FK mà không re-check)*
  - `AnalyticalIK.hpp`: `d86b9ab81120fcea21bbb6801c9daa5fa1bd5a486762492783175ce5821388c7` *(tự đánh dấu `DEPRECATED: Uses Modified DH convention which produces incorrect FK` tại dòng `5`)*
- **Build & Negative Lock (`debug_output/E1-TRJ-KIN-B2-V4/u3_checks.json`, `u3_char_build.log`, `u3_neg_nodir.log`, `u3_neg_badhash.log`):**
  - Visual Studio 17 2022 (`x64`), MSVC `19.40.33813.0`, C++17 Release, clean build (`--clean-first`) toàn bộ 4 TU (`test_kinematics_char.cpp`, `KinematicsTypes.cpp`, `ForwardKinematics.cpp`, `GeometricJacobian.cpp`) dưới `/W4 /WX /fp:precise /utf-8`; file legacy chỉ đọc tách riêng trong object target `legacy_analytical_kinematics` vì legacy có biến cục bộ thừa `C4189` ở dòng `496, 774-775`.
  - Negative configure checks: thiếu `-DLEGACY_KINEMATICS_DIR` (`exit = 1`) và sai SHA-256 (`exit = 1`) đều fail-closed. SHA-256 cả 5 file trước và sau chạy khớp 100%.

## 2. Kết quả đối chiếu 3 chiều (Oracle Độc Lập ↔ Core Mới ↔ Controller Cũ)
- **Tổng hợp thực thi (`debug_output/E1-TRJ-KIN-B2-V4/u3_char_ctest.log`, `u3_char_direct.log`, `u3_gate_strict.log`):**
  - Standalone CTest `char_kinematics` (`--no-tests=error`): **`1/1 PASS`**
  - Production strict gate (`./scripts/gate_local.sh --strict`): **`PASS`** (`Protected checksums: 9/9 PASS`, `repo-contracts` 2/2, `repo-core-kernel` 13/13, `repo-hardware` 4/4)
  - Tổng kiểm chứng: **`241` checks / `0` failures** (`oracle=10`, `fk=42`, `jac=42`, `ik=137`, `domain=10`, tích lũy lỗi `NaN`-propagating `MaxErr`) + **`8` `[OBS]`** tách biệt:

| Hạng mục đo (Frozen Budgets — không nới tolerance) | Ngân sách cố định | Sai số cực đại thực đo | Kết luận quy ước |
|---|---|---|---|
| Pre-flight Independent Analytic Oracle (MA2010 home `(1332,0,1465)`, Generic 6R home `(-950,0,1265)`, planar quarter-turn `q != 0` có `sign = ±1`, ZYX 30/60/90, Jacobian vs FD cho cả `tcp=0` & non-zero TCP, Rodrigues `atan2` $SO(3)$ geodesic tại `0, 1e-12, π/2, π-1e-12`) | `1e-9 mm` / `1e-12` / `1e-5` | `10/10 PASS` (`0` fail) | Oracle được kiểm chéo độc lập trước SUT trên cả `q=0`, `q!=0`, `sign`, TCP và toàn miền `[0, π]` |
| FK 3 chiều MA2010 (`tcp=0`, `d6=100` trong DH link 6, 12 tư thế, `sign={+1,+1,-1,-1,-1,-1}`, `offset_2=-90°`) | `1e-9 mm` / `1e-12` | `pos = 0.000e+00 mm`, `rot = 6.661e-16` | **Đồng nhất 100% quy ước `mm`/`rad` & Standard-DH** giữa Oracle, Core mới và Legacy |
| FK & Jacobian Generic 6R + TCP ZYX khác 0 (`xyz={15,-25,110}`, `rpy={0.3,-0.5,0.8}`) — Core ↔ Oracle (có `IsRigidSO3`, gộp vào `MAX_ERR`) | `1e-9 mm` / `1e-12` / `1e-9` | `12/12 PASS` (`fk_core_pos=0.000e+00`, `fk_rot=6.661e-16`, `jac_core=0.000e+00`) | Core mới config-driven & tách TCP ZYX sạch; Legacy hardcode MA2010 & `T_tool_correction_ = I` |
| Geometric Jacobian 3 chiều MA2010 (`[linear mm/rad; angular rad/rad]`, 12 tư thế) | `1e-9` | `core=0.000e+00`, `leg=0.000e+00`, `cross=0.000e+00` | Khớp tuyệt đối đơn vị, thứ tự hàng và `dh.sign` |
| Legacy Analytical IK Round-Trip (`computeIK`, 11 tư thế nội bộ, đối chiếu qua cả Oracle FK & Core FK) | `1e-6 mm` / `1e-9 rad` | `pos = 1.031e-12 mm`, `ori = 7.270e-16 rad`, **`max_branches = 8`** | Thuật toán Pieper 8 nhánh đạt độ chính xác sát machine-epsilon trên miền hợp lệ |
| `computeIKNearest` continuity & `computeWeldingIK` non-trivial tool-Z spin (`+0.7 rad` target spin, xác minh `\|psi\| > 0.1`) | `1e-7 rad` / `1e-6 mm` | PASS (`0` fail) | Chọn nhánh liên tục & khai thác quay trục Z tool (`psi != 0`) bảo toàn vị trí + trục Z đúng |
| Domain checks (unreachable max-reach & inner dead-zone, partial joint-limit filter `raw > filt`, full rejection `raw > 0 && filt == 0`, Core FK/Jac fail-closed `NaN`/`±Inf`) | Categorical (`0` tolerance) | `10/10 PASS` | `computeIK` không silent-clamp trên miền hữu hạn; Core fail-closed 100% giữ nguyên `out` |

## 3. Quan sát thực nghiệm & Khiếm khuyết An toàn/RT của Legacy (`[OBS]` + Kiểm toán tĩnh)

| Kịch bản / Phát hiện | Kết quả thực đo / Bằng chứng nguồn | Hệ quả cho Batch B3 (`RF06` / `RF07`) |
|---|---|---|
| **`legacy_ik_nan_pos`** (`x = NaN`) | **`sols = 8`, `nonfinite_sols = 8`** | **LỖI AN TOÀN NGHIÊM TRỌNG:** `isWithinJointLimits` kiểm `q < q_min \|\| q > q_max` luôn `false` với `NaN` → `computeIK(NaN)` trả về **8 nghiệm `NaN` như hợp lệ**! |
| **`legacy_ik_nan_quat`** (`qw = NaN`) | **`sols = 8`, `nonfinite_sols = 8`** | Cùng lỗ hổng: không có guard `std::isfinite` cho orientation → phát 8 nghiệm `NaN`. |
| **`legacy_ik_zero_quat`** (`q = (0,0,0,0)`) | **`sols = 3`, `nonfinite_sols = 0`** | `Eigen::Quaterniond(0,0,0,0).toRotationMatrix()` sinh ma trận đơn vị nên solver âm thầm tạo 3 nghiệm giả thay vì reject fail-closed! |
| **`normalizeAngle(±Inf)`** *(kiểm toán tĩnh `AnalyticalKinematics.cpp:118-122`)* | `while (a > PI) a -= 2*PI;` | **Treo vòng lặp vô hạn** trên `±Inf` (cấm tuyệt đối trên RT path; harness cố tình không gọi `±Inf` để tránh hang). |
| **Hidden heap allocation** *(tĩnh `AnalyticalKinematics.cpp:207, 359, 616`)* | `std::vector` trong `solvePosition`, `solveOrientation`, `IKSolution` | Trái với comment header dòng `115` ("no dynamic allocation in hot path"); không đạt chuẩn RT `noexcept`/fixed-capacity. |
| **`sing_shoulder_overhead_exact`** (`wc_rxy = 1.688e-13 mm`, `computeIK`) | `sols = 1`, `best_pos_mm = 1.285e-13`, `best_ori_rad = 1.416e-16`, `worst_pos_mm = 1.285e-13`, **`legacy_isSingularity = false`** | `manipulabilityMeasure` dùng `det(J*J^T)` chưa chuẩn hóa tỷ lệ `mm` vs `rad` ($1000^6 = 10^{18}$) nên **bỏ lọt hoàn toàn kỳ dị vai**! |
| **`sing_elbow_extended_exact`** (`q3 = atan2(1082, 200)`, `computeIK`) | `sols = 2`, `best_pos_mm = 4.263e-14`, `best_ori_rad = 9.658e-17`, `worst_pos_mm = 4.263e-14`, **`legacy_isSingularity = false`** | Cùng lỗi thiếu chuẩn hóa đơn vị Jacobian → **bỏ lọt kỳ dị khuỷu** (so với `SafetyShield::Verify` dùng `jacobian_linear_scale_mm` + SVD `sigma_min` đúng chuẩn). |
| **`sing_wrist_q5_zero` (`computeIK`) / `sing_wrist_q5_zero_with_ref` (`computeIKRaw`) / `sing_wrist_q5_1e-6` (`computeIK`)** | `sols = 6 / 7 (computeIKRaw) / 4`, `best_pos_mm <= 8.527e-14` (`worst_pos_mm <= 5.092e-13`), `best_ori_rad <= 1.747e-16`, `legacy_isSingularity = true` | Pieper wrist pole xử lý chính xác về mặt toán học khi `q5 ≈ 0` (chọn cặp `(best_pos, best_ori)` trên cùng 1 nghiệm và đo thêm `worst_pos` toàn bộ nhánh). |
| **Hardcoded geometry & `license: UNVERIFIED`** | Hardcode MA2010 DH, `d6=100`, `alpha` pattern cố định, không tách TCP ZYX; không có license notice | Không thể transplant nguyên trạng vào `repo-core-kernel` config-driven (`ADR-005`) và tránh rủi ro bản quyền `UNVERIFIED`. |

## 4. Quyết định Kiến trúc cho Batch B3 (`RF06` + `RF07`)

| Thành phần Batch B3 | Quyết định | Lý do có bằng chứng & Yêu cầu kỹ thuật bắt buộc |
|---|---|---|
| **Core FK & Geometric Jacobian hiện có** (`src/kinematics/{ForwardKinematics,GeometricJacobian}.cpp`) | **`KEEP`** | Khớp Oracle độc lập tới `0.000e+00 mm` / `6.661e-16` trên cả MA2010 và Generic 6R + non-zero TCP, config-driven, `noexcept`, no-heap, fail-closed `NaN`/`±Inf`. |
| **`RF06` (Close `M2-DEBT-01` — Home/Workspace check trong `RobotPackageLoader`)** | **`BUILD`** | Dùng trực tiếp `ComputeForwardKinematics` (đã chứng minh) trên cấu hình đã validate; kiểm TCP tại `home_position` nằm trong workspace AABB (không bắt workspace chứa `(0,0,0)`), fail-closed giữ nguyên `out`. |
| **`RF07` — Analytical 6-DOF Spherical-Wrist IK (`src/kinematics/`)** | **`BUILD` (Clean-Room Pieper Config-Driven)** *(không copy code legacy `license: UNVERIFIED`)* | Thực nghiệm chứng minh quy ước Standard-DH + Pieper 8-branch đạt `1.031e-12 mm / 7.270e-16 rad`, nhưng code cũ hardcode MA2010, thiếu TCP tách rời, phát 8 nghiệm `NaN` với `NaN`, tạo 3 nghiệm giả với zero-quaternion, treo vô hạn với `±Inf`, cấp phát `std::vector` và bỏ lọt kỳ dị vai/khuỷu. **Bắt buộc viết clean-room config-driven** trong `src/kinematics/`: (1) nhận `RobotKinConfig` + `(tcp_xyz_mm, tcp_rpy_rad)` tách rời (đảo `T_flange = T_target * T_tcp^-1`); (2) kiểm tương thích hình học spherical-wrist tường minh (unsupported family -> fail-closed); (3) fixed-capacity `std::array<..., 8>` + `noexcept` + 0 heap; (4) `std::isfinite` + kiểm chuẩn quaternion/trực giao $SO(3)$ + `std::remainder` thay `while`; (5) kiểm giới hạn khớp fail-closed (`!(q >= q_min && q <= q_max)`) và giữ `SafetyShield` SVD là thẩm quyền singularity. |
| **`RF07` — Numerical IK Fallback (`KDLKinematics`)** | **`DEFER` legacy wrapper; `BUILD` clean-room Non-RT adapter sau nếu cần** | `KDLKinematics.cpp` cũ mở `ik_debug.txt` & cấp phát `KDL::JntArray` (`ASSET-D03`, dòng `173-186`), kéo `Logger.hpp`, URDF-only, có vòng `while` nguy hiểm trên `±Inf` (`:222-223, 240-241`), và silent-clamp wrist-spin (`J4-J6`) sau FK/limit verify (`:348-372`). Khi mở numerical fallback cho robot non-spherical trong scope riêng, xây mới sạch dùng trực tiếp `orocos_kdl` từ `RobotKinConfig` Standard-DH ở Non-RT (không đưa vào RT loop). |
| **Legacy `AnalyticalIK.hpp`** | **`DEFER` / LOẠI BỎ** | Đã tự đánh dấu `DEPRECATED` tại dòng `5` (Modified DH sai FK). |

## 5. Giới hạn bảo toàn
- Báo cáo chỉ đánh giá động học trên Windows/MSVC 2022 x64 Release; không sửa hay phân phối code controller cũ (`license/provenance: UNVERIFIED`), không đóng `SURVEY-DEBT-02` (chờ hoàn tất `RF06`/`RF07`), và giữ nguyên `PENDING_LINUX_HW`.
