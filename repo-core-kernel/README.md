# `robotcore_kernel` SDK Package

Trạng thái: V6_U5B_SDK_0130_NDOF_CBF_QP11 (Windows/MSVC Release; B12..B20 `R3` signed off Simulation; V6-U4A/V6-U4B/V6-U5A/V6-U5B `R3` `PENDING_HUMAN_SAFETY_REVIEW_R3`; `PENDING_LINUX_HW`)
Last updated: 2026-12-08

## Scope & Architecture Boundary
- `repo-core-kernel` cung cấp static C++17 SDK `0.13.0` cho toàn bộ capability E0..B20 (`3..11` DOF `ADR-009`) cộng thêm nền Hard-RT `SERVO_STREAM_VLA` (`ADR-011`, Units `V6-U4A` + `V6-U4B` + `V6-U5A` + `V6-U5B`): `SafetyDynamicLimits`, `VlaRuckigAdapter` (vendored MIT `pantor/ruckig v0.15.3` trong opaque storage `alignas(64)` `40 KiB`), `FdccAdmittance` (Backward Euler A-stable 5A/5B + Energy Tank 2-pass + tùy chọn Series-PC), `SafetyShield v2` (`SafetyShieldV2Types.hpp`, `SafetyInputV2`, lưu companion `2432 B` `alignas(8)` không phá `sizeof(SafetyConfig)==792`, `Verify(SafetyInput)` ủy thác trực tiếp `Verify(SafetyInputV2)` `0` bypass `ADR-004`, kiểm tra chuỗi cát tuyến `j_max` + tập phanh $\Omega$ + `WorkspaceZoneMonitor` độc lập `geometryEnabled(c)` luôn `REJECT`), `RtCycle v2` (theo dõi gia tốc cát tuyến + rollback hook POD `376 B`), và **`NdofCbfQp11`** (clean-room C++17 `0`-heap Kinematic-OSCBF QP `n <= 11`, `M <= 128`, Goldfarb-Idnani dual active-set với `2n <= 22` cận hộp ngầm, 2 chế độ mục tiêu, 3 Jacobian tách bạch, 5 họ rào chắn giải tích + `0`-slack `BACKUP_BRAKING` có `j_max` + bảo vệ lùi ULP khớp `SafetyShield v2`).
- Toàn bộ thuật toán và third-party MIT vendor (`third_party/ruckig/`, private `OBJECT` lib `ruckig_mit_vendor` ẩn symbol) nằm trong `src/` / `third_party/` (không cài đặt source/header nội bộ hay header Ruckig); gói cài đặt chỉ xuất đúng allowlist **35 public headers** dưới `include/robotcore/` và thư viện tĩnh `robotcore_kernel.lib` (ADR-003).

## CMake Package & Target Naming
- **Package:** `robotcore_kernel`, version `0.13.0`, `COMPATIBILITY SameMinorVersion`, **architecture-dependent** (không dùng `ARCH_INDEPENDENT` do đóng gói static library nhị phân x64).
- **Entry point:** `find_package(robotcore_kernel 0.13 CONFIG REQUIRED)` hoặc `0.13.0` (cài đặt tại `lib/cmake/robotcore_kernel/`). `SameMinorVersion` chấp nhận `0.13` / `0.13.0` và từ chối fail-closed `0.12`, `0.12.2`, `0.13.1`, `0.14`, `1.0`, `1.1`, `0.0`.
- **Exported targets:**
  - `robotcore::robotcore_kernel` — canonical `STATIC IMPORTED` target từ `robotcore_kernel-targets.cmake`.
  - `robotcore::kernel` — compatibility `INTERFACE IMPORTED` target (link `robotcore::robotcore_kernel`), giữ tên nhất quán với build-tree `ALIAS` `robotcore::kernel`.

## Declared Toolchain, CRT & Dependency Matrix (Windows / MSVC Release)
- **Baseline đã kiểm chứng:** Visual Studio 17 2022 (`x64`), MSVC `19.40` (toolset `v143`), CMake `>=3.20` (đã test `4.0.2`), C++17 (`/std:c++17`), cấu hình **`Release`** (`/O2 /Ob2 /DNDEBUG /EHsc`), dynamic CRT **`/MD`** (`MultiThreadedDLL`, `_ITERATOR_DEBUG_LEVEL=0`), `vcpkg` triplet `x64-windows`.
- **Cảnh báo C++ ABI:** Public headers dùng `std::string`, `std::vector`, `std::optional` và class layout (`SafetyShield`, `RtCycle`). Consumer **phải khớp compiler family, kiến trúc x64 và Release `/MD`**; không cam kết tương thích cross-compiler hoặc Debug `/MDd` ↔ Release `/MD`. Chỉ `robotcontracts` (`abi_rt_v1.h`, `abi_vla_v1.h`) là C11/C++17 POD ABI ổn định.

| Dependency | Version baseline (`vcpkg x64-windows`) | Scope trong `robotcore_kernel` | Xử lý trong `robotcore_kernelConfig.cmake` | Artifact link/runtime |
|---|---|---|---|---|
| `robotcontracts` | `0.1.1` (ABI 1, `SameMinorVersion`) | `PUBLIC` | `find_dependency(robotcontracts 0.1.1 CONFIG)` | Header-only (`abi_rt_v1.h`, `abi_vla_v1.h`) |
| `ruckig` (vendored MIT `v0.15.3`) | `0.15.3` (`third_party/ruckig/`) | `PRIVATE` (`OBJECT` lib) | Nhúng trực tiếp trong `robotcore_kernel.lib` | `0` header cài đặt, `0` dep consumer |
| `Eigen3` | `3.4.1` (`>=3.4`) | `PUBLIC` | `find_dependency(Eigen3 3.4)` | Header-only |
| `yaml-cpp` | `0.8.0` | `PRIVATE` (`LINK_ONLY`) | `find_dependency(yaml-cpp)` (+ compat target `yaml-cpp::yaml-cpp`) | `yaml-cpp.lib` + `yaml-cpp.dll` |
| `spdlog` (+ `fmt`) | `1.16.0` (`fmt 12.1.0`) | `PRIVATE` (`LINK_ONLY`) | `find_dependency(spdlog)` (kéo `fmt` + `Threads`) | `spdlog.lib`/`dll`, `fmt.lib`/`dll` |
| `orocos_kdl` *(optional)* | `1.5.3` | `PRIVATE` (`LINK_ONLY`, nếu producer bật) | Có điều kiện theo `ROBOTKERNEL_HAS_OROCOS_KDL` | `orocos-kdl.lib` (static) |
| `GTest` / `repo-hardware` | **Loại trừ** | Producer test-only | **Không xuất hiện** trong exported targets | 0 phụ thuộc consumer |

## Installed Public Header Allowlist (35 files)
1. `include/robotcore/config/RobotPackageLoader.hpp`
2. `include/robotcore/kinematics/AnalyticalPieperIK.hpp`
3. `include/robotcore/kinematics/ForwardKinematics.hpp`
4. `include/robotcore/kinematics/GeometricJacobian.hpp`
5. `include/robotcore/kinematics/KinematicsTypes.hpp`
6. `include/robotcore/kinematics/NdofCbfQp11.hpp`
7. `include/robotcore/kinematics/NdofKinematics.hpp`
8. `include/robotcore/kinematics/NumericalIk6.hpp`
9. `include/robotcore/kinematics/PositionerKinematics.hpp`
10. `include/robotcore/kinematics/RedundantWorkcellQp8.hpp`
11. `include/robotcore/kinematics/TwistDecomposition.hpp`
12. `include/robotcore/kinematics/UrdfForwardKinematics.hpp`
13. `include/robotcore/kinematics/WeldTorchOrientation.hpp`
14. `include/robotcore/kinematics/WristSingularityHandler.hpp`
15. `include/robotcore/rt/FdccAdmittance.hpp`
16. `include/robotcore/rt/RtCycle.hpp`
17. `include/robotcore/rt/RtPlatformQualification.hpp`
18. `include/robotcore/rt/RtSeamCorrection.hpp`
19. `include/robotcore/rt/RtTrajectoryTracker.hpp`
20. `include/robotcore/rt/RtTrajectoryTrackerN.hpp`
21. `include/robotcore/safety/PayloadAndCycleTiming.hpp`
22. `include/robotcore/safety/SafetyConfig.hpp`
23. `include/robotcore/safety/SafetyDynamicLimits.hpp`
24. `include/robotcore/safety/SafetyShield.hpp`
25. `include/robotcore/safety/SafetyShieldV2Types.hpp`
26. `include/robotcore/safety/WorkspaceZoneMonitor.hpp`
27. `include/robotcore/trajectory/CartesianInterpolator.hpp`
28. `include/robotcore/trajectory/CartesianSplineInterpolator.hpp`
29. `include/robotcore/trajectory/DoubleSScalar.hpp`
30. `include/robotcore/trajectory/JointMotionLimits6.hpp`
31. `include/robotcore/trajectory/JointPtp6.hpp`
32. `include/robotcore/trajectory/JointPtpN.hpp`
33. `include/robotcore/trajectory/JointSplinePlannerN.hpp`
34. `include/robotcore/trajectory/VelocityLookAhead.hpp`
35. `include/robotcore/trajectory/VlaRuckigAdapter.hpp`

## Split-Prefix Producer Install & Relocated Consumer Verification (`tests/sdk_consumer/`)
- **4 CTest targets:** `sdk_consumer_compat` (`robotcore::kernel`) và `sdk_consumer_canonical` (`robotcore::robotcore_kernel`) — kiểm chứng đầy đủ bề mặt SDK `0.13.0` gồm E0–B20 + `V6-U4A` + `V6-U4B` + `V6-U5A` + `V6-U5B` (`NdofCbfQp11`) cùng khẳng định `!IsComplete<ruckig::Ruckig<11>>`; `sdk_consumer_config_only` chứng minh compile-time decoupling của `SafetyConfig.hpp` / `RobotPackageLoader.hpp` (gồm `!IsComplete` cho `SafetyShieldV2Types` & `NdofCbf*`); `sdk_consumer_rt_cycle_only` chỉ `#include <robotcore/rt/RtCycle.hpp>` chứng minh `!IsComplete` đối với mọi kiểu VLA/FDCC/Ruckig/`SafetyDynamicLimitsPod`/`WorkspaceZoneSetPod`/`NdofCbf*` và kiểm smoke hook rollback `CLAMP`.
- **Zero-leak audit & Artifact/PE DLL inventory đo thực tế (Windows/MSVC Release x64):**

| Hạng mục kiểm kê | Kết quả đo thực tế (`V6-U5B` / `0.13.0`) |
|---|---|
| Installed prefix files | **40 files:** đúng **35 `.hpp`** allowlist + 4 `.cmake` + `lib/robotcore_kernel.lib` (`0` `.pdb`, `0` file `src/`, `0` private headers `GoldfarbIdnaniQp11`/`SafetyShieldV2Internal`, `0` header Ruckig) |
| Zero-leak audit (`include/`, `lib/cmake/`, `CMakeCache.txt`, `*.vcxproj`, `*.tlog`) | **`0` leaks** trên toàn bộ files quét (không tham chiếu source/build/`orig_*`/`GTest`/`repo-hardware`/`ContactWallBench`/`third_party/ruckig`/`GoldfarbIdnaniQp11`) |
| Static archive (`lib /LIST robotcore_kernel.lib`) | Đúng **47 `.obj`** production: 45 `.obj` của `0.12.2` + `GoldfarbIdnaniQp11.obj` + `NdofCbfQp11.obj` |
| Negative SDK versions (`0.12`, `0.12.2`, `0.13.1`, `0.14`, `1.0`, `1.1`, `0.0`) + `COMPONENTS NonExistent` + `robotcontracts 0.1.0` + source guards | `11/11` fail-closed (`exit_code = 1` tại `find_package`/configure) |

## Explicit Limits
- Package `0.13.0` chứng minh dependency closure, bề mặt API E0..B20 + V6-U4A/V6-U4B/V6-U5A/V6-U5B (`SafetyDynamicLimits`, `VlaRuckigAdapter`, `FdccAdmittance`, `SafetyShield v2`, `RtCycle v2`, `NdofCbfQp11`) và relocatable CMake boundary cục bộ trên Windows/MSVC Release (`KDL=ON` & `KDL=OFF`); **không** chứng nhận Linux GCC/Clang, `PREEMPT_RT`, GCC/`gcovr` coverage (`PENDING_LINUX_HW`), an toàn phần cứng thật, phân quyền CI/ACL hay chống dịch ngược nhị phân.
- `RobotPackageLoader` đọc YAML từ filesystem và chỉ dùng ở giai đoạn Non-RT initialization; không gọi trong RT thread. Mọi bộ giải động học/QP/spline/bù mối hàn/giám sát vùng không thay thế `SafetyShield`.
