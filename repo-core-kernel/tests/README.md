# Core tests — inventory and future acceptance locations
Trạng thái: STRUCT-01 — CURRENT_TEST_SOURCE_INVENTORY; future locations chỉ là reservation
Last updated: 2026-11-22

## Current source inventory
| Existing file | Responsibility |
|---|---|
| test_kinematics_types.cpp | Model/types validation |
| test_robot_package_loader.cpp | Non-RT config validation and unchanged-output cases |
| test_forward_kinematics.cpp | Independent FK geometry/rotation/config cases |
| test_geometric_jacobian.cpp | Independent goldens/finite differences/overflow/unchanged output |
| test_safety_shield.cpp | Shield violation/property/fuzz logic |
| test_safety_coverage.cpp | Safety branch fixtures; file name không chứng nhận GCC coverage |
| test_rt_cycle.cpp | ABI/freshness/replay/fault/E-stop preparation |
| test_simulated_loop.cpp | Core/simulator contract-driven integration |

## Future tests / mocks / handoff
Existing CMake glob tests/test_*.cpp chỉ tự phát hiện đúng pattern đó; subdirectory tests sẽ cần scope build registration riêng. Proposed tests/characterization, tests/fixtures và tests/sdk_consumer là vị trí cho grant tương lai, chưa tạo suites trong STRUCT-01.
Characterization đọc source/call graph/license/provenance trước port; dùng independent expected values bên cạnh legacy goldens. Consumer acceptance phải build/link/run bằng installed SDK/contracts/dependencies, không checkout core source/history; chưa được chứng minh chỉ bằng hiện trạng8 test sources.
Không xóa assertion, nới tolerance hoặc skip/sửa test che lỗi. Future tests giữ negative cases, config-driven limits/units/frame và fail-closed; không tạo hook bypass Shield/E-stop. Không real hardware trong phạm vi này.

## Evidence / limits
[Allocation](../../repo-docs/structure/module-layout.md), [trajectory reservation](../src/trajectory/README.md), CURRENT_STATE và gate logs giữ kết quả thực tế. Tồn tại file không là fresh PASS; số source files khác số CTest cases. Windows/MSVC Release không chứng nhận Linux PREEMPT_RT timing/GCC coverage, braking/STO hoặc physical safety. Giữ PENDING_LINUX_HW và6 existing debts OPEN.
