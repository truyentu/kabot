# SURVEY-01 — Module, dependency và binary SDK
Trạng thái: INSPECTION_ONLY — đề xuất chưa triển khai
Last updated: 2026-11-21

Khảo sát source có chọn lọc; không build, chạy controller/hardware/model, inspect release binary hoặc chứng nhận runtime/ABI/API. SHA-256 nguồn ở `debug_output/SURVEY-01/sdk-evidence.json`. Không đọc private/secrets/vendors/generated. Giữ `PENDING_LINUX_HW`.

## Hiện trạng quan sát được

| Boundary | Evidence và hệ quả |
|---|---|
| Accepted decision | `repo-docs/decisions/ADR-003-repo-split.md:54`: repo độc lập/contracts; `:63`: include public, implementation src; `:69`: breaking major + ADR. Không thay ADR bằng khảo sát này. |
| Core binary | `repo-core-kernel/CMakeLists.txt:71`: STATIC, alias build robotcore::kernel; `:73`: hidden visibility. Không có shared/export macro policy trong CMake đã đọc; static archive vẫn có object code. |
| Includes | `repo-core-kernel/CMakeLists.txt:78`: include PUBLIC, src PRIVATE. Sáu public headers đã đọc không include controller/HMI. |
| Link dependencies | `repo-core-kernel/CMakeLists.txt:38`: Eigen/spdlog/yaml required; `:86`: Eigen + robotcontracts PUBLIC, spdlog/yaml PRIVATE; `:95`: KDL optional PRIVATE. Với STATIC, PRIVATE dependencies có thể vẫn cần final link; phải inspect export/package thực để chốt closure. |
| Source coupling | `repo-core-kernel/CMakeLists.txt:45`: sibling contracts add_subdirectory; `:148`: simulated-loop test compile trực tiếp sibling hardware source; `:187`: benchmark include hardware. Đây là producer build/test coupling, không chứng minh consumer SDK cần checkout hardware. |
| Install/export | `repo-core-kernel/CMakeLists.txt:107`: library install; `:115`: mọi *.hpp trong include; `:120`: namespace robotcore::. Export dự kiến robotcore::robotcore_kernel khác build alias. CMake đã đọc không tạo Config.cmake/ConfigVersion.cmake/find_dependency; chưa chứng minh find_package SDK độc lập hoạt động. |
| Contracts package | `repo-contracts/CMakeLists.txt:2`: version0.1.0, INTERFACE, alias robotcontracts::abi; `:22`: export target robotcontracts với namespace robotcontracts::. Không tạo Config/Version trong file này. Cần kiểm tra mapping core link tên robotcontracts khi dùng installed packages. |
| RT ABI | `repo-contracts/include/robotcontracts/abi_rt_v1.h:1`: C11/C++17 POD package0.1.0/ABI1; `:15`: ABI constant; `repo-contracts/tests/layout_checks.h:12`: size/offset/alignment assertions. Đây là message ABI, không phải toàn bộ library C++ ABI. |
| C++ API | `repo-core-kernel/include/robotcore/kinematics/KinematicsTypes.hpp:88`: vector; `:195`: string/vector config; `repo-core-kernel/include/robotcore/config/RobotPackageLoader.hpp:35`: std::string; `repo-core-kernel/include/robotcore/safety/SafetyShield.hpp:58`: class layout chứa config. Cần pin compiler/STL/CRT; non-RT config dynamic types không tự là RT violation. |
| New consumers | `repo-controller-app/README.md:3`, `repo-perception-ai/README.md:3`: Skeleton; inventory ordinary files chỉ README. Dependency/IK multi-branch trong README là mục tiêu, chưa phải consumer/API đã verify. |

## Controller cũ: seam có thể giữ và coupling cần tháo

`OLD/...` là `E:/DEV_CONTEXT_PROJECTs/Robot_controller/...`.

| Source | Finding |
|---|---|
| `OLD/src/ui/RobotController.UI/RobotController.UI.csproj:35` | ProjectReference Common; `:15`–`:31` NuGet UI/NetMQ/logging, không native core ProjectReference trong file này. Tests reference UI tại `OLD/src/ui/RobotController.Tests/RobotController.Tests.csproj:22`. Không phải audit mọi runtime load. |
| `OLD/src/ui/RobotController.UI/RobotController.UI.csproj:47` | Copy relative robots config; `:55` external_axes assets: UI package cần manifest config được phép phân phối. |
| `OLD/src/ui/RobotController.Common/Services/IIpcClientService.cs:6` | Typed interface requests/status/events là seam cho mock UI. `OLD/src/ui/RobotController.Common/Services/IpcClientService.cs:45`: NetMQ RequestSocket/SubscriberSocket + Connect. |
| `OLD/src/ui/RobotController.UI/Services/IpcKinematicsProxy.cs:9` | IK qua IPC; `:37`–`:55`: rad↔degree conversion. Không copy degrees assumption sang RT ABI radians. |
| `OLD/src/ui/RobotController.Common/Messages/IpcMessage.cs:19` | Envelope type/id/timestamp/payload; `:40`: UTC wall-clock ms. Khác TARGET `repo-docs/architecture/IPC_CONTRACTS.md:32` schema_version/correlation_id/ts_ms, `:45` monotonic. Cần adapter/versioned characterization; không coi old IPC tương thích ipc/1.0. |
| `OLD/src/core/CMakeLists.txt:271` | STATIC robot_core_lib; `:282`: PUBLIC src/include/OCCT include; `:289`: PUBLIC Eigen/KDL/spdlog/json, PRIVATE IPC/YAML/Boost/Ruckig/OCCT. Consumer native nhìn được implementation headers qua src: boundary này chưa là SDK. |
| `OLD/src/core/src/ipc/IpcServer.hpp:8` | Header src kéo zmq/json/thread/mutex: non-RT adapter, không đưa xuống public RT POD. `OLD/src/core/CMakeLists.txt:2659`: install executable/config, không chứng minh SDK consumer install. |

## Ownership mục tiêu để tuyển người và scale

Tương thích ADR-003 và `repo-docs/architecture/ARCHITECTURE.md:75`; chưa audit repository ACL.

| Owner | Source được giao | Giao diện dùng chung |
|---|---|---|
| Chủ dự án | Core algorithms, Shield, RT; owner-only producer CI | Binary SDK/public headers/version manifest; không giao core src/history cho consumer |
| Nhân viên UI | HMI/Common/presentation/mock tests | IPC DTO/schema + mock/status fixtures + allowlisted config assets; không cần native solver source |
| Team controller | Orchestration/planning/welding/Data Plane/non-RT adapters | IPC/schema + SDK public API + joint-waypoint contract; không bypass Shield |
| Team perception | Camera/pose/scene/policy adapters | Perception/controller contract + mock; SDK chỉ cho API approved; ảnh/pointcloud không xuống RT |
| Team hardware | Firmware/fieldbus/simulator | Contracts ABI1 feedback/status/config; không cần IK implementation |
| Contract maintainer | Versioned schema/layout | Producer-consumer matrix; breaking major + ADR; không chứa core algorithms |

Binary giảm lộ source nhưng không bảo đảm tuyệt đối IP: disassembly, symbols/debug strings, public layout, PDB/source maps/embedded paths, artifacts, permissions/history vẫn cần kiểm soát. Phải inspect release archive thực, symbols/debug artifacts và repo/CI ACL trước claim an toàn. Consumer cache/artifact không được chứa core checkout.

## Lộ trình đề nghị — cần grant implementation riêng

1. Inventory sáu headers/API thực cần cho controller; pin contracts/compiler/STL/CRT/arch/config. Giữ API hiện tại; opaque/C facade hoặc shared build là unit riêng có characterization và ADR nếu breaking. Types/README không chứng minh IK API đã có.
2. Owner-only producer CI dùng Windows/MSVC Release hiện có; SDK gồm binary, allowlisted headers, contracts package, dependency closure, hashes/license notices. Contracts Config/Version/export là unit R2 riêng trong repo-contracts; sau đó core SDK Config/Version/find_dependency/export là unit R3 riêng trong repo-core-kernel, CMake cần ngoại lệ scope tường minh. Không gộp hai repo thành một review unit.
3. Consumer CI workspace sạch chỉ SDK+contracts+mock/config fixtures, không core read token/checkout. Build/link native smoke consumer; UI IPC mock tests. Không source/build/sibling paths trong include/link.
4. Release matrix SDK/package/ABI/toolchain, versioned old IPC adapter tests về units/timestamp/schema. Đổi behavior/API qua unit hữu hạn, không sửa ADR accepted âm thầm.

## SDK acceptance tương lai — chưa chạy

| Check | Điều kiện đạt |
|---|---|
| Install/relocation | Install temp prefix, relocate, find_package CONFIG REQUIRED + exported target build/link; không core source/build checkout. |
| Closure | SDK+contracts+declared dependencies+mock đủ; không GTest/hardware source ở consumer; static final link resolved; target naming thống nhất. |
| Header/symbol/artifact | Allowlist headers, audit symbols/archive list/source paths/PDB/source maps; inspect release artifact thực, không dựa hidden visibility. |
| ABI/version negatives | C11/C++17 layout tests; bad magic/ABI major/size/reserved/schema reject theo contract; pin producer-consumer matrix. Package0.1.0 không chứng minh C++ ABI stable. |
| Config driven | Validated RobotPackage; thay robot bằng config; invalid/missing limits fail-closed; units mm/rad + old IPC degree conversion; không hardcode DH/nới Shield. |
| No-core CI | Checkout/cache/artifact/token allowlist không core source/history/debug source; wrong SDK version/arch/toolchain/CRT fail rõ ràng. |
| Safety/debt | Mock không chứng nhận hardware; giữ Shield/E-stop, RT no heap/mutex/throw/I/O; Linux PREEMPT_RT/GCC coverage vẫn PENDING_LINUX_HW. |

Đây là khảo sát tĩnh và acceptance backlog; chưa chạy install/export/consumer tests, chưa audit binary hoặc ACL, không có SDK PASS.


