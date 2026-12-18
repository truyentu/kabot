# Core implementation map
Trạng thái: STRUCT-01 — CURRENT_INVENTORY_AND_RESERVED_PATHS; README-only
Last updated: 2026-11-22

## Responsibility / IN
Private implementation của M-CFG/M-KIN/M-SAFE/M-RT và reservation M-TRJ. Thuật toán ở src; include/robotcore chỉ public API/ABI declarations. Không có thuật toán mới trong STRUCT-01.

| Path | Current evidence / boundary |
|---|---|
| config/RobotPackageLoader.cpp | Non-RT validate/load6R Standard-DH; immutable validated model/config trước cycle |
| kinematics/ | KinematicsTypes, ForwardKinematics, GeometricJacobian hiện có; IK chưa có ở đây |
| safety/SafetyShield.cpp | Deterministic command verification; không bypass E-stop/Shield |
| rt/RtCycle.cpp | Prepare/freshness/sequence/Shield/publication cho simulator baseline |
| [trajectory](trajectory/README.md) | Reserved M-TRJ; chưa có profile/planner/sampler implementation |
| frames/, external_axis/ | Existing empty reservations; không suy ra world authority hoặc hỗ trợ11-axis robot |

## Scope OUT / dependencies
Không import app/HMI/perception implementation, job/weld policy hoặc driver direct-write vào math/RT. Chỉ declared contracts/public model/config types và dependencies đã có. C01 ABI1 hiện core→simulator command và simulator→core trusted feedback; app→core trajectory loading C05 là future integration.
RT không heap/mutex/throw/I/O. No bypass Shield/E-stop; robot/DH/limits từ validated config. Config/file loading ngoài RT. Future sampler phải được review/call-graph/allocation/timing chứng minh riêng; folder không là RT proof.

## Tests / handoff / limits
[Tests inventory](../tests/README.md); [physical allocation](../../repo-docs/structure/module-layout.md); [walkthroughs](../../repo-docs/structure/boundary-walkthroughs.md). Existing CMake glob chỉ src/*.cpp; README không thêm build target hoặc dependencies. Consumer chỉ nhận approved public headers/contracts/binary; SDK closure/artifact/ACL acceptance còn thiếu. M2-DEBT-01..03, SURVEY-DEBT-01..03 và PENDING_LINUX_HW vẫn OPEN.
