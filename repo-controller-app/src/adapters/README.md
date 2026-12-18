# M-ADAPT — external boundary
Trạng thái: STRUCT-01 — PLACEHOLDER_NOT_IMPLEMENTED
Last updated: 2026-11-22

## Responsibility / IN
CypWeld/CAD/backend/ROS2/Intrinsic translation tại edge; version/units/frame/provenance mapping. Đây là thư mục reservation mới duy nhất của app.

## Scope OUT
Không absorb upstream engine vào core, không direct actuator hoặc native ecosystem compatibility claim.

## Dependencies
M-CON và selected C02/C06/C07/C08 proposal; vendor-heavy process isolation chỉ khi có evidence.

## Tests / mocks
../../tests: future golden import/export, malformed/version-negative, cancellation và backend mocks; pin/license review trước library integration.

## Status / evidence
README-only placeholder; chưa có implementation/build target tại đây. STRUCT-01 khảo sát tĩnh; không dùng folder/test plan làm PASS. Xem [structure allocation](../../../repo-docs/structure/module-layout.md) và [walkthroughs](../../../repo-docs/structure/boundary-walkthroughs.md); source hashes nằm debug_output/STRUCT-01/source-evidence.json ở workspace root.

## Handoff
Trước code: chọn feature slice, chốt version/units/frame/time/authority/failure behavior của inputs/outputs, dependency allowlist, fixture provenance và negative acceptance. Contractor dùng interface/mocks và SDK công khai nếu cần; không checkout core src/history hoặc dùng quyền drive. Schema/classes/libraries chỉ thêm trong grant implementation phù hợp.
