# M-WORLD — scene reservation
Trạng thái: STRUCT-01 — PLACEHOLDER_NOT_IMPLEMENTED
Last updated: 2026-11-22

## Responsibility / IN
Hold proposed immutable robot/tool/fixture/sensor/object snapshot views for planning/sim consistency.

## Scope OUT
Không nhận canonical calibrated-frame authority mặc định; không rendering engine/full digital twin/RT transport.

## Dependencies
M-CON/C07 proposal; canonical publisher, frame graph ownership and revision protocol OPEN before implementation.

## Tests / mocks
Future transform/units/time/version/stale consistency fixtures shared with planning; no scene implementation today.

## Status / evidence
README-only placeholder; chưa có implementation/build target tại đây. STRUCT-01 khảo sát tĩnh; không dùng folder/test plan làm PASS. Xem [structure allocation](../../../repo-docs/structure/module-layout.md) và [walkthroughs](../../../repo-docs/structure/boundary-walkthroughs.md); source hashes nằm debug_output/STRUCT-01/source-evidence.json ở workspace root.

## Handoff
Trước code: chọn feature slice, chốt version/units/frame/time/authority/failure behavior của inputs/outputs, dependency allowlist, fixture provenance và negative acceptance. Contractor dùng interface/mocks và SDK công khai nếu cần; không checkout core src/history hoặc dùng quyền drive. Schema/classes/libraries chỉ thêm trong grant implementation phù hợp.
