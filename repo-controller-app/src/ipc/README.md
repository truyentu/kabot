# M-APP — IPC boundary
Trạng thái: STRUCT-01 — PLACEHOLDER_NOT_IMPLEMENTED
Last updated: 2026-11-22

## Responsibility / IN
Validate/rout request, correlation và feedback events giữa HMI/mock và orchestration. C02 là target; không tự coi old JSON tương thích.

## Scope OUT
Không giữ robot math/job state/driver authority; không cho UI clear safety bits.

## Dependencies
M-CON và injected job capability; ZeroMQ/JSON là hướng đã nêu, chưa được cài/link ở skeleton.

## Tests / mocks
../../tests: future envelope/version/duplicate/disconnect/mode tests bằng mocks; PTP/jog route theo walkthroughs.

## Status / evidence
README-only placeholder; chưa có implementation/build target tại đây. STRUCT-01 khảo sát tĩnh; không dùng folder/test plan làm PASS. Xem [structure allocation](../../../repo-docs/structure/module-layout.md) và [walkthroughs](../../../repo-docs/structure/boundary-walkthroughs.md); source hashes nằm debug_output/STRUCT-01/source-evidence.json ở workspace root.

## Handoff
Trước code: chọn feature slice, chốt version/units/frame/time/authority/failure behavior của inputs/outputs, dependency allowlist, fixture provenance và negative acceptance. Contractor dùng interface/mocks và SDK công khai nếu cần; không checkout core src/history hoặc dùng quyền drive. Schema/classes/libraries chỉ thêm trong grant implementation phù hợp.
