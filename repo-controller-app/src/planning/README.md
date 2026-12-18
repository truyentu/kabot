# M-PLAN — offline preflight
Trạng thái: STRUCT-01 — PLACEHOLDER_NOT_IMPLEMENTED
Last updated: 2026-11-22

## Responsibility / IN
Path/constraint/collision/IK-branch preflight ngoài RT từ validated robot/tool và immutable scene snapshot.

## Scope OUT
Không inference, direct servo, RT sampler hoặc final safety authority.

## Dependencies
Public KIN/TRJ SDK, M-WORLD snapshot/C07 và M-CON; OMPL/FCL chỉ candidate, không dependency đã tích hợp.

## Tests / mocks
../../tests: future feasible/infeasible/stale-scene/frame/unit fixtures và independent collision oracle; reject không có world policy.

## Status / evidence
README-only placeholder; chưa có implementation/build target tại đây. STRUCT-01 khảo sát tĩnh; không dùng folder/test plan làm PASS. Xem [structure allocation](../../../repo-docs/structure/module-layout.md) và [walkthroughs](../../../repo-docs/structure/boundary-walkthroughs.md); source hashes nằm debug_output/STRUCT-01/source-evidence.json ở workspace root.

## Handoff
Trước code: chọn feature slice, chốt version/units/frame/time/authority/failure behavior của inputs/outputs, dependency allowlist, fixture provenance và negative acceptance. Contractor dùng interface/mocks và SDK công khai nếu cần; không checkout core src/history hoặc dùng quyền drive. Schema/classes/libraries chỉ thêm trong grant implementation phù hợp.
