# M-PER — isolated policy lifecycle
Trạng thái: STRUCT-01 — PLACEHOLDER_NOT_IMPLEMENTED
Last updated: 2026-11-22

## Responsibility / IN
Reserve inference/policy versioning, validation/manual fallback and future data-driven updates after useful field data.

## Scope OUT
Không relearn classic IK/interpolation hoặc override Shield; không uncontrolled model deployment/training now.

## Dependencies
Approved observations/world/contracts/data assets only; private weights/customer data need scoped access, runtime not selected.

## Tests / mocks
Future offline replay/independent validation/model-version/crash/timeout/safety regression; fail behavior and operator fallback defined per slice.

## Status / evidence
README-only placeholder; chưa có implementation/build target tại đây. STRUCT-01 khảo sát tĩnh; không dùng folder/test plan làm PASS. Xem [structure allocation](../../../repo-docs/structure/module-layout.md) và [walkthroughs](../../../repo-docs/structure/boundary-walkthroughs.md); source hashes nằm debug_output/STRUCT-01/source-evidence.json ở workspace root.

## Handoff
Trước code: chọn feature slice, chốt version/units/frame/time/authority/failure behavior của inputs/outputs, dependency allowlist, fixture provenance và negative acceptance. Contractor dùng interface/mocks và SDK công khai nếu cần; không checkout core src/history hoặc dùng quyền drive. Schema/classes/libraries chỉ thêm trong grant implementation phù hợp.
