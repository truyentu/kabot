# M-WELD — process coordination
Trạng thái: STRUCT-01 — PLACEHOLDER_NOT_IMPLEMENTED
Last updated: 2026-11-22

## Responsibility / IN
Recipe/weave semantics, arc sequence và phối hợp requested speed/process với motion acknowledgement/feedback.

## Scope OUT
Không generic job façade, IK/Shield hoặc write drive trực tiếp; không coi requested là measured.

## Dependencies
M-CON/C06 proposal và typed injected motion/process ports; handshake/version schema còn OPEN.

## Tests / mocks
../../tests: future arc retry/loss/gas-loss, speed propagation, pause/abort/recovery mocks. OLD-WELD notify comment không chứng minh integration.

## Status / evidence
README-only placeholder; chưa có implementation/build target tại đây. STRUCT-01 khảo sát tĩnh; không dùng folder/test plan làm PASS. Xem [structure allocation](../../../repo-docs/structure/module-layout.md) và [walkthroughs](../../../repo-docs/structure/boundary-walkthroughs.md); source hashes nằm debug_output/STRUCT-01/source-evidence.json ở workspace root.

## Handoff
Trước code: chọn feature slice, chốt version/units/frame/time/authority/failure behavior của inputs/outputs, dependency allowlist, fixture provenance và negative acceptance. Contractor dùng interface/mocks và SDK công khai nếu cần; không checkout core src/history hoặc dùng quyền drive. Schema/classes/libraries chỉ thêm trong grant implementation phù hợp.
