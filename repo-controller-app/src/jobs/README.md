# M-APP / M-EXEC — lifecycle
Trạng thái: STRUCT-01 — PLACEHOLDER_NOT_IMPLEMENTED
Last updated: 2026-11-22

## Responsibility / IN
Sở hữu job/mode/teach/jog lifecycle và orchestration theo capability ports. M-EXEC giữ chỗ cho reusable cancel/precondition/result lifecycle khi có use-case.

## Scope OUT
Không gom IK/profile/driver/arc/inference/storage vào façade; chưa chọn interpreter hay xây skill engine.

## Dependencies
Declared contracts + public CFG/KIN/TRJ capabilities, injected PLAN/WELD/DATA/ADAPT. Không import implementation core.

## Tests / mocks
../../tests: future legal/illegal transitions, stop/cancel/fault/correlation, mock motion/process; language/mode policy còn OPEN.

## Status / evidence
README-only placeholder; chưa có implementation/build target tại đây. STRUCT-01 khảo sát tĩnh; không dùng folder/test plan làm PASS. Xem [structure allocation](../../../repo-docs/structure/module-layout.md) và [walkthroughs](../../../repo-docs/structure/boundary-walkthroughs.md); source hashes nằm debug_output/STRUCT-01/source-evidence.json ở workspace root.

## Handoff
Trước code: chọn feature slice, chốt version/units/frame/time/authority/failure behavior của inputs/outputs, dependency allowlist, fixture provenance và negative acceptance. Contractor dùng interface/mocks và SDK công khai nếu cần; không checkout core src/history hoặc dùng quyền drive. Schema/classes/libraries chỉ thêm trong grant implementation phù hợp.
