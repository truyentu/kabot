# M-PER — pose / seam inference
Trạng thái: STRUCT-01 — PLACEHOLDER_NOT_IMPLEMENTED
Last updated: 2026-11-22

## Responsibility / IN
Convert approved frames into pose/seam observations with confidence/model/frame/time provenance.

## Scope OUT
Không direct joint/servo authority hoặc hard-code a mandatory ML model.

## Dependencies
Camera observations, M-WORLD snapshot and C07; model/runtime/license decision deferred, core math only via public interface if later needed.

## Tests / mocks
Independent ground truth, metal/occlusion cases, latency/timeout/nonfinite/frame mismatch; no inference runtime currently.

## Status / evidence
README-only placeholder; chưa có implementation/build target tại đây. STRUCT-01 khảo sát tĩnh; không dùng folder/test plan làm PASS. Xem [structure allocation](../../../repo-docs/structure/module-layout.md) và [walkthroughs](../../../repo-docs/structure/boundary-walkthroughs.md); source hashes nằm debug_output/STRUCT-01/source-evidence.json ở workspace root.

## Handoff
Trước code: chọn feature slice, chốt version/units/frame/time/authority/failure behavior của inputs/outputs, dependency allowlist, fixture provenance và negative acceptance. Contractor dùng interface/mocks và SDK công khai nếu cần; không checkout core src/history hoặc dùng quyền drive. Schema/classes/libraries chỉ thêm trong grant implementation phù hợp.
