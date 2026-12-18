# M-PER — camera acquisition
Trạng thái: STRUCT-01 — PLACEHOLDER_NOT_IMPLEMENTED
Last updated: 2026-11-22

## Responsibility / IN
Acquire timestamped/calibrated sensor frames with explicit source/units/extrinsics provenance.

## Scope OUT
Không pose/planning/servo; không chọn camera/model theo tên thư viện có sẵn.

## Dependencies
C07 observation proposal và approved sensor SDK behind adapter; RealSense/Orbbec/GigE là candidates, chưa chọn.

## Tests / mocks
Recorded/synthetic fixtures, drop/reorder/disconnect/calibration mismatch; no live camera run.

## Status / evidence
README-only placeholder; chưa có implementation/build target tại đây. STRUCT-01 khảo sát tĩnh; không dùng folder/test plan làm PASS. Xem [structure allocation](../../../repo-docs/structure/module-layout.md) và [walkthroughs](../../../repo-docs/structure/boundary-walkthroughs.md); source hashes nằm debug_output/STRUCT-01/source-evidence.json ở workspace root.

## Handoff
Trước code: chọn feature slice, chốt version/units/frame/time/authority/failure behavior của inputs/outputs, dependency allowlist, fixture provenance và negative acceptance. Contractor dùng interface/mocks và SDK công khai nếu cần; không checkout core src/history hoặc dùng quyền drive. Schema/classes/libraries chỉ thêm trong grant implementation phù hợp.
