# Perception tests reservation
Trạng thái: STRUCT-01 — PLACEHOLDER_NO_TEST_IMPLEMENTATION
Last updated: 2026-11-22

## Responsibility / IN
Future replay/ground-truth fixtures for camera/pose/world/policy, including frame/time/version and stale/crash/timeout rejection. Proposed tests/fixtures is not created as a fake test suite.
## Scope OUT
No live robot/camera, direct servo, ML benchmark or PASS from folder existence.
## Dependencies
Approved recorded/synthetic data with license/provenance; contract/world mocks; optional model runtime chosen later. No core checkout required.
## Evidence / acceptance
Independent expected values, released data scope and bounded validation metrics before implementation. Camera choice, frame authority and runtime remain OPEN.
## Handoff
Only approved module/data/model source/assets; verify isolated replay and failure fallback before integration. [Allocation](../../repo-docs/structure/module-layout.md).
