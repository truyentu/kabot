# Controller app tests reservation
Trạng thái: STRUCT-01 — PLACEHOLDER_NO_TEST_IMPLEMENTATION
Last updated: 2026-11-22

## Responsibility / IN
Future isolated job/jog/process/IPC/data/adapter tests with contract-driven mocks, independent of core checkout. Proposed tests/fixtures and tests/integration locations are not created in STRUCT-01.
## Scope OUT
No physical servo/weld execution, fake PASS, copied implementation as oracle or implicit UI/core source dependency.
## Dependencies
Only module interfaces, approved public SDK where math is required, synthetic/released fixtures and simulator endpoint/mock; toolchain/build framework OPEN.
## Evidence / acceptance
Use four boundary walkthroughs to choose negative cases: stale/version/disconnect/cancel/arc loss/speed acknowledgement/disk-full. Fixture license, units/frame/time and expected values must be reviewed before behavior code.
## Handoff
Contractor can run relevant module tests without core implementation/history. No tests or build executed for this empty module tree. [Allocation](../../repo-docs/structure/module-layout.md).
