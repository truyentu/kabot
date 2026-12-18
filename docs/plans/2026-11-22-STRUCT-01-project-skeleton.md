# STRUCT-01 — Concrete project skeleton implementation plan
Trạng thái: APPROVED_OUTCOME_SCOPE — user “ok,tiến hành” after six-step proposal; documentation/skeleton only.
Last updated: 2026-11-22

Goal: materialize the module map as actual responsibility placeholders, after current/legacy structure inspection.
Architecture: reuse existing repo/directory naming and add README-only skeleton; no classes, headers or build targets. Core implementation remains private src with public declarations in include.
Skills: writing-plans and executing-plans within V3 outcome; original user approval covers six steps. No repeated microstep approval, local commit or worktree/source relocation. R1 doc self-review; CORE risk floor R3 review/gate. New tests are documentation checks, not mirrored algorithm tests.

## Task ID
STRUCT-01; fixed units MAP→APP/AI/CORE→HANDOFF. Original registration deadline4h; maximum5 attempted reviewer launches for CORE (2plan/2code/1conditional arbitration). Local commit=false, r1_local_commit=false. Do not inherit prior expired/completed grants.

## Goal
Allocate F001..F087 through18 logical M-* modules to current or explicitly reserved paths. Document IN/OUT, allowed dependencies, status, old/new evidence, test/fixture/mock placement, handoff inputs and OPEN decisions. Walk PTP/jog/weld/fault routes to find missing boundaries before behavior implementation. No new overall roadmap.

## Files Allowed
Exact finite paths, frozen in grant JSON:
- repo-docs/structure/README.md
- repo-docs/structure/module-layout.md
- repo-docs/structure/boundary-walkthroughs.md
- repo-docs/structure/modules.json
- repo-controller-app/README.md
- repo-controller-app/src/ipc/README.md
- repo-controller-app/src/jobs/README.md
- repo-controller-app/src/planning/README.md
- repo-controller-app/src/welding/README.md
- repo-controller-app/src/dataplane/README.md
- repo-controller-app/src/adapters/README.md
- repo-controller-app/tests/README.md
- repo-perception-ai/README.md
- repo-perception-ai/src/camera_drivers/README.md
- repo-perception-ai/src/pose_est/README.md
- repo-perception-ai/src/scene_graph/README.md
- repo-perception-ai/src/policy/README.md
- repo-perception-ai/tests/README.md
- repo-core-kernel/src/README.md
- repo-core-kernel/src/trajectory/README.md
- repo-core-kernel/tests/README.md
- repo-docs/00_INDEX.md
- docs/roadmap/controller-module-map.md
- docs/roadmap/controller-execution-roadmap.md
- CURRENT_STATE.md
- DEBT.md
- docs/plans/STRUCT-01-checkpoint.md
- docs/plans/2026-11-22-STRUCT-01-project-skeleton.md
- docs/plans/2026-11-22-STRUCT-01.json
- debug_output/STRUCT-01/

## Scope OUT
No product code .cpp/.hpp/.h/.py, classes/API/ABI/schema/algorithm/dependencies, CMake/CI changes; no source move/delete; no accepted ADR/governance/manifest changes; no hardware/controller run/install/commit/push/merge. No full HAL/skill/digital-twin framework or model choices. No secrets/private/profile/vendor/generated/log content reads. Old source sampling ordinary core/UI/CMake/tests read-only. Existing repo-docs/roadmap/ROADMAP.md dirty diff inherited from ROADMAP-01 preserved byte-for-byte and not staged.

## Risks
Logical modules are not new repos/processes. Empty directories are reservations, not implementations. HMI repo/canonical frame/world ownership stay OPEN. README notes cannot certify safety/IP/ABI/RT behavior. CORE R3 sensitivity retained even though noncompiled docs only; no R1 self-review called Claude PASS. Exit21 isolates CORE+dependent HANDOFF with no retries/commits, only eligible independent R1 work may continue. Other failure handling, quota/deadline and no-counter-reset semantics from AGENTS remain unchanged.

## Done Criteria
MAP: actual tree/inventory; old call sites/build definitions sampled with line/hash evidence; current vs target routing for PTP/jog/weld/fault;18 modules and87 feature mappings, no new guessed signatures. Design self-review before materialization.
APP/AI: exact README placeholders above include responsibility/OUT/dependency/status/evidence/tests/handoff; source files remain absent, root READMEs navigate local placeholders and do not assert future dependencies are installed.
CORE: wrapper batch CORE --plan PASS then --check-plan before adding3 README files below. Add-N exact3 paths, strict Windows/MSVC Release gate then wrapper code audit. Diff<=800, no existing algorithms/header/build changes. No real stage/commit permission. Never use stale receipt.
HANDOFF: links/IDs/path coverage/module ownership/dependency DAG/metadata checks; source/old audit/protected9 preserved; all repo HEADs/branches unchanged; distinguish inherited dirty roadmap and intended core add-N. Update existing recommendation from SDK-first to approved structure-first steering; keep old findings/history and all pending debts. No new product grant.

## Context
Approval: user “ok,tiến hành” after explicit six-step skeleton proposal. Exact files are routine concretization within that authorization, not a request to modify governance. Product bases and other repo states recorded in debug_output/STRUCT-01/baseline.json. Root has no Git repo. Core/contracts/hardware/app/perception initially clean; repo-docs inherited only roadmap/ROADMAP.md dirty. No source relocation/new worktree needed for noncompiled docs; preserve existing branches, no commits.
Read CLAUDE/AGENTS/current state/safety/RT/contracts, SURVEY-01 and ROADMAP-01; read current CMake/source/tests and old ordinary source only as needed. Existing core trajectory/frames/external_axis and app/perception directories are empty reservations. Contract ABI1/package0.1.0 unchanged. Keep M2-DEBT01..03, SURVEY-DEBT01..03 and PENDING_LINUX_HW.

### CORE exact planned content for reviewer
1. src/README.md indexes current config/kinematics/rt/safety vs reserved trajectory/frames/external_axis. Algorithms stay src; include only public declarations; no imports from app/UI/perception; no driver bypass. README ignored by existing *.cpp source glob; no build changes.
2. src/trajectory/README.md: PLACEHOLDER_NOT_IMPLEMENTED. M-TRJ/F013..F019,F039,F076 reservation; only after old source/call-graph review and independent characterization. Non-RT planning/RT sampling separation, immutable validated config/fixed storage; no direct servo write and no RT heap/mutex/throw/IO. PTP/LIN/CIRC/blend remain future separate reviewed units. Future test/fixture paths documented, not created as fake working tests.
3. tests/README.md maps existing8 test source files to config/math/Shield/RT/simulation scope; current glob test_*.cpp only. Future golden/characterization/mock/consumer tests need scoped implementation; independent expected values, no assertion removal/tolerance laundering. Test existence is not fresh PASS; Linux/HW remains pending.
The three files state existing constraints and locations, not new safety/motion semantics or algorithm implementation. Wrapper includes full README diff and public headers. No need to read credentials or execute external payloads.

### Execution checklist
- [ ] Baseline/register grant; original start/deadline/counters/checkpoint.
- [ ] MAP scoped source inventory + walkthrough design + semantic self-review.
- [ ] APP then AI responsibility placeholders, relevant checks, no runnable code.
- [ ] CORE plan/check-plan→README-only materialization→add-N→strict gate→code audit.
- [ ] HANDOFF navigation/roadmap/state/debt and final verification, no commit/new grant.

### Alternatives
Selected: existing dirs with README responsibility contracts plus versioned repo-docs/structure map. A virtual-only tree would not materialize handoff locations; class/API/build scaffolding would fix interfaces prematurely. Unknowns remain explicit OPEN; future implementation revises structure only with evidence. User approved this design direction, not a new runtime framework.
