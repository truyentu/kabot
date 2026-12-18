# Checkpoint — KABOT-CONTROL-AUTH-U1 (Risk Tier R3)

- **Task ID:** `KABOT-CONTROL-AUTH-U1`
- **Risk Tier:** `R3` (**`R3_SIM_SIGNED_OFF_CONSOLIDATED_MAIN`** — Owner signed off Human Safety Review (`R3 Simulation`, `2026-12-14`) & `--no-ff` merged into root `repo-controller-app main @ 2da6f198`)
- **Date:** `2026-12-14`
- **Target Repo & Base:** `repo-controller-app` (`main @ 9ce0b179462153f5086b377662832570a30bc963` → consolidated **`main @ 2da6f198a97c22b28b1b6db52c97461a7766b912`**)
- **Worktree & Branch:** `debug_output/KABOT-CONTROL-AUTH-U1/app-wt` -> `r3/kabot-control-auth-u1-mastership-and-studio-allowlist`
- **Branch Commit / Root Merge SHA:** `2c3c68e29fcb0b1be17895dfa51caf5f0448f9bb` (`2c3c68e2`) → `--no-ff` merged **`2da6f198a97c22b28b1b6db52c97461a7766b912`** (`2da6f198`, parents `9ce0b179` + `2c3c68e2`, `TREE_EQUAL = True` [`8352a106`], `DIFF_CHECK_EXIT = 0`, `POST_DIRTY = 0`)
- **Owner-Approved Decisions:** `D1-A`, `D2-A`, `D3-A`, `D4-A`, `D5-A`, plus Owner **Human Safety Review (`R3 Simulation`) Sign-Off** (`2026-12-14`)
- **Invariants Preserved:** `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `hardware_safety_owned=true`, `F058 <= 250 ms`, `0` edits to `CMakeLists.txt` / `NabotWeldAndDiagIpcModule.*` / `SafetyShield.*` / `RtCycle.*` / `abi_rt_v1.h` / `ADR-001..013` / 9 sealed files / 8 sibling repos / `Robot_controller`, `0` file deletions, `0` remote push/hardware.

## 1. Files Delivered & Size/Diff Compliance
- **Exact 12 files committed (`9` product + `3` test, `git diff --cached --check = 0`, 100% CRLF):**
  - `include/robotcontroller/ipc/ControlAuthorityManager.hpp` *(NEW, `99 L < 100 L`)*
  - `src/ipc/ControlAuthorityManager.cpp` *(NEW, `495 L <= 500 L`)*
  - `include/robotcontroller/ipc/IpcEnvelope.hpp` *(`91 L < 100 L`, `+9/-1`)*
  - `src/ipc/IpcDispatcher.cpp` *(`498 L <= 500 L`, `+17/-13`)*
  - `include/robotcontroller/ipc/ControllerCapabilities.hpp` *(`55 L < 100 L`, `+2/-0`)*
  - `src/ipc/ControllerCapabilities.cpp` *(`200 L`, `+14/-8`)*
  - `include/robotcontroller/ipc/ControllerDaemonHost.hpp` *(`96 L < 100 L`, `+1/-0`)*
  - `src/ipc/ControllerDaemonHost.cpp` *(`591 L`, `+20/-1`)*
  - `apps/robotcontroller_daemon_main.cpp` *(`159 L`, `+2/-0`)*
  - `tests/test_kabot_control_auth_r3.cpp` *(NEW, `1047 L` — 4-group `R3` suite + Round-1 regressions)*
  - `tests/test_kabot_ipc_caps_u2.cpp` *(`+7/-2`, updated `studio_allowlist_server_enforced=true` + additive lease assertions, `0` safety assertions removed)*
  - `tests/test_studio_unify_ipc.cpp` *(`+25/-29`, updated Part 3 gap characterization to post-U1 Studio enforcement regression, `0` safety assertions removed)*
- **True product diff (new + mod add+del):** **`682 L <= 800 L`**.
- **Root workspace hygiene:** `9/9` root code repos `dirty = 0` (`repo-controller-app main @ 2da6f198`), `FINAL_OWN_LIVE_PROCS = 0`.

## 2. Implemented Behavior Summary (`D1-A..D4-A`)
1. **Policy Modes (`D1-A`):**
   - Default `COMPAT_LEASE_ACTIVATED`: Studio allowlist ALWAYS enforced; existing `ipc/1.1`/`ipc/1.2` HMIs stay 100% backward-compatible when no lease is active; once any HMI acquires a lease, exclusive mutator ownership is enforced via 128-bit OS CSPRNG `lease_token`.
   - `STRICT_MASTERSHIP_REQUIRED` via `--require-mastership` or `GRC_REQUIRE_MASTERSHIP=1` (internal `--initial-model` boot executes cleanly before strict enforcement and ZMQ bind).
2. **Command Precedence & ADR-013 Studio Allowlist (`D2-A`):**
   - Priority 1: `IsSafetyOverrideAttempt` (`FORBIDDEN_SAFETY_OVERRIDE`, `"hardware_safety_owned"`).
   - Priority 2: 6 unconditional `EMERGENCY_STOP` commands (`JOG_STOP`, `STOP_JOB`, `STOP_HOMING`, `WELD_ARC_STOP`, `DISARM_VLA_STREAM`, `JOG_KEEPALIVE{deadman_held:false}`) — **NEVER blocked** by mastership, Studio allowlist, or malformed top-level/payload identity metadata.
   - Priority 3: `identity_metadata_invalid` fail-closed (`INVALID_ENVELOPE`) + identity/conflict/spoofing resolution (`STUDIO_READONLY` top-level/payload or case-insensitive `studio-` `correlation_id` prefix).
   - Studio allowlist: 10 explicit `READ_ONLY_STUDIO_SAFE` queries; `IMPORT_WELD_JOB` & `SET_WELD_RECIPE` allowed ONLY when cell is idle (rejects active runner/job/weld/burst/VLA/RTCP with `BUSY` and `FAULT_LATCHED`/Burst `FAULTED` with `FAULT_LATCHED`) even while HMI holds mastership; `SELECT_ROBOT_MODEL` BLOCKED (`CONTROL_AUTHORITY_DENIED`) whenever HMI holds active mastership or strict mode is enabled; all remaining/unknown commands default-deny (`MUTATOR`).
3. **Lease Lifecycle, Secret Hygiene & PUB/D1 Sync (`D3-A`):**
   - TTL default `2000 ms`, valid range `[250, 10000] ms` (reject out-of-range with `INVALID_PAYLOAD`, no silent clamp), monotonic clock (`DefaultMonotonicNowNs` / injectable test clock).
   - 128-bit OS CSPRNG (`BCryptGenRandom` on Windows; unbuffered `::open("/dev/urandom", O_RDONLY | O_CLOEXEC)` + `EINTR`-safe `::read` on POSIX; fail-closed on RNG failure), `volatile` 32-byte constant-time compare, `WipeString` + `WipeJsonSecrets` + `WipeEnvelopeSecrets` across parse/dispatch/serialize/rollback paths.
   - `CutMotionAndResetRole` (cuts jog/job/weld/burst/VLA/RTCP, clears `MANUAL_T2` `deadman_held`, cancels active Wave8 skill, resets `user_role_` to `OPERATOR`) executes on EVERY acquire (both compat->lease and `ADMIN` `force_takeover`), voluntary release, and lease expiry (1 ms daemon loop + pre-dispatch check).
   - Atomic rollback (`RevokeUnpublishedLease`) if `AuditAuthorityEvent`, `weld_->OnPostCommandAccepted`, or `AuditUiEvent` fails; `ConsumeAuthorityPubBroadcastPrefix()` + `SyncD1WithRecentEvents` guarantees PUB `STATUS` broadcast & D1 timestamp sync even when cell is `IDLE`.
   - `lease_token` returned ONLY ONCE in `CONTROL_MASTERSHIP_ACQUIRED` and NEVER emitted in `HELLO_ACK`, `CONTROLLER_CAPABILITIES`, `CONTROL_AUTHORITY_STATE`, `STATUS`, PUB messages, or disk audit logs.
4. **SDK `v0.1.5` Wire Compatibility (`D4-A`):**
   - Preserves all 6 mandatory SDK `v0.1.5` keys in `capabilities.control_authority` (`role_model`, `current_user_role`, `exclusive_mastership_enforced`, `studio_allowlist_server_enforced=true`, `hardware_safety_owned=true`, `operation_mode`) plus 7 additive lease fields (`mastership_lease_supported`, `mastership_strict_mode`, `mastership_active`, `mastership_client_id`, `mastership_client_kind`, `mastership_lease_ttl_ms`, `mastership_epoch`).

## 3. Verification Evidence (Post Final Edit)
- **MSVC 2022 x64 Release `/W4 /WX`:** `0W/0E` across `9` targets (`robotcontroller_daemon`, `test_kabot_control_auth_r3`, `test_kabot_ipc_caps_u2`, `test_studio_unify_ipc`, `test_ipc_v11_modules_and_compat`, `test_c02_sil_u2_pub_joint_and_weave_guard`, `test_weld_daemon_ipc`, `test_ndof_plan_and_d1`, `test_role_auth_salted_r2`).
- **4-Group `R3` Safety Suite (`test_kabot_control_auth_r3 --gtest_repeat=3`):** **`33/33 PASS`** (`11 x 3`):
  - **Unit:** Compat vs Strict + CLI/env + daemon boot, 16x distinct CSPRNG tokens + TTL `[250..10000]` + zero-leak disk audit, `D2-A` Studio allowlist/staging/busy/mastership/spoof, 6 `EMERGENCY_STOP` + malformed top-level identity metadata (`BLOCKER-1`), compat->lease reset & `MANUAL_T2` deadman clear & faulted staging (`BLOCKER-2`/`MAJOR-4`), `ADMIN` `force_takeover` + `GRC_REQUIRE_AUTH_CONFIG=1` & corrupt `auth_roles.json`, rollback & strict-mode Studio staging (`MAJOR-1`/`MINOR-1`).
  - **Property:** `600` deterministic seeded transitions (`0xC0A7A071`) — single master, monotonic `lease_epoch`, role reset to `OPERATOR`, zero secret leaks, unconditional `JOG_STOP`.
  - **Fuzz:** `10,000` deterministic mutated requests — `0` crashes, `0` uncaught exceptions, `0` unauthorized mutator accepts.
  - **Timing & Live ZMQ:** `50,000` `PreCheckAndHandle` samples **`p50 = 0.9 us`**, **`p95 = 2.7–4.4 us`**, **`p99 = 3.1–4.6 us`** (`<< 50 us`); live 2-client + Studio `ControllerDaemonHost` verifies `JOG` & active `JOB` cut on expiry, `IDLE` voluntary release & `IDLE` `force_takeover` PUB `STATUS` (`user_role == "OPERATOR"`), unconditional Studio `JOG_STOP` RTT **`1.57–4.65 ms`** (`<< 50 ms`), and `0` secrets on disk.
- **7 C++ Regression Suites:** **`36/36 PASS`** (`test_kabot_ipc_caps_u2` `4/4`, `test_studio_unify_ipc` `5/5`, `test_ipc_v11_modules_and_compat` `7/7`, `test_c02_sil_u2_pub_joint_and_weave_guard` `7/7`, `test_weld_daemon_ipc` `3/3`, `test_ndof_plan_and_d1` `4/4`, `test_role_auth_salted_r2` `6/6`).
- **CLI Subprocess Verification:** `--mastership-ttl-ms 249` -> exit `2`, `--mastership-ttl-ms 10001` -> exit `2`, `--require-mastership --mastership-ttl-ms 500 --initial-model robot_package_e2_valid --max-runtime-ms 250` -> exit `0`.
- **Cross-UI Backward-Compat Live 3-Process E2E (unmodified root HMIs vs worktree daemon + root perception `ac0dc88b`):**
  - **KUKA (`a7fea4ac`):** **`17/17 PASS`** (`[KUKA_U4A_LIVE_PASS] f058_kill_ms=33.58`, `[B24_3PROC_E2E_PASS] f058_kill_ms=28.58`, `LEAKED_PROCESSES=0`).
  - **Cobot (`da4cc343`):** **`13/13 PASS`** (`[B25_COBOT_3PROC_E2E_PASS] deadman_ms=2.05 f058_kill_ms=47.41`, `[COBOT_U4B_LIVE_PASS] f058_kill_ms=29.44`, `LEAKED_PROCESSES=0`).
  - `OWN_LIVE_PROCS = 0`.
- **`./scripts/gate_local.sh --strict` (`High`):** **`LOCAL_GATE: PASS`** (`9/9` protected checksums, `repo-contracts 4/4`, `repo-core-kernel 43/43`, `repo-hardware 8/8`).

## 4. Dual Independent Read-Only Review Record
- **Round 1 (`REVISE`):** `brand-spec-reviewer` (`c4a7b82b`: 1 BLOCKER, 1 MAJOR, 4 MINOR) & `brand-code-reviewer` (`c41f73d3`: 2 BLOCKER, 4 MAJOR, 4 MINOR). All 2 BLOCKER + 4 MAJOR + 4 MINOR resolved and re-verified.
- **Round 2 (`2/2 VERDICT: READY`):**
  - `brand-spec-reviewer` (`c4a7b82b`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 0 MINOR`).
  - `brand-code-reviewer` (`c41f73d3`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 2 non-blocking MINOR + 1 out-of-scope DEBT` logged in `DEBT.md` as `KABOT-CONTROL-AUTH-U1-DEBT-02`).

## 5. Human Safety Review (`R3 Simulation`) Sign-Off & Root Post-Merge Verification (`2026-12-14`)
- **Sign-Off Status:** **SIGNED OFF (`R3 Simulation`)** by Owner (`2026-12-14`) covering all 5 safety review criteria:
  1. Emergency-stop priority (`FORBIDDEN_SAFETY_OVERRIDE` 1st -> 6 `EMERGENCY_STOP` 2nd, immune to malformed top-level identity metadata & mastership).
  2. `COMPAT_LEASE_ACTIVATED` -> `LEASE_SCOPED_ROLE` cut-motion & role-reset semantics (`BLOCKER-2` fix) + `STRICT_MASTERSHIP_REQUIRED` CLI/env behavior.
  3. `D2-A` Studio allowlist & idle-only staging (`IMPORT_WELD_JOB` / `SET_WELD_RECIPE` allowed idle even under HMI mastership; `SELECT_ROBOT_MODEL` blocked under mastership/strict mode; `FAULTED`/busy blocked).
  4. `D3-A` lease expiry/release/`ADMIN` force-takeover motion cut (incl. `MANUAL_T2` deadman & Wave8 skill), role reset to `OPERATOR`, secret wiping, and PUB `STATUS` broadcast.
  5. Known limits retained: `PENDING_LINUX_HW` (POSIX `/dev/urandom` path compile-checked on Linux later; Windows results do not certify Linux `PREEMPT_RT` or GCC/gcovr coverage), `hardware_validated=false`, `live_arc_execution_authorized=false`, and `KABOT-CONTROL-AUTH-U1-DEBT-01`/`02` tracked in `DEBT.md`.
- **Post-Merge Verification Directly on Root `repo-controller-app main @ 2da6f198`:**
  - **Merge Integrity:** `--no-ff` `2c3c68e2` -> `2da6f198a97c22b28b1b6db52c97461a7766b912` (`parents: 9ce0b179 + 2c3c68e2`, `TREE_EQUAL = True` [`8352a106`], `DIFF_CHECK_EXIT = 0`, `POST_DIRTY = 0`).
  - **Root MSVC 2022 x64 Release `/W4 /WX`:** `0W/0E` (`9/9` targets rebuilt cleanly via `ZERO_CHECK` + `--parallel`).
  - **Root `test_kabot_control_auth_r3 --gtest_repeat=3`:** **`33/33 PASS`** (`11 x 3`, `p50 = 0.9 us`, `p95 = 3.2–3.7 us`, `p99 = 4.6–4.8 us << 50 us`, Studio unconditional `JOG_STOP` RTT `1.70–2.20 ms`).
  - **Root 7 C++ Regression Suites:** **`36/36 PASS`** (`test_kabot_ipc_caps_u2` `4/4`, `test_studio_unify_ipc` `5/5`, `test_ipc_v11_modules_and_compat` `7/7`, `test_c02_sil_u2_pub_joint_and_weave_guard` `7/7`, `test_weld_daemon_ipc` `3/3`, `test_ndof_plan_and_d1` `4/4`, `test_role_auth_salted_r2` `6/6`).
  - **Root CLI Subprocess Checks:** `--mastership-ttl-ms 249` -> exit `2`, `10001` -> exit `2`, `--require-mastership --mastership-ttl-ms 500 --initial-model robot_package_e2_valid --max-runtime-ms 250` -> exit `0`.
  - **Root Cross-UI Live 3-Process E2E** (unmodified root HMIs vs root daemon `2da6f198` + root perception `ac0dc88b`, `-- xunit.parallelizeTestCollections=false`): **KUKA (`a7fea4ac`) `17/17 PASS`** (`f058_kill_ms = 39.54 / 29.74 ms`, `LEAKED_PROCESSES = 0`) + **Cobot (`da4cc343`) `13/13 PASS`** (`deadman_ms = 1.96 ms`, `f058_kill_ms = 58.07 / 36.50 ms`, `LEAKED_PROCESSES = 0`).
  - **Root `./scripts/gate_local.sh --strict` (`High`):** **`LOCAL_GATE: PASS (9/9)`** (`repo-contracts 4/4 [0.30 s]`, `repo-core-kernel 43/43 [30.21 s]`, `repo-hardware 8/8 [3.35 s]`).
  - **Cross-Project Sync:** `shared_status/{FROM_GENERIC_CONTROLLER,SHARED_DECISIONS_AND_ICD}.md` updated (`ICD-05` & `ICD-07`). `KABOT-IPC-CAPS-U1-GAP-01 #3` closed on `main`.
