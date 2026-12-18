# KABOT-CONTROL-AUTH-U1 — Exclusive Control Mastership Lease & Server-Side Studio Allowlist Enforcement (R3)

- **Task ID:** `KABOT-CONTROL-AUTH-U1`
- **Risk Tier:** `R3` (Control authority / exclusive motion ownership / Studio allowlist enforcement; requires 4-group `R3` tests, Dual Independent Read-Only Review `2/2 READY`, and **Human Safety Review before merge into `main`**)
- **Date:** `2026-12-14`
- **Target Repo & Base:** `repo-controller-app` (`main @ 9ce0b179`)
- **Worktree & Branch:** `debug_output/KABOT-CONTROL-AUTH-U1/app-wt` -> `r3/kabot-control-auth-u1-mastership-and-studio-allowlist`
- **Owner-Approved Decisions:** `D1-A`, `D2-A`, `D3-A`, `D4-A`, `D5-A`
- **Invariants Preserved:** `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `hardware_safety_owned=true`, `F058 <= 250 ms`, `0` edits to `SafetyShield` / `RtCycle` / `abi_rt_v1.h` / `ADR-001..013` / 9 sealed files / `CMakeLists.txt` / sibling repos / `Robot_controller`.

## 1. Goal & Scope Fence
Close `KABOT-IPC-CAPS-U1-GAP-01 #3` on the controller daemon (`repo-controller-app` only, product diff `<= 800 L`, all public headers `< 100 L`, `IpcDispatcher.cpp <= 500 L`):
1. Implement `ControlAuthorityManager` (`include/robotcontroller/ipc/ControlAuthorityManager.hpp`, `src/ipc/ControlAuthorityManager.cpp`) with:
   - **Policy modes (`D1-A`):** default `COMPAT_LEASE_ACTIVATED` (Studio allowlist ALWAYS enforced; existing `ipc/1.1` & `ipc/1.2` HMIs stay 100% compatible when no lease is active; once any HMI acquires a lease, exclusive mutator ownership is enforced via 128-bit OS CSPRNG `lease_token`), plus `STRICT_MASTERSHIP_REQUIRED` via `--require-mastership` or `GRC_REQUIRE_MASTERSHIP=1`.
   - **Command classification (default-deny for mutators):**
     1. `IsSafetyOverrideAttempt` runs FIRST (`FORBIDDEN_SAFETY_OVERRIDE`, `"hardware_safety_owned"`).
     2. `EMERGENCY_STOP` (`JOG_STOP`, `STOP_JOB`, `STOP_HOMING`, `WELD_ARC_STOP`, `DISARM_VLA_STREAM`, `JOG_KEEPALIVE` with `deadman_held == false`): **NEVER blocked** by mastership, Studio allowlist, or identity metadata.
     3. `MASTERSHIP_CONTROL` (`ACQUIRE_CONTROL_MASTERSHIP`, `RENEW_CONTROL_MASTERSHIP`, `RELEASE_CONTROL_MASTERSHIP`): always rejected for `STUDIO_READONLY` / `DIAGNOSTIC_READONLY` / `studio-*` correlation IDs.
     4. `READ_ONLY_STUDIO_SAFE` (10 explicit commands: `PING`, `HELLO`, `GET_CONTROLLER_CAPABILITIES`, `GET_CONTROL_AUTHORITY_STATE`, `GET_STATUS`, `GET_JOINT_POSITIONS`, `GET_ROBOT_CATALOG`, `GET_ACTIVE_ROBOT`, `GET_TOOL_LIST`, `GET_STAGED_WELD_JOB`): allowed for all clients.
     5. `READ_ONLY_HMI_SAFE` (explicit non-mutating HMI query table): allowed for non-Studio HMIs, denied for Studio/Diagnostic.
     6. `STUDIO_STAGING` (`D2-A`): `IMPORT_WELD_JOB` & `SET_WELD_RECIPE` allowed for Studio ONLY when cell is idle (even while HMI holds mastership); `SELECT_ROBOT_MODEL` BLOCKED (`CONTROL_AUTHORITY_DENIED`) for Studio whenever HMI holds active mastership or strict mode is enabled (otherwise idle-only).
     7. `MUTATOR` (default for all remaining/unknown commands): denied for Studio/Diagnostic; requires active master `lease_token` (constant-time compare + matching `client_id` if present) whenever a lease is active or strict mode is enabled.
   - **Lease lifecycle & fail-closed safety (`D3-A`):**
     - TTL default `2000 ms`, valid range `[250, 10000] ms` (reject out-of-range with `INVALID_PAYLOAD`, no silent clamp), monotonic clock (`NowNs()` / injectable test clock).
     - On expiry (polled every 1 ms in `ControllerDaemonHost::RunCoordinatorLoop` and before every IPC dispatch), voluntary release, or `ADMIN`-authenticated `force_takeover`: call `CutCellMotion(...)`, reset `user_role_` to `OPERATOR`, wipe old `lease_token` via `RoleAuthStore::WipeString`, bump `lease_epoch`, emit audit event (NEVER logging `lease_token` or `admin_passcode`), and publish `STATUS` snapshot on daemon PUB socket.
     - `lease_token` (128-bit OS CSPRNG via `BCryptGenRandom` on Windows / `/dev/urandom` on POSIX; fail-closed if OS RNG fails) is returned ONLY ONCE in `CONTROL_MASTERSHIP_ACQUIRED` and NEVER emitted in `HELLO_ACK`, `CONTROLLER_CAPABILITIES`, `CONTROL_AUTHORITY_STATE`, `STATUS`, PUB messages, or audit logs.
2. Update `ControllerCapabilities` (`D4-A`) keeping all 6 mandatory SDK `v0.1.5` keys in `capabilities.control_authority` (`role_model`, `current_user_role`, `exclusive_mastership_enforced`, `studio_allowlist_server_enforced=true`, `hardware_safety_owned=true`, `operation_mode`) plus additive lease fields (`mastership_lease_supported`, `mastership_strict_mode`, `mastership_active`, `mastership_client_id`, `mastership_client_kind`, `mastership_lease_ttl_ms`, `mastership_epoch`).
3. Update `ControllerDaemonHost` and `robotcontroller_daemon_main.cpp` for `--require-mastership`, `--mastership-ttl-ms`, `GRC_REQUIRE_MASTERSHIP`, post-`initial_model` policy activation, and 1 ms expiry polling.

## 2. Files Allowed
- `docs/plans/KABOT-CONTROL-AUTH-U1.md`
- `repo-controller-app/include/robotcontroller/ipc/ControlAuthorityManager.hpp` *(NEW, `< 100 L`)*
- `repo-controller-app/src/ipc/ControlAuthorityManager.cpp` *(NEW, `<= 500 L`)*
- `repo-controller-app/include/robotcontroller/ipc/IpcEnvelope.hpp` *(`< 100 L`)*
- `repo-controller-app/src/ipc/IpcDispatcher.cpp` *(`<= 500 L`)*
- `repo-controller-app/include/robotcontroller/ipc/ControllerCapabilities.hpp` *(`< 100 L`)*
- `repo-controller-app/src/ipc/ControllerCapabilities.cpp`
- `repo-controller-app/include/robotcontroller/ipc/ControllerDaemonHost.hpp` *(`< 100 L`)*
- `repo-controller-app/src/ipc/ControllerDaemonHost.cpp`
- `repo-controller-app/apps/robotcontroller_daemon_main.cpp`
- `repo-controller-app/tests/test_kabot_control_auth_r3.cpp` *(NEW — 4-group `R3` suite)*
- `repo-controller-app/tests/test_kabot_ipc_caps_u2.cpp`
- `repo-controller-app/tests/test_studio_unify_ipc.cpp`
- `docs/plans/KABOT-CONTROL-AUTH-U1-checkpoint.md`, `CURRENT_STATE.md`, `DEBT.md` *(post-verification)*

## 3. R3 4-Group Verification Plan (`test_kabot_control_auth_r3.cpp`)
1. **Unit:** Policy modes (`COMPAT` vs `STRICT` + CLI/env), 4 commands (`ACQUIRE`/`RENEW`/`RELEASE`/`GET_CONTROL_AUTHORITY_STATE`), TTL bounds `[250, 10000]`, 128-bit CSPRNG token non-predictability & zero-leak audit, `D2-A` Studio allowlist/staging/busy/mastership matrix, 6 `EMERGENCY_STOP` bypasses, `FORBIDDEN_SAFETY_OVERRIDE` precedence, `ADMIN` `force_takeover` (motion cut + role reset + Studio denied even with valid `ADMIN` passcode + `GRC_REQUIRE_AUTH_CONFIG` respect).
2. **Property:** Deterministic seeded state-machine model (`>= 500` transitions) asserting single active master, monotonic `lease_epoch`, role reset to `OPERATOR` on every release/expiry/takeover, zero secret leakage in all responses/capabilities/status/logs, and unconditional `EMERGENCY_STOP` availability.
3. **Fuzz:** `>= 10,000` deterministic mutated requests (malformed tokens, spoofing `client_kind` top-level vs payload, `studio-` case variants, invalid TTLs, unknown commands, `JOG_KEEPALIVE` malformed `deadman_held`, oversized/control chars) -> `0` crashes, `0` uncaught exceptions, `0` unauthorized mutator accepts.
4. **Timing:** `50,000` `PreCheck` micro-benchmark samples (`p50 < 5 us`, `p99 < 50 us`), plus live ZeroMQ 2-client `ControllerDaemonHost` test verifying lease expiry cuts active jog/job & resets role within bounded latency and non-master `JOG_STOP` halts motion cleanly.

## 4. Verification & Gate Criteria
- Product diff `<= 800 L`, all public headers `< 100 L`, `IpcDispatcher.cpp <= 500 L`, `git diff --check = 0`, 100% CRLF, `0` edits outside Scope Fence.
- MSVC 2022 x64 Release `/W4 /WX` (`0W/0E`); `test_kabot_control_auth_r3 --gtest_repeat=3` + full regression suite `100% PASS`.
- Cross-UI backward-compat Live 3-Process E2E: unmodified root **KUKA (`a7fea4ac`)** & **Cobot (`da4cc343`)** live suites PASS against worktree `robotcontroller_daemon.exe` (`OWN_LIVE_PROCS = 0`).
- `./scripts/gate_local.sh --strict` (`9/9 PASS`).
- Dual Independent Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`): `2/2 READY` (`0 BLOCKER / 0 MAJOR`).
- Local commit on `r3/kabot-control-auth-u1-mastership-and-studio-allowlist`; **STOP BEFORE MERGE into `main`** awaiting Owner **Human Safety Review (`R3 Simulation`)** (`D5-A`).
