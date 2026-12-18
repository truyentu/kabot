# Plan — AI-TEACH-01-SH02: Restricted Local Teaching Endpoint & Kernel Peer Identity (R3)

Trạng thái: COMPLETED_AND_CONSOLIDATED_MAIN (`R3 Simulation` Human Safety Review signed off `2026-12-15`, gồm `RevertGuard` `__fastfail` policy; `--no-ff` merged vào root `repo-controller-app main @ d3a5e54` từ `c7eee74`, `parents: 26b7d8e + c7eee74`, `TREE_EQUAL = True`, `3/3` Round-5 `VERDICT: READY`, Root `LOCAL_GATE: PASS (9/9)`). Xem `docs/plans/AI-TEACH-01-SH02-checkpoint.md`.
Last updated: 2026-12-15

## 1. Scope & Governance Fence
- **Task ID:** `AI-TEACH-01-SH02` (`R3` — Security Hardening, closes transport/identity slice of Blocker B2; B2 remains `OPEN` until `SH04`).
- **Base:** `repo-controller-app main @ 26b7d8e0298b95a8fa07d2c6145eadeac18b0dff` (`SH01` merged, `9/9` root code repos `dirty = 0`).
- **Target Branch / Worktree / Build:**
  - Branch: `r3/ai-teach-01-sh02-restricted-endpoint`
  - Worktree: `debug_output/AI-TEACH-01/sh02-controller-wt`
  - Build tree: `debug_output/AI-TEACH-01/sh02-build` (VS 2022 x64 MSVC Release `/W4 /WX`, vcpkg, `reloc_u1_consolidated`)
- **Files Allowed (EXACTLY 5 files):**
  1. `[NEW] repo-controller-app/include/robotcontroller/ipc/TeachingRestrictedEndpoint.hpp` (`< 100 L`, target `<= 95 L`)
  2. `[NEW] repo-controller-app/src/ipc/TeachingPeerIdentity.cpp` (`<= 350 L`)
  3. `[NEW] repo-controller-app/src/ipc/TeachingRestrictedEndpoint.cpp` (`<= 350 L`)
  4. `[MODIFY] repo-controller-app/CMakeLists.txt` (`+3/-0` Win32 `advapi32` link)
  5. `[NEW] repo-controller-app/tests/test_teaching_transport_identity.cpp` (4-group `R3` suite: Unit, Property >= 200, Fuzz >= 10,000, Timing)
- **Diff Budget (`D3-A`):** Product/build diff (4 files) `<= 600 L << 800 L`; test file sized cleanly (`~380–450 L`, zero weakening).
- **Scope OUT:** `SH03` (`IpcEnvelope.hpp`, `IpcDispatcher.cpp`, `TeachingIngressPolicy.cpp`), `SH04` (`ControllerDaemonHost.*`, `robotcontroller_daemon_main.cpp`), `ControlAuthorityManager.{hpp,cpp}`, `ZmqIpcServer.*`, `SafetyShield`, `RtCycle`, 8 sibling repos, 9 protected files.
- **Immutable Invariants:** `0` changes to 9 protected files, `0` deletions, `0` remote pushes, `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `0` real LLM connections, **HOLD merge into root `main` pending Human Safety Review (`R3 Simulation`)**.

## 2. Locked Decisions & Phase 1 Security Safeguards (`B01–B05`)
- **`D1-A` (Wire Framing):** 4-byte LE `uint32_t` length (`1..65536 = IpcDispatcher::kMaxMessageBytes`) via unsigned shifts + strict UTF-8 payload (`MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, ...)` on Win32, RFC 3629 on POSIX, zero raw NUL). Reject invalid length BEFORE allocating payload buffer; wipe request/response/session buffers via `RoleAuthStore::WipeString` before clear/shrink/destruct.
- **`D2-A` + `B01–B05` (Win32 Named Pipe & Kernel Peer Auth):**
  - Default pipe `\\.\pipe\GRC.Teaching.Proposal.v1` (+ optional `[A-Za-z0-9-]` `<= 32` chars `instance_suffix`; never arbitrary pipe path).
  - Exact pipe flags: `PIPE_ACCESS_DUPLEX | FILE_FLAG_FIRST_PIPE_INSTANCE | FILE_FLAG_OVERLAPPED`, `PIPE_TYPE_BYTE | PIPE_READMODE_BYTE | PIPE_WAIT | PIPE_REJECT_REMOTE_CLIENTS`, `nMaxInstances = 1`, `bInheritHandle = FALSE`. Single pipe `HANDLE` per `Start()->Stop()`, reused via `DisconnectNamedPipe` + `ConnectNamedPipe` (closes name-squatting gap).
  - `B01`: `ImpersonateNamedPipeClient` strictly AFTER first successful `ReadFile` (4-byte prefix validated in `[1, 65536]`) and re-validated on fragmented reads.
  - `B02`: Positive canonical SID validation (`S-1-5-21-A-B-C-RID`, `RID >= 1000`, `ConvertStringSidToSidW` + `IsValidSid` + round-trip `ConvertSidToStringSidW` + `LookupAccountSidW == SidTypeUser` + `!EqualSid(teaching_sid, controller_owner_sid)`). Protected explicit DACL `O:<OWNER>D:P(A;;FA;;;<OWNER>)(A;;0x00120083;;;<TEACH>)` (zero `GW`/`GA`/`FILE_CREATE_PIPE_INSTANCE`/`WRITE_DAC`/`WRITE_OWNER`/`DELETE`), verified post-parse (`IsValidSecurityDescriptor`, `SE_DACL_PROTECTED`, `DaclPresent`, `pDacl != nullptr`, `IsValidAcl`, 2 ACEs, exact masks & SIDs).
  - `B03`: Minimal impersonation window: confirm no pre-existing thread impersonation -> `ImpersonateNamedPipeClient` -> RAII `RevertGuard` -> `OpenThreadToken(GetCurrentThread(), TOKEN_QUERY, TRUE, &token)` ONLY -> checked `RevertToSelf` (fail-fast process on `RevertToSelf` failure; flagged for R3 Human Safety Review). Outside impersonation verify `TokenImpersonationLevel == SecurityIdentification`, aligned `TokenUser + EqualSid`, `TokenStatistics.AuthenticationId`, `TokenSessionId`.
  - `B04`: Single-owner state machine, one outstanding `OVERLAPPED`, bounded `steady_clock` frame/idle deadlines, persistent request/response session (no post-write disconnect, no blocking `FlushFileBuffers`), `RequestStop()` + `CancelIoEx(pipe, &ov)` + terminal drain (`FAULT` retains ownership if drain exceeds grace period).
  - `B05`: Bind `TokenUser + EqualSid`, `TokenStatistics.AuthenticationId`, `GetNamedPipeClientProcessId != 0`, `GetNamedPipeClientSessionId == TokenSessionId == expected_windows_session_id` (default `0`, configurable). Server-generated 32-hex CSPRNG `session_id` via `ControlAuthorityManager::GenerateCsprngTokenHex32`; hardcoded `AuthorityClientKind::TEACHING_PROPOSAL_ONLY (6)`. Non-Windows `#else` fail-closed.
- **`D4-A` (Zero-Bypass Production & Honest Fixture Gate):**
  - Production `TeachingRestrictedEndpoint::Start()` enforces 100% strict distinct-account separation (`!EqualSid(teaching_sid, owner_sid)`) with **zero production bypass**.
  - `test_teaching_transport_identity` exercises full Unit, Property (`>= 256` sessions), Fuzz (`10,000` deterministic mutations with `cov[] > 0`), Timing (`50,000` samples/path, `p50 < 10 µs`, `p99 < 50 µs`), real Win32 kernel `ERROR_CANNOT_IMPERSONATE` + `SecurityIdentification` vs `SecurityAnonymous` + SDDL/DACL ACE inspection, and optional live 2-account mode via non-secret `GRC_SH02_TEACHING_SID`.
  - Without a pre-provisioned 2-account / 2-host Windows fixture today, live positive cross-principal E2E and remote SMB rejection are explicitly tracked as `PENDING_TWO_ACCOUNT_WIN_FIXTURE` and `PENDING_REMOTE_SMB_FIXTURE`.

## 3. Verification & Review Plan
1. MSVC 2022 x64 Release `/W4 /WX` build (`0W/0E`) on `sh02-build`.
2. `test_teaching_transport_identity.exe --gtest_repeat=3` + CTest `A(test_teaching_transport_identity)` + `A(test_teaching_authority)` + `AR` (`7/7`) + `./scripts/gate_local.sh --strict` (`9/9`).
3. Phase 3 Fresh Independent Adversarial Review (`GPT-6.3-Astra` `xhigh` `read-only` fresh `codex_run` + V4 `brand-spec-reviewer` + `brand-code-reviewer`), loop until `3/3 VERDICT: READY` (`0 BLOCKER / 0 MAJOR`), re-verifying after final edit.
4. Local commit ONLY on `r3/ai-teach-01-sh02-restricted-endpoint` (NO merge to root `main`).
