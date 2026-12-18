# Execution Plan — `AI-TEACH-01-SH01`

- **Trạng thái:** `COMPLETED_AND_CONSOLIDATED_MAIN` (`R3 Simulation` Human Safety Review signed off `2026-12-15`, `--no-ff` merged vào root `repo-controller-app main @ 26b7d8e` từ `1f8d332`, `TREE_EQUAL = True`, `3/3` Round-2 `VERDICT: READY`)
- **Last updated:** 2026-12-14
- **Phase 1 Tag:** `GPT-6.3-Astra | phase=plan | effort=xhigh | sandbox=read-only | thread=01a2756c`
- **Target Repo / Base:** `repo-controller-app` (`main @ 2da6f198a97c22b28b1b6db52c97461a7766b912`, `dirty = 0`)
- **Feature Branch / Worktree:** `r3/ai-teach-01-sh01-authority` @ `debug_output/AI-TEACH-01/sh01-controller-wt`
- **Blocker Scope:** Opening `R3` unit of **Blocker B2 (Authority & Strict Mastership)** — Part 1 §1.b.1–1.b.4 & Part 2 §4.6 (`SH02–SH04` remain `OPEN` for OS transport ACL, trusted ingress binding, and daemon boot policy; real LLM remains strictly forbidden).

## Locked Decisions & Scope Fence
- **D1-A:** Any resolved `TEACHING_PROPOSAL_ONLY` request carrying a non-empty `mastership_token` (top-level or payload) is rejected fail-closed with `CONTROL_AUTHORITY_DENIED` (`teaching_mastership_token_forbidden`) even on the 8 allowlisted Teaching RPCs, taking precedence over `studio-` prefix mismatch once a valid teaching identity is resolved.
- **D2-A:** Keep `AuthorityCommandClass` (`0..6`) unchanged; add standalone `bool IsTeachingProposalAllowedCommand(const std::string& type) noexcept;` for exact case-sensitive matching of the 8 allowlisted Teaching RPCs (`GET_TEACHING_CAPABILITIES`, `GET_TEACHING_WORLD`, `GET_TEACHING_SKILL_CATALOG`, `CREATE_TEACHING_OPERATION`, `VALIDATE_TEACHING_OPERATION`, `PREVIEW_TEACHING_OPERATION`, `GET_TEACHING_OPERATION_STATE`, `GET_TEACHING_PREVIEW_ARTIFACT`).
- **Files Allowed (`3 <= 5`, `0` edits to `CMakeLists.txt` or any other file):**
  1. `[MODIFY] include/robotcontroller/ipc/ControlAuthorityManager.hpp` (`<= 99 L < 100 L`)
  2. `[MODIFY] src/ipc/ControlAuthorityManager.cpp` (`<= 500 L`)
  3. `[NEW] tests/test_teaching_authority.cpp` (4-group `R3` test suite: Unit, Property >= 600 transitions, Fuzz >= 10,000 mutations, Timing 50,000 samples `p50 < 10 us, p99 < 50 us`)
- **Total Staged Diff Ceiling:** `<= 800 L` (product + test), 100% CRLF, `git diff --cached --check` clean.
- **Scope OUT:** `SH02–SH04`, `CF09–CF11`, `ZmqIpcServer.cpp` (`KABOT-CONTROL-AUTH-U1-DEBT-02`), `IpcEnvelope.hpp`, `IpcDispatcher.cpp`, `SafetyShield`, `RtCycle`, 8 sibling repos, 9 protected files, real LLM connections, root `main` merge before Human Safety Review, remote push.

## Precedence Invariant (`IpcDispatcher` + `ControlAuthorityManager`)
1. `HandleRawRequest`: `CheckMastershipExpiry` & `ParseRequestEnvelope` (`ParseOptionalClientIdentity` skips 6 `EMERGENCY_STOP` commands).
2. `DispatchEnvelope`: `FORBIDDEN_SAFETY_OVERRIDE` (preserving `ACKNOWLEDGE_SAFETY_FAULT` exception; still denied to teaching by authority).
3. `PreCheckAndHandle`:
   - `CheckAndExpireLease`
   - `IsEmergencyStopCommand` -> continue (`false`) unconditionally
   - `req.identity_metadata_invalid` -> `INVALID_ENVELOPE` (`invalid_client_identity_metadata`)
   - `ResolveRequestIdentity`: top-level/payload validation & conflict check -> bounded `ParseClientKindStr` (empty -> `UNSPECIFIED_LEGACY`, literal `"UNSPECIFIED_LEGACY"` rejected) -> `D1-A` (`TEACHING_PROPOSAL_ONLY` + non-empty `token` -> `teaching_mastership_token_forbidden`) -> `studio-` prefix rejects `HMI_*` and `TEACHING_PROPOSAL_ONLY` (`studio_correlation_kind_mismatch`)
   - `id.kind == TEACHING_PROPOSAL_ONLY` (inserted **before** `GET_CONTROL_AUTHORITY_STATE`, `ACQUIRE/RENEW/RELEASE`, Studio/Diag, and compat fallback): allow only exact 8 Teaching RPCs (`return false`), deny everything else with `CONTROL_AUTHORITY_DENIED` (`teaching_command_not_allowed`)
   - Existing authority queries, mastership lifecycle, Studio/Diag, strict/compat policies unchanged.

## Verification & Exit Gates
- Configure & build dedicated worktree build (`debug_output/AI-TEACH-01/sh01-build`, VS 2022 x64 Release `/W4 /WX`, `0W/0E`).
- `A(test_teaching_authority)` (CTest `TIMEOUT 60` + `--gtest_repeat=3`, 4 groups PASS, `p50 < 10 us, p99 < 50 us`).
- `AR`: 7/7 existing controller regression suites PASS (`TIMEOUT 60`).
- `G`: `./scripts/gate_local.sh --strict` `LOCAL_GATE: PASS (9/9)`.
- Phase 3: Fresh `GPT-6.3-Astra` (`xhigh`, `read-only`) adversarial review loop (up to 3 rounds, `0 BLOCKER / 0 MAJOR`) + V4 dual read-only review (`brand-spec-reviewer` + `brand-code-reviewer`), re-verify after final fix.
- Local commit ONLY on `r3/ai-teach-01-sh01-authority`; hold root `main` merge pending Owner Human Safety Review (`R3 Simulation`).
- Keep `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `0` real LLM connections.
