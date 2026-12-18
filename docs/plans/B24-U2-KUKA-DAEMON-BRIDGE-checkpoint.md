# Checkpoint: B24-U2-KUKA-DAEMON-BRIDGE (`B24-U2A` + `B24-U2B` + `B24-R3-FIX1/FIX2/FIX3`)

- **Task IDs:** `B24-U2A-KUKA-FOUNDATION-ADAPTER` (`R3`), `B24-U2B-KUKA-SIMOP-TRANSLATOR-EXT` (`R3`), và các bản vá sau soát chéo độc lập `B24-R3-FIX1` (`R3`), `B24-R3-FIX2` (`R3`), `B24-R3-FIX3` (`R3`)
- **Last updated:** 2026-12-03
- **Repo độc lập:** `e:\DEV_CONTEXT_PROJECTs\generic_robot_control\repo-hmi-kuka`
- **Chuỗi Commit đã xác minh (từng unit đều `PROD_DIFF <= 800`):**
  - `B24-U2A` (`b24/kuka-foundation-adapter`): `8fa023684911f43b4e15cf879ad3ff7f68097169` (`PROD_DIFF = 762 <= 800`, worktree `u2a-kuka-foundation-adapter-wt`)
  - `B24-U2B` (`b24/kuka-simop-translator-ext`): `91def45d35efe7d854dbffbedbfc3fab8b5a3049` (`PROD_DIFF = 372 <= 800`, worktree `u2b-kuka-simop-translator-ext-wt`)
  - `B24-R3-FIX1` (`b24/kuka-r3-fix1-adapter-safety`): `adb2cd4543630b51d789c585d5af2d1c994a45ce` (`PROD_DIFF = 786 <= 800`, worktree `r3-fix1-adapter-safety-wt`)
  - `B24-R3-FIX2` (`b24/kuka-r3-fix2-3d-shell-tests`): `e9a53fd441735c8dbd6e267061e28cd11fce8669` (`PROD_DIFF = 441 <= 800`, worktree `r3-fix2-3d-shell-tests-wt`)
  - `B24-R3-FIX3` (`b24/kuka-r3-fix3-spec-parity`): `3d64c70d92b9090ad67e02c95c8e029e19d9dca0` (`PROD_DIFF = 179 <= 800`, worktree `r3-fix3-spec-parity-wt`)
- **Merge hợp nhất `repo-hmi-kuka main`:** `545c8efe9f5efe672bcb313504bbc9f07f962eb1` (`dirty = 0`)

## Những gì đã hoàn thành
1. **Gỡ 3 khóa cứng Foundation (`HmiSessionContext`, `HmiSimRuntimeClient`, `KukaBackendAndAxisProjection`, `ServiceWorkspaceViewModel`):**
   - Khóa 1: thay `DriverName != "FirmwareSimulator"` bằng kiểm `ipc_schema_major == 1` & đối chiếu nhất quán `driver_name`/`backend_kind ∈ {"sim", "cia402_hw"}`, gắn nhãn trung thực `[SIM]` vs `[HW — CiA-402]` (sticky `_detectedCia402Hw` trên `Cia402Armed || Cia402FaultLatched`, cấm gắn nhầm `[SIM]`).
   - Khóa 2: mở đủ 4 chế độ `("T1" | "T2" | "AUT" | "AUT_EXT")` trên `HmiSimRuntimeClient` và bộ dịch.
   - Khóa 3: hỗ trợ N-DOF `joints.Length ∈ [3, 11]` + `joint_kind_mask11` (`HmiUnits` `rad->deg`/`m->mm`, cấm bịa `[0,0,0,0,0,0]`) và chiếu `ProjectKuka8DisplayView()` hiển thị `"—"` cho ô chưa cấu hình cả ở topbar lẫn `AxisRows` (`F059 = 0`).
2. **Triển khai `GenericDaemonIpcAdapter : UnsupportedLegacyIpcBase` (`ipc/1.1` + F058 `<= 250 ms`):**
   - Tách khóa `_stateLock` (non-blocking, bao trọn `_bannerGuard.Evaluate`/`EvaluateDisconnectEvent` & `_pumpTask`) khỏi `_ioLock` (thứ tự nghiêm ngặt `_ioLock -> _stateLock`, zero AB-BA deadlock).
   - Kẹp `_pollTimeoutMs <= 250 ms`, thêm vòng bơm `SubPumpLoopAsync` 25 Hz (`TryPollPubEvent` + watchdog F058 `fromPump: true`, giữ kết nối khi `StaleTelemetry` đồng thời khóa `MotionLocked = true` + bắn `JOG_STOP`, và cắt socket tức thì khi `Disconnected || !_client.IsConnected`), áp trần freshness `250 ms` ở `HmiSessionContext`/`HmiSimRuntimeClient`, và re-evaluate `_bannerGuard` sau khi daemon xác nhận `JOG_STOP`.
   - Sinh `_sourceSession` mới mỗi lần `ConnectAsync`, reset sạch state/token, phân tách lỗi transport (`IOException`/`SocketException`/`TimeoutException`/`EndOfStreamException`/`ObjectDisposedException` -> `null` outcome UNKNOWN, không giả `HmiDefinitiveRejection`).
   - Phối hợp focus cấp ứng dụng giữa `HmiShellView` và `SimToolsView` (mất focus ra ngoài lập tức hạ focus + release deadman + `JOG_STOP`), khóa fail-closed `#BSTEP` (`BWD_STEP` & `BackwardStepAsync`) đòi đủ `IsConnected && !MotionLocked && ManualT1 && WindowHasFocus && DeadmanHeld && IsArcOff`.
3. **Triển khai `HmiSimOpTranslator` & `HmiSimOpTranslator.Extended` (Nhóm A, B1–B4, C):**
   - Xóa hoàn toàn mọi passcode hardcode khỏi production; atomic pre-validation cho `SET_MODE`/`CONTEXT`; sửa dứt điểm F059 speed override (`1% -> 0.01`); dùng `IsSafeId` chống path traversal; chuẩn hóa `RUNMODE` (`#GO`/`#MSTEP`/`#ISTEP`), `WELD_WEAVE_*` (`WeldCoreSimClient.ToWeavePayload`), `PRO_IP_READ` (`CallerStackViewModel`), `INTERRUPTS_READ` (`InterruptMonitorViewModel`), `SUBMIT_MGR_SYNC`, `SELECT` SHA-256 thật, `AUT_EXT_HANDSHAKE_SIM` cô lập UI (`motion_dispatched=false`), chặn tuyệt đối các lệnh `OVERRIDE_SAFETY`/`BYPASS_*`/`FORCE_ESTOP_*`/`CLEAR_SHIELD_*`/`WELD_INJECT_RUNTIME_FAULT`.

## Bằng chứng R3 4 nhóm & Soát chéo Độc lập
- **Unit + Property + Fuzz (`10,500` payload lỗi + `NaN`/`Infinity`/`1e400`) + Timing (`50` lượt F058 `<= 250 ms`):** `KukaBridgeR3SafetyTests` + `KukaFoundationAndAdapterTests` + `R3Fix3_*` **100% PASS** trong bộ **`1003/1003`** isolated Gate 1 và **`22/22`** Gate 4 trên `repo-hmi-kuka main @ 545c8efe`.
- **Dual Independent Read-Only Review Round-3 trên commit cuối `3d64c70d`:**
  - `brand-spec-reviewer` (`523a3bc4-ff42-4bcc-ad3b-56e6e6a26578`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 2 MINOR` phi-chặn).
  - `brand-code-reviewer` (`e4163ffb-9f8e-430a-80e7-039fd0b94294`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 0 MINOR mới`).
- **Cổng R3 còn chờ:** **Human Safety Review (`R3`) sign-off** cho 5 commit `R3` (`8fa02368`, `91def45d`, `adb2cd45`, `e9a53fd4`, `3d64c70d`) và merge hợp nhất `repo-hmi-kuka main` (`545c8efe`); giữ `PENDING_LINUX_HW`, cấm push remote, cấm chạy phần cứng thật.
