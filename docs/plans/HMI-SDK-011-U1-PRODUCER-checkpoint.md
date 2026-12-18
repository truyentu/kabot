# Checkpoint: `HMI-SDK-011-U1-PRODUCER` (`R2`)
Trạng thái: CONSOLIDATED_ON_MAIN (repo-hmi main @ 0df849c1)
Last updated: 2026-12-09

## 1. Hợp nhất Root `--no-ff` & Phạm vi Đã Chốt
- **Risk Tier:** `R2` (Producer SDK hardening & packaging chỉ trong `repo-hmi`; 0 chạm RT/Safety Shield/C++ core/8 sibling repos).
- **Nhánh nguồn / Worktree:** `debt/hmi-sdk-011-producer @ b9abfef2091a55ebdedbabcae575d16911939580` (`debug_output/HMI-SDK-011/hmi-sdk-011-wt`).
- **Root Merge Commit (`--no-ff` vào `repo-hmi main`):** **`0df849c1f2816354a2c3423e25b12940649d2ba3`** (`0df849c1`), parents `0ea5600b6a3e5fa64d70ee4be71d3ecb8fbdab13` + `b9abfef2091a55ebdedbabcae575d16911939580`, `0` xung đột, `DIFF_CHECK_RC = 0`, `DELETED_FILES = 0`, `POST_MERGE_DIRTY = 0`, `0` push remote, `0` xóa file, giữ nguyên `PENDING_LINUX_HW`.
- **Files Changed (`12` files, `+695/-89`, `MERGE_PROD_DIFF = 297 <= 300 L`):**
  1. `Directory.Build.props` (`+2/-2`): nâng `Version` & `PackageVersion` `0.1.0 -> 0.1.1`.
  2. `scripts/pack_hmi_sdk.ps1` (`+3/-3`): default `Version = "0.1.1"`, cập nhật `Gate2OddProbe.$Version.nupkg`.
  3. `src/RobotHmi.Protocol/IpcContractsDto.cs` (`+2/-2`): nâng trần `IsSafeText` `240 -> 1024` printable cho `last_logbook_message` (`TryReadWave8CellOpsState`) & `message` (`TryReadLogbookEntries`), vẫn fail-closed ở `> 1024` hoặc non-printable (`B25-DEBT-01` gốc SDK).
  4. `src/RobotHmi.Protocol/ZmtpIpcClient.cs` (`+91/-44`): `ZmtpConn` + `ZmtpConnSlot` tách `_sync` (frame I/O) vs `_stateSync` (O(1) pointer swap + `next.Close()` ngoài lock + `catch { }` khi cancel), `IsConnected` lock-free, `ZmtpReqClient`/`ZmtpSubClient.Disconnect()` non-blocking `< 150 ms` khi RPC/`TryReceive` dài đang bay, cắt lát `sock.Poll(<= 20 ms)` (`B25-DEBT-02` gốc SDK).
  5. `src/RobotHmi.Protocol/IpcV11Client.cs` (`+43/-14`): bảo toàn **100% chữ ký IL ABI `0.1.0`**; thêm `DefaultRequestTimeoutMs` (`volatile int`, default `1500`, `<= 0` ném `ArgumentOutOfRangeException`), 4 overload `int timeoutMs` tường minh (`GetBackwardTraceState`, `StepBackwardHoldLease`, `SetOperatingMode`, `SendJogStop`), và `_sessionGen` + `DisconnectIfSession(long gen)` chống race reconnect (`B25-DEBT-02` gốc SDK).
  6. `src/RobotHmi.MockServer/DeterministicMockCellState.cs` (`+28/-11`): áp `IsMotionBlocked()` trên `START_HOMING` & `STEP_BACKWARD_HOLD_LEASE`; `ApplyFaultScenario` xóa `_arcCmd`/`_arcOn`/`_driveRun`/`_bstepLeaseActive` + khóa `_powerLockedOff = true` trên mọi nhánh lỗi an toàn + `None`; reset `_weldIntAck`/`_overlapReady` trên job/Stop2; `COMPILE_BURST_PROGRAM` đạt parity 1:1 C++ `BurstProgramAndIoIpcModule.cpp` (`B23-DEBT-01 #1`, gốc SDK `CI-U5-DEBT-01 #2`).
  7. `src/RobotHmi.MockServer/ZmtpMockServer.cs` (`+12/-9`): local capture `cts`/`ct`/`rep`/`pub` trong `Start()` & theo dõi `_workers` chống race (`B23-DEBT-01 #2`).
  8. `src/RobotHmi.MockServer/InMemoryMockTransport.cs` (`+1/-1`): `private volatile string _schemaVersion` (`B23-DEBT-01 #3`).
  9. `src/RobotHmi.Scene3D.Core/SceneGraphAndOverlayBuilder.cs` (`+6/-2`): chống tràn `half`/`localMid` ở `±1e308` + kiểm fail-closed `<= 1e6 mm` (`B23-DEBT-01 #4a`).
  10. `src/RobotHmi.Scene3D.Core/RobotPackageAndMeshLoader.cs` (`+20/-1`): `TryNormalizeDouble` có scale + tích có hướng `double` trong `SafeFaceNormal` chống tràn ở `>= 2e19f` (`B23-DEBT-01 #4b`).
  11. `tests/RobotHmi.SdkTests/{Program.cs,HmiSdk011HardeningTests.cs}` (`+1/-0` & `+486/-0`): 6 nhóm TDD Red-Green regression tests + kiểm phản xạ 6 chữ ký IL ABI `0.1.0`, `0` xóa/nới assertion cũ.

## 2. Bằng chứng Kiểm chứng Hậu Hợp nhất trên Root (`repo-hmi main @ 0df849c1`)
- **Non-incremental Release Build (`repo-hmi/RobotHmi.sln -c Release`):** **`0 Warning(s), 0 Error(s)`** (`13.32 s`, `BUILD_RC = 0`).
- **`3x Root RobotHmi.SdkTests.exe` (nối sống daemon C++ root `repo-controller-app @ 8c20da03` & `repo-perception-ai @ ac0dc88b`):** **`3/3` ALL PASSED** (`ROOT_SDK_TESTS_3X_RC = 0`, `0` flake): `[B23-U1] Live daemon ipc/1.1 parity PASSED`, `ALL 6+1 FIXTURES` Live C# vs C++ FK parity (`0.000E+000 mm`), `[HMI-SDK-011] Hardening tests PASSED (6/6)`.
- **`Root RobotHmi.Tests.exe --b22-only`:** **`[B22_AUTONOMY_E2E_PASS]`** (`ROOT_B22_E2E_RC = 0`, `f059=0`, `d10_protected=true`).
- **`repo-hmi/scripts/pack_hmi_sdk.ps1 -OutputDir debug_output/HMI-SDK-011/nupkg_main -Version 0.1.1 -RunIsolationGate` (`ROOT_PACK_GATE_RC = 0`):**
  - `[GATE2_ZERO_PATH_SOURCE_LEAK] PASS` (4 clean v`0.1.1` `.nupkg`, `0` pdb/cs/path-leak/PInvoke/unsafe, exact DAG)
  - `[GATE2_NEGATIVE_ODD_UTF16_PROBE] PASS` (`caught odd-offset=1741 forward-slash path D:/secret_host/repo/file.cs`)
  - `[CONSUMER1_KUKA_SIM] PASS (F058_reaction_ms=2)` & `[CONSUMER2_COBOT_SIM] PASS (F058_reaction_ms=1)`
  - `[GATE1_ZERO_CORE_CHECKOUT] PASS` & `[GATE4_ANTI_FAKE_TELEMETRY_F058] PASS`
  - **4 gói `.0.1.1.nupkg` chính thức trong `debug_output/HMI-SDK-011/nupkg_main/` khớp `4/4` `<repository commit="0df849c1f2816354a2c3423e25b12940649d2ba3">`:**
    - `RobotHmi.Protocol.0.1.1.nupkg`: `176,465 B`, SHA-256 `734A5DFDE2C9A0CF4BFA7B21B9F176DC8200C1A10999E134C7B6DABB41895503`
    - `RobotHmi.MockServer.0.1.1.nupkg`: `36,606 B`, SHA-256 `592FEDB7464E3BA5594876EBA2C94C1AA8B228096563EB53304435A2E37A1754`
    - `RobotHmi.Scene3D.Core.0.1.1.nupkg`: `42,164 B`, SHA-256 `B295B9118DA83349363A0B5EF9B68CE65A70845418E48AD1CEABEFB4D7CE2967`
    - `RobotHmi.Abstractions.0.1.1.nupkg`: `16,727 B`, SHA-256 `BE8686A55E232B8A6CB66B298428A6E86E6FA2CEBFEB9D4FF462E79A33D08972`
- **`./scripts/gate_local.sh --strict` (Git Bash, Windows/MSVC Release, ưu tiên `High`):** **`LOCAL_GATE: PASS`** (`GATE_LOCAL_RC = 0`, `83.91 s`, `Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 [0.14 s]`, `repo-core-kernel: 42/42 [24.15 s]`, `repo-hardware: 8/8 [3.28 s]`; ghi nhận 2 lượt trước gặp Windows Non-RT CPU preemption dưới tải `79%` từ tiến trình ngoài `kicad-cli`, đạt PASS sạch ngay khi tải CPU hạ).
- **Dual Independent Read-Only Review (`R2`, trước commit `b9abfef2`):** Round 2 **`2/2 VERDICT: READY`** (`brand-spec-reviewer` `bb5d2957` `0/0/2` carry-over [MINOR-2 đã đóng hậu commit & hậu merge], `brand-code-reviewer` `150fa5b1` `0/0/0` in-scope; 3 mục ngoài scope ghi `DEBT.md` `HMI-SDK-011-DEBT-01`).
- **Toàn vẹn Workspace:** `9/9` root code repos `dirty = 0` (`repo-contracts 6be4158c`, `repo-hardware fb76110e`, `repo-core-kernel 23fb54ba`, `repo-controller-app 8c20da03`, `repo-perception-ai ac0dc88b`, **`repo-hmi 0df849c1`**, `repo-hmi-kuka 545c8efe`, `repo-hmi-cobot fdc2606f`, `repo-hmi-studio 671b7878`); `LEAKED_PROCS = 0`; `C:` trống `7.19 GiB`, `E:` trống `15.61 GiB`.

## 3. Khảo sát Kế tiếp & Giới hạn Bảo lưu
- Đã khảo sát chỉ-đọc (`0` sửa mã) so sánh `HMI-SDK-011-U2-CONSUMERS` (`R2`, khuyến nghị ưu tiên) vs `B24-DEBT-01` (`R3`, `MANUAL_T2` / `EXT` trên 15+ file `repo-controller-app`) và đề xuất Scope Fence chờ người dùng duyệt.
- Giữ nguyên **`PENDING_LINUX_HW`** (chưa có benchmark Linux `PREEMPT_RT` >= 60 s & GCC/`gcovr` coverage thật); `0` push remote, `0` xóa file.
