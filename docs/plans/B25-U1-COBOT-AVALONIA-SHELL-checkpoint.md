# Checkpoint: B25-U1-COBOT-AVALONIA-SHELL

- **Task ID:** `B25-U1-COBOT-AVALONIA-SHELL` (`R2`)
- **Repo / Branch:** `repo-hmi-cobot` / `b25/cobot-avalonia-shell` (hợp nhất `--no-ff` qua chuỗi dual-review fix `b25/cobot-dual-review-fix-r3` vào `main` @ `f1d363b78a29f7d6735c657d8bbb63241eff1755`)
- **Commits:**
  - `B25-U0` (`main` init): `7f02706edbf3f4d4e6b6f6c35f0452dd9a30e1de` (`PROD_DIFF_SRC=0`)
  - `B25-U1`: `da30a43604cee395da057bbe78702d0ba4897510` (`PROD_DIFF_SRC=680 <= 800`)
  - Dual-review hardening on U1 files (`AvaloniaOpenGlViewportAdapter.cs`, `CobotShellHost.cs`, `OmniCoreMainWindow.cs`): `7f6dfaf7` (`424`), `852d585f` (`519`), `ded0a810` (`194`), `592e581c` (`647`), `771d8aae` (`303`), `80d08eb2` (`773`), `2b1b93da` (`468`), `23ac2863` (`43`) -> merged `--no-ff` `main` @ `f1d363b78a29f7d6735c657d8bbb63241eff1755`
- **Worktree (preserved):** `debug_output/B25-COBOT-STUDIO-AVALONIA-V4/cobot-u1-shell-wt`

## Delivered
- Standalone `.NET 8` Avalonia (`11.2.5`, `net8.0`) solution `RobotHmi.Cobot.sln` with self-contained `./local-sdk-feed/*.nupkg` (`4/4` v`0.1.0` SHA-256 verified), `nuget.config` (`packageSourceMapping` locking `RobotHmi.*` to `./local-sdk-feed`), and deterministic `Directory.Build.props` (`PathMap=/cobot/`, `DebugType=none`, `EmbedAllSources=false`, `AllowUnsafeBlocks=false`, `TreatWarningsAsErrors=true`).
- `AvaloniaOpenGlViewportAdapter : OpenGlControlBase, IScene3DViewportAdapter` using managed `GlInterface` (CPU MVP matrix via `System.Numerics.Matrix4x4` + pinned `GCHandle` buffer upload, `0` P/Invoke, `0` `unsafe`, headless projection & raycast fallback).
- `CobotShellHost : IShellHost` + `OmniCoreMainWindow` (ABB OmniCore App Launcher tiles `>= 56x56 px`, F058 safety banner with honest `[SIM]` / `[HW — CiA-402]` badge).

## Verification
- `dotnet build` default + `win-x64` + `linux-x64` (`-p:TreatWarningsAsErrors=true`): **`0 Warning(s) / 0 Error(s)`**.
- `Avalonia.Headless.XUnit` (`CobotShellAndViewportTests` + full non-E2E suite): **`40/40` PASS**; `RobotHmi.Cobot.exe --headless-smoke` exit `0`.
- Dual Independent Read-Only Review Round-4 (`brand-spec-reviewer` `9b1782a7` & `brand-code-reviewer` `8728f3d2`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR`).
- Post-merge verified directly on `repo-hmi-cobot main @ f1d363b78a29f7d6735c657d8bbb63241eff1755`.
