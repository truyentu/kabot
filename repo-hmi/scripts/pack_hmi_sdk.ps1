param(
    [Parameter(Mandatory = $true)][string]$OutputDir,
    [string]$Version = "0.1.6",
    [switch]$RunIsolationGate
)
$ErrorActionPreference = "Stop"
$RepoHmiRoot = Split-Path -Parent $PSScriptRoot
New-Item -ItemType Directory -Force -Path $OutputDir | Out-Null
$FullOutDir = (Resolve-Path $OutputDir).Path

$AvaloniaPinnedVersion = "11.2.5"
$coreForbiddenRefs = @("PresentationFramework", "PresentationCore", "WindowsBase", "System.Windows.Forms", "Avalonia", "NetMQ")
$avaloniaForbiddenRefs = @("PresentationFramework", "PresentationCore", "WindowsBase", "System.Windows.Forms", "NetMQ", "RobotHmi.MockServer", "Avalonia.Desktop", "Avalonia.Win32", "Avalonia.X11", "Avalonia.Native", "Avalonia.FreeDesktop")

$SdkProjects = @(
    @{ Id = "RobotHmi.Protocol";         Path = "src/RobotHmi.Protocol/RobotHmi.Protocol.csproj";                 Deps = @{}; Forbidden = $coreForbiddenRefs },
    @{ Id = "RobotHmi.Scene3D.Core";     Path = "src/RobotHmi.Scene3D.Core/RobotHmi.Scene3D.Core.csproj";         Deps = @{}; Forbidden = $coreForbiddenRefs },
    @{ Id = "RobotHmi.MockServer";       Path = "src/RobotHmi.MockServer/RobotHmi.MockServer.csproj";             Deps = @{ "RobotHmi.Protocol" = $Version }; Forbidden = $coreForbiddenRefs },
    @{ Id = "RobotHmi.Abstractions";     Path = "src/RobotHmi.Abstractions/RobotHmi.Abstractions.csproj";         Deps = @{ "RobotHmi.Protocol" = $Version; "RobotHmi.Scene3D.Core" = $Version }; Forbidden = $coreForbiddenRefs },
    @{ Id = "RobotHmi.Scene3D.Avalonia"; Path = "src/RobotHmi.Scene3D.Avalonia/RobotHmi.Scene3D.Avalonia.csproj"; Deps = @{ "RobotHmi.Protocol" = $Version; "RobotHmi.Scene3D.Core" = $Version; "RobotHmi.Abstractions" = $Version; "Avalonia" = $AvaloniaPinnedVersion }; Forbidden = $avaloniaForbiddenRefs }
)

Write-Host "[PACK] Building & packing 5 HMI SDK v$Version packages (4 core + 1 Avalonia) to $FullOutDir ..."
foreach ($pkg in $SdkProjects) {
    $proj = Join-Path $RepoHmiRoot $pkg.Path
    & dotnet pack $proj -c Release --nologo -nr:false /p:Version=$Version /p:PackageVersion=$Version /p:IncludeSymbols=false /p:DebugType=none /p:DebugSymbols=false -o $FullOutDir
    if ($LASTEXITCODE -ne 0) { throw "dotnet pack failed for $($pkg.Id)" }
}

# === GATE 2: ZeroPathAndSourceLeakGate + Clean .nuspec DAG ===
Write-Host "[GATE2] Inspecting .nupkg archives, .nuspec DAG, path leaks, and PE metadata..."
Add-Type -AssemblyName System.IO.Compression.FileSystem
$forbiddenAppPkg = Get-ChildItem -LiteralPath $FullOutDir -Filter "RobotHmi.App*.nupkg"
if ($forbiddenAppPkg.Count -gt 0) { throw "GATE2 FAIL: RobotHmi.App must NOT be packed!" }
$forbiddenSnupkg = Get-ChildItem -LiteralPath $FullOutDir -Filter "*.snupkg"
if ($forbiddenSnupkg.Count -gt 0) { throw "GATE2 FAIL: .snupkg symbol packages must NOT be produced!" }

$leakPatterns = @(
    "DEV_CONTEXT_PROJECTs", "generic_robot_control", "u4-abstractions-pack-e2e-wt", "hmi-u1b-wt", "hmi-u3a-wt", "KABOT-IPC-CAPS-U3", "KABOT-CONTROL-AUTH-U2", "hmi-wt",
    "debug_output", "C:\Users\", "E:\DEV_", $RepoHmiRoot, "\Users\$env:USERNAME"
) | Where-Object { -not [string]::IsNullOrWhiteSpace($_) } | Select-Object -Unique

function Test-NupkgGate2 {
    param([string]$NupkgPath, [string]$PkgId, [string]$ExpectedVersion, [hashtable]$ExpectedDeps, [string[]]$ForbiddenAssemblyRefs, [bool]$VerifyNuspec = $true)
    if (-not (Test-Path -LiteralPath $NupkgPath)) { throw "GATE2 FAIL: Missing expected package $NupkgPath" }
    $winPathRx = '(?<![A-Za-z0-9_])[A-Za-z]:[\\/][^\x00-\x1F"<>|]{2,}'
    $unixPathRx = '(?<![A-Za-z0-9_])/(Users|home)/[^\x00-\x1F"<>|]{2,}'
    $zip = [System.IO.Compression.ZipFile]::OpenRead($NupkgPath)
    try {
        $dllEntries = @()
        $nuspecEntry = $null
        foreach ($e in $zip.Entries) {
            $ext = [System.IO.Path]::GetExtension($e.FullName).ToLowerInvariant()
            if ($ext -in @(".pdb", ".cs", ".cpp", ".hpp", ".h", ".c", ".so", ".lib")) {
                throw "GATE2 FAIL: Forbidden artifact '$($e.FullName)' in $PkgId.$ExpectedVersion.nupkg"
            }
            if ($ext -eq ".nuspec") { $nuspecEntry = $e }
            elseif ($ext -eq ".dll") { $dllEntries += $e }
        }
        if ($VerifyNuspec) {
            if ($null -eq $nuspecEntry) { throw "GATE2 FAIL: Missing .nuspec in $PkgId" }
            if ($dllEntries.Count -ne 1 -or $dllEntries[0].FullName -ne "lib/net8.0/$PkgId.dll") {
                throw "GATE2 FAIL: Unexpected DLL set in ${PkgId}: $($dllEntries.FullName -join ', ')"
            }
            $sr = New-Object System.IO.StreamReader($nuspecEntry.Open())
            [xml]$nuspec = $sr.ReadToEnd()
            $sr.Dispose()
            $nsMgr = New-Object System.Xml.XmlNamespaceManager($nuspec.NameTable)
            $nsMgr.AddNamespace("n", $nuspec.DocumentElement.NamespaceURI)
            $depNodes = $nuspec.SelectNodes("//n:dependencies//n:dependency", $nsMgr)
            $actualDeps = @{}
            foreach ($dn in $depNodes) {
                $did = $dn.GetAttribute("id"); $dver = $dn.GetAttribute("version")
                if (-not $ExpectedDeps.ContainsKey($did)) { throw "GATE2 FAIL: Unexpected dependency '$did' ($dver) in $PkgId" }
                if ($dver -ne $ExpectedDeps[$did]) { throw "GATE2 FAIL: Dependency '$did' in $PkgId has version '$dver' != '$($ExpectedDeps[$did])'" }
                $actualDeps[$did] = $dver
            }
            $expSorted = ($ExpectedDeps.Keys | Sort-Object) -join ","
            $actSorted = ($actualDeps.Keys | Sort-Object) -join ","
            if ($expSorted -ne $actSorted) { throw "GATE2 FAIL: $PkgId .nuspec deps '$actSorted' != expected '$expSorted'" }
        }

        # Read EVERY entry in the .nupkg (ASCII + UTF-16LE at BOTH offset 0 and odd offset 1 for #US strings after >=64-char literals)
        foreach ($e in $zip.Entries) {
            $ems = New-Object System.IO.MemoryStream
            $es = $e.Open(); $es.CopyTo($ems); $es.Dispose()
            $eb = $ems.ToArray(); $ems.Dispose()
            $views = @([System.Text.Encoding]::ASCII.GetString($eb), [System.Text.Encoding]::Unicode.GetString($eb))
            if ($eb.Length -gt 1) { $views += [System.Text.Encoding]::Unicode.GetString($eb, 1, $eb.Length - 1) }
            foreach ($v in $views) {
                foreach ($pat in $leakPatterns) {
                    if ($v.IndexOf($pat, [System.StringComparison]::OrdinalIgnoreCase) -ge 0) {
                        throw "GATE2 FAIL: Host path/user leak '$pat' detected in ${PkgId}::$($e.FullName)"
                    }
                }
                if ([regex]::IsMatch($v, $winPathRx) -or [regex]::IsMatch($v, $unixPathRx)) {
                    throw "GATE2 FAIL: Absolute host path pattern detected in ${PkgId}::$($e.FullName)"
                }
            }
        }

        # Scan DLL PE metadata for P/Invoke, InternalCall, Unmanaged, unsafe, forbidden UI/NetMQ refs
        foreach ($dllE in $dllEntries) {
            $ms = New-Object System.IO.MemoryStream
            $s = $dllE.Open(); $s.CopyTo($ms); $s.Dispose()
            $ms.Position = 0
            $pe = New-Object System.Reflection.PortableExecutable.PEReader($ms)
            try {
                $mr = [System.Reflection.Metadata.PEReaderExtensions]::GetMetadataReader($pe)
                foreach ($mh in $mr.MethodDefinitions) {
                    $md = $mr.GetMethodDefinition($mh)
                    if (($md.Attributes -band [System.Reflection.MethodAttributes]::PinvokeImpl) -ne 0) { throw "GATE2 FAIL: P/Invoke method found in $PkgId.dll" }
                    if (($md.ImplAttributes -band [System.Reflection.MethodImplAttributes]::InternalCall) -ne 0) { throw "GATE2 FAIL: InternalCall method found in $PkgId.dll" }
                    if (($md.ImplAttributes -band [System.Reflection.MethodImplAttributes]::Unmanaged) -ne 0) { throw "GATE2 FAIL: Unmanaged method found in $PkgId.dll" }
                }
                foreach ($trh in $mr.TypeReferences) {
                    $tn = $mr.GetString($mr.GetTypeReference($trh).Name)
                    if ($tn -in @("DllImportAttribute", "LibraryImportAttribute", "UnverifiableCodeAttribute", "UnmanagedCallersOnlyAttribute", "NativeLibrary")) {
                        throw "GATE2 FAIL: Forbidden native/unsafe attribute '$tn' in $PkgId.dll"
                    }
                }
                foreach ($arh in $mr.AssemblyReferences) {
                    $an = $mr.GetString($mr.GetAssemblyReference($arh).Name)
                    foreach ($forb in $ForbiddenAssemblyRefs) {
                        if ($an.StartsWith($forb, [System.StringComparison]::OrdinalIgnoreCase)) { throw "GATE2 FAIL: Forbidden assembly ref '$an' in $PkgId.dll" }
                    }
                }
            } finally { $pe.Dispose(); $ms.Dispose() }
        }
    } finally { $zip.Dispose() }
}

foreach ($pkg in $SdkProjects) {
    Test-NupkgGate2 -NupkgPath (Join-Path $FullOutDir "$($pkg.Id).$Version.nupkg") -PkgId $pkg.Id -ExpectedVersion $Version -ExpectedDeps $pkg.Deps -ForbiddenAssemblyRefs $pkg.Forbidden -VerifyNuspec $true
}
Write-Host "[GATE2_ZERO_PATH_SOURCE_LEAK] PASS (5 clean v$Version .nupkg: 4 core 0-Avalonia + 1 Scene3D.Avalonia, 0 pdb/cs/path-leak/PInvoke/unsafe, exact DAG)"
Write-Host "[GATE3_CROSS_UI_ISOLATION] SDK_PREREQ_PASS | CROSS_REPO_2UI=DEFER_TO_KUKA_AND_COBOT"

if (-not $RunIsolationGate) { exit 0 }

# === GATE 1 (ZeroCoreCheckoutGate) & GATE 4 (AntiFakeTelemetryGate F058) ===
$isoRoot = Join-Path ([System.IO.Path]::GetTempPath()) ("robothmi_iso_gate_" + [guid]::NewGuid().ToString("N"))
New-Item -ItemType Directory -Force -Path $isoRoot | Out-Null
try {
    $pkgCache = Join-Path $isoRoot "pkgcache"
    $nugetCfg = @"
<?xml version="1.0" encoding="utf-8"?>
<configuration>
  <packageSources>
    <clear />
    <add key="local-hmi-sdk" value="$FullOutDir" />
  </packageSources>
  <config>
    <add key="globalPackagesFolder" value="$pkgCache" />
  </config>
</configuration>
"@
    Set-Content -LiteralPath (Join-Path $isoRoot "nuget.config") -Value $nugetCfg -Encoding UTF8

    $commonCsproj = @"
<Project Sdk="Microsoft.NET.Sdk">
  <PropertyGroup>
    <OutputType>Exe</OutputType>
    <TargetFramework>net8.0</TargetFramework>
    <ImplicitUsings>enable</ImplicitUsings>
    <Nullable>enable</Nullable>
    <TreatWarningsAsErrors>true</TreatWarningsAsErrors>
  </PropertyGroup>
  <ItemGroup>
    <PackageReference Include="RobotHmi.Protocol" Version="$Version" />
    <PackageReference Include="RobotHmi.Scene3D.Core" Version="$Version" />
    <PackageReference Include="RobotHmi.Abstractions" Version="$Version" />
    <PackageReference Include="RobotHmi.MockServer" Version="$Version" />
  </ItemGroup>
</Project>
"@

    # Consumer 1: Simulated KUKA/WPF-style UI consumer (TCP ZmtpMockServer + ITechPack + IScene3DViewportAdapter + Gate 4 F058)
    $c1Dir = Join-Path $isoRoot "ConsumerUiKukaSim"
    New-Item -ItemType Directory -Force -Path $c1Dir | Out-Null
    Set-Content -LiteralPath (Join-Path $c1Dir "ConsumerUiKukaSim.csproj") -Value $commonCsproj -Encoding UTF8
    Set-Content -LiteralPath (Join-Path $c1Dir "Program.cs") -Encoding UTF8 -Value @'
using System.Diagnostics;
using RobotHmi.Abstractions;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

using var srv = new ZmtpMockServer(new MockServerOptions(StartHomed: true));
srv.Start();
using var vm = new PendantViewModel(staleTimeoutMs: 250, keepaliveIntervalMs: 60);
if (!vm.Connect(srv.RepEndpoint, srv.PubEndpoint, 2000) || !vm.IsSystemSafeReady) throw new Exception("C1 connect failed");

// Verify ITechPack + IShellRouteRegistry + IScene3DViewportAdapter + Scene3DFrameBuilder
var routes = new InMemoryShellRouteRegistry();
var pack = new SampleWeldPack();
pack.RegisterRoutes(routes);
if (!routes.TryGetRoute("weld.catalog", out var rd) || rd!.MinRole != HmiUserRole.Expert) throw new Exception("C1 route failed");

var builder = new Scene3DFrameBuilder();
var vp = new DummyViewport();
builder.AddObb(SceneObbParser.BuildWorkspaceZoneObb(1, "INSIDE_STOP", Vec3d.Zero, Vec3d.Zero, new(-10, -10, 0), new(10, 10, 20)));
vp.SyncSceneGraph(builder.BuildDiffSnapshot(1, 100));
vp.SetHighlightSpan(new SourceSpanDto(1u, 12u, 1, SourceDialectKind.KrlSrc, 0, "krl_line_12"));
if (vp.SyncCount != 1 || vp.LastSpan.LineNo != 12u) throw new Exception("C1 viewport sync failed");

// Gate 4 (F058): sudden disconnect during active jog -> UNKNOWN/DISCONNECTED <= 250ms + motion locked + JOG_STOP on focus loss
vm.SetDeadmanPosition(DeadmanSwitchPosition.CenterEnabled);
if (!vm.PressJointJog(0, 3.0, 0.10) || !vm.IsJogActive) throw new Exception("C1 jog start failed");
bool jogStopSent = false;
var guard = new SafetyBannerGuard(250);
var sw = Stopwatch.StartNew();
srv.Faults.Inject(MockFaultScenario.SuddenDisconnect);
vm.PollTelemetryCycle();
var ev = guard.EvaluateDisconnectEvent(wasJogging: true, () => jogStopSent = true);
sw.Stop();
if (vm.IsTelemetryFresh || vm.SafetyBanner != PendantViewModel.UnknownCommsBanner || vm.IsJogActive ||
    !ev.MotionLocked || ev.State != SafetyBannerState.UnknownDisconnected || !jogStopSent || sw.ElapsedMilliseconds > 250)
    throw new Exception($"C1 F058 failed: elapsed={sw.ElapsedMilliseconds}ms");
Console.WriteLine($"[CONSUMER1_KUKA_SIM] PASS (F058_reaction_ms={sw.ElapsedMilliseconds})");

sealed class SampleWeldPack : ITechPack
{
    public TechPackDescriptor Descriptor => new("pack.weld", "Weld Pack", "0.1.0", ["ipc/1.1"], HmiUserRole.Expert);
    public void RegisterRoutes(IShellRouteRegistry r) => r.RegisterRoute(new("weld.catalog", "Weld Catalog", "Weld", HmiUserRole.Expert));
    public void OnTelemetryTick(in TelemetrySnapshotV11 s, Scene3DFrameBuilder b) { }
    public ValueTask OnEmergencyOrModeChangeAsync(CellOperatingMode m, CancellationToken ct) => ValueTask.CompletedTask;
}
sealed class DummyViewport : IScene3DViewportAdapter
{
    public int SyncCount; public SourceSpanDto LastSpan;
    public event EventHandler<ScenePickEventArgs>? EntityPicked;
    public void SyncSceneGraph(in ImmutableSceneGraphSnapshot g) { SyncCount++; _ = EntityPicked; }
    public void SetHighlightSpan(in SourceSpanDto s) => LastSpan = s;
}
'@

    # Consumer 2: Simulated Cobot/Avalonia-style UI consumer (ZmtpIpcV11Client + InMemoryMockTransport + ROS URDF + TwoStepSafetyPrompt + F058)
    $c2Dir = Join-Path $isoRoot "ConsumerUiCobotSim"
    New-Item -ItemType Directory -Force -Path $c2Dir | Out-Null
    Set-Content -LiteralPath (Join-Path $c2Dir "ConsumerUiCobotSim.csproj") -Value $commonCsproj -Encoding UTF8
    Set-Content -LiteralPath (Join-Path $c2Dir "Program.cs") -Encoding UTF8 -Value @'
using System.Diagnostics;
using RobotHmi.Abstractions;
using RobotHmi.MockServer;
using RobotHmi.Protocol;
using RobotHmi.Scene3D.Core;

using var tr = new InMemoryMockTransport();
using var cli = new ZmtpIpcV11Client(tr, staleTimeoutMs: 250);
var hello = cli.Connect("inmem://rep", "inmem://pub", 1000, IpcCodec.SchemaV11);
if (hello.NegotiatedVersion != "ipc/1.1") throw new Exception("C2 handshake failed");
if (HmiUserRoleMapper.ToWireString(HmiUserRole.SafetyAdmin) != "ADMIN") throw new Exception("C2 role map failed");

var prompt = new FailClosedTwoStepSafetyPrompt((_, _) => ValueTask.FromResult((true, true)));
var denyAuto = await prompt.RequestConfirmationAsync(new("act1", "Ack", "Warn", HmiUserRole.Expert, RequireT1Mode: true), CellOperatingMode.Auto, HmiUserRole.Expert);
var allowT1 = await prompt.RequestConfirmationAsync(new("act1", "Ack", "Warn", HmiUserRole.Expert, RequireT1Mode: true), CellOperatingMode.ManualT1, HmiUserRole.Expert);
if (denyAuto.Approved || !allowT1.Approved) throw new Exception("C2 2-step prompt failed");

// Verify v0.1.4 GET_STAGED_WELD_JOB & WeldStudioDisplayMeshLoader symbol from RobotHmi.Protocol + RobotHmi.Scene3D.Core
var stagedInit = cli.GetStagedWeldJob();
if (stagedInit is null || stagedInit.HasStagedJob || stagedInit.SourceKind != "NONE") throw new Exception("C2 GET_STAGED_WELD_JOB failed");
if (WeldStudioDisplayMeshLoader.SchemaId != "weldstudio.cad_display_mesh/1") throw new Exception("C2 WeldStudioDisplayMeshLoader schema mismatch");

// Verify v0.1.5 ipc/1.2 ControllerCapabilities & flat STATUS backend identity symbols
var hello12 = cli.Connect("inmem://rep", "inmem://pub", 1000, IpcCodec.SchemaV12);
if (hello12.NegotiatedVersion != IpcCodec.SchemaV12 || hello12.Capabilities is null || cli.LastCapabilities is null)
    throw new Exception("C2 ipc/1.2 HELLO capabilities failed");
var capsResp = cli.GetControllerCapabilities();
if (capsResp is null || capsResp.SchemaMaxVersion != IpcCodec.SchemaV12 ||
    capsResp.Capabilities.Backend.BackendKind != ControllerCapabilityConstants.BackendSimulated ||
    capsResp.Capabilities.Backend.HardwareValidated)
    throw new Exception("C2 GET_CONTROLLER_CAPABILITIES failed");

// Verify v0.1.6 Exclusive Control Mastership Lease DTO/Client/MockServer symbols (D1-A, D2-A)
if (capsResp.Capabilities.ControlAuthority is not { StudioAllowlistServerEnforced: true, MastershipLeaseSupported: true, MastershipActive: false } || cli.HasActiveMastershipLease)
    throw new Exception("C2 v0.1.6 control_authority capabilities failed");
cli.ConfigureClientIdentity("c2_cobot_iso", ControlAuthorityClientKind.HmiCobot);
var authSt0 = cli.GetControlAuthorityState();
if (authSt0 is not { PolicyMode: ControlAuthorityPolicyMode.CompatLeaseActivated, Authority.MastershipActive: false })
    throw new Exception("C2 GET_CONTROL_AUTHORITY_STATE failed");
var acq = cli.AcquireControlMastership(leaseTtlMs: 1500);
if (acq is null || acq.ClientId != "c2_cobot_iso" || !cli.HasActiveMastershipLease || cli.ActiveMastershipLease?.LeaseEpoch != acq.LeaseEpoch)
    throw new Exception("C2 ACQUIRE_CONTROL_MASTERSHIP failed");
if (cli.RenewControlMastership(1500) is not { ClientId: "c2_cobot_iso" })
    throw new Exception("C2 RENEW_CONTROL_MASTERSHIP failed");
if (cli.ReleaseControlMastership() is not { Released: true, MotionCut: true, RoleResetTo: HmiUserRoleWire.Operator } || cli.HasActiveMastershipLease)
    throw new Exception("C2 RELEASE_CONTROL_MASTERSHIP failed");
if (cli.AcquireControlMastership(leaseTtlMs: 1500) is null || !cli.HasActiveMastershipLease)
    throw new Exception("C2 re-acquire before SuddenDisconnect failed");

// Verify ROS URDF m->mm FK works purely from RobotHmi.Scene3D.Core package
const string urdf = "<robot name=\"c\"><link name=\"b\"/><link name=\"l1\"/><link name=\"l2\"/><link name=\"l3\"/><joint name=\"j1\" type=\"revolute\"><parent link=\"b\"/><child link=\"l1\"/><origin xyz=\"0 0 0.5\" rpy=\"0 0 0\"/><axis xyz=\"0 0 1\"/></joint><joint name=\"j2\" type=\"prismatic\"><parent link=\"l1\"/><child link=\"l2\"/><origin xyz=\"0.3 0 0\" rpy=\"0 0 0\"/><axis xyz=\"1 0 0\"/></joint><joint name=\"j3\" type=\"revolute\"><parent link=\"l2\"/><child link=\"l3\"/><origin xyz=\"0 0 0.2\" rpy=\"0 0 0\"/><axis xyz=\"0 0 1\"/></joint></robot>";
var model = RobotPackageAndMeshLoader.ParseRosUrdf(urdf);
var fk = NdofKinematics3D.ComputeFk(model, [0.0, 0.1, 0.0]);
if (Math.Abs(fk.WorldTcp.P.X - 400.0) > 1e-6 || Math.Abs(fk.WorldTcp.P.Z - 700.0) > 1e-6) throw new Exception("C2 FK failed");

// Gate 4 (F058): healthy InMemory poll + deadman/focus loss dispatches JOG_STOP + SuddenDisconnect -> UNKNOWN <= 250ms
var guard = new SafetyBannerGuard(250);
var snap = cli.PollTelemetrySnapshot();
if (snap.Freshness != ConnectionFreshnessState.ConnectedFresh || cli.Freshness != ConnectionFreshnessState.ConnectedFresh || snap.BurstStatus is null ||
    snap.Status is not { HasBackendIdentity: true, BackendKind: ControllerCapabilityConstants.BackendSimulated, HardwareValidated: false })
    throw new Exception($"C2 healthy poll failed: snap={snap.Freshness} cli={cli.Freshness} burst={snap.BurstStatus is not null} backend={snap.Status?.BackendKind}");
var focusLoss = guard.Evaluate(cli.Freshness, snap, isJogging: true, windowHasFocus: false, deadmanHeld: true, () => cli.SendJogStop());
if (focusLoss.Reason != "FOCUS_LOST" || !focusLoss.MotionLocked || !focusLoss.MustSendJogStop || !tr.SentCommands.Contains("JOG_STOP"))
    throw new Exception($"C2 JOG_STOP on focus loss failed: {focusLoss}");

var sw = Stopwatch.StartNew();
tr.Faults.Inject(MockFaultScenario.SuddenDisconnect);
var snapDead = cli.PollTelemetrySnapshot();
var evalDead = guard.Evaluate(cli.Freshness, snapDead, isJogging: true, windowHasFocus: true, deadmanHeld: true, () => cli.SendJogStop());
sw.Stop();
if (evalDead.State != SafetyBannerState.UnknownDisconnected || !evalDead.MotionLocked ||
    guard.LastEvaluation.State != SafetyBannerState.UnknownDisconnected || !guard.LastEvaluation.MotionLocked ||
    cli.LastCapabilities is not null || cli.ActiveMastershipLease is not null || cli.LastControlAuthorityState is not null || sw.ElapsedMilliseconds > 250)
    throw new Exception($"C2 F058 failed: {evalDead.State} caps={cli.LastCapabilities is not null} lease={cli.ActiveMastershipLease is not null} {sw.ElapsedMilliseconds}ms");
Console.WriteLine($"[CONSUMER2_COBOT_SIM] PASS (F058_reaction_ms={sw.ElapsedMilliseconds})");
'@

    # Negative Gate 2 Probe: compile DLL with >=64-char #US prefix string forcing odd UTF-16LE offset before forward-slash Windows path
    $probeDir = Join-Path $isoRoot "Gate2OddProbe"
    New-Item -ItemType Directory -Force -Path $probeDir | Out-Null
    Set-Content -LiteralPath (Join-Path $probeDir "Gate2OddProbe.csproj") -Encoding UTF8 -Value @'
<Project Sdk="Microsoft.NET.Sdk">
  <PropertyGroup><TargetFramework>net8.0</TargetFramework><DebugType>none</DebugType><DebugSymbols>false</DebugSymbols></PropertyGroup>
</Project>
'@
    Set-Content -LiteralPath (Join-Path $probeDir "Probe.cs") -Encoding UTF8 -Value @'
public static class OddProbe
{
    public static string Prefix() => "AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA";
    public static string Leaked() => "D:/secret_host/repo/file.cs";
}
'@
    & dotnet build (Join-Path $probeDir "Gate2OddProbe.csproj") -c Release --nologo -nr:false
    if ($LASTEXITCODE -ne 0) { throw "GATE2 PROBE FAIL: Could not build Gate2OddProbe.csproj" }
    $probeDll = Join-Path $probeDir "bin\Release\net8.0\Gate2OddProbe.dll"
    $probeBytes = [System.IO.File]::ReadAllBytes($probeDll)
    $needle = [System.Text.Encoding]::Unicode.GetBytes("D:/secret_host/repo/file.cs")
    $foundOff = -1
    for ($i = 0; $i -le $probeBytes.Length - $needle.Length; $i++) {
        $match = $true
        for ($j = 0; $j -lt $needle.Length; $j++) { if ($probeBytes[$i + $j] -ne $needle[$j]) { $match = $false; break } }
        if ($match) { $foundOff = $i; break }
    }
    if ($foundOff -lt 0 -or ($foundOff % 2) -ne 1) { throw "GATE2 PROBE FAIL: Expected odd UTF-16LE offset for leaked path, got $foundOff" }
    $probeZipPath = Join-Path $isoRoot "Gate2OddProbe.$Version.nupkg"
    $pz = [System.IO.Compression.ZipFile]::Open($probeZipPath, [System.IO.Compression.ZipArchiveMode]::Create)
    try { [System.IO.Compression.ZipFileExtensions]::CreateEntryFromFile($pz, $probeDll, "lib/net8.0/Gate2OddProbe.dll") | Out-Null } finally { $pz.Dispose() }
    $caughtOdd = $false
    try { Test-NupkgGate2 -NupkgPath $probeZipPath -PkgId "Gate2OddProbe" -ExpectedVersion $Version -ExpectedDeps @{} -ForbiddenAssemblyRefs $coreForbiddenRefs -VerifyNuspec $false }
    catch { if ($_.Exception.Message -like "*GATE2 FAIL*Absolute host path*") { $caughtOdd = $true } }
    if (-not $caughtOdd) { throw "GATE2 PROBE FAIL: Odd-offset UTF-16LE forward-slash Windows path was NOT caught!" }
    Write-Host "[GATE2_NEGATIVE_ODD_UTF16_PROBE] PASS (caught odd-offset=$foundOff forward-slash path D:/secret_host/repo/file.cs)"

    foreach ($cDir in @($c1Dir, $c2Dir)) {
        $name = Split-Path -Leaf $cDir
        $projPath = Join-Path $cDir "$name.csproj"
        & dotnet restore $projPath --configfile (Join-Path $isoRoot "nuget.config") --nologo
        if ($LASTEXITCODE -ne 0) { throw "GATE1 FAIL: Isolated restore failed for $name" }
        & dotnet build $projPath -c Release --no-restore --nologo -nr:false
        if ($LASTEXITCODE -ne 0) { throw "GATE1 FAIL: Isolated build failed for $name" }
        & (Join-Path $cDir "bin\Release\net8.0\$name.exe")
        if ($LASTEXITCODE -ne 0) { throw "GATE1/GATE4 FAIL: Isolated execution failed for $name" }
    }

    # Consumer 3: Isolated Avalonia 3D UI consumer (RobotHmi.Scene3D.Avalonia + packageSourceMapping locking RobotHmi.* -> local-hmi-sdk)
    $c3Dir = Join-Path $isoRoot "ConsumerUiAvaloniaSim"; $pkgCacheAv = Join-Path $isoRoot "pkgcache_avalonia"
    New-Item -ItemType Directory -Force -Path $c3Dir | Out-Null
    Set-Content -LiteralPath (Join-Path $c3Dir "nuget.config") -Encoding UTF8 -Value @"
<?xml version="1.0" encoding="utf-8"?>
<configuration>
  <packageSources><clear /><add key="local-hmi-sdk" value="$FullOutDir" /><add key="nuget.org" value="https://api.nuget.org/v3/index.json" /></packageSources>
  <packageSourceMapping>
    <packageSource key="local-hmi-sdk"><package pattern="RobotHmi.*" /></packageSource>
    <packageSource key="nuget.org"><package pattern="*" /></packageSource>
  </packageSourceMapping>
  <config><add key="globalPackagesFolder" value="$pkgCacheAv" /></config>
</configuration>
"@
    Set-Content -LiteralPath (Join-Path $c3Dir "ConsumerUiAvaloniaSim.csproj") -Encoding UTF8 -Value @"
<Project Sdk="Microsoft.NET.Sdk">
  <PropertyGroup><OutputType>Exe</OutputType><TargetFramework>net8.0</TargetFramework><ImplicitUsings>enable</ImplicitUsings><Nullable>enable</Nullable><TreatWarningsAsErrors>true</TreatWarningsAsErrors></PropertyGroup>
  <ItemGroup>
    <PackageReference Include="Avalonia.Headless" Version="$AvaloniaPinnedVersion" />
    <PackageReference Include="RobotHmi.Protocol" Version="$Version" /><PackageReference Include="RobotHmi.Scene3D.Core" Version="$Version" />
    <PackageReference Include="RobotHmi.Abstractions" Version="$Version" /><PackageReference Include="RobotHmi.MockServer" Version="$Version" />
    <PackageReference Include="RobotHmi.Scene3D.Avalonia" Version="$Version" />
  </ItemGroup>
</Project>
"@
    Set-Content -LiteralPath (Join-Path $c3Dir "Program.cs") -Encoding UTF8 -Value @'
using Avalonia; using Avalonia.Headless; using RobotHmi.Scene3D.Avalonia; using RobotHmi.Scene3D.Core;
AppBuilder.Configure<IsoAvaloniaApp>().UseHeadless(new AvaloniaHeadlessPlatformOptions()).SetupWithoutStarting();
using var vp = new AvaloniaScene3DViewportControl { MinCameraDistanceMm = 200f };
var ov = new Scene3DViewportOverlayControl(); ov.Attach(vp);
var b = new Scene3DFrameBuilder();
b.AddObb(SceneObbParser.BuildWorkspaceZoneObb(1, "INSIDE_STOP", Vec3d.Zero, Vec3d.Zero, new(-100, -100, 0), new(100, 100, 200), isViolation: true));
var snap = b.BuildDiffSnapshot(1, 100); vp.SyncSceneGraph(in snap);
var (_, lines) = vp.RebuildSceneBuffersForTest(1280, 800); ov.RebuildLayoutForTest(1280, 800);
if (lines.Length == 0 || ov.LastViewCubeFaces.Count == 0 || ov.LastPlacedLabels.Count == 0) throw new Exception("C3 render/overlay failed");
vp.RenderingSuspended = true; ov.RebuildLayoutForTest(1280, 800); var (st, sl) = vp.RebuildSceneBuffersForTest(1280, 800);
if (st.Length != 0 || sl.Length != 0 || ov.LastPlacedLabels.Count != 0) throw new Exception("C3 RenderingSuspended OFF guard failed");
vp.RenderingSuspended = false; var disc = new ImmutableSceneGraphSnapshot(99, 99999, 99, [], [], [], [], [], []); vp.SyncSceneGraph(in disc);
if (vp.RenderedNodeCount != 0 || vp.SyncedObbCount != 0) throw new Exception("C3 F058 empty snapshot clear failed");
ov.Detach(); Console.WriteLine("[CONSUMER3_AVALONIA3D_SIM] PASS (5-pkg SDK ViewCube+Suspend+F058 verified)");
sealed class IsoAvaloniaApp : Application { }
'@
    $c3Proj = Join-Path $c3Dir "ConsumerUiAvaloniaSim.csproj"
    & dotnet restore $c3Proj --configfile (Join-Path $c3Dir "nuget.config") --nologo
    if ($LASTEXITCODE -ne 0) { throw "GATE1 FAIL: Isolated restore failed for ConsumerUiAvaloniaSim" }
    & dotnet build $c3Proj -c Release --no-restore --nologo -nr:false
    if ($LASTEXITCODE -ne 0) { throw "GATE1 FAIL: Isolated build failed for ConsumerUiAvaloniaSim" }
    & (Join-Path $c3Dir "bin\Release\net8.0\ConsumerUiAvaloniaSim.exe")
    if ($LASTEXITCODE -ne 0) { throw "GATE1/GATE4 FAIL: Isolated execution failed for ConsumerUiAvaloniaSim" }

    Write-Host "[GATE1_ZERO_CORE_CHECKOUT] PASS (3 isolated %TEMP% consumers: 2 offline 4-core + 1 Avalonia 5-pkg with packageSourceMapping)"
    Write-Host "[GATE4_ANTI_FAKE_TELEMETRY_F058] PASS (sudden disconnect -> UNKNOWN/DISCONNECTED <= 250 ms + JOG_STOP)"
} finally {
    try { Remove-Item -LiteralPath $isoRoot -Recurse -Force -ErrorAction SilentlyContinue } catch { }
}
