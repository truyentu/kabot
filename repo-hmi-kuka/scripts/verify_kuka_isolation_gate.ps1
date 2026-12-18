param(
    [string]$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path,
    [string]$CobotRepoRoot = ""
)

$ErrorActionPreference = "Stop"
Add-Type -AssemblyName System.Reflection.Metadata

function Assert-Condition([bool]$Cond, [string]$Message) {
    if (-not $Cond) { throw "ISOLATION_GATE_FAIL: $Message" }
}

Write-Host "=== B24 Outsource Isolation Gate 1-4 ==="
Write-Host "RepoRoot: $RepoRoot"

# Verify SDK feed SHA-256 manifest before copying
$shaManifest = Join-Path $RepoRoot "local-sdk-feed\SDK_FEED_SHA256.txt"
Assert-Condition (Test-Path -LiteralPath $shaManifest) "Missing local-sdk-feed/SDK_FEED_SHA256.txt"
$allNupkgs = @(Get-ChildItem -File -LiteralPath (Join-Path $RepoRoot "local-sdk-feed") -Filter *.nupkg)
Assert-Condition ($allNupkgs.Count -eq 4) "Expected exactly 4 .nupkg files in local-sdk-feed, found $($allNupkgs.Count)"
foreach ($np in $allNupkgs) {
    Assert-Condition ($np.Name.EndsWith(".0.1.6.nupkg", [StringComparison]::OrdinalIgnoreCase)) "Expected HMI SDK v0.1.6 .nupkg, found $($np.Name)"
}
$avNupkgs = @($allNupkgs | Where-Object { $_.Name -like "*Avalonia*" })
Assert-Condition ($avNupkgs.Count -eq 0) "ADR-012 violation: found $($avNupkgs.Count) Avalonia .nupkg file(s) in KUKA local-sdk-feed"
$manifestLines = @(Get-Content -LiteralPath $shaManifest | Where-Object { $_.Trim().Length -gt 0 })
Assert-Condition ($manifestLines.Count -eq 4) "Expected 4 SDK .nupkg hashes in SDK_FEED_SHA256.txt, found $($manifestLines.Count)"
$seenPkgs = [System.Collections.Generic.HashSet[string]]::new([StringComparer]::OrdinalIgnoreCase)
$kukaHashes = @{}
foreach ($line in $manifestLines) {
    $parts = @($line.Trim() -split '\s+')
    Assert-Condition ($parts.Count -eq 2) "Invalid SDK_FEED_SHA256.txt line format: $line"
    $expectedHash = $parts[0].ToUpperInvariant()
    $pkgName = $parts[1]
    Assert-Condition (-not ($pkgName.Contains('\') -or $pkgName.Contains('/'))) "Manifest package name must not contain path separators: $pkgName"
    Assert-Condition ($pkgName.EndsWith(".0.1.6.nupkg", [StringComparison]::OrdinalIgnoreCase)) "Manifest entry must reference a v0.1.6 .nupkg file: $pkgName"
    Assert-Condition ($pkgName.IndexOf("Avalonia", [StringComparison]::OrdinalIgnoreCase) -lt 0) "ADR-012 violation: Avalonia package in KUKA SDK_FEED_SHA256.txt: $pkgName"
    Assert-Condition ($seenPkgs.Add($pkgName)) "Duplicate package entry in SDK_FEED_SHA256.txt: $pkgName"
    $pkgPath = Join-Path $RepoRoot "local-sdk-feed\$pkgName"
    Assert-Condition (Test-Path -LiteralPath $pkgPath) "Missing SDK package $pkgName"
    $actualHash = (Get-FileHash -Algorithm SHA256 -LiteralPath $pkgPath).Hash.ToUpperInvariant()
    Assert-Condition ($actualHash -eq $expectedHash) "SHA-256 mismatch on $pkgName ($actualHash != $expectedHash)"
    $kukaHashes[$pkgName] = $actualHash
}
Assert-Condition ($seenPkgs.Count -eq 4) "Expected 4 unique core SDK .nupkg entries in SDK_FEED_SHA256.txt"
Assert-Condition ($seenPkgs.SetEquals([string[]]@($allNupkgs.Name))) "SDK_FEED_SHA256.txt package set mismatch with local-sdk-feed/*.nupkg"
Write-Host "[PRECHECK] 4/4 HMI SDK v0.1.6 .nupkg SHA-256 verified (4 core, 0 Avalonia per ADR-012)."

# === GATE 1: ZeroCoreCheckoutGate (Isolated %TEMP% copy, 0 C++ repos, 0 repo-hmi source) ===
$isoDir = Join-Path ([System.IO.Path]::GetTempPath()) ("kuka_iso_gate_" + $PID + "_" + [DateTimeOffset]::UtcNow.ToUnixTimeMilliseconds())
New-Item -ItemType Directory -Path $isoDir -Force | Out-Null
Write-Host "[GATE 1] Copying repo-hmi-kuka cleanly to isolated directory: $isoDir"

$excludeDirs = @(".git", "bin", "obj", "TestResults")
$roboArgs = @($RepoRoot, $isoDir, "/E", "/NFL", "/NDL", "/NJH", "/NJS", "/NC", "/NS", "/XF", ".git", "/XD") + $excludeDirs
& robocopy @roboArgs | Out-Null
Assert-Condition ($LASTEXITCODE -lt 8) "robocopy to $isoDir failed with exit code $LASTEXITCODE"

Push-Location $isoDir
try {
    $prevLive = $env:ROBOTHMI_E2E_REQUIRE_LIVE
    $env:ROBOTHMI_E2E_REQUIRE_LIVE = "0"
    try {
        dotnet restore RobotHmi.Kuka.sln --configfile nuget.config
        Assert-Condition ($LASTEXITCODE -eq 0) "Gate 1 dotnet restore failed"

        dotnet build RobotHmi.Kuka.sln -c Release --no-restore -p:TreatWarningsAsErrors=true
        Assert-Condition ($LASTEXITCODE -eq 0) "Gate 1 dotnet build (TreatWarningsAsErrors=true) failed"

        dotnet test RobotHmi.Kuka.sln -c Release --no-build --verbosity minimal --filter "Category!=Live3ProcessE2E"
        Assert-Condition ($LASTEXITCODE -eq 0) "Gate 1 dotnet test failed"

        $smokeExe = Join-Path $isoDir "src\RobotHmi.Kuka.App\bin\Release\net8.0-windows\RobotHmi.Kuka.exe"
        $p = Start-Process -FilePath $smokeExe -ArgumentList "--sta-smoke" -PassThru
        $exited = $p.WaitForExit(20000)
        if (-not $exited) { try { $p.Kill($true) } catch {} }
        Assert-Condition ($exited -and $p.ExitCode -eq 0) "Gate 1 RobotHmi.Kuka.exe --sta-smoke timed out or exited $($p.ExitCode)"
    }
    finally {
        $env:ROBOTHMI_E2E_REQUIRE_LIVE = $prevLive
    }
}
finally {
    Pop-Location
}
Write-Host "[GATE 1] PASS — ZeroCoreCheckoutGate succeeded completely isolated in $isoDir"

# === GATE 2: ZeroPathAndSourceLeakGate (Binary ASCII + UTF-16LE even/odd + IL Metadata P/Invoke + Output/Source scan) ===
$appOutDir = Join-Path $isoDir "src\RobotHmi.Kuka.App\bin\Release\net8.0-windows"
$contractsOutDir = Join-Path $isoDir "src\RobotHmi.Kuka.Contracts\bin\Release\net8.0"
$pdbFiles = @(Get-ChildItem -Recurse -File $appOutDir,$contractsOutDir -Filter *.pdb)
Assert-Condition ($pdbFiles.Count -eq 0) "Gate 2 found $($pdbFiles.Count) leaked .pdb symbol files in Release output"
Assert-Condition (-not (Test-Path (Join-Path $appOutDir "RobotHmi.MockServer.dll"))) "Gate 2 MockServer leaked into App Release output"
$avaloniaOutFiles = @(Get-ChildItem -Recurse -File $appOutDir,$contractsOutDir -Filter *Avalonia*)
Assert-Condition ($avaloniaOutFiles.Count -eq 0) "Gate 2 ADR-012 violation: found $($avaloniaOutFiles.Count) Avalonia file(s) in KUKA Release output"
foreach ($coreDll in @("RobotHmi.Protocol.dll", "RobotHmi.Scene3D.Core.dll", "RobotHmi.Abstractions.dll")) {
    Assert-Condition (Test-Path (Join-Path $appOutDir $coreDll)) "Gate 2 missing core SDK DLL in KUKA Release output: $coreDll"
}
$depsJson = Join-Path $appOutDir "RobotHmi.Kuka.deps.json"
Assert-Condition (Test-Path $depsJson) "Gate 2 missing RobotHmi.Kuka.deps.json"
$depsTxt = Get-Content -Raw $depsJson
Assert-Condition ($depsTxt.IndexOf("RobotHmi.MockServer", [StringComparison]::OrdinalIgnoreCase) -lt 0) "Gate 2 RobotHmi.MockServer referenced in RobotHmi.Kuka.deps.json"
Assert-Condition ($depsTxt.IndexOf("NetMQ", [StringComparison]::OrdinalIgnoreCase) -lt 0) "Gate 2 NetMQ referenced in RobotHmi.Kuka.deps.json"
Assert-Condition ($depsTxt.IndexOf("RobotHmi.Scene3D.Avalonia", [StringComparison]::OrdinalIgnoreCase) -lt 0) "Gate 2 ADR-012 violation: RobotHmi.Scene3D.Avalonia referenced in RobotHmi.Kuka.deps.json"
Assert-Condition ($depsTxt.IndexOf("Avalonia", [StringComparison]::OrdinalIgnoreCase) -lt 0) "Gate 2 ADR-012 violation: Avalonia referenced in RobotHmi.Kuka.deps.json"

$builtBinaries = @(
    (Join-Path $appOutDir "RobotHmi.Kuka.dll"),
    (Join-Path $appOutDir "RobotHmi.Kuka.exe"),
    (Join-Path $contractsOutDir "RobotHmi.Kuka.Contracts.dll")
)

$forbiddenBinaryTokens = @(
    "DEV_CONTEXT_PROJECTs",
    "Users\brand",
    "Users/brand",
    "generic_robot_control",
    "Robot_controller",
    "repo-core-kernel",
    "repo-controller-app",
    "repo-perception-ai",
    "repo-hmi\src",
    "repo-hmi/src",
    "NetMQ",
    "RobotHmi.Scene3D.Avalonia",
    "Avalonia"
)

foreach ($dll in $builtBinaries) {
    Assert-Condition (Test-Path $dll) "Missing built binary $dll"
    $bytes = [System.IO.File]::ReadAllBytes($dll)
    $ascii = [System.Text.Encoding]::ASCII.GetString($bytes)
    $utf16Even = [System.Text.Encoding]::Unicode.GetString($bytes, 0, $bytes.Length - ($bytes.Length % 2))
    $utf16Odd = if ($bytes.Length -gt 2) { [System.Text.Encoding]::Unicode.GetString($bytes, 1, ($bytes.Length - 1) - (($bytes.Length - 1) % 2)) } else { "" }

    foreach ($tok in $forbiddenBinaryTokens) {
        Assert-Condition ($ascii.IndexOf($tok, [StringComparison]::OrdinalIgnoreCase) -lt 0) "Gate 2 ASCII binary leak '$tok' in $(Split-Path -Leaf $dll)"
        Assert-Condition ($utf16Even.IndexOf($tok, [StringComparison]::OrdinalIgnoreCase) -lt 0) "Gate 2 UTF16-even binary leak '$tok' in $(Split-Path -Leaf $dll)"
        Assert-Condition ($utf16Odd.IndexOf($tok, [StringComparison]::OrdinalIgnoreCase) -lt 0) "Gate 2 UTF16-odd binary leak '$tok' in $(Split-Path -Leaf $dll)"
    }

    if ([System.IO.Path]::GetExtension($dll).Equals(".exe", [StringComparison]::OrdinalIgnoreCase)) { continue }

    # IL Metadata inspection: 0 P/Invoke, 0 DllImport/LibraryImport/UnmanagedCallersOnly, 0 NativeLibrary, 0 NetMQ assembly ref
    $fs = [System.IO.File]::OpenRead($dll)
    try {
        $pe = [System.Reflection.PortableExecutable.PEReader]::new($fs)
        try {
            $mr = [System.Reflection.Metadata.PEReaderExtensions]::GetMetadataReader($pe)
            foreach ($h in $mr.AssemblyReferences) {
                $ar = $mr.GetAssemblyReference($h)
                $an = $mr.GetString($ar.Name)
                Assert-Condition ($an.IndexOf("NetMQ", [StringComparison]::OrdinalIgnoreCase) -lt 0) "Gate 2 NetMQ AssemblyReference in $(Split-Path -Leaf $dll)"
                Assert-Condition ($an.IndexOf("RobotHmi.MockServer", [StringComparison]::OrdinalIgnoreCase) -lt 0) "Gate 2 RobotHmi.MockServer AssemblyReference in $(Split-Path -Leaf $dll)"
                Assert-Condition ($an.IndexOf("RobotHmi.Scene3D.Avalonia", [StringComparison]::OrdinalIgnoreCase) -lt 0) "Gate 2 ADR-012 violation: RobotHmi.Scene3D.Avalonia AssemblyReference in $(Split-Path -Leaf $dll)"
                Assert-Condition ($an.IndexOf("Avalonia", [StringComparison]::OrdinalIgnoreCase) -lt 0) "Gate 2 ADR-012 violation: Avalonia AssemblyReference in $(Split-Path -Leaf $dll)"
            }
            foreach ($h in $mr.MethodDefinitions) {
                $md = $mr.GetMethodDefinition($h)
                $attrs = $md.Attributes
                $implAttrs = $md.ImplAttributes
                Assert-Condition (-not $attrs.HasFlag([System.Reflection.MethodAttributes]::PinvokeImpl)) "Gate 2 PinvokeImpl found in $(Split-Path -Leaf $dll): $($mr.GetString($md.Name))"
                Assert-Condition (-not $implAttrs.HasFlag([System.Reflection.MethodImplAttributes]::InternalCall)) "Gate 2 InternalCall found in $(Split-Path -Leaf $dll): $($mr.GetString($md.Name))"
            }
            foreach ($h in $mr.TypeReferences) {
                $tr = $mr.GetTypeReference($h)
                $tn = $mr.GetString($tr.Name)
                Assert-Condition ($tn -notin @("DllImportAttribute", "LibraryImportAttribute", "UnmanagedCallersOnlyAttribute", "NativeLibrary")) "Gate 2 forbidden interop TypeReference '$tn' in $(Split-Path -Leaf $dll)"
            }
        }
        finally { $pe.Dispose() }
    }
    finally { $fs.Dispose() }
}

$propsText = Get-Content -Raw (Join-Path $isoDir "Directory.Build.props")
Assert-Condition ($propsText.IndexOf("<AllowUnsafeBlocks>false</AllowUnsafeBlocks>", [StringComparison]::Ordinal) -ge 0) "Gate 2 Directory.Build.props must enforce <AllowUnsafeBlocks>false</AllowUnsafeBlocks>"

$forbiddenSrcTokens = @(
    "NetMQ",
    "ViewportService",
    "EngineeringWorkspace",
    "EngineeringIpcAdapter",
    "repo-core-kernel",
    "repo-contracts",
    "repo-hardware",
    "repo-controller-app",
    "repo-perception-ai",
    "DllImport",
    "LibraryImport",
    "<AllowUnsafeBlocks>true</AllowUnsafeBlocks>",
    "RobotHmi.MockServer",
    "RobotHmi.Scene3D.Avalonia",
    "Avalonia"
)
$unsafeKeywordRegex = [regex]::new('\bunsafe\s+(class|struct|interface|static|void|readonly|ref|partial|\{|public|private|internal|protected|extern|delegate|fixed|stackalloc)')
$srcFiles = Get-ChildItem -Recurse -File (Join-Path $isoDir "src") | Where-Object {
    $_.FullName -notmatch '\\(bin|obj)\\' -and $_.Extension -in @(".cs", ".xaml", ".csproj")
}
foreach ($sf in $srcFiles) {
    $txt = Get-Content -Raw $sf.FullName
    foreach ($tok in $forbiddenSrcTokens) {
        Assert-Condition ($txt.IndexOf($tok, [StringComparison]::OrdinalIgnoreCase) -lt 0) "Gate 2 forbidden source token '$tok' in $($sf.Name)"
    }
    if ($sf.Extension -eq ".cs") {
        Assert-Condition (-not $unsafeKeywordRegex.IsMatch($txt)) "Gate 2 C# unsafe block/modifier in $($sf.Name)"
    }
}
$testFiles = Get-ChildItem -Recurse -File (Join-Path $isoDir "tests") | Where-Object {
    $_.FullName -notmatch '\\(bin|obj)\\' -and $_.Extension -in @(".cs", ".csproj")
}
foreach ($tf in $testFiles) {
    $txt = Get-Content -Raw $tf.FullName
    foreach ($tok in @("DEV_CONTEXT_PROJECTs", "Users\brand", "Users/brand", "generic_robot_control")) {
        Assert-Condition ($txt.IndexOf($tok, [StringComparison]::OrdinalIgnoreCase) -lt 0) "Gate 2 host path leak '$tok' in tests/$($tf.Name)"
    }
}
Write-Host "[GATE 2] PASS — ZeroPathAndSourceLeakGate (ASCII + UTF-16LE even/odd + IL Metadata P/Invoke + 0 Avalonia + src scan clean)"

# === GATE 3: CrossUiIsolationGate ===
$projFiles = Get-ChildItem -Recurse -File $isoDir -Include *.csproj,*.sln,nuget.config | Where-Object { $_.FullName -notmatch '\\(bin|obj)\\' }
$crossUiTokens = @("repo-hmi\", "repo-hmi/", "repo-hmi-cobot", "repo-hmi-studio", "..\repo-", "../repo-", "Robot_controller")
foreach ($pf in $projFiles) {
    $txt = Get-Content -Raw $pf.FullName
    foreach ($tok in $crossUiTokens) {
        Assert-Condition ($txt.IndexOf($tok, [StringComparison]::OrdinalIgnoreCase) -lt 0) "Gate 3 cross-repo reference '$tok' in $($pf.Name)"
    }
}
if (-not [string]::IsNullOrWhiteSpace($CobotRepoRoot)) {
    $cobotFeedDir = Join-Path $CobotRepoRoot "local-sdk-feed"
    $cobotManifest = Join-Path $cobotFeedDir "SDK_FEED_SHA256.txt"
    Assert-Condition (Test-Path -LiteralPath $cobotManifest) "Gate 3 CROSS_REPO_2UI missing Cobot SDK_FEED_SHA256.txt at $cobotManifest"
    $cobotDiskNupkgs = @(Get-ChildItem -File -LiteralPath $cobotFeedDir -Filter *.nupkg)
    Assert-Condition ($cobotDiskNupkgs.Count -eq 5) "Gate 3 CROSS_REPO_2UI expected 5 .nupkg files on disk in Cobot feed, found $($cobotDiskNupkgs.Count)"
    $cobotLines = @(Get-Content -LiteralPath $cobotManifest | Where-Object { $_.Trim().Length -gt 0 })
    Assert-Condition ($cobotLines.Count -eq 5) "Gate 3 CROSS_REPO_2UI expected 5 Cobot v0.1.6 SDK hashes, found $($cobotLines.Count)"
    $cobotHashes = @{}
    foreach ($cl in $cobotLines) {
        $cp = @($cl.Trim() -split '\s+')
        Assert-Condition ($cp.Count -eq 2 -and -not ($cp[1].Contains('\') -or $cp[1].Contains('/')) -and $cp[1].EndsWith(".0.1.6.nupkg", [StringComparison]::OrdinalIgnoreCase)) "Gate 3 CROSS_REPO_2UI invalid Cobot manifest entry: $cl"
        Assert-Condition (-not $cobotHashes.ContainsKey($cp[1])) "Gate 3 CROSS_REPO_2UI duplicate Cobot manifest entry: $($cp[1])"
        $cPath = Join-Path $cobotFeedDir $cp[1]
        Assert-Condition (Test-Path -LiteralPath $cPath) "Gate 3 CROSS_REPO_2UI missing Cobot package $($cp[1])"
        $cAct = (Get-FileHash -Algorithm SHA256 -LiteralPath $cPath).Hash.ToUpperInvariant()
        Assert-Condition ($cAct -eq $cp[0].ToUpperInvariant()) "Gate 3 CROSS_REPO_2UI Cobot hash mismatch on $($cp[1])"
        $cobotHashes[$cp[1]] = $cAct
    }
    Assert-Condition ($cobotHashes.Count -eq 5) "Gate 3 CROSS_REPO_2UI expected 5 unique Cobot packages"
    $cobotSeen = [System.Collections.Generic.HashSet[string]]::new([string[]]@($cobotHashes.Keys), [StringComparer]::OrdinalIgnoreCase)
    Assert-Condition ($cobotSeen.SetEquals([string[]]@($cobotDiskNupkgs.Name))) "Gate 3 CROSS_REPO_2UI Cobot manifest set mismatch with disk .nupkg files"
    Assert-Condition ($cobotHashes.ContainsKey("RobotHmi.Scene3D.Avalonia.0.1.6.nupkg")) "Gate 3 CROSS_REPO_2UI missing Scene3D.Avalonia v0.1.6 in Cobot feed"
    foreach ($kPkg in $kukaHashes.Keys) {
        Assert-Condition ($cobotHashes.ContainsKey($kPkg) -and $cobotHashes[$kPkg] -eq $kukaHashes[$kPkg]) "Gate 3 CROSS_REPO_2UI SHA-256 parity mismatch between KUKA and Cobot on $kPkg"
    }
    Write-Host "[GATE 3] PASS — CrossUiIsolationGate (KUKA_ISOLATED_PASS; CROSS_REPO_2UI=PASS: 4-core v0.1.6 SHA-256 KUKA==Cobot, KUKA 0-Avalonia, Cobot 5-pkg)"
} else {
    Write-Host "[GATE 3] PASS — CrossUiIsolationGate (KUKA_ISOLATED_PASS; CROSS_REPO_2UI=DEFER_SIBLING_NOT_SUPPLIED)"
}

# === GATE 4: AntiFakeTelemetryGate (F058 <= 250 ms + JOG_STOP + F059=0 + TechPack T1 gates) ===
Push-Location $isoDir
try {
    $prevLive4 = $env:ROBOTHMI_E2E_REQUIRE_LIVE
    $env:ROBOTHMI_E2E_REQUIRE_LIVE = "0"
    try {
        dotnet test RobotHmi.Kuka.sln -c Release --no-build --verbosity minimal --filter "Category!=Live3ProcessE2E&(FullyQualifiedName~KukaBridgeR3SafetyTests|FullyQualifiedName~KukaFoundationAndAdapterTests|FullyQualifiedName~Kuka3DAndTechPacksTests|FullyQualifiedName~KukaThreeProcessLiveE2eTests|FullyQualifiedName~KukaCleanCutContractTests|FullyQualifiedName~KukaSdk013UpgradeTests|FullyQualifiedName~Kuka16x10SplitShellAndTwinU1Tests|FullyQualifiedName~Kuka16x10CellPackageAndJogRailU2Tests|FullyQualifiedName~Kuka16x10CartesianCoordJogU3Tests|FullyQualifiedName~KukaFramesAndCalibBridgeU1Tests|FullyQualifiedName~KukaWorkspaceAndStationBridgeU2Tests|FullyQualifiedName~KukaStudioJobUnifyTests|FullyQualifiedName~KukaCapabilitiesU4aTests|FullyQualifiedName~KukaControlAuthU3aTests)"
        Assert-Condition ($LASTEXITCODE -eq 0) "Gate 4 AntiFakeTelemetryGate tests failed"
    }
    finally {
        $env:ROBOTHMI_E2E_REQUIRE_LIVE = $prevLive4
    }
}
finally {
    Pop-Location
}
Write-Host "[GATE 4] PASS — AntiFakeTelemetryGate (F058 <= 250 ms + JOG_STOP + F059=0 + TechPack T1 gates verified)"
Write-Host "=== ALL 4 OUTSOURCE ISOLATION GATES PASSED (Isolated dir retained at: $isoDir) ==="
