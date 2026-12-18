param(
    [string]$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path,
    [string]$KukaRepoRoot = "",
    [string]$CobotRepoRoot = ""
)

$ErrorActionPreference = "Stop"
Add-Type -AssemblyName System.Reflection.Metadata

function Assert-Condition([bool]$Cond, [string]$Message) {
    if (-not $Cond) { throw "ISOLATION_GATE_FAIL: $Message" }
}

function Verify-SdkFeedManifest([string]$RootDir, [string]$Label, [int]$ExpectedCount = 5, [bool]$ForbidAvaloniaPkg = $false) {
    $shaManifest = Join-Path $RootDir "local-sdk-feed\SDK_FEED_SHA256.txt"
    Assert-Condition (Test-Path $shaManifest) "[$Label] Missing local-sdk-feed/SDK_FEED_SHA256.txt"
    $allNupkgs = @(Get-ChildItem -File (Join-Path $RootDir "local-sdk-feed") -Filter *.nupkg)
    Assert-Condition ($allNupkgs.Count -eq $ExpectedCount) "[$Label] Expected $ExpectedCount .nupkg files in local-sdk-feed, found $($allNupkgs.Count)"
    if ($ForbidAvaloniaPkg) {
        $avPkgs = @($allNupkgs | Where-Object { $_.Name -like "*Avalonia*" })
        Assert-Condition ($avPkgs.Count -eq 0) "[$Label] Forbidden Avalonia .nupkg in non-Avalonia UI feed: $($avPkgs.Name -join ', ')"
    }
    $manifestLines = @(Get-Content $shaManifest | Where-Object { $_.Trim().Length -gt 0 })
    Assert-Condition ($manifestLines.Count -eq $ExpectedCount) "[$Label] Expected $ExpectedCount hashes in SDK_FEED_SHA256.txt"
    $map = @{}
    foreach ($line in $manifestLines) {
        $parts = $line.Trim() -split '\s+'
        Assert-Condition ($parts.Count -eq 2) "[$Label] Malformed SDK_FEED_SHA256.txt line: '$line'"
        Assert-Condition (-not $map.ContainsKey($parts[1])) "[$Label] Duplicate package entry '$($parts[1])' in SDK_FEED_SHA256.txt"
        $pkgPath = Join-Path $RootDir "local-sdk-feed\$($parts[1])"
        Assert-Condition (Test-Path $pkgPath) "[$Label] Missing SDK package $($parts[1])"
        $actual = (Get-FileHash -Algorithm SHA256 $pkgPath).Hash.ToUpperInvariant()
        Assert-Condition ($actual -eq $parts[0].ToUpperInvariant()) "[$Label] SHA-256 mismatch on $($parts[1])"
        $map[$parts[1]] = $actual
    }
    Assert-Condition ($map.Count -eq $ExpectedCount) "[$Label] Expected $ExpectedCount unique SDK entries, got $($map.Count)"
    return $map
}

function Verify-RepoCrossIsolation([string]$RootDir, [string]$SelfName, [string[]]$OtherUiNames) {
    $nugetCfg = Join-Path $RootDir "nuget.config"
    Assert-Condition (Test-Path $nugetCfg) "[$SelfName] Missing nuget.config"
    $ncTxt = Get-Content -Raw $nugetCfg
    Assert-Condition ($ncTxt.IndexOf("packageSourceMapping", [StringComparison]::OrdinalIgnoreCase) -ge 0) "[$SelfName] nuget.config missing packageSourceMapping"
    Assert-Condition ($ncTxt.IndexOf("RobotHmi.*", [StringComparison]::OrdinalIgnoreCase) -ge 0) "[$SelfName] nuget.config missing RobotHmi.* lock"
    Assert-Condition ($ncTxt.IndexOf("local-sdk-feed", [StringComparison]::OrdinalIgnoreCase) -ge 0) "[$SelfName] nuget.config missing local-sdk-feed"

    $projFiles = Get-ChildItem -Recurse -File $RootDir -Include *.csproj,*.sln,nuget.config | Where-Object { $_.FullName -notmatch '\\(bin|obj)\\' }
    $crossTokens = @("repo-hmi\", "repo-hmi/", "..\repo-", "../repo-", ("Robot_" + "controller"), "repo-core-kernel", "repo-controller-app", "repo-perception-ai") + $OtherUiNames
    foreach ($pf in $projFiles) {
        $txt = Get-Content -Raw $pf.FullName
        foreach ($tok in $crossTokens) {
            Assert-Condition ($txt.IndexOf($tok, [StringComparison]::OrdinalIgnoreCase) -lt 0) "[$SelfName] Cross-repo ref '$tok' in $($pf.Name)"
        }
    }
    $srcDir = Join-Path $RootDir "src"
    if (Test-Path $srcDir) {
        $srcCs = Get-ChildItem -Recurse -File $srcDir -Include *.cs,*.csproj | Where-Object { $_.FullName -notmatch '\\(bin|obj)\\' }
        foreach ($sf in $srcCs) {
            $txt = Get-Content -Raw $sf.FullName
            foreach ($other in $OtherUiNames) {
                Assert-Condition ($txt.IndexOf($other, [StringComparison]::OrdinalIgnoreCase) -lt 0) "[$SelfName] Cross-UI ref '$other' in src/$($sf.Name)"
            }
        }
    }
}

Write-Host "=== B25 Outsource Isolation Gate 1-4 (repo-hmi-studio + CROSS_REPO_3UI) ==="
Write-Host "RepoRoot: $RepoRoot"

# Precheck: 5/5 SDK .nupkg SHA-256 (4 core + RobotHmi.Scene3D.Avalonia per ADR-012)
$studioHashes = Verify-SdkFeedManifest -RootDir $RepoRoot -Label "repo-hmi-studio" -ExpectedCount 5
Assert-Condition (@($studioHashes.Keys | Where-Object { $_ -like "RobotHmi.Scene3D.Avalonia.*.nupkg" }).Count -eq 1) "[repo-hmi-studio] Missing 5th SDK package RobotHmi.Scene3D.Avalonia"
Write-Host "[PRECHECK] 5/5 HMI SDK v0.1.3 .nupkg SHA-256 verified (4 core + RobotHmi.Scene3D.Avalonia)."

# GATE 1: ZeroCoreCheckoutGate (Isolated %TEMP%, 0 C++ checkout, win-x64 + linux-x64 0W/0E + Headless tests + smoke)
$isoDir = Join-Path ([System.IO.Path]::GetTempPath()) ("studio_iso_gate_" + $PID + "_" + [DateTimeOffset]::UtcNow.ToUnixTimeMilliseconds())
New-Item -ItemType Directory -Path $isoDir -Force | Out-Null
$roboArgs = @($RepoRoot, $isoDir, "/E", "/NFL", "/NDL", "/NJH", "/NJS", "/NC", "/NS", "/XD", ".git", "bin", "obj", "TestResults")
& robocopy @roboArgs | Out-Null
Assert-Condition ($LASTEXITCODE -lt 8) "robocopy to $isoDir failed"

Push-Location $isoDir
try {
    dotnet restore RobotHmi.Studio.sln --configfile nuget.config
    Assert-Condition ($LASTEXITCODE -eq 0) "Gate 1 dotnet restore failed"

    dotnet build RobotHmi.Studio.sln -c Release --no-restore -p:TreatWarningsAsErrors=true
    Assert-Condition ($LASTEXITCODE -eq 0) "Gate 1 default build failed"

    dotnet build src\RobotHmi.Studio.App\RobotHmi.Studio.App.csproj -c Release -r win-x64 --no-self-contained -p:TreatWarningsAsErrors=true
    Assert-Condition ($LASTEXITCODE -eq 0) "Gate 1 win-x64 build failed"

    dotnet build src\RobotHmi.Studio.App\RobotHmi.Studio.App.csproj -c Release -r linux-x64 --no-self-contained -p:TreatWarningsAsErrors=true
    Assert-Condition ($LASTEXITCODE -eq 0) "Gate 1 linux-x64 build failed"

    dotnet test RobotHmi.Studio.sln -c Release --no-build --verbosity minimal --filter "Category!=Live3ProcessE2E"
    Assert-Condition ($LASTEXITCODE -eq 0) "Gate 1 dotnet test failed"

    $smokeExe = Join-Path $isoDir "src\RobotHmi.Studio.App\bin\Release\net8.0\win-x64\RobotHmi.Studio.exe"
    $p = Start-Process -FilePath $smokeExe -ArgumentList "--headless-smoke" -PassThru
    $exited = $p.WaitForExit(15000)
    if (-not $exited) { try { $p.Kill($true) } catch {} }
    Assert-Condition ($exited -and $p.ExitCode -eq 0) "Gate 1 RobotHmi.Studio.exe --headless-smoke failed"
}
finally { Pop-Location }
Write-Host "[GATE 1] PASS — ZeroCoreCheckoutGate (win-x64 + linux-x64 + Headless tests + smoke) in $isoDir"

# GATE 2: ZeroPathAndSourceLeakGate (ASCII + UTF-16LE even/odd + IL P/Invoke/WPF/NetMQ + 0 .pdb + 0 MockServer in App)
$appDirs = @(
    (Join-Path $isoDir "src\RobotHmi.Studio.App\bin\Release\net8.0"),
    (Join-Path $isoDir "src\RobotHmi.Studio.App\bin\Release\net8.0\win-x64"),
    (Join-Path $isoDir "src\RobotHmi.Studio.App\bin\Release\net8.0\linux-x64")
)
foreach ($d in $appDirs) {
    $pdbs = @(Get-ChildItem -File $d -Filter *.pdb)
    Assert-Condition ($pdbs.Count -eq 0) "Gate 2 leaked .pdb in $d"
    Assert-Condition (-not (Test-Path (Join-Path $d "RobotHmi.MockServer.dll"))) "Gate 2 MockServer leaked into $d"
    Assert-Condition (Test-Path (Join-Path $d "RobotHmi.Scene3D.Avalonia.dll")) "Gate 2 missing shared RobotHmi.Scene3D.Avalonia.dll in $d"
    $deps = Join-Path $d "RobotHmi.Studio.deps.json"
    Assert-Condition (Test-Path $deps) "Gate 2 missing deps.json in $d"
    $depsTxt = Get-Content -Raw $deps
    foreach ($forbDep in @("RobotHmi.MockServer", "NetMQ", "PresentationFramework", "PresentationCore", "WindowsBase")) {
        Assert-Condition ($depsTxt.IndexOf($forbDep, [StringComparison]::OrdinalIgnoreCase) -lt 0) "Gate 2 forbidden dep '$forbDep' in $deps"
    }
}

$forbiddenBinaryTokens = @(
    ("DEV_CONTEXT" + "_PROJECTs"), ("Users\" + "brand"), ("Users/" + "brand"),
    ("generic_robot" + "_control"), ("Robot_" + "controller"),
    "repo-core-kernel", "repo-controller-app", "repo-perception-ai", "repo-hmi\src", "repo-hmi/src", "NetMQ"
)
$builtBinaries = @(
    (Join-Path $isoDir "src\RobotHmi.Studio.App\bin\Release\net8.0\RobotHmi.Studio.dll"),
    (Join-Path $isoDir "src\RobotHmi.Studio.App\bin\Release\net8.0\win-x64\RobotHmi.Studio.dll"),
    (Join-Path $isoDir "src\RobotHmi.Studio.App\bin\Release\net8.0\win-x64\RobotHmi.Studio.exe"),
    (Join-Path $isoDir "src\RobotHmi.Studio.App\bin\Release\net8.0\linux-x64\RobotHmi.Studio.dll"),
    (Join-Path $isoDir "src\RobotHmi.Studio.App\bin\Release\net8.0\linux-x64\RobotHmi.Studio")
)
foreach ($bin in $builtBinaries) {
    Assert-Condition (Test-Path $bin) "Missing built binary $bin"
    $bytes = [System.IO.File]::ReadAllBytes($bin)
    $ascii = [System.Text.Encoding]::ASCII.GetString($bytes)
    $u16Even = [System.Text.Encoding]::Unicode.GetString($bytes, 0, $bytes.Length - ($bytes.Length % 2))
    $u16Odd = if ($bytes.Length -gt 2) { [System.Text.Encoding]::Unicode.GetString($bytes, 1, ($bytes.Length - 1) - (($bytes.Length - 1) % 2)) } else { "" }
    foreach ($tok in $forbiddenBinaryTokens) {
        Assert-Condition ($ascii.IndexOf($tok, [StringComparison]::OrdinalIgnoreCase) -lt 0) "Gate 2 ASCII leak '$tok' in $(Split-Path -Leaf $bin)"
        Assert-Condition ($u16Even.IndexOf($tok, [StringComparison]::OrdinalIgnoreCase) -lt 0) "Gate 2 UTF16-even leak '$tok' in $(Split-Path -Leaf $bin)"
        Assert-Condition ($u16Odd.IndexOf($tok, [StringComparison]::OrdinalIgnoreCase) -lt 0) "Gate 2 UTF16-odd leak '$tok' in $(Split-Path -Leaf $bin)"
    }
    if (-not [System.IO.Path]::GetExtension($bin).Equals(".dll", [StringComparison]::OrdinalIgnoreCase)) { continue }
    $fs = [System.IO.File]::OpenRead($bin)
    try {
        $pe = [System.Reflection.PortableExecutable.PEReader]::new($fs)
        try {
            $mr = [System.Reflection.Metadata.PEReaderExtensions]::GetMetadataReader($pe)
            foreach ($h in $mr.AssemblyReferences) {
                $an = $mr.GetString($mr.GetAssemblyReference($h).Name)
                foreach ($fa in @("NetMQ", "PresentationFramework", "PresentationCore", "WindowsBase", "RobotHmi.MockServer")) {
                    Assert-Condition ($an.IndexOf($fa, [StringComparison]::OrdinalIgnoreCase) -lt 0) "Gate 2 forbidden AssemblyReference '$an'"
                }
            }
            foreach ($h in $mr.MethodDefinitions) {
                $md = $mr.GetMethodDefinition($h)
                Assert-Condition (-not $md.Attributes.HasFlag([System.Reflection.MethodAttributes]::PinvokeImpl)) "Gate 2 PinvokeImpl in $($mr.GetString($md.Name))"
                Assert-Condition (-not $md.ImplAttributes.HasFlag([System.Reflection.MethodImplAttributes]::InternalCall)) "Gate 2 InternalCall in $($mr.GetString($md.Name))"
            }
            foreach ($h in $mr.TypeReferences) {
                $tn = $mr.GetString($mr.GetTypeReference($h).Name)
                Assert-Condition ($tn -notin @("DllImportAttribute", "LibraryImportAttribute", "UnmanagedCallersOnlyAttribute", "NativeLibrary")) "Gate 2 forbidden interop TypeRef '$tn'"
            }
        } finally { $pe.Dispose() }
    } finally { $fs.Dispose() }
}

$propsText = Get-Content -Raw (Join-Path $isoDir "Directory.Build.props")
Assert-Condition ($propsText.IndexOf("<AllowUnsafeBlocks>false</AllowUnsafeBlocks>", [StringComparison]::Ordinal) -ge 0) "Gate 2 AllowUnsafeBlocks must be false"

$unsafeRegex = [regex]::new('\bunsafe\s+(class|struct|interface|static|void|readonly|ref|partial|\{|public|private|internal|protected|extern|delegate|fixed|stackalloc)')
$forbiddenSrcTokens = @("NetMQ", "PresentationFramework", "PresentationCore", "WindowsBase", "RobotHmi.MockServer", "repo-core-kernel", "repo-contracts", "repo-hardware", "repo-controller-app", "repo-perception-ai", "DllImport", "LibraryImport", "<AllowUnsafeBlocks>true</AllowUnsafeBlocks>")
foreach ($sf in (Get-ChildItem -Recurse -File (Join-Path $isoDir "src") | Where-Object { $_.FullName -notmatch '\\(bin|obj)\\' -and $_.Extension -in @(".cs", ".axaml", ".csproj") })) {
    $txt = Get-Content -Raw $sf.FullName
    foreach ($tok in $forbiddenSrcTokens) { Assert-Condition ($txt.IndexOf($tok, [StringComparison]::OrdinalIgnoreCase) -lt 0) "Gate 2 forbidden src token '$tok' in $($sf.Name)" }
    if ($sf.Extension -eq ".cs") { Assert-Condition (-not $unsafeRegex.IsMatch($txt)) "Gate 2 C# unsafe in $($sf.Name)" }
}
foreach ($tf in (Get-ChildItem -Recurse -File (Join-Path $isoDir "tests") | Where-Object { $_.FullName -notmatch '\\(bin|obj)\\' -and $_.Extension -in @(".cs", ".csproj") })) {
    $txt = Get-Content -Raw $tf.FullName
    foreach ($tok in @(("DEV_CONTEXT" + "_PROJECTs"), ("Users\" + "brand"), ("Users/" + "brand"), ("generic_robot" + "_control"))) {
        Assert-Condition ($txt.IndexOf($tok, [StringComparison]::OrdinalIgnoreCase) -lt 0) "Gate 2 host path leak '$tok' in tests/$($tf.Name)"
    }
}
Write-Host "[GATE 2] PASS — ZeroPathAndSourceLeakGate (0 PDB, 0 P/Invoke, 0 unsafe, 0 WPF, 0 NetMQ, 0 MockServer in App)"

# GATE 3: CrossUiIsolationGate + CROSS_REPO_3UI (Studio + KUKA + Cobot)
Verify-RepoCrossIsolation -RootDir $isoDir -SelfName "repo-hmi-studio" -OtherUiNames @("repo-hmi-kuka", "repo-hmi-cobot")

$parentDir = Split-Path -Parent $RepoRoot
if ([string]::IsNullOrWhiteSpace($KukaRepoRoot)) {
    $candKuka = Join-Path $parentDir "repo-hmi-kuka"
    if (Test-Path $candKuka) { $KukaRepoRoot = $candKuka }
}
if ([string]::IsNullOrWhiteSpace($CobotRepoRoot)) {
    $candCobot = Join-Path $parentDir "repo-hmi-cobot"
    if (Test-Path $candCobot) { $CobotRepoRoot = $candCobot }
}

if ((-not [string]::IsNullOrWhiteSpace($KukaRepoRoot)) -and (Test-Path $KukaRepoRoot) -and
    (-not [string]::IsNullOrWhiteSpace($CobotRepoRoot)) -and (Test-Path $CobotRepoRoot)) {
    $kukaHashes = Verify-SdkFeedManifest -RootDir $KukaRepoRoot -Label "repo-hmi-kuka" -ExpectedCount 4 -ForbidAvaloniaPkg $true
    $cobotHashes = Verify-SdkFeedManifest -RootDir $CobotRepoRoot -Label "repo-hmi-cobot" -ExpectedCount 5
    $coreKeys = @($studioHashes.Keys | Where-Object { $_ -notlike "RobotHmi.Scene3D.Avalonia.*" })
    $avaloniaKeys = @($studioHashes.Keys | Where-Object { $_ -like "RobotHmi.Scene3D.Avalonia.*" })
    Assert-Condition ($coreKeys.Count -eq 4 -and $avaloniaKeys.Count -eq 1) "CROSS_REPO_3UI unexpected SDK package layout"
    foreach ($pkgKey in $coreKeys) {
        Assert-Condition ($kukaHashes.ContainsKey($pkgKey) -and $kukaHashes[$pkgKey] -eq $studioHashes[$pkgKey]) "CROSS_REPO_3UI core SDK hash mismatch between studio and kuka on $pkgKey"
        Assert-Condition ($cobotHashes.ContainsKey($pkgKey) -and $cobotHashes[$pkgKey] -eq $studioHashes[$pkgKey]) "CROSS_REPO_3UI core SDK hash mismatch between studio and cobot on $pkgKey"
    }
    foreach ($avKey in $avaloniaKeys) {
        Assert-Condition ($cobotHashes.ContainsKey($avKey) -and $cobotHashes[$avKey] -eq $studioHashes[$avKey]) "CROSS_REPO_3UI Avalonia SDK hash mismatch between studio and cobot on $avKey"
    }
    Verify-RepoCrossIsolation -RootDir $KukaRepoRoot -SelfName "repo-hmi-kuka" -OtherUiNames @("repo-hmi-cobot", "repo-hmi-studio")
    Verify-RepoCrossIsolation -RootDir $CobotRepoRoot -SelfName "repo-hmi-cobot" -OtherUiNames @("repo-hmi-kuka", "repo-hmi-studio")
    Write-Host "[GATE 3] PASS — CrossUiIsolationGate (CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS; 4-core 3/3 + Scene3D.Avalonia 2/2 + KUKA 0-Avalonia)"
}
else {
    Write-Host "[GATE 3] PASS — CrossUiIsolationGate (STUDIO_ISOLATED_PASS; sibling KUKA/Cobot roots not supplied)"
}

# GATE 4: AntiFakeTelemetryGate
Push-Location $isoDir
try {
    dotnet test RobotHmi.Studio.sln -c Release --no-build --verbosity minimal --filter "Category!=Live3ProcessE2E&(FullyQualifiedName~StudioOlpShellTests|FullyQualifiedName~StudioAiComposerAndGateR3Tests|FullyQualifiedName~StudioFlywheelAndReplayTests|FullyQualifiedName~StudioAdversarialReviewRegressionTests)"
    Assert-Condition ($LASTEXITCODE -eq 0) "Gate 4 AntiFakeTelemetryGate failed"
}
finally { Pop-Location }
Write-Host "[GATE 4] PASS — AntiFakeTelemetryGate (F058 <= 250 ms + ADR-010 64-corner Gate + D1..D10 Replay < 1 ms + Shadow Canary 2-step TOCTOU verified)"
Write-Host "=== ALL 4 STUDIO OUTSOURCE ISOLATION GATES PASSED (Isolated dir: $isoDir) ==="
