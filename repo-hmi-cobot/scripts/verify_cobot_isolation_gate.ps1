param(
    [string]$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path,
    [string]$KukaRepoRoot = ""
)

$ErrorActionPreference = "Stop"
Add-Type -AssemblyName System.Reflection.Metadata

function Assert-Condition([bool]$Cond, [string]$Message) {
    if (-not $Cond) { throw "ISOLATION_GATE_FAIL: $Message" }
}

Write-Host "=== B25 Outsource Isolation Gate 1-4 (repo-hmi-cobot) ==="
Write-Host "RepoRoot: $RepoRoot"

# Precheck: 5/5 SDK v0.1.6 .nupkg SHA-256 (4 core + RobotHmi.Scene3D.Avalonia per ADR-012)
$shaManifest = Join-Path $RepoRoot "local-sdk-feed\SDK_FEED_SHA256.txt"
Assert-Condition (Test-Path -LiteralPath $shaManifest) "Missing local-sdk-feed/SDK_FEED_SHA256.txt"
$allNupkgs = @(Get-ChildItem -File -LiteralPath (Join-Path $RepoRoot "local-sdk-feed") -Filter *.nupkg)
Assert-Condition ($allNupkgs.Count -eq 5) "Expected 5 .nupkg files in local-sdk-feed, found $($allNupkgs.Count)"
foreach ($np in $allNupkgs) {
    Assert-Condition ($np.Name.EndsWith(".0.1.6.nupkg", [StringComparison]::OrdinalIgnoreCase)) "Expected HMI SDK v0.1.6 .nupkg, found $($np.Name)"
}
$avaloniaNupkgs = @($allNupkgs | Where-Object { $_.Name -eq "RobotHmi.Scene3D.Avalonia.0.1.6.nupkg" })
Assert-Condition ($avaloniaNupkgs.Count -eq 1) "Expected exactly 1 RobotHmi.Scene3D.Avalonia.0.1.6.nupkg in local-sdk-feed (ADR-012)"
$manifestLines = @(Get-Content -LiteralPath $shaManifest | Where-Object { $_.Trim().Length -gt 0 })
Assert-Condition ($manifestLines.Count -eq 5) "Expected 5 hashes in SDK_FEED_SHA256.txt"
$cobotHashes = @{}
foreach ($line in $manifestLines) {
    $parts = @($line.Trim() -split '\s+')
    Assert-Condition ($parts.Count -eq 2) "Malformed SHA-256 manifest line: $line"
    Assert-Condition ($parts[1].IndexOfAny([char[]]@('\', '/')) -lt 0) "Path separator forbidden in SDK_FEED_SHA256.txt: $($parts[1])"
    Assert-Condition ($parts[1].EndsWith(".0.1.6.nupkg", [StringComparison]::OrdinalIgnoreCase)) "Manifest entry must reference v0.1.6 .nupkg: $($parts[1])"
    Assert-Condition (-not $cobotHashes.ContainsKey($parts[1])) "Duplicate package entry in SDK_FEED_SHA256.txt: $($parts[1])"
    $pkgPath = Join-Path $RepoRoot "local-sdk-feed\$($parts[1])"
    Assert-Condition (Test-Path -LiteralPath $pkgPath) "Missing SDK package $($parts[1])"
    $actual = (Get-FileHash -Algorithm SHA256 -LiteralPath $pkgPath).Hash.ToUpperInvariant()
    Assert-Condition ($actual -eq $parts[0].ToUpperInvariant()) "SHA-256 mismatch on $($parts[1])"
    $cobotHashes[$parts[1]] = $actual
}
Assert-Condition ($cobotHashes.Count -eq 5) "Expected 5 unique v0.1.6 SDK entries"
$seenPkgs = [System.Collections.Generic.HashSet[string]]::new([string[]]@($cobotHashes.Keys), [StringComparer]::OrdinalIgnoreCase)
Assert-Condition ($seenPkgs.SetEquals([string[]]@($allNupkgs.Name))) "SDK_FEED_SHA256.txt package set mismatch with local-sdk-feed/*.nupkg"
Write-Host "[PRECHECK] 5/5 HMI SDK v0.1.6 .nupkg SHA-256 verified (4 core + RobotHmi.Scene3D.Avalonia per ADR-012)."

# GATE 1: ZeroCoreCheckoutGate (Isolated %TEMP%, 0 C++ checkout, win-x64 + linux-x64 0W/0E + Headless tests + smoke)
$isoDir = Join-Path ([System.IO.Path]::GetTempPath()) ("cobot_iso_gate_" + $PID + "_" + [DateTimeOffset]::UtcNow.ToUnixTimeMilliseconds())
New-Item -ItemType Directory -Path $isoDir -Force | Out-Null
$roboArgs = @($RepoRoot, $isoDir, "/E", "/NFL", "/NDL", "/NJH", "/NJS", "/NC", "/NS", "/XF", ".git", "/XD", ".git", "bin", "obj", "TestResults")
& robocopy @roboArgs | Out-Null
Assert-Condition ($LASTEXITCODE -lt 8) "robocopy to $isoDir failed"

Push-Location $isoDir
try {
    dotnet restore RobotHmi.Cobot.sln --configfile nuget.config
    Assert-Condition ($LASTEXITCODE -eq 0) "Gate 1 dotnet restore failed"

    dotnet build RobotHmi.Cobot.sln -c Release --no-restore -p:TreatWarningsAsErrors=true
    Assert-Condition ($LASTEXITCODE -eq 0) "Gate 1 default build failed"

    dotnet build src\RobotHmi.Cobot.App\RobotHmi.Cobot.App.csproj -c Release -r win-x64 --no-self-contained -p:TreatWarningsAsErrors=true
    Assert-Condition ($LASTEXITCODE -eq 0) "Gate 1 win-x64 build failed"

    dotnet build src\RobotHmi.Cobot.App\RobotHmi.Cobot.App.csproj -c Release -r linux-x64 --no-self-contained -p:TreatWarningsAsErrors=true
    Assert-Condition ($LASTEXITCODE -eq 0) "Gate 1 linux-x64 build failed"

    dotnet test RobotHmi.Cobot.sln -c Release --no-build --verbosity minimal --filter "Category!=Live3ProcessE2E" -- xUnit.MaxParallelThreads=2
    Assert-Condition ($LASTEXITCODE -eq 0) "Gate 1 dotnet test failed"

    $smokeExe = Join-Path $isoDir "src\RobotHmi.Cobot.App\bin\Release\net8.0\win-x64\RobotHmi.Cobot.exe"
    $p = Start-Process -FilePath $smokeExe -ArgumentList "--headless-smoke" -NoNewWindow -PassThru
    $exited = $p.WaitForExit(15000)
    if (-not $exited) { try { $p.Kill($true) } catch {} }
    Assert-Condition ($exited -and $p.ExitCode -eq 0) "Gate 1 RobotHmi.Cobot.exe --headless-smoke failed (exited=$exited exitCode=$($p.ExitCode))"
}
finally { Pop-Location }
Write-Host "[GATE 1] PASS — ZeroCoreCheckoutGate (win-x64 + linux-x64 + Headless tests + smoke) in $isoDir"

# GATE 2: ZeroPathAndSourceLeakGate (ASCII + UTF-16LE even/odd + IL P/Invoke/WPF/NetMQ + 0 .pdb + 0 MockServer in App)
$appDirs = @(
    (Join-Path $isoDir "src\RobotHmi.Cobot.App\bin\Release\net8.0"),
    (Join-Path $isoDir "src\RobotHmi.Cobot.App\bin\Release\net8.0\win-x64"),
    (Join-Path $isoDir "src\RobotHmi.Cobot.App\bin\Release\net8.0\linux-x64")
)
foreach ($d in $appDirs) {
    $pdbs = @(Get-ChildItem -File -LiteralPath $d -Filter *.pdb)
    Assert-Condition ($pdbs.Count -eq 0) "Gate 2 leaked .pdb in $d"
    Assert-Condition (-not (Test-Path -LiteralPath (Join-Path $d "RobotHmi.MockServer.dll"))) "Gate 2 MockServer leaked into $d"
    Assert-Condition (Test-Path -LiteralPath (Join-Path $d "RobotHmi.Scene3D.Avalonia.dll")) "Gate 2 missing RobotHmi.Scene3D.Avalonia.dll in $d"
    $deps = Join-Path $d "RobotHmi.Cobot.deps.json"
    Assert-Condition (Test-Path -LiteralPath $deps) "Gate 2 missing deps.json in $d"
    $depsTxt = Get-Content -Raw -LiteralPath $deps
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
    (Join-Path $isoDir "src\RobotHmi.Cobot.App\bin\Release\net8.0\RobotHmi.Cobot.dll"),
    (Join-Path $isoDir "src\RobotHmi.Cobot.App\bin\Release\net8.0\win-x64\RobotHmi.Cobot.dll"),
    (Join-Path $isoDir "src\RobotHmi.Cobot.App\bin\Release\net8.0\win-x64\RobotHmi.Cobot.exe"),
    (Join-Path $isoDir "src\RobotHmi.Cobot.App\bin\Release\net8.0\linux-x64\RobotHmi.Cobot.dll"),
    (Join-Path $isoDir "src\RobotHmi.Cobot.App\bin\Release\net8.0\linux-x64\RobotHmi.Cobot")
)
foreach ($bin in $builtBinaries) {
    Assert-Condition (Test-Path -LiteralPath $bin) "Missing built binary $bin"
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

$propsText = Get-Content -Raw -LiteralPath (Join-Path $isoDir "Directory.Build.props")
Assert-Condition ($propsText.IndexOf("<AllowUnsafeBlocks>false</AllowUnsafeBlocks>", [StringComparison]::Ordinal) -ge 0) "Gate 2 AllowUnsafeBlocks must be false"

$unsafeRegex = [regex]::new('\bunsafe\s+(class|struct|interface|static|void|readonly|ref|partial|\{|public|private|internal|protected|extern|delegate|fixed|stackalloc)')
$forbiddenSrcTokens = @("NetMQ", "PresentationFramework", "PresentationCore", "WindowsBase", "RobotHmi.MockServer", "repo-core-kernel", "repo-contracts", "repo-hardware", "repo-controller-app", "repo-perception-ai", "DllImport", "LibraryImport", "<AllowUnsafeBlocks>true</AllowUnsafeBlocks>")
foreach ($sf in (Get-ChildItem -Recurse -File -LiteralPath (Join-Path $isoDir "src") | Where-Object { $_.FullName -notmatch '\\(bin|obj)\\' -and $_.Extension -in @(".cs", ".axaml", ".csproj") })) {
    $txt = Get-Content -Raw -LiteralPath $sf.FullName
    foreach ($tok in $forbiddenSrcTokens) { Assert-Condition ($txt.IndexOf($tok, [StringComparison]::OrdinalIgnoreCase) -lt 0) "Gate 2 forbidden src token '$tok' in $($sf.Name)" }
    if ($sf.Extension -eq ".cs") { Assert-Condition (-not $unsafeRegex.IsMatch($txt)) "Gate 2 C# unsafe in $($sf.Name)" }
}
foreach ($tf in (Get-ChildItem -Recurse -File -LiteralPath (Join-Path $isoDir "tests") | Where-Object { $_.FullName -notmatch '\\(bin|obj)\\' -and $_.Extension -in @(".cs", ".csproj") })) {
    $txt = Get-Content -Raw -LiteralPath $tf.FullName
    foreach ($tok in @(("DEV_CONTEXT" + "_PROJECTs"), ("Users\" + "brand"), ("Users/" + "brand"), ("generic_robot" + "_control"))) {
        Assert-Condition ($txt.IndexOf($tok, [StringComparison]::OrdinalIgnoreCase) -lt 0) "Gate 2 host path leak '$tok' in tests/$($tf.Name)"
    }
}
Write-Host "[GATE 2] PASS — ZeroPathAndSourceLeakGate (0 PDB, 0 P/Invoke, 0 unsafe, 0 WPF, 0 NetMQ, 0 MockServer in App)"

# GATE 3: CrossUiIsolationGate
$projFiles = Get-ChildItem -Recurse -File -LiteralPath $isoDir | Where-Object { $_.FullName -notmatch '\\(bin|obj)\\' -and ($_.Extension -in @(".csproj", ".sln") -or $_.Name -eq "nuget.config") }
$crossUiTokens = @("repo-hmi\", "repo-hmi/", "repo-hmi-kuka", "repo-hmi-studio", "..\repo-", "../repo-", ("Robot_" + "controller"))
foreach ($pf in $projFiles) {
    $txt = Get-Content -Raw -LiteralPath $pf.FullName
    foreach ($tok in $crossUiTokens) { Assert-Condition ($txt.IndexOf($tok, [StringComparison]::OrdinalIgnoreCase) -lt 0) "Gate 3 cross-repo ref '$tok' in $($pf.Name)" }
}
if (-not [string]::IsNullOrWhiteSpace($KukaRepoRoot)) {
    $kukaFeedDir = Join-Path $KukaRepoRoot "local-sdk-feed"
    $kukaManifest = Join-Path $kukaFeedDir "SDK_FEED_SHA256.txt"
    Assert-Condition (Test-Path -LiteralPath $kukaManifest) "Gate 3 CROSS_REPO_2UI missing KUKA SDK_FEED_SHA256.txt at $kukaManifest"
    $kukaDiskNupkgs = @(Get-ChildItem -File -LiteralPath $kukaFeedDir -Filter *.nupkg)
    Assert-Condition ($kukaDiskNupkgs.Count -eq 4) "Gate 3 CROSS_REPO_2UI expected 4 .nupkg files on disk in KUKA feed, found $($kukaDiskNupkgs.Count)"
    $kukaLines = @(Get-Content -LiteralPath $kukaManifest | Where-Object { $_.Trim().Length -gt 0 })
    Assert-Condition ($kukaLines.Count -eq 4) "Gate 3 CROSS_REPO_2UI expected 4 KUKA v0.1.6 SDK hashes, found $($kukaLines.Count)"
    $kukaHashes = @{}
    foreach ($kl in $kukaLines) {
        $kp = @($kl.Trim() -split '\s+')
        Assert-Condition ($kp.Count -eq 2 -and $kp[1].IndexOfAny([char[]]@('\', '/')) -lt 0 -and $kp[1].EndsWith(".0.1.6.nupkg", [StringComparison]::OrdinalIgnoreCase)) "Gate 3 CROSS_REPO_2UI invalid KUKA manifest entry: $kl"
        Assert-Condition ($kp[1].IndexOf("Avalonia", [StringComparison]::OrdinalIgnoreCase) -lt 0) "Gate 3 CROSS_REPO_2UI ADR-012 violation: Avalonia package in KUKA feed: $($kp[1])"
        Assert-Condition (-not $kukaHashes.ContainsKey($kp[1])) "Gate 3 CROSS_REPO_2UI duplicate KUKA manifest entry: $($kp[1])"
        $kPath = Join-Path $kukaFeedDir $kp[1]
        Assert-Condition (Test-Path -LiteralPath $kPath) "Gate 3 CROSS_REPO_2UI missing KUKA package $($kp[1])"
        $kAct = (Get-FileHash -Algorithm SHA256 -LiteralPath $kPath).Hash.ToUpperInvariant()
        Assert-Condition ($kAct -eq $kp[0].ToUpperInvariant()) "Gate 3 CROSS_REPO_2UI KUKA hash mismatch on $($kp[1])"
        $kukaHashes[$kp[1]] = $kAct
    }
    Assert-Condition ($kukaHashes.Count -eq 4) "Gate 3 CROSS_REPO_2UI expected 4 unique KUKA core packages"
    $kukaSeen = [System.Collections.Generic.HashSet[string]]::new([string[]]@($kukaHashes.Keys), [StringComparer]::OrdinalIgnoreCase)
    Assert-Condition ($kukaSeen.SetEquals([string[]]@($kukaDiskNupkgs.Name))) "Gate 3 CROSS_REPO_2UI KUKA manifest set mismatch with disk .nupkg files"
    foreach ($kPkg in $kukaHashes.Keys) {
        Assert-Condition ($cobotHashes.ContainsKey($kPkg) -and $cobotHashes[$kPkg] -eq $kukaHashes[$kPkg]) "Gate 3 CROSS_REPO_2UI SHA-256 parity mismatch between Cobot and KUKA on $kPkg"
    }
    Write-Host "[GATE 3] PASS — CrossUiIsolationGate (COBOT_ISOLATED_PASS; CROSS_REPO_2UI=PASS: 4-core v0.1.6 SHA-256 Cobot==KUKA, KUKA 0-Avalonia, Cobot 5-pkg)"
} else {
    Write-Host "[GATE 3] PASS — CrossUiIsolationGate (COBOT_ISOLATED_PASS; CROSS_REPO_2UI=DEFER_SIBLING_NOT_SUPPLIED)"
}

# GATE 4: AntiFakeTelemetryGate
Push-Location $isoDir
try {
    dotnet test RobotHmi.Cobot.sln -c Release --no-build --verbosity minimal --filter "Category!=Live3ProcessE2E&(FullyQualifiedName~CobotDaemonSafetyR3Tests|FullyQualifiedName~CobotShellAndViewportTests|FullyQualifiedName~CobotPolyScopeAndTechPacksTests|FullyQualifiedName~CobotAdversarialReviewRegressionTests|FullyQualifiedName~CobotSdk013Scene3dAndFzg1Tests|FullyQualifiedName~CobotStudioJobUnifyTests|FullyQualifiedName~CobotCapabilitiesU4bTests|FullyQualifiedName~CobotControlAuthU3bTests)" -- xUnit.MaxParallelThreads=1
    Assert-Condition ($LASTEXITCODE -eq 0) "Gate 4 AntiFakeTelemetryGate failed"
}
finally { Pop-Location }
Write-Host "[GATE 4] PASS — AntiFakeTelemetryGate (F058 <= 250 ms + Deadman < 50 ms + #BSTEP + PolyScope verified)"
Write-Host "=== ALL 4 COBOT OUTSOURCE ISOLATION GATES PASSED (Isolated dir: $isoDir) ==="
