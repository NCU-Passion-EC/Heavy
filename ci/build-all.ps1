# build-all.ps1 - local board build matrix + MANIFEST lock check
# ASCII-only comments: Windows PowerShell 5.1 reads BOM-less .ps1 as ANSI.
param(
    [string]$Uv4 = "F:\Keil\UV4\UV4.exe"
)
$ErrorActionPreference = "Stop"

$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$logDir   = Join-Path $PSScriptRoot "logs"
New-Item -ItemType Directory -Force -Path $logDir | Out-Null

# ---- 1. board list: add boards here (explicit; name != dir name) ----
$boards = @(
    @{ Name = 'Gimbal'; Project = 'Gimbal\MDK-ARM\Gimbal.uvprojx' }, 
    @{ Name = 'Custom Controller'; Project = 'Custom Controller\MDK-ARM\Custom Controller.uvprojx' },
    @{ Name = 'Mechanical Arm'; Project = 'Mechanical Arm\MDK-ARM\Arm_Algorithm.uvprojx' }
    # @{ Name = 'Suspend'; Project = 'Suspend Chassis\MDK-ARM\Suspend Chassis.uvprojx' }   # example, after submodule switch
)

# ---- 2. MANIFEST lock check (before building) ----
$fail = 0
$manifest = Join-Path $repoRoot "MANIFEST.md"
if (Test-Path $manifest) {
    $expected = [regex]::Match((Get-Content $manifest -Raw), 'rm-common:\s*([0-9a-fA-F]{40})').Groups[1].Value
    if ($expected) {
        $subStatus = git -C $repoRoot submodule status 2>$null
        $actual = if ($subStatus -match '([0-9a-fA-F]{40})\s+external/rm-common') { $Matches[1] } else { "" }
        Write-Output ("rm-common locked: {0} (MANIFEST expects {1})" -f $actual, $expected)
        if ($actual -ne $expected) {
            Write-Output "MANIFEST MISMATCH: run 'git submodule update --remote external/rm-common' and update MANIFEST.md"
            $fail++
        }
    }
} else {
    Write-Output "WARN: MANIFEST.md not found, skip lock check"
}

# ---- 3. build each board ----
$results = @()
foreach ($b in $boards) {
    $proj = Join-Path $repoRoot $b.Project
    $log  = Join-Path $logDir ($b.Name + ".log")
    Write-Output ("Building {0} ..." -f $b.Name)
    $p = Start-Process -FilePath $Uv4 -ArgumentList '-b', ('"' + $proj + '"'), '-o', ('"' + $log + '"'), '-j0' -Wait -PassThru
    $code = $p.ExitCode
    $ok   = ($code -le 1)
    if (-not $ok) { $fail++ }
    $results += [PSCustomObject]@{ Name = $b.Name; Code = $code; Status = $(if ($ok) { "OK" } else { "FAIL" }) }
    Write-Output ("  -> {0} (exit {1})" -f $(if ($ok) { "OK" } else { "FAIL" }), $code)
}

# ---- 4. summary ----
Write-Output "========================"
$results | Format-Table -AutoSize
Write-Output ("TOTAL={0} FAIL={1}" -f $results.Count, $fail)
if ($fail -gt 0) { exit 1 }
Write-Output "ALL BOARDS OK."
