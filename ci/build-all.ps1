# build-all.ps1 - shared board build entry point for local use and GitHub Actions.
# Keep comments ASCII-only because Windows PowerShell 5.1 reads BOM-less files as ANSI.
[CmdletBinding(DefaultParameterSetName = 'Build')]
param(
    [Parameter(Mandatory = $true, ParameterSetName = 'ListMatrix')]
    [switch]$ListMatrix,

    [Parameter(ParameterSetName = 'Build')]
    [string]$Board,

    [Parameter(ParameterSetName = 'Build')]
    [string]$Uv4 = $(if ($env:UV4) { $env:UV4 } else { 'F:\Keil\UV4\UV4.exe' }),

    [Parameter(ParameterSetName = 'Build')]
    [string]$OutputDirectory,

    [Parameter(ParameterSetName = 'Build')]
    [switch]$AllowWarnings
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$configPath = Join-Path $PSScriptRoot 'boards.psd1'
$config = Import-PowerShellDataFile -Path $configPath
if (-not $config.Contains('Boards')) {
    throw ('Board config is missing Boards in {0}' -f $configPath)
}
$boards = @($config.Boards)

if ($boards.Count -eq 0) {
    throw ('No boards found in {0}' -f $configPath)
}

$boardNames = @{}
foreach ($entry in $boards) {
    foreach ($property in @('Name', 'Artifact', 'Project', 'Hex')) {
        if (-not $entry.Contains($property) -or [string]::IsNullOrWhiteSpace([string]$entry[$property])) {
            throw ('Board config is missing {0} in {1}' -f $property, $configPath)
        }
    }

    $name = [string]$entry.Name
    if ($boardNames.ContainsKey($name)) {
        throw ('Duplicate board name {0} in {1}' -f $name, $configPath)
    }
    $boardNames[$name] = $true

    $projectPath = Join-Path $repoRoot ([string]$entry.Project -replace '/', '\')
    if (-not (Test-Path -LiteralPath $projectPath -PathType Leaf)) {
        throw ('Project not found for {0}: {1}' -f $name, $projectPath)
    }

    $hexParent = Split-Path -Parent (Join-Path $repoRoot ([string]$entry.Hex -replace '/', '\'))
    if (-not (Test-Path -LiteralPath $hexParent -PathType Container)) {
        throw ('Hex output directory not found for {0}: {1}' -f $name, $hexParent)
    }
}

if ($ListMatrix) {
    $include = @(
        foreach ($entry in $boards) {
            [PSCustomObject]@{
                board    = [string]$entry.Name
                artifact = [string]$entry.Artifact
                project  = [string]$entry.Project
                hex      = [string]$entry.Hex
            }
        }
    )
    $matrix = [PSCustomObject]@{ include = $include }
    Write-Output ($matrix | ConvertTo-Json -Compress -Depth 5)
    return
}

function Assert-CommonLock {
    $manifestPath = Join-Path $repoRoot 'MANIFEST.md'
    $submodulePath = Join-Path $repoRoot 'external\rm-common'

    if (-not (Test-Path -LiteralPath $manifestPath -PathType Leaf)) {
        throw 'Missing MANIFEST.md'
    }
    if (-not (Test-Path -LiteralPath $submodulePath -PathType Container)) {
        throw ('Missing submodule directory: {0}' -f $submodulePath)
    }

    $manifest = Get-Content -LiteralPath $manifestPath -Raw
    $match = [regex]::Match($manifest, '(?m)^rm-common:\s*([0-9a-fA-F]{40})\s*$')
    if (-not $match.Success) {
        throw 'MANIFEST.md does not contain a valid rm-common commit'
    }
    $expected = $match.Groups[1].Value.ToLowerInvariant()

    $actual = & git -C $submodulePath rev-parse HEAD 2>$null
    if ($LASTEXITCODE -ne 0 -or [string]::IsNullOrWhiteSpace([string]$actual)) {
        throw 'Unable to read the rm-common submodule commit'
    }
    $actual = ([string]$actual).Trim().ToLowerInvariant()

    if ($actual -ne $expected) {
        throw ('rm-common mismatch: MANIFEST={0} submodule={1}' -f $expected, $actual)
    }
    Write-Output ('rm-common locked: {0}' -f $actual)
}

if ($Board) {
    $selectedBoards = @($boards | Where-Object { [string]$_.Name -eq $Board })
    if ($selectedBoards.Count -eq 0) {
        throw ('Unknown board {0}. Available boards: {1}' -f $Board, ($boardNames.Keys -join ', '))
    }
} else {
    $selectedBoards = $boards
}

Assert-CommonLock

if (-not (Test-Path -LiteralPath $Uv4 -PathType Leaf)) {
    throw ('Keil UV4 not found: {0}' -f $Uv4)
}
$Uv4 = (Resolve-Path -LiteralPath $Uv4).Path

if ([string]::IsNullOrWhiteSpace($OutputDirectory)) {
    $OutputDirectory = Join-Path $repoRoot 'ci\logs'
} elseif (-not [IO.Path]::IsPathRooted($OutputDirectory)) {
    $OutputDirectory = Join-Path $repoRoot $OutputDirectory
}
New-Item -ItemType Directory -Force -Path $OutputDirectory | Out-Null

$results = @()
$failures = 0

foreach ($entry in $selectedBoards) {
    $projectPath = (Resolve-Path -LiteralPath (Join-Path $repoRoot ([string]$entry.Project -replace '/', '\'))).Path
    $logPath = Join-Path $OutputDirectory ([string]$entry.Artifact + '.log')
    if (Test-Path -LiteralPath $logPath) {
        Remove-Item -LiteralPath $logPath -Force
    }

    Write-Output ('Building {0} ...' -f $entry.Name)
    $quote = [char]34
    $arguments = '-b {0}{1}{0} -o {0}{2}{0} -j0' -f $quote, $projectPath, $logPath
    $process = Start-Process -FilePath $Uv4 -ArgumentList $arguments -Wait -PassThru
    $exitCode = $process.ExitCode
    $ok = ($exitCode -eq 0) -or ($AllowWarnings -and $exitCode -eq 1)

    $hexPattern = Join-Path $repoRoot ([string]$entry.Hex -replace '/', '\')
    $hexFiles = @()
    if ($ok) {
        $hexFiles = @(Get-ChildItem -Path $hexPattern -File | Sort-Object LastWriteTime -Descending)
        if ($hexFiles.Count -eq 0) {
            $ok = $false
            Write-Output ('ERROR: build produced no Hex file for {0}: {1}' -f $entry.Name, $hexPattern)
        }
    }

    if ($ok) {
        $hexMetadata = @()
        foreach ($hexFile in $hexFiles) {
            $copiedHex = Join-Path $OutputDirectory $hexFile.Name
            Copy-Item -LiteralPath $hexFile.FullName -Destination $copiedHex -Force
            $hash = Get-FileHash -LiteralPath $copiedHex -Algorithm SHA256
            $hexMetadata += [PSCustomObject]@{
                file   = $hexFile.Name
                bytes  = $hexFile.Length
                sha256 = $hash.Hash.ToLowerInvariant()
            }
        }

        $repoCommit = ([string](& git -C $repoRoot rev-parse HEAD 2>$null)).Trim()
        $commonCommit = ([string](& git -C (Join-Path $repoRoot 'external\rm-common') rev-parse HEAD 2>$null)).Trim()
        $metadata = [ordered]@{
            schemaVersion   = 1
            board           = [string]$entry.Name
            artifact        = [string]$entry.Artifact
            project         = [string]$entry.Project
            repository      = $repoCommit
            rmCommon        = $commonCommit
            uv4             = $Uv4
            builtAtUtc      = (Get-Date).ToUniversalTime().ToString('o')
            hex             = @($hexMetadata)
        }
        $metadataPath = Join-Path $OutputDirectory ([string]$entry.Artifact + '.build-info.json')
        $metadata | ConvertTo-Json -Depth 5 | Set-Content -LiteralPath $metadataPath -Encoding UTF8
    }

    if (-not $ok) {
        $failures++
    }
    $status = if ($ok) { 'OK' } else { 'FAIL' }
    $results += [PSCustomObject]@{
        Name   = [string]$entry.Name
        Code   = $exitCode
        Status = $status
        Log    = $logPath
    }
    Write-Output ('  -> {0} (exit {1})' -f $status, $exitCode)
}

Write-Output '========================'
$results | Format-Table -AutoSize | Out-Host
Write-Output ('TOTAL={0} FAIL={1}' -f $results.Count, $failures)

if ($failures -gt 0) {
    exit 1
}
Write-Output 'ALL SELECTED BOARDS OK.'
exit 0
