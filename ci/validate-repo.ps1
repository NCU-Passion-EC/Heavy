# validate-repo.ps1 - validate multi-repo and generated-file invariants.
[CmdletBinding()]
param()

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$gitModulesPath = Join-Path $repoRoot '.gitmodules'
$manifestPath = Join-Path $repoRoot 'MANIFEST.md'
$submodulePath = Join-Path $repoRoot 'external\rm-common'

if (-not (Test-Path -LiteralPath $gitModulesPath -PathType Leaf)) {
    throw 'Missing .gitmodules'
}

$gitModules = Get-Content -LiteralPath $gitModulesPath -Raw
$paths = @([regex]::Matches($gitModules, '(?m)^\s*path\s*=\s*(.+?)\s*$') | ForEach-Object { $_.Groups[1].Value })
$urls = @([regex]::Matches($gitModules, '(?m)^\s*url\s*=\s*(.+?)\s*$') | ForEach-Object { $_.Groups[1].Value })

if ($paths.Count -ne 1 -or $paths[0] -ne 'external/rm-common') {
    throw 'Expected exactly one submodule path: external/rm-common'
}
if ($urls.Count -ne 1 -or $urls[0] -ne 'https://github.com/NCU-Passion-EC/rm-common.git') {
    throw 'rm-common must use the organization remote URL'
}
if (Test-Path -LiteralPath (Join-Path $repoRoot 'rm-common')) {
    throw 'Unexpected legacy rm-common directory'
}
if (-not (Test-Path -LiteralPath $submodulePath -PathType Container)) {
    throw 'Missing external/rm-common submodule'
}

$tree = ([string](& git -C $repoRoot ls-tree HEAD external/rm-common 2>$null)).Trim()
if ($LASTEXITCODE -ne 0 -or $tree -notmatch '^160000 commit [0-9a-f]{40}\s+external/rm-common$') {
    throw 'external/rm-common is not a tracked Gitlink'
}

$manifest = Get-Content -LiteralPath $manifestPath -Raw
$manifestMatch = [regex]::Match($manifest, '(?m)^rm-common:\s*([0-9a-fA-F]{40})\s*$')
if (-not $manifestMatch.Success) {
    throw 'MANIFEST.md has no valid rm-common lock'
}
$treeCommit = ($tree -split '\s+')[2].ToLowerInvariant()
$manifestCommit = $manifestMatch.Groups[1].Value.ToLowerInvariant()
if ($treeCommit -ne $manifestCommit) {
    throw ('rm-common Gitlink and MANIFEST.md differ: {0} != {1}' -f $treeCommit, $manifestCommit)
}
$actualCommit = ([string](& git -C $submodulePath rev-parse HEAD 2>$null)).Trim().ToLowerInvariant()
if ($LASTEXITCODE -ne 0 -or $actualCommit -ne $manifestCommit) {
    throw ('Checked-out rm-common and MANIFEST.md differ: {0} != {1}' -f $actualCommit, $manifestCommit)
}

$trackedOutputs = @(& git -C $repoRoot ls-files -- '*.hex' '*.log' 'ci/logs/*' 'ci/out/*' 2>$null)
if ($LASTEXITCODE -ne 0) {
    throw 'Unable to inspect tracked build outputs'
}
if ($trackedOutputs.Count -gt 0) {
    throw ('Tracked build outputs are not allowed: {0}' -f ($trackedOutputs -join ', '))
}

$matrix = (& (Join-Path $PSScriptRoot 'build-all.ps1') -ListMatrix | Out-String).Trim()
$parsedMatrix = $matrix | ConvertFrom-Json
if ($parsedMatrix.include.Count -eq 0) {
    throw 'Board matrix is empty'
}

Write-Output ('Repository validation OK: {0} boards, rm-common {1}' -f $parsedMatrix.include.Count, $treeCommit)
