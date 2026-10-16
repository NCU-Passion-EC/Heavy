# update-rm-common.ps1 - pin rm-common to an explicit commit or tag.
[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)]
    [string]$Ref,

    [switch]$NoFetch
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

if ($Ref.StartsWith('-')) {
    throw 'Ref must not start with a dash'
}

$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$submodulePath = Join-Path $repoRoot 'external\rm-common'
$manifestPath = Join-Path $repoRoot 'MANIFEST.md'

if (-not (Test-Path -LiteralPath $submodulePath -PathType Container)) {
    throw ('Missing rm-common submodule: {0}' -f $submodulePath)
}
if (-not (Test-Path -LiteralPath $manifestPath -PathType Leaf)) {
    throw ('Missing dependency manifest: {0}' -f $manifestPath)
}

if (-not $NoFetch) {
    & git -C $submodulePath fetch origin --tags
    if ($LASTEXITCODE -ne 0) {
        throw 'Failed to fetch rm-common'
    }
}

$resolved = ([string](& git -C $submodulePath rev-parse ($Ref + '^{commit}') 2>$null)).Trim()
if ($LASTEXITCODE -ne 0 -or [string]::IsNullOrWhiteSpace($resolved)) {
    throw ('Unable to resolve rm-common ref: {0}' -f $Ref)
}

& git -C $submodulePath checkout --detach $resolved
if ($LASTEXITCODE -ne 0) {
    throw ('Failed to checkout rm-common commit: {0}' -f $resolved)
}

$manifest = Get-Content -LiteralPath $manifestPath -Raw
$updated = [regex]::Replace($manifest, '(?m)^rm-common:\s*[0-9a-fA-F]{40}\s*$', ('rm-common: ' + $resolved))
if ($updated -eq $manifest -and $manifest -notmatch ('rm-common:\s*' + [regex]::Escape($resolved))) {
    throw 'MANIFEST.md does not contain a replaceable rm-common lock entry'
}
$crlf = [string][char]13 + [string][char]10
$normalized = $updated.Replace($crlf, [string][char]10).Replace([string][char]13, [string][char]10)
[IO.File]::WriteAllText($manifestPath, $normalized, (New-Object System.Text.UTF8Encoding($false)))

Write-Output ('rm-common pinned to {0}' -f $resolved)
Write-Output 'Review and commit both external/rm-common and MANIFEST.md together.'
