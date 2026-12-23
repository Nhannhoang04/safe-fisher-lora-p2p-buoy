[CmdletBinding()]
param()
$ErrorActionPreference = 'Stop'
$sourceRoot = Split-Path -Parent $PSScriptRoot
$candidateRoot = Join-Path $sourceRoot 'experimental/ACK_V2_STAGE3'
if (Test-Path -LiteralPath $candidateRoot) { throw 'Candidate exists; refusing to overwrite it.' }
$folders = @('SAFE_FISHER_RAK_V82_OBSERVER', 'SAFE_FISHER_RELAY1_V82_OBSERVER',
  'SAFE_FISHER_RELAY2_V31_V82_OBSERVER', 'SAFE_FISHER_MOTHER_V4_V82_OBSERVER',
  'SAFE_FISHER_HELTEC_V4_BUOY', 'verification', 'future/dashboard',
  'JC_DASHBOARD/SAFE_FISHER_JC')
$copied = @()
foreach ($folder in $folders) {
  $from = Join-Path $sourceRoot $folder
  $to = Join-Path $candidateRoot $folder
  New-Item -ItemType Directory -Path $to -Force | Out-Null
  foreach ($file in (Get-ChildItem -LiteralPath $from -File)) {
    if ($file.Name -eq 'all.inc' -or $file.Name -eq 'prepare_ack_v2.ps1') { continue }
    if ($file.Extension -notin @('.ino','.h','.hpp','.cpp','.py','.ps1','.sh','.md')) { continue }
    $destination = Join-Path $to $file.Name
    Copy-Item -LiteralPath $file.FullName -Destination $destination
    $relative = $folder + '/' + $file.Name
    $sourceHash = (Get-FileHash -LiteralPath $file.FullName -Algorithm SHA256).Hash
    if ((Get-FileHash -LiteralPath $destination -Algorithm SHA256).Hash -ne $sourceHash) {
      throw "Copy mismatch: $relative"
    }
    $copied += @{path=$relative; sha256=$sourceHash}
  }
}
Copy-Item -LiteralPath (Join-Path $sourceRoot 'AGENTS.md') -Destination (Join-Path $candidateRoot 'AGENTS.md')
# This is generated provenance, not firmware source. Preserve original hashes.
$manifest = @{created_utc=[DateTime]::UtcNow.ToString('o'); original_root=$sourceRoot;
  status='isolated_source_snapshot_before_ACK_changes'; files=$copied}
$manifest | ConvertTo-Json -Depth 5 | Set-Content -LiteralPath (Join-Path $candidateRoot 'baseline_manifest.json') -Encoding UTF8
Write-Host "Isolated candidate created: $candidateRoot ($($copied.Count) files verified)."
