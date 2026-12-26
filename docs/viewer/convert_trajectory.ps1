# =============================================================================
# convert_trajectory.ps1
#
# Converts a mjpc TrajectoryRecorder .bin file into trajectory_data.js
# for the MuJoCo web viewer. Works on file:// with no server needed.
#
# USAGE:
#   .\convert_trajectory.ps1 -BinFile <path.bin> -XmlFile <model.xml> [-OutFile <out.js>]
#
# EXAMPLE:
#   .\convert_trajectory.ps1 `
#       -BinFile "models\mjpc_trajectory_20261226_BiCycleStable1.bin" `
#       -XmlFile "..\..\mjpc\tasks\BiCycleStable1\BiCycleStable1.xml" `
#       -OutFile "models\trajectory_data.js"
#
# OUTPUT (trajectory_data.js):
#   const TRAJ_FRAMES = <frameCount>;
#   const TRAJ_NQ    = <nq>;
#   const TRAJ_B64   = "<base64>";
#
#   Data layout per frame (Float32):
#     [0]       = time
#     [1..nq]   = qpos[0..nq-1]
#
# Binary format (mjpc TrajectoryRecorder):
#   [0..3]  int32   state_size   (number of float64 per frame)
#   [4..11] int64   frame_count
#   [12..]  frame_count x state_size x float64 (little-endian)
#
# mjSTATE_INTEGRATION field order inside each frame:
#   time(1), qpos(nq), qvel(nv), act(na), warmstart(nv),
#   ctrl(nu), qfrc_applied(nv), xfrc_applied(nbody*6)
#   => time + qpos are always the first (1+nq) float64 values
# =============================================================================

param(
    [Parameter(Mandatory)][string]$BinFile,
    [Parameter(Mandatory)][string]$XmlFile,
    [string]$OutFile = "trajectory_data.js"
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

# Resolve paths relative to current working directory
if (-not [System.IO.Path]::IsPathRooted($BinFile)) { $BinFile = Join-Path (Get-Location) $BinFile }
if (-not [System.IO.Path]::IsPathRooted($XmlFile)) { $XmlFile = Join-Path (Get-Location) $XmlFile }
if (-not [System.IO.Path]::IsPathRooted($OutFile))  { $OutFile  = Join-Path (Get-Location) $OutFile  }

# ── 1. Validate inputs ────────────────────────────────────────────────────────
if (-not (Test-Path $BinFile)) { Write-Error "BinFile not found: $BinFile"; exit 1 }
if (-not (Test-Path $XmlFile)) { Write-Error "XmlFile not found: $XmlFile"; exit 1 }

# ── 2. Count nq from XML ──────────────────────────────────────────────────────
Write-Host "Reading XML: $XmlFile"
[xml]$xml = Get-Content $XmlFile -Encoding UTF8

$nq = 0
$jointInfo = @()

foreach ($node in $xml.SelectNodes("//*")) {
    if ($node.LocalName -eq "freejoint") {
        $n = $node.GetAttribute("name")
        $nq += 7
        $jointInfo += "${n}:free(7)"
    } elseif ($node.LocalName -eq "joint") {
        $n = $node.GetAttribute("name")
        $t = $node.GetAttribute("type")
        if ($t -eq "" -or $t -eq $null) { $t = "hinge" }
        if ($t -eq "free") {
            $nq += 7; $jointInfo += "${n}:free(7)"
        } elseif ($t -eq "ball") {
            $nq += 4; $jointInfo += "${n}:ball(4)"
        } else {
            $nq += 1; $jointInfo += "${n}:${t}(1)"
        }
    }
}

Write-Host "  Joints : $($jointInfo -join ', ')"
Write-Host "  nq     = $nq"

if ($nq -eq 0) {
    Write-Error "No joints found in XML. Check the file and structure."
    exit 1
}

# ── 3. Read binary header ─────────────────────────────────────────────────────
Write-Host "Reading binary: $BinFile"
$bytes      = [System.IO.File]::ReadAllBytes($BinFile)
$stateSize  = [BitConverter]::ToInt32($bytes, 0)
$frameCount = [BitConverter]::ToInt64($bytes, 4)
$dataOffset = 12

Write-Host "  state_size  = $stateSize"
Write-Host "  frame_count = $frameCount"
Write-Host "  file size   = $([math]::Round($bytes.Length / 1KB, 1)) KB"

$expectedSize = $dataOffset + $frameCount * $stateSize * 8
if ($bytes.Length -ne $expectedSize) {
    Write-Warning "File size mismatch: expected $expectedSize, got $($bytes.Length). Continuing anyway."
}

if ($stateSize -lt (1 + $nq)) {
    Write-Error "state_size ($stateSize) < 1+nq ($( 1+$nq )). XML and bin file probably don't match."
    exit 1
}

# ── 4. Extract time + qpos, convert to Float32 ───────────────────────────────
$valPerFrame = 1 + $nq
Write-Host "Extracting $valPerFrame values/frame (time + qpos) from $frameCount frames..."

$outBytes = New-Object byte[] ($frameCount * $valPerFrame * 4)
$outIdx   = 0

for ($f = 0; $f -lt $frameCount; $f++) {
    $base = $dataOffset + $f * $stateSize * 8
    for ($v = 0; $v -lt $valPerFrame; $v++) {
        $d    = [BitConverter]::ToDouble($bytes, $base + $v * 8)
        $f32b = [BitConverter]::GetBytes([float]$d)
        $outBytes[$outIdx++] = $f32b[0]
        $outBytes[$outIdx++] = $f32b[1]
        $outBytes[$outIdx++] = $f32b[2]
        $outBytes[$outIdx++] = $f32b[3]
    }
}

# ── 5. Base64 encode ──────────────────────────────────────────────────────────
Write-Host "Encoding..."
$b64 = [Convert]::ToBase64String($outBytes)

# ── 6. Write output ───────────────────────────────────────────────────────────
$modelName = [System.IO.Path]::GetFileNameWithoutExtension($XmlFile)
$binName   = [System.IO.Path]::GetFileName($BinFile)

$lines = @()
$lines += "// Auto-generated by convert_trajectory.ps1"
$lines += "// Bin  : $binName"
$lines += "// XML  : $([System.IO.Path]::GetFileName($XmlFile))"
$lines += "// Model: $modelName"
$lines += "//"
$lines += "// Layout per frame (Float32, $valPerFrame values):"
$lines += "//   [0]      = time"
$lines += "//   [1..$nq] = qpos[0..$($nq-1)]"
$lines += "//"
$lines += "// Joint order from XML:"
foreach ($ji in $jointInfo) {
    $lines += "//   $ji"
}
$lines += ""
$lines += "const TRAJ_FRAMES = $frameCount;"
$lines += "const TRAJ_NQ    = $nq;"
$lines += "const TRAJ_B64   = `"$b64`";"

[System.IO.File]::WriteAllLines($OutFile, $lines, [System.Text.Encoding]::ASCII)

$outSize = (Get-Item $OutFile).Length
Write-Host ""
Write-Host "Done."
Write-Host "  Output : $OutFile  ($([math]::Round($outSize/1KB,1)) KB)"
Write-Host "  Frames : $frameCount"
Write-Host "  nq     : $nq"
Write-Host ""
Write-Host "Load in your HTML:"
Write-Host "  <script src=`"./models/trajectory_data.js`"></script>"
Write-Host ""
Write-Host "JS access:"
Write-Host "  TRAJ_FRAMES              -> frame count"
Write-Host "  TRAJ_NQ                  -> nq"
Write-Host "  frames[i*(1+NQ) + 0]     -> time"
Write-Host "  frames[i*(1+NQ) + 1..NQ] -> qpos[0..NQ-1]"
