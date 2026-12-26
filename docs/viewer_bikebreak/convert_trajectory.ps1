# Converts a rider + bicycle .bin + bikeDyMATarBreak.xml into trajectory_data.js
#
#   .\convert_trajectory.ps1 -BinFile path\to\recording.bin -XmlFile models\bikeDyMATarBreak.xml
#
# The number of mocap markers and userdata values comes from the mjpc task, not
# from this XML. They are detected from the recording. If detection fails, give
# both: -Mocap N -UserData M
param(
    [Parameter(Mandatory)][string]$BinFile,
    [Parameter(Mandatory)][string]$XmlFile,
    [string]$OutFile = "models\trajectory_data.js",
    [ValidateRange(1,1000)][int]$Step = 2,
    [int]$Mocap = -1,       # -1 = detect
    [int]$UserData = -1     # -1 = detect
)
Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

function Resolve-Full([string]$p) {
    if ([System.IO.Path]::IsPathRooted($p)) { return $p }
    return [System.IO.Path]::GetFullPath((Join-Path (Get-Location).Path $p))
}
$BinFile = Resolve-Full $BinFile
$XmlFile = Resolve-Full $XmlFile
$OutFile = Resolve-Full $OutFile

# ---- 1. Load XML and expand <include> ----------------------------------------
function Expand-Includes([System.Xml.XmlElement]$node, [string]$dir) {
    foreach ($child in @($node.ChildNodes)) {
        if ($child -isnot [System.Xml.XmlElement]) { continue }
        if ($child.LocalName -ne 'include') { Expand-Includes $child $dir; continue }
        $path = Join-Path $dir $child.GetAttribute('file')
        if (Test-Path $path) {
            $inc = New-Object System.Xml.XmlDocument
            $inc.Load((Resolve-Path $path).Path)
            Expand-Includes $inc.DocumentElement $dir
            foreach ($c in @($inc.DocumentElement.ChildNodes)) {
                [void]$node.InsertBefore($node.OwnerDocument.ImportNode($c, $true), $child)
            }
        } else {
            Write-Warning "Include not found, skipped: $path (fine for common.xml, which has no bodies)"
        }
        [void]$node.RemoveChild($child)
    }
}
$xml = New-Object System.Xml.XmlDocument
$xml.Load($XmlFile)
Expand-Includes $xml.DocumentElement (Split-Path $XmlFile -Parent)

# ---- 2. Model sizes ----------------------------------------------------------
$nq = 0; $nv = 0; $nbody = 1; $nmocap = 0; $nu = 0; $na = 0
foreach ($j in $xml.SelectNodes('//worldbody//freejoint | //worldbody//joint')) {
    $t = $j.GetAttribute('type')
    if ($j.LocalName -eq 'freejoint' -or $t -eq 'free') { $nq += 7; $nv += 6 }
    elseif ($t -eq 'ball') { $nq += 4; $nv += 3 }
    else { $nq += 1; $nv += 1 }
}
foreach ($b in $xml.SelectNodes('//worldbody//body')) {
    $nbody++
    if ($b.GetAttribute('mocap') -eq 'true') { $nmocap++ }
}
foreach ($a in $xml.SelectNodes('//actuator/*')) {
    $nu++
    $dyn = $a.GetAttribute('dyntype')
    if ($dyn -ne '' -and $dyn -ne 'none') { $na++ }
}
$neq = $xml.SelectNodes('//equality/*').Count

# mjSTATE_INTEGRATION: time qpos qvel act warmstart ctrl qfrc xfrc eq_active mocap_pos mocap_quat userdata
if ($nmocap -ne 0) { throw "Pass the model XML without mocap bodies and use -Mocap for their number." }
# ---- 3. Read binary ----------------------------------------------------------
$bytes      = [System.IO.File]::ReadAllBytes($BinFile)
$stateSize  = [BitConverter]::ToInt32($bytes, 0)
$frameCount = [BitConverter]::ToInt64($bytes, 4)
Write-Host "Model : nq=$nq nv=$nv nu=$nu nbody=$nbody nmocap=$nmocap"
Write-Host "Bin   : state_size=$stateSize frames=$frameCount"

$xfrcStart = 1 + $nq + $nv + $na + $nv + $nu + $nv
if ($frameCount -lt 1) { throw "The recording has no frames." }
if ($bytes.Length -lt 12 + $frameCount * $stateSize * 8) { throw "The .bin file is truncated." }
function Value([int]$i) { return [BitConverter]::ToDouble($bytes, 12 + $i * 8) }   # value i of frame 0

if ($Mocap -ge 0 -and $UserData -ge 0) {
    $nmocap      = $Mocap
    $mocapOffset = $stateSize - $UserData - 7 * $nmocap
    $eqOffset    = $mocapOffset - $neq
    if ($eqOffset -lt $xfrcStart) { throw "-Mocap / -UserData are too large for state_size $stateSize." }
} else {
    if ($neq -eq 0) { throw "Cannot detect the layout without equality constraints; pass -Mocap and -UserData." }
    # xfrc_applied is 6 values per body; it is followed by eq_active (all 1 at the start)
    $eqOffset = -1
    for ($i = $xfrcStart + 6 * $nbody; $i + $neq -le $stateSize -and $eqOffset -lt 0; $i += 6) {
        $allOn = $true
        for ($k = 0; $k -lt $neq; $k++) { if ((Value ($i + $k)) -ne 1.0) { $allOn = $false; break } }
        if ($allOn) { $eqOffset = $i }
    }
    if ($eqOffset -lt 0) { throw "Could not detect the layout (wrong XML, or welds already off in frame 0). Pass -Mocap and -UserData." }
    $mocapOffset = $eqOffset + $neq
    # mocap_pos (3N) is followed by mocap_quat (4N unit quaternions)
    $nmocap = -1
    for ($n = 1; $mocapOffset + 7 * $n -le $stateSize; $n++) {
        $allUnit = $true
        for ($q = 0; $q -lt $n; $q++) {
            $o = $mocapOffset + 3 * $n + 4 * $q
            $len = 0.0
            for ($k = 0; $k -lt 4; $k++) { $v = Value ($o + $k); $len += $v * $v }
            if ([math]::Abs($len - 1.0) -gt 1e-6) { $allUnit = $false; break }
        }
        if ($allUnit) { $nmocap = $n; break }
    }
    if ($nmocap -lt 0) {
        Write-Warning "No mocap markers detected. To show them, pass -Mocap and -UserData."
        $nmocap = 0
    }
}
Write-Host "Task  : markers=$nmocap userdata=$($stateSize - $mocapOffset - 7 * $nmocap)"

if ($bytes.Length -lt 12 + $frameCount * $stateSize * 8) { throw "The .bin file is truncated." }
if ($frameCount -lt 1) { throw "The recording has no frames." }

# ---- 4. Keep time + qpos + mocap (Float32) -----------------------------------
$val = 1 + $nq + 3 * $nmocap + $neq   # time, qpos, marker positions, eq_active
$idx = New-Object System.Collections.Generic.List[long]
for ($f = [long]0; $f -lt $frameCount; $f += $Step) { $idx.Add($f) }
if ($idx[$idx.Count - 1] -ne $frameCount - 1) { $idx.Add($frameCount - 1) }

$out = New-Object 'single[]' ($idx.Count * $val)
$k = 0
foreach ($f in $idx) {
    $base = 12 + $f * $stateSize * 8
    for ($v = 0; $v -le $nq; $v++) {
        $out[$k++] = [single][BitConverter]::ToDouble($bytes, $base + $v * 8)
    }
    for ($v = 0; $v -lt 3 * $nmocap; $v++) {
        $out[$k++] = [single][BitConverter]::ToDouble($bytes, $base + ($mocapOffset + $v) * 8)
    }
    for ($v = 0; $v -lt $neq; $v++) {
        $out[$k++] = [single][BitConverter]::ToDouble($bytes, $base + ($eqOffset + $v) * 8)
    }
}
$outBytes = New-Object byte[] ($out.Length * 4)
[System.Buffer]::BlockCopy($out, 0, $outBytes, 0, $outBytes.Length)

# ---- 5. Write JS -------------------------------------------------------------
$xmlB64  = [Convert]::ToBase64String([System.Text.Encoding]::UTF8.GetBytes($xml.OuterXml))
$dataB64 = [Convert]::ToBase64String($outBytes)
$lines = @(
    "// Auto-generated by convert_trajectory.ps1 - do not edit",
    "const TRAJ_FRAMES = $($idx.Count);",
    "const TRAJ_NQ     = $nq;",
    "const TRAJ_NMOCAP = $nmocap;",
    "const TRAJ_NEQ    = $neq;",
    "const TRAJ_XML_B64 = `"$xmlB64`";",
    "const TRAJ_B64     = `"$dataB64`";"
)
[void][System.IO.Directory]::CreateDirectory((Split-Path $OutFile -Parent))
[System.IO.File]::WriteAllLines($OutFile, [string[]]$lines, [System.Text.Encoding]::ASCII)
Write-Host "Done  : $OutFile ($($idx.Count) frames kept)"
