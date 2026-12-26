# Converts a rider + bicycle .bin + trackbikeDyMA.xml into trajectory_data.js
#
#   .\convert_trajectory.ps1 -BinFile models\trajectory.bin -XmlFile models\trackbikeDyMA.xml
#
# The mjpc task adds mocap markers and userdata that are not in the model XML.
# They sit at the END of each frame, so only their sizes are needed:
# -Mocap (number of markers) and -UserData (nuserdata).
param(
    [Parameter(Mandatory)][string]$BinFile,
    [Parameter(Mandatory)][string]$XmlFile,
    [string]$OutFile = "models\trajectory_data.js",
    [ValidateRange(1,1000)][int]$Step = 1,
    [int]$Mocap = 16,       # mocap (reference marker) bodies defined in task.xml
    [int]$UserData = 40     # nuserdata of the task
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
$nmocap = $Mocap
# smallest possible frame for this XML (the task may add bodies, 6 xfrc values each)
$minState = 1 + $nq + $nv + $na + $nv + $nu + $nv + 6 * ($nbody + $nmocap) + $neq + 7 * $nmocap + $UserData

# ---- 3. Read binary ----------------------------------------------------------
$bytes      = [System.IO.File]::ReadAllBytes($BinFile)
$stateSize  = [BitConverter]::ToInt32($bytes, 0)
$frameCount = [BitConverter]::ToInt64($bytes, 4)
Write-Host "Model : nq=$nq nv=$nv nu=$nu nbody=$nbody nmocap=$nmocap"
Write-Host "Bin   : state_size=$stateSize frames=$frameCount"

$extra = $stateSize - $minState
if ($extra -lt 0 -or $extra % 6 -ne 0) {
    throw "state_size $stateSize does not fit this XML with -Mocap $Mocap -UserData $UserData."
}
$mocapOffset = $stateSize - $UserData - 7 * $nmocap
if ($bytes.Length -lt 12 + $frameCount * $stateSize * 8) { throw "The .bin file is truncated." }
if ($frameCount -lt 1) { throw "The recording has no frames." }

# ---- 4. Keep time + qpos + mocap (Float32) -----------------------------------
$val = 1 + $nq + 3 * $nmocap      # marker positions only; spheres need no rotation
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
    "const TRAJ_XML_B64 = `"$xmlB64`";",
    "const TRAJ_B64     = `"$dataB64`";"
)
[void][System.IO.Directory]::CreateDirectory((Split-Path $OutFile -Parent))
[System.IO.File]::WriteAllLines($OutFile, [string[]]$lines, [System.Text.Encoding]::ASCII)
Write-Host "Done  : $OutFile ($($idx.Count) frames kept)"
