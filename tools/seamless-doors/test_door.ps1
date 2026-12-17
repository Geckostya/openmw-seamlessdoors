# Finds the door the portal picks in a cell (from the log), then films it from the front and walks through.
#   powershell -File test_door.ps1 -Cell Balmora -Name balmora
param(
    [string]$Cell = "Balmora",
    [string]$Name = "balmora",
    [double]$Back = 260,
    # The test config run_test.ps1 uses (its default: testcfg\ next to this script).
    [string]$Config = "$PSScriptRoot\testcfg"
)
$ErrorActionPreference = "Stop"
$shots = "$PSScriptRoot\shots"
$log = "$Config\openmw.log"
$run = "$PSScriptRoot\run_test.ps1"
New-Item -ItemType Directory -Force $shots | Out-Null

powershell -ExecutionPolicy Bypass -File $run -Config $Config -Cell $Cell -Out "$shots\${Name}_start.png" -Wait 18 | Out-Null
$line = Select-String $log -Pattern 'DoorPortal: showing' | Select-Object -Last 1
if (-not $line) { throw "no portal in $Cell" }
$line.Line
if ($line.Line -notmatch 'outside spot (\S+) (\S+) (\S+) facing (\S+)') { throw "cannot parse" }
$x = [double]$Matches[1]; $y = [double]$Matches[2]; $z = [double]$Matches[3]; $f = [double]$Matches[4]
$rad = $f * [Math]::PI / 180
# The outside spot faces away from the door: step further away and turn around.
$vx = $x + [Math]::Sin($rad) * $Back; $vy = $y + [Math]::Cos($rad) * $Back
$yaw = ($f + 180) % 360
$t = "{0} {1} {2} {3}" -f [int]$vx, [int]$vy, [int]($z + 20), [int]$yaw
"viewpoint: $t"
powershell -ExecutionPolicy Bypass -File $run -Config $Config -Cell $Cell -Teleport $t -Out "$shots\${Name}_off.png" -Wait 10 -Portal 0 | Out-Null
powershell -ExecutionPolicy Bypass -File $run -Config $Config -Cell $Cell -Teleport $t -Out "$shots\${Name}_on.png" -Wait 10 -Walk 5 -WalkShots 5
Select-String $log -Pattern 'walking through|void' | Select-Object -Last 2 | ForEach-Object Line
