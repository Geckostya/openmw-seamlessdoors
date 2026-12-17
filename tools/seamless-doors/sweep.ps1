# Takes a fixed set of views of one doorway (outside, at an angle, in the doorway, inside looking back) and joins
# them into shots\<Dir>\<Name>_sheet.png. No input, no window focus (see run_auto.ps1).
param([string]$Cell = "Balmora", [string]$Snap = "0", [string]$SnapModel = "", [string]$Name = "bal",
    [string]$Dir = "v5", [string]$Extra = "",
    [string]$Poses = "-260 0 0 0;-160 160 45 0;-160 -160 -45 0;-60 0 0 0;-20 20 0 0;-6 -20 30 0;-6 0 0 -25;-3 25 -60 0;-30 -25 40 10;-3 0 180 0;3 0 0 0;3 0 180 0;60 0 180 0;150 100 215 0;150 -100 145 0;20 0 180 -30;40 -25 140 -10;8 25 250 0;25 0 90 0;25 0 0 0")
$n = ($Poses -split ";").Count
& "$PSScriptRoot\run_auto.ps1" -Cell $Cell -Snap $Snap -SnapModel $SnapModel -Open -Out "$PSScriptRoot\shots\$Dir\$Name" `
    -ShotStart 450 -ShotEvery 40 -Shots $n -Poses $Poses -Extra $Extra
python "$PSScriptRoot\make_sheet.py" "$PSScriptRoot\shots\$Dir" $Name
