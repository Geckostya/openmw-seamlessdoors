# Films the door portal in several towns, at several times of day and in several weathers, walking in each time.
#   powershell -File test_matrix.ps1 [-Towns "Balmora,Caldera"] [-Conditions "day,night,storm"]
param(
    [string]$Towns = "Seyda Neen,Balmora,Caldera,Ald-ruhn,Suran,Gnisis,Sadrith Mora,Pelagiad",
    [string]$Conditions = "day,night,storm",
    [string]$Snap = "0",
    # The test config run_test.ps1 uses (its default: testcfg\ next to this script).
    [string]$Config = "$PSScriptRoot\testcfg"
)
$shots = "$PSScriptRoot\shots\matrix"
$log = "$Config\openmw.log"
$run = "$PSScriptRoot\run_test.ps1"
New-Item -ItemType Directory -Force $shots | Out-Null
$cond = @{
    day   = @{ Hour = "13"; Weather = "0" }
    night = @{ Hour = "23"; Weather = "0" }
    storm = @{ Hour = "16"; Weather = "5" }
    ash   = @{ Hour = "13"; Weather = "6" }
    fog   = @{ Hour = "8";  Weather = "2" }
}
foreach ($town in $Towns.Split(",")) {
    foreach ($c in $Conditions.Split(",")) {
        $name = ($town -replace '[^A-Za-z]', '').ToLower() + "_$c"
        $out = "$shots\$name.png"
        powershell -ExecutionPolicy Bypass -File $run -Config $Config -Cell $town -Out $out -Wait 12 -Walk 6 -WalkShots 6 `
            -Hour $cond[$c].Hour -Weather $cond[$c].Weather -Snap $Snap | Out-Null
        $snapLine = Select-String $log -Pattern 'snapped to|only \d+ doors' | Select-Object -Last 1
        $showLine = Select-String $log -Pattern 'DoorPortal: showing' | Select-Object -Last 1
        $walkLine = Select-String $log -Pattern 'walking through' | Select-Object -Last 1
        "== $name"
        if ($snapLine) { "  " + ($snapLine.Line -replace '^.*DoorPortal debug: ', '') }
        if ($showLine) { "  " + ($showLine.Line -replace '^.*DoorPortal: ', '') -replace ' through door.*', '' }
        "  walked in: " + [bool]$walkLine
    }
}
