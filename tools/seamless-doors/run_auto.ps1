# Runs a door portal test entirely inside the game: no keyboard input, no window focus, no screen capture.
# The game walks the player itself (OPENMW_DOOR_PORTAL_WALK), saves its own frames as JPEG
# (OPENMW_DOOR_PORTAL_SHOTS) and quits after the last one. Safe to run while someone uses the computer.
#   powershell -File run_auto.ps1 -Cell Balmora -Snap 0 -Open -Turn 150 -WalkStart 260 -WalkFrames 900 -Out shots\v3\bal
param(
    [string]$Cell = "Seyda Neen",
    [string]$Out = "$PSScriptRoot\shots\auto\run",
    [string]$Snap = "",
    [string]$SnapModel = "",
    [switch]$Open,
    [string]$Turn = "",
    [int]$WalkStart = 260,
    [int]$WalkFrames = 0,
    [int]$ShotStart = 240,
    [int]$ShotEvery = 30,
    [int]$Shots = 12,
    [string]$Hour = "",
    [string]$Weather = "",
    [string]$Teleport = "",
    [string]$Poses = "",
    [string]$Extra = "",
    # Shows the game window on the desktop in use. By default the game runs on a hidden desktop of its own.
    [switch]$Visible,
    [int]$Timeout = 180,
    [string]$Bin = "",
    [string]$Config = ""
)

$ErrorActionPreference = "Stop"
# Paths: by default the build is <repo>\MSVC2022_64\RelWithDebInfo (what build_openmw.bat makes) and the test
# config is testcfg\ next to this script (see README.md); -Bin and -Config override them.
if (-not $Bin) { $Bin = Join-Path $PSScriptRoot "..\..\MSVC2022_64\RelWithDebInfo" }
if (-not $Config) { $Config = Join-Path $PSScriptRoot "testcfg" }
$bin = [System.IO.Path]::GetFullPath($Bin)
$cfg = [System.IO.Path]::GetFullPath($Config)
$Out = [System.IO.Path]::GetFullPath($Out)
New-Item -ItemType Directory -Force (Split-Path $Out) | Out-Null
Get-ChildItem "$Out`_*.jpg" -ErrorAction SilentlyContinue | Remove-Item

$env:OPENMW_DOOR_PORTAL = "1"
$env:OPENMW_DOOR_PORTAL_DEBUG = "1"
$env:OPENMW_DOOR_PORTAL_SNAP = $Snap
$env:OPENMW_DOOR_PORTAL_SNAPMODEL = $(if ($SnapModel) { $SnapModel } else { $null })
$env:OPENMW_DOOR_PORTAL_OPEN = $(if ($Open) { "1" } else { $null })
$env:OPENMW_DOOR_PORTAL_TURN = $Turn
$env:OPENMW_DOOR_PORTAL_HOUR = $Hour
$env:OPENMW_DOOR_PORTAL_WEATHER = $Weather
$env:OPENMW_DOOR_PORTAL_TELEPORT = $Teleport
$env:OPENMW_DOOR_PORTAL_POSES = $(if ($Poses) { $Poses } else { $null })
# -Extra "NAME=value,NAME2=value": more OPENMW_DOOR_PORTAL_* variables.
foreach ($pair in ($Extra -split "," | Where-Object { $_ })) { $kv = $pair -split "=", 2; Set-Item "env:OPENMW_DOOR_PORTAL_$($kv[0])" $kv[1] }
$env:OPENMW_DOOR_PORTAL_WALK = $(if ($WalkFrames -gt 0) { "$WalkStart $WalkFrames" } else { $null })
$env:OPENMW_DOOR_PORTAL_SHOTS = "$Out $ShotStart $ShotEvery $Shots"

$gameArgs = @("--replace=config", "--config=$bin", "--config=$cfg", "--user-data=$cfg\data",
    "--skip-menu", "--start=`"$Cell`"", "--no-sound")
if ($Visible) {
    $p = Start-Process -FilePath "$bin\openmw.exe" -ArgumentList $gameArgs -WorkingDirectory $bin -NoNewWindow `
        -RedirectStandardOutput "$cfg\stdout.txt" -RedirectStandardError "$cfg\stderr.txt" -PassThru
    if (-not $p.WaitForExit($Timeout * 1000)) {
        Stop-Process -Id $p.Id -Force
        Write-Output "timed out, stopped the game (pid $($p.Id))"
    }
}
else {
    # A desktop of its own in the same window station: the window never shows on the desktop in use, takes no
    # focus and gets no input, and the game still draws with the graphics card.
    Add-Type -Namespace HiddenRun -Name Native -MemberDefinition @'
[StructLayout(LayoutKind.Sequential, CharSet = CharSet.Unicode)]
public struct STARTUPINFO {
    public int cb; public string lpReserved; public string lpDesktop; public string lpTitle;
    public int dwX, dwY, dwXSize, dwYSize, dwXCountChars, dwYCountChars, dwFillAttribute, dwFlags;
    public short wShowWindow, cbReserved2; public IntPtr lpReserved2, hStdInput, hStdOutput, hStdError;
}
[StructLayout(LayoutKind.Sequential)]
public struct PROCESS_INFORMATION { public IntPtr hProcess, hThread; public int dwProcessId, dwThreadId; }
[DllImport("user32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
public static extern IntPtr CreateDesktop(string name, IntPtr device, IntPtr devmode, int flags, uint access, IntPtr sa);
[DllImport("user32.dll")] public static extern bool CloseDesktop(IntPtr desktop);
[DllImport("kernel32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
public static extern bool CreateProcess(string app, System.Text.StringBuilder cmd, IntPtr pa, IntPtr ta, bool inherit,
    uint flags, IntPtr env, string dir, ref STARTUPINFO si, out PROCESS_INFORMATION pi);
[DllImport("kernel32.dll")] public static extern bool CloseHandle(IntPtr h);
'@
    $desktopName = "OpenMWAutoTest"
    $desktop = [HiddenRun.Native]::CreateDesktop($desktopName, [IntPtr]::Zero, [IntPtr]::Zero, 0, 0x10000000, [IntPtr]::Zero)
    if ($desktop -eq [IntPtr]::Zero) { throw "CreateDesktop failed: $([Runtime.InteropServices.Marshal]::GetLastWin32Error())" }
    $si = New-Object HiddenRun.Native+STARTUPINFO
    $si.cb = [Runtime.InteropServices.Marshal]::SizeOf($si)
    $si.lpDesktop = "WinSta0\$desktopName"
    $pi = New-Object HiddenRun.Native+PROCESS_INFORMATION
    $cmd = New-Object System.Text.StringBuilder ("`"$bin\openmw.exe`" " + ($gameArgs -join " "))
    if (-not [HiddenRun.Native]::CreateProcess([NullString]::Value, $cmd, [IntPtr]::Zero, [IntPtr]::Zero, $false, 0, [IntPtr]::Zero, $bin, [ref]$si, [ref]$pi)) {
        throw "CreateProcess failed: $([Runtime.InteropServices.Marshal]::GetLastWin32Error())"
    }
    [HiddenRun.Native]::CloseHandle($pi.hThread) | Out-Null
    [HiddenRun.Native]::CloseHandle($pi.hProcess) | Out-Null
    $p = Get-Process -Id $pi.dwProcessId
    if (-not $p.WaitForExit($Timeout * 1000)) {
        Stop-Process -Id $p.Id -Force
        Write-Output "timed out, stopped the game (pid $($p.Id))"
    }
    [HiddenRun.Native]::CloseDesktop($desktop) | Out-Null
}
$saved = @(Get-ChildItem "$Out`_*.jpg" -ErrorAction SilentlyContinue)
Write-Output "saved $($saved.Count) frames as $Out`_N.jpg"
