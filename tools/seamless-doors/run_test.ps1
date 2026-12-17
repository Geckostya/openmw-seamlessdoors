# Starts the freshly built OpenMW in a window with the test config, waits, saves a screenshot of the window
# and closes the game.
#   powershell -File run_test.ps1 -Cell "Seyda Neen" -Script testcfg\pos_front.txt -Out shot.png
param(
    [string]$Cell = "Seyda Neen",
    [string]$Script = "",
    [string]$Out = "$PSScriptRoot\shots\shot.png",
    [int]$Wait = 25,
    [string]$Portal = "1",
    [string]$Teleport = "",
    [double]$Walk = 0,
    [int]$WalkShots = 4,
    [string]$Hour = "",
    [string]$Weather = "",
    [string]$Snap = "",
    [switch]$Open,
    [string]$Turn = "",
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
New-Item -ItemType Directory -Force (Split-Path $Out) | Out-Null

Add-Type @"
using System;
using System.Runtime.InteropServices;
public static class Win {
    [StructLayout(LayoutKind.Sequential)] public struct RECT { public int L, T, R, B; }
    [DllImport("user32.dll")] public static extern bool GetWindowRect(IntPtr h, out RECT r);
    [DllImport("user32.dll")] public static extern bool SetForegroundWindow(IntPtr h);
    [DllImport("user32.dll")] public static extern bool SetProcessDPIAware();
    public delegate bool EnumProc(IntPtr h, IntPtr l);
    [DllImport("user32.dll")] public static extern bool EnumWindows(EnumProc cb, IntPtr l);
    [DllImport("user32.dll")] public static extern uint GetWindowThreadProcessId(IntPtr h, out uint pid);
    [DllImport("user32.dll")] public static extern bool IsWindowVisible(IntPtr h);
    [DllImport("user32.dll", CharSet = CharSet.Unicode)] public static extern int GetClassName(IntPtr h, System.Text.StringBuilder s, int n);
    [DllImport("user32.dll")] public static extern void keybd_event(byte vk, byte scan, uint flags, UIntPtr extra);
    public static void Key(byte scan, bool down) { keybd_event(0, scan, 0x0008u | (down ? 0u : 0x0002u), UIntPtr.Zero); }
    public static IntPtr FindSdlWindow(uint pid) {
        IntPtr found = IntPtr.Zero;
        EnumWindows((h, l) => {
            uint p; GetWindowThreadProcessId(h, out p);
            if (p != pid || !IsWindowVisible(h)) return true;
            var sb = new System.Text.StringBuilder(256); GetClassName(h, sb, 256);
            if (sb.ToString().StartsWith("SDL")) { found = h; return false; }
            return true;
        }, IntPtr.Zero);
        return found;
    }
}
"@
[Win]::SetProcessDPIAware() | Out-Null
Add-Type -AssemblyName System.Drawing

$env:OPENMW_DOOR_PORTAL = $Portal
$env:OPENMW_DOOR_PORTAL_DEBUG = "1"
$env:OPENMW_DOOR_PORTAL_TELEPORT = $Teleport
$env:OPENMW_DOOR_PORTAL_HOUR = $Hour
$env:OPENMW_DOOR_PORTAL_WEATHER = $Weather
$env:OPENMW_DOOR_PORTAL_SNAP = $Snap
$env:OPENMW_DOOR_PORTAL_OPEN = $(if ($Open) { "1" } else { $null })
$env:OPENMW_DOOR_PORTAL_TURN = $Turn
$gameArgs = @("--replace=config", "--config=$bin", "--config=$cfg", "--user-data=$cfg\data",
    "--skip-menu", "--start=`"$Cell`"", "--no-sound")
if ($Script) { $gameArgs += "--script-run=`"$Script`"" }
$p = Start-Process -FilePath "$bin\openmw.exe" -ArgumentList $gameArgs -WorkingDirectory $bin -NoNewWindow -RedirectStandardOutput "$cfg\stdout.txt" -RedirectStandardError "$cfg\stderr.txt" -PassThru

try {
    $deadline = (Get-Date).AddSeconds(60)
    $hwnd = [IntPtr]::Zero
    while ($hwnd -eq [IntPtr]::Zero -and -not $p.HasExited -and (Get-Date) -lt $deadline) {
        Start-Sleep -Milliseconds 500; $hwnd = [Win]::FindSdlWindow([uint32]$p.Id)
    }
    if ($hwnd -eq [IntPtr]::Zero) { throw "no game window" }
    if ($p.HasExited) { throw "openmw exited early with code $($p.ExitCode)" }
    Start-Sleep -Seconds $Wait
    [Win]::SetForegroundWindow($hwnd) | Out-Null
    Start-Sleep -Milliseconds 500
    $r = New-Object Win+RECT
    [Win]::GetWindowRect($hwnd, [ref]$r) | Out-Null
    $w = $r.R - $r.L; $h = $r.B - $r.T
    $bmp = New-Object System.Drawing.Bitmap $w, $h
    $g = [System.Drawing.Graphics]::FromImage($bmp)
    $g.CopyFromScreen($r.L, $r.T, 0, 0, $bmp.Size)
    $bmp.Save($Out, [System.Drawing.Imaging.ImageFormat]::Png)
    $g.Dispose(); $bmp.Dispose()
    "saved $Out ($w x $h)"

    if ($Walk -gt 0) {
        # Hold W (scan code 0x11) and take screenshots along the way.
        $base = [System.IO.Path]::ChangeExtension($Out, $null).TrimEnd('.')
        [Win]::Key(0x11, $true)
        for ($i = 1; $i -le $WalkShots; $i++) {
            Start-Sleep -Milliseconds ([int](1000 * $Walk / $WalkShots))
            $shot = "${base}_walk$i.png"
            $bmp = New-Object System.Drawing.Bitmap $w, $h
            $g = [System.Drawing.Graphics]::FromImage($bmp)
            $g.CopyFromScreen($r.L, $r.T, 0, 0, $bmp.Size)
            $bmp.Save($shot, [System.Drawing.Imaging.ImageFormat]::Png)
            $g.Dispose(); $bmp.Dispose()
            "saved $shot"
        }
        [Win]::Key(0x11, $false)
        Start-Sleep -Seconds 2
    }
}
finally {
    if (-not $p.HasExited) { Stop-Process -Id $p.Id -Force }
}
