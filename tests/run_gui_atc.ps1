# run_gui_atc.ps1 - tool changer page of the GRBL2MACH window, driven through its controls
#
# Starts the bridge with its window on the fake controller, homes it, moves it over TCP as a sender
# does, then fills the page with Grab and typed values, applies, switches the changer on (the bridge
# restarts) and off. Close any running GRBL2MACH window first (one window at a time).
#
# Usage: powershell -File tests\run_gui_atc.ps1 [-OutDir folder]     (screenshots are saved there)

param([string]$OutDir = "$env:TEMP\grbl2mach_gui", [int]$Port = 23140)

$ErrorActionPreference = "Stop"
. (Join-Path $PSScriptRoot "sim_client.ps1")
Add-Type -AssemblyName System.Drawing
Add-Type @"
using System; using System.Text; using System.Runtime.InteropServices;
public static class W {
  [DllImport("user32.dll", CharSet=CharSet.Ansi)] public static extern IntPtr FindWindowA(string c, string t);
  [DllImport("user32.dll")] public static extern IntPtr GetDlgItem(IntPtr h, int id);
  [DllImport("user32.dll", CharSet=CharSet.Ansi)] public static extern IntPtr SendMessageA(IntPtr h, uint m, IntPtr w, string l);
  [DllImport("user32.dll", CharSet=CharSet.Ansi)] public static extern IntPtr SendMessageA(IntPtr h, uint m, IntPtr w, StringBuilder l);
  [DllImport("user32.dll")] public static extern bool PostMessageA(IntPtr h, uint m, IntPtr w, IntPtr l);
  [DllImport("user32.dll")] public static extern uint GetWindowThreadProcessId(IntPtr h, out uint pid);
  [DllImport("user32.dll")] public static extern bool IsWindowEnabled(IntPtr h);
  [DllImport("user32.dll")] public static extern bool SetProcessDPIAware();
  [DllImport("user32.dll")] public static extern bool PrintWindow(IntPtr h, IntPtr dc, uint f);
  [DllImport("user32.dll")] public static extern bool GetWindowRect(IntPtr h, out R r);
  public struct R { public int l, t, r, b; }
}
"@
[W]::SetProcessDPIAware() | Out-Null     # whole window in the screenshots
$script:failures = 0
function Check([bool]$cond, [string]$what) { if ($cond) { "  ok   : $what" } else { "  FAIL : $what"; $script:failures++ } }

# control ids: see gui_win.c and gui_atc.c
$Tab = 110; $Field = 200; $Switch = 220; $ApplyId = 221; $Limiter = 225; $Grab = 240
$F = @{ Count = 0; FirstX = 1; FirstY = 2; LastX = 3; LastY = 4; Contact = 5; ManualX = 6; ManualY = 7; Stick = 8; Touch = 9 }
$R = @{ First = 2; Last = 3; Contact = 4; Manual = 5; Touch = 9 }

$OpenAdvanced = 226; $Adv = 250; $AdvApply = 290; $AdvRevert = 291; $AdvDefaults = 292; $AdvBack = 293
$A = @{ Entry = 0; Unscrew = 1; UnloadRetries = 5; Travel = 6; LoadRpm = 7; StopLoose = 11; SpinAbove = 12; SafeZ = 15 }

function Get-Window([uint32]$NotPid = 0) {
    for ($i = 0; $i -lt 150; $i++) {
        $h = [W]::FindWindowA("GRBL2MACH.Window", [NullString]::Value); $p = [uint32]0
        if ($h -ne [IntPtr]::Zero) { [W]::GetWindowThreadProcessId($h, [ref]$p) | Out-Null; if ($p -ne $NotPid) { return @{ H = $h; Pid = $p } } }
        Start-Sleep -Milliseconds 100
    }
    throw "No GRBL2MACH window"
}
function Click($w, [int]$id) { [W]::PostMessageA([W]::GetDlgItem($w.H, $id), 0xF5, [IntPtr]::Zero, [IntPtr]::Zero) | Out-Null; Start-Sleep -Milliseconds 400 }
function Get-Field($w, [string]$name) { $b = New-Object Text.StringBuilder 64; [W]::SendMessageA([W]::GetDlgItem($w.H, $Field + $F[$name]), 0xD, [IntPtr]64, $b) | Out-Null; $b.ToString() }
function Set-Field($w, [string]$name, [string]$v) { [W]::SendMessageA([W]::GetDlgItem($w.H, $Field + $F[$name]), 0xC, [IntPtr]::Zero, $v) | Out-Null; Start-Sleep -Milliseconds 100 }
function Get-Adv($w, [string]$name) { $b = New-Object Text.StringBuilder 64; [W]::SendMessageA([W]::GetDlgItem($w.H, $Adv + $A[$name]), 0xD, [IntPtr]64, $b) | Out-Null; $b.ToString() }
function Set-Adv($w, [string]$name, [string]$v) { [W]::SendMessageA([W]::GetDlgItem($w.H, $Adv + $A[$name]), 0xC, [IntPtr]::Zero, $v) | Out-Null; Start-Sleep -Milliseconds 100 }
function Answer-Ok {   # OK in the question box
    for ($i = 0; $i -lt 50; $i++) {
        $d = [W]::FindWindowA("#32770", "GRBL2MACH")
        if ($d -ne [IntPtr]::Zero) { [W]::PostMessageA($d, 0x111, [IntPtr]1, [IntPtr]::Zero) | Out-Null; return $true }
        Start-Sleep -Milliseconds 100
    }
    return $false
}
function Save-Shot($w, [string]$name) {
    $r = New-Object W+R; [W]::GetWindowRect($w.H, [ref]$r) | Out-Null
    $bmp = New-Object Drawing.Bitmap ($r.r - $r.l), ($r.b - $r.t); $g = [Drawing.Graphics]::FromImage($bmp); $dc = $g.GetHdc()
    [W]::PrintWindow($w.H, $dc, 2) | Out-Null; $g.ReleaseHdc($dc); $bmp.Save((Join-Path $OutDir "$name.png")); $g.Dispose(); $bmp.Dispose()
}
function Get-Setting([string]$name) { $m = [regex]::Match([IO.File]::ReadAllText($P600), "(?m)^#<$name> = ([-0-9.]+)"); if ($m.Success) { [double]::Parse($m.Groups[1].Value, [Globalization.CultureInfo]::InvariantCulture) } }
function Connect-Bridge { for ($i = 0; $i -lt 100; $i++) { try { $c = Connect-Sim $null $Port; Start-Sleep -Milliseconds 500; Read-Sim $c | Out-Null; return $c } catch { Start-Sleep -Milliseconds 100 } }; throw "Bridge not reachable" }
function Move-To($s, [string]$xyz) { Invoke-GCode $s "G21 G90;G53 G0 $xyz;G4 P0"; Wait-State $s "Idle" 60000 | Out-Null; Start-Sleep -Milliseconds 400 }

if ([W]::FindWindowA("GRBL2MACH.Window", [NullString]::Value) -ne [IntPtr]::Zero) { throw "A GRBL2MACH window is open: close it first" }
New-Item -ItemType Directory -Force $OutDir | Out-Null
$sd = Join-Path $OutDir "SD"; $P600 = Join-Path $sd "P600.macro"; $eep = Join-Path $OutDir "test.eep"
Remove-Item $sd, $eep -Recurse -Force -ErrorAction SilentlyContinue
New-Item -ItemType Directory -Force $sd | Out-Null
$fakeEnv = @{ GRBL2MACH_FAKE_HOME = "2000,1500,1000,99999999"; GRBL2MACH_FAKE_HOME_HYST = "120"; GRBL2MACH_FAKE_PROBE_Z = "-30000"
              GRBL2MACH_FAKE_PROBE_PIN = "2"; GRBL2MACH_FAKE_TOOLSETTER = "5,-10000" }
foreach ($k in $fakeEnv.Keys) { [Environment]::SetEnvironmentVariable($k, $fakeEnv[$k]) }
$exe = (Resolve-Path $script:SimExe).Path
Start-Process $exe -ArgumentList "--gui -n -e `"$eep`" -b NUL -s NUL -p $Port -f `"$(Join-Path $OutDir 'fake.log')`" -d `"$sd`" --rnr-in xhome=3low,yhome=3low,zhome=3low,probe=2" -WorkingDirectory $OutDir
$s = $null; $w = $null
try {
    "=== window: tool changer page"
    $w = Get-Window; $s = Connect-Bridge
    Click $w $Tab
    Save-Shot $w "1_fresh"
    Check ((Get-Field $w Count) -eq "1" -and (Get-Field $w FirstX) -eq "") "nothing set yet: one pocket, positions empty"
    Check (-not [W]::IsWindowEnabled([W]::GetDlgItem($w.H, $Grab + $R.First))) "Grab off while the machine is not homed"

    foreach ($l in '$22=9', '$23=0', '$44=4', '$45=1', '$46=2', '$24=200', '$25=1500', '$27=0.5', '$130=400', '$131=400', '$132=100', '$110=5000', '$111=5000', '$112=5000', '$452=0', '$450=5') { Invoke-Line $s $l | Out-Null }
    $home1 = Invoke-Line $s '$H'; Wait-State $s "Idle" 60000 | Out-Null; Start-Sleep -Milliseconds 600
    Check ($home1 -match "ok" -and [W]::IsWindowEnabled([W]::GetDlgItem($w.H, $Grab + $R.First))) "Grab on once homed"

    Set-Field $w Count "4"
    Move-To $s "X-100 Y-50 Z-20"; Click $w ($Grab + $R.First)
    Move-To $s "X-250 Y-50"; Click $w ($Grab + $R.Last)
    Click $w ($Grab + $R.Contact)
    Check ((Get-Field $w FirstX) -eq "-100" -and (Get-Field $w FirstY) -eq "-50" -and (Get-Field $w LastX) -eq "-250" -and (Get-Field $w Contact) -eq "-20") "positions grabbed (first $(Get-Field $w FirstX) $(Get-Field $w FirstY), last $(Get-Field $w LastX) $(Get-Field $w LastY), Z $(Get-Field $w Contact))"
    Save-Shot $w "2_contact"
    Click $w $ApplyId
    Check (-not (Test-Path $P600)) "Apply refused while the manual change position is empty"
    Set-Field $w ManualX "-9000"; Set-Field $w ManualY "-30"; Click $w $ApplyId
    Save-Shot $w "3_refused"
    Check (-not (Test-Path $P600)) "Apply refused outside the machine travel"
    Set-Field $w ManualX "-10,5"; Click $w $ApplyId
    Check ((Test-Path $P600) -and (Get-Setting _atc_pockets) -eq 4 -and (Get-Setting _atc_pn_x) -eq -250 -and (Get-Setting _atc_manual_x) -eq -10.5) "applied: values in P600.macro, decimal comma accepted"
    Check ((Get-Setting _atc_entry_z) -eq -14.3 -and (Get-Setting _atc_lock_z) -eq -24.3) "heights deduced from the contact (entry $(Get-Setting _atc_entry_z), unscrew $(Get-Setting _atc_lock_z))"

    Check ((Get-Setting _atc_limiter) -eq 1) "torque limiter on by default"
    Click $w $Limiter; $before = Get-Setting _atc_limiter; Click $w $ApplyId
    Check ($before -eq 1 -and (Get-Setting _atc_limiter) -eq 0) "torque limiter off, written by Apply only"
    Click $w $Limiter; Click $w $ApplyId
    Check ((Get-Setting _atc_limiter) -eq 1) "torque limiter on again"

    Click $w $Switch
    Check (-not (Test-Path (Join-Path $sd "tc.macro"))) "switch on refused: sensor not set, not calibrated"
    Click $w ($Grab + $R.Touch)
    Check ((Get-Field $w Touch) -eq "") "sensor Grab refused without G59.3"
    Invoke-GCode $s 'G10 L2 P9 X-50 Y-50 Z0'
    Move-To $s "X-50 Y-50 Z-5"
    $probe = Invoke-Line $s "G91 G38.2 P1 Z-60 F2000"; Invoke-GCode $s "G90;G4 P0"; Wait-State $s "Idle" | Out-Null; Start-Sleep -Milliseconds 400
    $prb = [double]::Parse([regex]::Match($probe + (Invoke-Line $s '$#'), "PRB:[-0-9.]+,[-0-9.]+,([-0-9.]+)").Groups[1].Value, [Globalization.CultureInfo]::InvariantCulture)
    Move-To $s "Z-5"
    Set-Field $w Stick "15.7"; Click $w ($Grab + $R.Touch)
    Save-Shot $w "4_sensor"
    Click $w $ApplyId
    Check ([math]::Abs((Get-Setting _atc_nut_z) - ($prb - 15.7)) -lt 0.002) "calibration: touch $prb - 15.7 = nut at $(Get-Setting _atc_nut_z), taken from the probing, not from the position"
    # comments and own lines are kept, the offsets of this changer follow the contact
    [IO.File]::WriteAllText($P600, [IO.File]::ReadAllText($P600).Replace("#<_atc_entry_z> = -14.3", "#<_atc_entry_z> = -13 ; mine"))
    Set-Field $w Contact "-21"; Click $w $ApplyId
    $text = [IO.File]::ReadAllText($P600)
    Check ($text -match "#<_atc_entry_z> = -14 ; mine" -and (Get-Setting _atc_lock_z) -eq -25.3 -and $text -match "\*+ RACK \*+") "contact lowered 1 mm: heights follow, comments kept"
    Check ((Get-Content "$P600.bak" -Raw) -match "#<_atc_entry_z> = -13 ; mine") "previous file kept as P600.macro.bak"

    # advanced part (reference -21, entry 7 above, unscrew 4.3 below)
    Click $w $OpenAdvanced
    Check ((Get-Adv $w Entry) -eq "7" -and (Get-Adv $w Unscrew) -eq "4.3" -and (Get-Adv $w UnloadRetries) -eq "0" -and (Get-Adv $w StopLoose) -eq "On") "advanced: heights shown from the reference, values of the file"
    Save-Shot $w "7_advanced"
    Set-Adv $w Unscrew "5"; Set-Adv $w UnloadRetries "1"; Set-Adv $w LoadRpm "1800"; Click $w ($Adv + $A.StopLoose); Click $w $AdvApply
    $text = [IO.File]::ReadAllText($P600)
    Check ((Get-Setting _atc_lock_z) -eq -26 -and $text -match "#<_atc_entry_z> = -14 ; mine" -and (Get-Setting _atc_unload_retries) -eq 1 -and (Get-Setting _atc_load_rpm) -eq 1800 -and (Get-Setting _atc_no_trip_pause) -eq 0) "advanced: applied, other lines kept"
    Set-Adv $w UnloadRetries "1.5"; Click $w $AdvApply; $r1 = Get-Setting _atc_unload_retries; Click $w $AdvRevert
    Set-Adv $w SafeZ "-30"; Click $w $AdvApply; $r2 = Get-Setting _atc_safe_z; Save-Shot $w "8_advanced_refused"; Click $w $AdvRevert
    Set-Adv $w Travel "50"; Set-Adv $w Unscrew "50"; Set-Adv $w SpinAbove "20"; Click $w $AdvApply; $r3 = Get-Setting _atc_load_travel
    Check ($r1 -eq 1 -and $r2 -eq 0 -and $r3 -eq 3) "advanced: half a retry, a safe Z below the start height, heights out of the travel refused"
    Click $w $AdvDefaults
    Check ((Get-Adv $w Entry) -eq "5.7" -and (Get-Adv $w LoadRpm) -eq "1500" -and (Get-Setting _atc_load_rpm) -eq 1800) "advanced: defaults shown, written by Apply only"
    Click $w $AdvRevert
    Check ((Get-Adv $w LoadRpm) -eq "1800") "advanced: Revert goes back to the file"
    Click $w $AdvBack; Click $w $Limiter; Click $w $ApplyId; Click $w $OpenAdvanced
    Check (-not [W]::IsWindowEnabled([W]::GetDlgItem($w.H, $Adv + $A.StopLoose)) -and (Get-Setting _atc_lock_z) -eq -26) "limiter off: stop if not tight greyed out; heights kept by the main page"
    Click $w $AdvBack; Click $w $Limiter; Click $w $ApplyId
    $first = Invoke-Line $s "G65 P600"
    Invoke-GCode $s "#1600=1"; Set-Field $w Count "3"; Click $w $ApplyId; Start-Sleep -Milliseconds 300
    $flag = Invoke-Line $s "(print, flag #1600)"
    Check ($first -match "ATC settings loaded" -and $flag -match "flag 0\.000") "applied values are read again at the next tool change"

    $s.Client.Close(); $s = $null
    Click $w $Switch
    Check (Answer-Ok) "switching on asks first"
    $w = Get-Window $w.Pid; $s = Connect-Bridge
    $info = Invoke-Line $s '$I'; $t0 = Invoke-Line $s '$675'
    Check ((Test-Path (Join-Path $sd "tc.macro")) -and (Test-Path (Join-Path $sd "P601.macro")) -and (Test-Path (Join-Path $sd "P602.macro"))) "macros installed in the SD folder"
    Check ($info -match "ATC=1") "bridge restarted with the changer (ATC=1)"
    Check ($t0 -match "\`$675=1") "M6 T0 runs the macro too (`$675=1)"
    Click $w $Tab; Save-Shot $w "5_on"
    $s.Client.Close(); $s = $null
    Click $w $Switch; Answer-Ok | Out-Null
    $w = Get-Window $w.Pid; $s = Connect-Bridge
    Check ((Invoke-Line $s '$I') -notmatch "ATC=1" -and (Test-Path (Join-Path $sd "tc.macro.off")) -and -not (Test-Path (Join-Path $sd "tc.macro"))) "switched off: tc.macro set aside, no ATC after the restart"
    Save-Shot $w "6_status"
} finally {
    if ($s) { try { Send-Sim $s ([string][char]6) } catch {}; $s.Client.Close() }
    Start-Sleep -Milliseconds 800
    if ($w) { Stop-Process -Id $w.Pid -Force -ErrorAction SilentlyContinue }
    foreach ($k in $fakeEnv.Keys) { [Environment]::SetEnvironmentVariable($k, $null) }
}
if ($script:failures -eq 0) { "RESULT: PASS"; exit 0 } else { "RESULT: FAIL ($script:failures)"; exit 1 }
