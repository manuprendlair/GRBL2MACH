# run_gui_probing.ps1 - probing page of the GRBL2MACH window, driven through its controls
#
# Starts the bridge with its window on the fake controller, with a workpiece the 3D probe touches
# (GRBL2MACH_FAKE_WORKPIECE), homes it, then probes edges, corners and the top and compares with
# where the workpiece is. Close any running GRBL2MACH window first (one window at a time).
#
# Usage: powershell -File tests\run_gui_probing.ps1 [-OutDir folder]     (screenshots are saved there)

param([string]$OutDir = "$env:TEMP\grbl2mach_gui_probing", [int]$Port = 23160)

$ErrorActionPreference = "Stop"
. (Join-Path $PSScriptRoot "sim_client.ps1")
. (Join-Path $PSScriptRoot "gui_client.ps1")
$inv = [Globalization.CultureInfo]::InvariantCulture

# control ids: see gui_win.c and gui_probing.c
$Tab = 111; $Field = 300; $Category = 320; $Outside = 330; $Inside = 331; $Top = 332; $HandTest = 333; $Start = 334; $Stop = 335; $Zero = 336; $Clear = 337; $Picture = 340
$F = @{ Down = 0; Clearance = 1; Corner = 2; Search = 3; Inset = 4; Ball = 5; Feed = 6; Slow = 7; BackOff = 8 }
$P = @{ BackLeft = 0; Back = 1; BackRight = 2; Left = 3; Top = 4; Right = 5; FrontLeft = 6; Front = 7; FrontRight = 8 }

function Test-Enabled($w, [int]$id) { [W]::IsWindowEnabled([W]::GetDlgItem($w.H, $id)) }
function Set-Field($w, [string]$name, [string]$v) { [W]::SendMessageA([W]::GetDlgItem($w.H, $Field + $F[$name]), 0xC, [IntPtr]::Zero, $v) | Out-Null }
function Touch-ByHand { New-Item -ItemType File -Force $hand | Out-Null; Start-Sleep -Milliseconds 400; Remove-Item $hand; Start-Sleep -Milliseconds 500 }
function Get-LogText { $f = Get-ChildItem (Join-Path (Split-Path $exe) "logs\*.log") | Sort-Object LastWriteTime | Select-Object -Last 1
    $fs = New-Object IO.FileStream $f.FullName, 'Open', 'Read', 'ReadWrite'; $r = New-Object IO.StreamReader $fs; $t = $r.ReadToEnd(); $r.Close(); $t }
# Starts the cycle selected; returns the line of the log that says how it ended
function Invoke-Cycle($w) {
    $before = [regex]::Matches((Get-LogText), "\[probe\] cycle: .*").Count
    Click $w $Start
    for ($i = 0; $i -lt 150; $i++) {
        $m = [regex]::Matches((Get-LogText), "\[probe\] cycle: (.*)")
        if ($m.Count -gt $before) { Start-Sleep -Milliseconds 400; return $m[$m.Count - 1].Groups[1].Value.Trim() }
        Start-Sleep -Milliseconds 100
    }
    return "no end"
}
# Starts the cycle and stops it with the button, once the condition on the machine position is met
function Stop-Cycle($w, $s, [scriptblock]$when) {
    $before = [regex]::Matches((Get-LogText), "\[probe\] cycle: stopped").Count
    Click $w $Start
    for ($i = 0; $i -lt 200 -and -not (& $when (Get-MPos (Wait-State $s ".*"))); $i++) { }
    $script:running = Test-Enabled $w $Stop; Click $w $Stop
    for ($i = 0; $i -lt 50 -and [regex]::Matches((Get-LogText), "\[probe\] cycle: stopped").Count -eq $before; $i++) { Start-Sleep -Milliseconds 100 }
    Start-Sleep -Milliseconds 500; Wait-State $s "Idle|Alarm.*" | Out-Null; Invoke-Line $s '$X' | Out-Null
}
function Get-Result([string]$line, [string]$axis) { $m = [regex]::Match($line, " $axis(-?[0-9.]+)"); if ($m.Success) { [double]::Parse($m.Groups[1].Value, $inv) } else { [double]::NaN } }
function Test-Near([double]$a, [double]$b, [double]$tol = 0.006) { [math]::Abs($a - $b) -le $tol }
function Get-G54($s) { $m = [regex]::Match((Invoke-Line $s '$#'), "\[G54:([-0-9.]+),([-0-9.]+),([-0-9.]+)"); 1..3 | ForEach-Object { [double]::Parse($m.Groups[$_].Value, $inv) } }

# Bridge and window on a workpiece given in machine mm: x0 y0 x1 y1 top. Homed, page open.
function Start-Bridge([double[]]$part, [string]$inside = "") {
    # controller steps = machine mm * 250 + where homing leaves the machine
    $v = @(($part[0] * 250 + 1875), ($part[1] * 250 + 1375), ($part[2] * 250 + 1875), ($part[3] * 250 + 1375), ($part[4] * 250 + 875), 250) | ForEach-Object { [int]$_ }
    [Environment]::SetEnvironmentVariable("GRBL2MACH_FAKE_WORKPIECE", ($v -join ",") + $inside)
    Remove-Item $eep, $hand -Force -ErrorAction SilentlyContinue
    Start-Process $exe -ArgumentList "--gui -n -e `"$eep`" -b NUL -s NUL -p $Port -f `"$(Join-Path $OutDir 'fake.log')`" -d `"$sd`" --rnr-in xhome=3low,yhome=3low,zhome=3low,probe=2" -WorkingDirectory $OutDir
    $script:w = Get-Window; $script:s = Connect-Bridge
    foreach ($l in '$22=9', '$23=0', '$44=4', '$45=1', '$46=2', '$24=200', '$25=1500', '$27=0.5', '$130=400', '$131=400', '$132=100', '$110=5000', '$111=5000', '$112=5000', '$120=500', '$121=500', '$122=500', '$452=1', '$450=5') { Invoke-Line $s $l | Out-Null }
}
function Stop-Bridge {
    if ($script:s) { $script:s.Client.Close(); $script:s = $null }
    if ($script:w) { Stop-Process -Id $script:w.Pid -Force -ErrorAction SilentlyContinue; $script:w = $null; Start-Sleep -Milliseconds 800 }
}

if ([W]::FindWindowA("GRBL2MACH.Window", [NullString]::Value) -ne [IntPtr]::Zero) { throw "A GRBL2MACH window is open: close it first" }
New-Item -ItemType Directory -Force $OutDir | Out-Null
$sd = Join-Path $OutDir "SD"; $eep = Join-Path $OutDir "test.eep"; $hand = Join-Path $OutDir "hand"
Remove-Item $sd -Recurse -Force -ErrorAction SilentlyContinue
New-Item -ItemType Directory -Force $sd | Out-Null
$exe = (Resolve-Path $script:SimExe).Path
$fakeEnv = @{ GRBL2MACH_FAKE_HOME = "2000,1500,1000,99999999"; GRBL2MACH_FAKE_HOME_HYST = "120"; GRBL2MACH_FAKE_PROBE_PIN = "2"
              GRBL2MACH_FAKE_TOOLSETTER = "5,-24500"; GRBL2MACH_FAKE_PROBE_HAND = $hand; GRBL2MACH_FAKE_WORKPIECE = "" }
foreach ($k in $fakeEnv.Keys) { [Environment]::SetEnvironmentVariable($k, $fakeEnv[$k]) }
$s = $null; $w = $null
try {
    "=== window: probing page, block X-200..-120 Y-150..-100, top Z-40, ball 2 mm, probe protection on"
    Start-Bridge @(-200, -150, -120, -100, -40)
    Click $w $Tab; Save-Shot $w "1_fresh"
    Check ((Test-Path (Join-Path $sd "P611.macro")) -and (Test-Path (Join-Path $sd "P610.macro"))) "macros and settings installed in the SD folder"
    Invoke-Line $s '$H' | Out-Null; Wait-State $s "Idle" 60000 | Out-Null; Start-Sleep -Milliseconds 500
    Check (-not (Test-Enabled $w $Start)) "Start off until the probe is touched by hand"
    New-Item -ItemType File -Force $hand | Out-Null; Start-Sleep -Milliseconds 600
    Save-Shot $w "2_held"; $held = Test-Enabled $w $Start
    Remove-Item $hand; Start-Sleep -Milliseconds 600
    Check (-not $held -and (Test-Enabled $w $Start)) "Start on once touched and released, not while it is held"
    Click $w ($Category + 1); Set-Field $w Feed "1500"; Set-Field $w Slow "300"; Save-Shot $w "3_setup"; Click $w $Category

    Move-To $s "X-199.2 Y-149.4"; Move-To $s "Z-35"
    Invoke-Line $s "G0 X" | Out-Null                     # an error of the sender left behind
    Read-Sim $s | Out-Null
    $r = Invoke-Cycle $w; $traffic = Read-Sim $s
    Check ((Test-Near (Get-Result $r X) -200) -and (Test-Near (Get-Result $r Y) -150) -and (Test-Near (Get-Result $r Z) -40)) "front left corner and top: $r"
    Check ($traffic -match "PRB" -and $traffic -notmatch "(?m)^(ok|error)") "the sender gets no ok or error it did not ask for"
    $m = Get-MPos (Wait-State $s "Idle")
    Check ((Test-Near $m[0] -200) -and (Test-Near $m[1] -150) -and (Test-Near $m[2] -35)) "ends above the corner, at the start height"
    Check ((Get-G54 $s | Measure-Object -Sum).Sum -eq 0) "work zero not changed by the cycle"
    Save-Shot $w "4_corner"
    Click $w $Zero; Start-Sleep -Milliseconds 300; $g = Get-G54 $s
    Check ((Test-Near $g[0] -200) -and (Test-Near $g[1] -150) -and (Test-Near $g[2] -40)) "Set zero: G54 = $g"
    Save-Shot $w "5_zero"

    Invoke-GCode $s "G43.1 Z10;G20 G91"
    Move-To $s "X-150 Y-101"; Invoke-GCode $s "G20 G91"
    Click $w ($Picture + $P.Back); $r = Invoke-Cycle $w; $modes = Invoke-Line $s '$G'
    Check ((Test-Near (Get-Result $r Y) -100) -and (Test-Near (Get-Result $r Z) -40) -and [double]::IsNaN((Get-Result $r X))) "back edge and top, sender in inches, G91, tool length 10: $r"
    Check ($modes -match "G20" -and $modes -match "G91") "G20 and G91 are back"
    Invoke-GCode $s "G49"; Click $w $Zero; Start-Sleep -Milliseconds 300; $g = Get-G54 $s
    Check ((Test-Near $g[0] -200) -and (Test-Near $g[1] -100) -and (Test-Near $g[2] -50)) "Set zero after the tool length changed: X kept, Y and Z right (G54 = $g)"

    Click $w $Top; Click $w ($Picture + $P.Right); Move-To $s "X-121 Y-125"
    $r = Invoke-Cycle $w; Check ((Test-Near (Get-Result $r X) -120) -and [double]::IsNaN((Get-Result $r Z))) "right edge, without the top: $r"
    Click $w ($Picture + $P.Top); Move-To $s "X-150 Y-125"
    $r = Invoke-Cycle $w; Check ((Test-Near (Get-Result $r Z) -40)) "top alone: $r"

    Click $w ($Picture + $P.Left); Move-To $s "X-180 Y-125"
    $r = Invoke-Cycle $w; $m = Get-MPos (Wait-State $s "Idle"); Save-Shot $w "6_obstacle"
    Check ($r -match "on the way" -and (Test-Near $m[2] -35)) "start point over the block: stops on the way down, back up ($r)"
    Check (-not (Test-Enabled $w $Start)) "after a failure the probe must be tested again"
    Touch-ByHand; Click $w ($Picture + $P.Front); Move-To $s "X-150 Y-180"
    $r = Invoke-Cycle $w; $m = Get-MPos (Wait-State $s "Idle")
    Check ($r -match "nothing touched in Y" -and (Test-Near $m[2] -35)) "start point too far: $r, back up"

    Touch-ByHand; Move-To $s "X-150 Y-149"; Invoke-GCode $s "M3 S1000"; Start-Sleep -Milliseconds 300
    Click $w $Start; Start-Sleep -Milliseconds 300
    Check ((Get-LogText) -match "refused, the spindle is on") "refused with the spindle on"
    Invoke-GCode $s "M5"; Start-Sleep -Milliseconds 300
    Stop-Cycle $w $s { param($m) $m[2] -lt -42 }
    $a = Get-MPos (Wait-State $s "Idle"); Start-Sleep -Milliseconds 1500; $b = Get-MPos (Wait-State $s "Idle")
    Check ($running -and "$a" -eq "$b" -and $a[2] -lt -36) "Stop ends the cycle, nothing moves afterwards (Z$($a[2]))"
    Save-Shot $w "7_down"
    $r = @('G53 G0 X-160', '$J=G91 G21 X1 F500', '$J=G91 G21 Z-1 F500', 'G53 G0 X-160 Z-10', 'G28', 'G38.3 X-160 F100', 'G91 G2 X1 Y0 R5 F500') | ForEach-Object { Invoke-Line $s $_; Invoke-Line $s '' | Out-Null }
    $b = Get-MPos (Wait-State $s "Idle")
    Check (($r | Where-Object { $_ -match "error:15" -and $_ -match "still down" }).Count -eq 7 -and "$a" -eq "$b") "probe left down: G0, jogs, G28, probing and arc refused, nothing moves ($(($r | ForEach-Object { [regex]::Match($_, 'ok|error:\d+').Value }) -join ' '))"
    Check (-not (Test-Enabled $w $Start)) "Start off as well"
    $r = Invoke-Line $s '$J=G91 G21 Z2 F500'; $m = Get-MPos (Wait-State $s "Idle")
    Check ($r -match "ok" -and (Test-Near $m[2] ($a[2] + 2))) "a jog up in Z runs"
    $r = (Invoke-Line $s 'G53 G0 X-160'), (Invoke-Line $s 'G53 G0 Z-36')
    Check ($r[0] -match "error:15" -and $r[1] -match "error:15") "below the start height: X still refused, and the rest of a program with it"
    Start-Sleep -Milliseconds 1300
    $r = (Invoke-Line $s 'G53 G0 Z-35') + (Invoke-Line $s 'G53 G0 X-160') + (Invoke-Line $s 'G4 P0'); $m = Get-MPos (Wait-State $s "Idle")
    Check ($r -notmatch "error" -and (Test-Near $m[0] -160) -and (Get-LogText) -match "clear: back at its start height") "back at the start height: moves run again"
    Check ((Invoke-Line $s "G90 G21") -match "ok") "the sender goes on normally"
    Stop-Bridge

    "=== window: probing page, pocket X-200..-120 Y-150..-100"
    Start-Bridge @(-200, -150, -120, -100, -40) ",1"
    Invoke-Line $s '$H' | Out-Null; Wait-State $s "Idle" 60000 | Out-Null
    Click $w $Tab; Click $w $Inside; Click $w ($Picture + $P.BackRight); Touch-ByHand
    Move-To $s "X-126 Y-107"; Move-To $s "Z-45"
    $r = Invoke-Cycle $w; $m = Get-MPos (Wait-State $s "Idle"); Save-Shot $w "7_inside"
    Check ((Test-Near (Get-Result $r X) -120) -and (Test-Near (Get-Result $r Y) -100) -and [double]::IsNaN((Get-Result $r Z))) "back right corner of the pocket: $r"
    Check ((Test-Near $m[0] -126) -and (Test-Near $m[1] -107) -and (Test-Near $m[2] -45)) "back at the start point, nothing moved in Z"
    Check ([IO.File]::ReadAllText((Join-Path $sd "P610.macro")) -match "#<_probe_feed> = 1500") "settings kept after a restart"
    Stop-Cycle $w $s { param($m) $m[0] -gt -124 }
    Invoke-Line $s "G53 G0 Z-30" | Out-Null; Wait-State $s "Idle" | Out-Null; Start-Sleep -Milliseconds 300
    Check ((Invoke-Line $s "G53 G0 X-160") -match "error:15") "stopped in the pocket: raised, X still refused"
    Start-Sleep -Milliseconds 1300
    Save-Shot $w "8_pocket_down"
    Click $w $Clear; $r = Invoke-Line $s "G53 G0 X-126 Y-107"; Wait-State $s "Idle" | Out-Null
    Check ($r -match "ok") "The probe is clear: moves run again"
    Touch-ByHand; Move-To $s "Z-45"; Stop-Cycle $w $s { param($m) $m[0] -gt -124 }
    Invoke-Line $s '$H' | Out-Null; Wait-State $s "Idle" 60000 | Out-Null
    Check ((Get-LogText) -match "clear: Z homed" -and (Invoke-Line $s "G53 G0 X-160") -match "ok") "homing, Z first, clears it too"
} finally {
    Stop-Bridge
    foreach ($k in $fakeEnv.Keys) { [Environment]::SetEnvironmentVariable($k, $null) }
}
if ($script:failures -eq 0) { "RESULT: PASS"; exit 0 } else { "RESULT: FAIL ($script:failures)"; exit 1 }
