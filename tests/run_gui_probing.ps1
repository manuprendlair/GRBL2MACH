# run_gui_probing.ps1 - probing page of the GRBL2MACH window, driven through its controls
#
# Starts the bridge with its window on the fake controller, with a workpiece the 3D probe touches
# (GRBL2MACH_FAKE_WORKPIECE), homes it, then probes edges, corners and the top and compares with
# where the workpiece is. Close any running GRBL2MACH window first (one window at a time).
#
# Usage: powershell -File tests\run_gui_probing.ps1 [-Part edges|round|rectangle|dimensions|angle|tool|calibration|calibration_z|all] [-OutDir folder]     (screenshots are saved there)

param([ValidateSet("edges", "round", "rectangle", "dimensions", "angle", "tool", "calibration", "calibration_z", "all")] [string]$Part = "all", [string]$OutDir = "$env:TEMP\grbl2mach_gui_probing", [int]$Port = 23160)

$ErrorActionPreference = "Stop"
. (Join-Path $PSScriptRoot "sim_client.ps1")
. (Join-Path $PSScriptRoot "gui_client.ps1")
$inv = [Globalization.CultureInfo]::InvariantCulture

# control ids: see gui_win.c and gui_probing.c
$Tab = 111; $Field = 360; $Category = 320; $Outside = 330; $Inside = 331; $Top = 332; $HandTest = 333; $Start = 334; $Stop = 335; $Zero = 336; $Clear = 337; $Picture = 340
$F = @{ Diameter = 0; SizeX = 1; SizeY = 2; Length = 3; Width = 4; Spread = 5; Down = 6; Clearance = 7; Corner = 8; Search = 9; Inset = 10; Passes = 11; KnownD = 12; KnownX = 13; KnownY = 14; Shim = 15; Ball = 16; ZTravel = 17; Feed = 18; Slow = 19; BackOff = 20 }
$Centers = $Category + 1; $Dims = $Category + 2; $Angle = $Category + 3; $Tool = $Category + 4; $Setup = $Category + 5; $ByHand = 354; $Again = 355; $Yes = 356; $Forget = 357
$Stylus = 381; $New = 387; $Delete = 388; $CalXY = 389; $CalZ = 390; $Shape = 391; $Surface = 394; $ShimOn = 395; $Save = 396; $HalfTurn = 397; $Name = 398; $AlongX = 350; $AlongY = 351; $Touch1 = 352; $Touch2 = 353
$P = @{ BackLeft = 0; Back = 1; BackRight = 2; Left = 3; Top = 4; Right = 5; FrontLeft = 6; Front = 7; FrontRight = 8 }

function Test-Enabled($w, [int]$id) { [W]::IsWindowEnabled([W]::GetDlgItem($w.H, $id)) }
function Set-Field($w, [string]$name, [string]$v) { [W]::SendMessageA([W]::GetDlgItem($w.H, $Field + $F[$name]), 0xC, [IntPtr]::Zero, $v) | Out-Null }
function Touch-ByHand { New-Item -ItemType File -Force $hand | Out-Null; Start-Sleep -Milliseconds 400; Remove-Item $hand; Start-Sleep -Milliseconds 500 }
function Get-LogText { $f = Get-ChildItem (Join-Path (Split-Path $exe) "logs\*.log") | Sort-Object LastWriteTime | Select-Object -Last 1
    $fs = New-Object IO.FileStream $f.FullName, 'Open', 'Read', 'ReadWrite'; $r = New-Object IO.StreamReader $fs; $t = $r.ReadToEnd(); $r.Close(); $t }
# Starts the cycle selected; returns the line of the log that says how it ended
function Invoke-Cycle($w, [int]$button = $Start) {
    $before = [regex]::Matches((Get-LogText), "\[probe\] cycle: .*").Count
    Click $w $button
    for ($i = 0; $i -lt 900; $i++) {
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
# -Again: with the EEPROM and the tool left by the last run
function Start-Bridge([double[]]$piece, [string]$inside = "", [switch]$Again) {
    # controller steps = machine mm * 250 + where homing leaves the machine
    $v = @(($piece[0] * 250 + 1875), ($piece[1] * 250 + 1375), ($piece[2] * 250 + 1875), ($piece[3] * 250 + 1375), ($piece[4] * 250 + 875), 250) | ForEach-Object { [int]$_ }
    [Environment]::SetEnvironmentVariable("GRBL2MACH_FAKE_WORKPIECE", ($v -join ",") + $inside)
    if (-not $Again) { Remove-Item $eep, $toolFile -Force -ErrorAction SilentlyContinue }
    Remove-Item $hand -Force -ErrorAction SilentlyContinue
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
$sd = Join-Path $OutDir "SD"; $eep = Join-Path $OutDir "test.eep"; $hand = Join-Path $OutDir "hand"; $toolFile = Join-Path $OutDir "test.tool"
Remove-Item $sd -Recurse -Force -ErrorAction SilentlyContinue
New-Item -ItemType Directory -Force $sd | Out-Null
$exe = (Resolve-Path $script:SimExe).Path
$fakeEnv = @{ GRBL2MACH_FAKE_HOME = "2000,1500,1000,99999999"; GRBL2MACH_FAKE_HOME_HYST = "120"; GRBL2MACH_FAKE_PROBE_PIN = "2"
              GRBL2MACH_FAKE_TOOLSETTER = "5,-24500"; GRBL2MACH_FAKE_PROBE_HAND = $hand; GRBL2MACH_FAKE_WORKPIECE = ""; GRBL2MACH_FAKE_PROBE_OFF = $null }
foreach ($k in $fakeEnv.Keys) { [Environment]::SetEnvironmentVariable($k, $fakeEnv[$k]) }
$s = $null; $w = $null
try {
    if ($Part -in "edges", "all") {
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
    Click $w $Setup; Set-Field $w Feed "1500"; Set-Field $w Slow "300"; Save-Shot $w "3_setup"; Click $w $Category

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
    Stop-Bridge
    }
    if ($Part -in "round", "rectangle", "all") {
    # name, picture, shape for the fake controller, its place, size given on the page, start point
    # (off the centre), depth. The sizes given are wrong on purpose.
    foreach ($c in @{ N = "Bore"; I = 0; K = ",3"; X = -175, -145; Y = -140, -110; Size = @{ Diameter = "26" }; At = "X-157 Y-127"; Z = -45 },
                   @{ N = "Boss"; I = 1; K = ",2"; X = -175, -145; Y = -140, -110; Size = @{ Diameter = "32" }; At = "X-158 Y-126.5"; Z = -35 },
                   @{ N = "Pocket"; I = 2; K = ",1"; X = -200, -120; Y = -150, -100; Size = @{ SizeX = "78"; SizeY = "53"; Passes = "1" }; At = "X-155 Y-122"; Z = -45 },
                   @{ N = "Block"; I = 3; K = ""; X = -200, -120; Y = -150, -100; Size = @{ SizeX = "80"; SizeY = "50"; Passes = "1" }; At = "X-162 Y-124"; Z = -35 }) {
        if ($Part -ne "all" -and ($Part -eq "round") -ne ($c.N -in "Bore", "Boss")) { continue }
        "=== window: centre, $($c.N)"
        Start-Bridge @($c.X[0], $c.Y[0], $c.X[1], $c.Y[1], -40) $c.K
        Invoke-Line $s '$H' | Out-Null; Wait-State $s "Idle" 60000 | Out-Null
        Click $w $Tab; Click $w $Setup; Set-Field $w Feed "1500"; Set-Field $w Slow "300"; Click $w $Centers; Click $w ($Picture + $c.I)
        foreach ($k in $c.Size.Keys) { Set-Field $w $k $c.Size[$k] }
        Touch-ByHand; Move-To $s $c.At; Move-To $s "Z$($c.Z)"; Invoke-GCode $s "G20 G91"; Read-Sim $s | Out-Null
        $r = Invoke-Cycle $w; $traffic = Read-Sim $s; $m = Get-MPos (Wait-State $s "Idle"); $modes = Invoke-Line $s '$G'
        $cx = ($c.X[0] + $c.X[1]) / 2; $cy = ($c.Y[0] + $c.Y[1]) / 2
        $size = [regex]::Match($r, "size ([0-9.]+) x ([0-9.]+)"); $sx = [double]::Parse("0" + $size.Groups[1].Value, $inv); $sy = [double]::Parse("0" + $size.Groups[2].Value, $inv)
        # round: the sphere touches the wall between two steps, a little beside the exact point
        $tol = if ($c.N -in "Bore", "Boss") { 0.015 } else { 0.006 }
        Check ((Test-Near (Get-Result $r X) $cx $tol) -and (Test-Near (Get-Result $r Y) $cy $tol)) "$($c.N): centre $cx $cy ($r)"
        Check ((Test-Near $sx ($c.X[1] - $c.X[0]) (2 * $tol)) -and (Test-Near $sy ($c.Y[1] - $c.Y[0]) (2 * $tol))) "$($c.N): size $sx x $sy"
        Check ((Test-Near $m[0] $cx $tol) -and (Test-Near $m[1] $cy $tol) -and (Test-Near $m[2] $c.Z)) "ends at the centre, at the start height"
        Check ($modes -match "G20" -and $modes -match "G91" -and $traffic -notmatch "(?m)^(ok|error)") "G20 and G91 are back, no ok or error to the sender"
        Save-Shot $w "c_$($c.N)"
        Click $w $Zero; Start-Sleep -Milliseconds 300; $g = Get-G54 $s
        Check ((Test-Near $g[0] $cx $tol) -and (Test-Near $g[1] $cy $tol) -and $g[2] -eq 0) "Set zero: X and Y only (G54 = $g)"
        if ($c.N -eq "Bore") {
            Invoke-GCode $s "G21 G90"; Set-Field $w Diameter "1"; Click $w $Start; Start-Sleep -Milliseconds 300
            Check (([regex]::Matches((Get-LogText), "cycle started")).Count -eq 1) "a diameter out of range is refused"
        }
        if ($c.N -eq "Boss") {
            Invoke-GCode $s "G21 G90"; Set-Field $w Diameter "15"; Touch-ByHand
            $r = Invoke-Cycle $w; $m = Get-MPos (Wait-State $s "Idle")
            Check ($r -match "on the way" -and (Test-Near $m[2] $c.Z)) "size far too small: stops on the way down, back up ($r)"
        }
        Stop-Bridge
    }
    }
    if ($Part -in "dimensions", "all") {
    "=== window: dimensions, block 80 x 50, right half 10.5 mm lower"
    Start-Bridge @(-200, -150, -120, -100, -40) ",0,$([int](-50.5 * 250 + 875))"
    Invoke-Line $s '$H' | Out-Null; Wait-State $s "Idle" 60000 | Out-Null
    Click $w $Tab; Click $w $Setup; Set-Field $w Feed "1500"; Set-Field $w Slow "300"; Click $w $Dims
    Set-Field $w Length "78"; Set-Field $w Down "18"; Touch-ByHand; Move-To $s "X-157 Y-124"; Move-To $s "Z-35"; Invoke-GCode $s "G20 G91"; Read-Sim $s | Out-Null
    $r = Invoke-Cycle $w; $traffic = Read-Sim $s; $m = Get-MPos (Wait-State $s "Idle"); $modes = Invoke-Line $s '$G'
    Check ($r -match "length 80\.00[0-3]$" -or $r -match "length 79\.99[7-9]$") "outside length along X: $r"
    Check ((Test-Near $m[0] -160) -and (Test-Near $m[1] -124) -and (Test-Near $m[2] -35)) "ends halfway, at the start height"
    Check ($modes -match "G20" -and $modes -match "G91" -and $traffic -notmatch "(?m)^(ok|error)") "G20 and G91 are back, no ok or error to the sender"
    Save-Shot $w "d_length"
    $g = Get-G54 $s; [W]::PostMessageA([W]::GetDlgItem($w.H, $Zero), 0xF5, [IntPtr]::Zero, [IntPtr]::Zero) | Out-Null; Start-Sleep -Milliseconds 400
    Check ("$g" -eq "$(Get-G54 $s)") "a length never changes the work zero"
    Invoke-GCode $s "G21 G90"; Click $w $AlongY; Set-Field $w Length "50"; $r = Invoke-Cycle $w
    Check ($r -match "length (50\.00[0-3]|49\.99[7-9])$") "outside length along Y: $r"; Save-Shot $w "d_along_y"
    Click $w ($Picture + 2); Move-To $s "X-180 Y-125"; $r1 = Invoke-Cycle $w $Touch1; Save-Shot $w "d_height1"
    Move-To $s "X-140 Y-125"; Move-To $s "Z-45"; $r2 = Invoke-Cycle $w $Touch2; Save-Shot $w "d_height2"
    Check ((Test-Near (Get-Result $r1 Z) -40) -and (Test-Near (Get-Result $r2 Z) -50.5)) "height difference: $r1, $r2"
    Stop-Bridge
    "=== window: dimensions, pocket 80 x 50"
    Start-Bridge @(-200, -150, -120, -100, -40) ",1"
    Invoke-Line $s '$H' | Out-Null; Wait-State $s "Idle" 60000 | Out-Null
    Click $w $Tab; Click $w $Dims; Click $w ($Picture + 1); Click $w $AlongY; Set-Field $w Width "47"; Touch-ByHand
    Move-To $s "X-150 Y-122"; Move-To $s "Z-45"; $r = Invoke-Cycle $w; $m = Get-MPos (Wait-State $s "Idle"); Save-Shot $w "d_width"
    Check ($r -match "length (50\.00[0-3]|49\.99[7-9])$") "inside width along Y: $r"
    Check ((Test-Near $m[0] -150) -and (Test-Near $m[1] -125) -and (Test-Near $m[2] -45)) "ends halfway, nothing moved in Z"
    Set-Field $w Width "10"; Set-Field $w Search "5"; $r = Invoke-Cycle $w; $m = Get-MPos (Wait-State $s "Idle")
    Check ($r -match "nothing touched in Y" -and (Test-Near $m[1] -125)) "faces too far: $r, back halfway"
    Stop-Bridge
    }
    if ($Part -in "angle", "all") {
    # the four edges of a turned block: same angle, same sign. The ball size given is wrong on purpose.
    foreach ($turn in 1.2, -0.4) {
        "=== window: edge angle, block 80 x 50 turned by $turn degrees"
        Start-Bridge @(-200, -150, -120, -100, -40) ",0,$([int](-40 * 250 + 875)),$([int]($turn * 1000))"
        Invoke-Line $s '$H' | Out-Null; Wait-State $s "Idle" 60000 | Out-Null
        Click $w $Tab; Click $w $Setup; Set-Field $w Feed "1500"; Set-Field $w Slow "300"; Set-Field $w Ball "3"; Click $w $Angle
        Set-Field $w Spread "40"; Touch-ByHand; Move-To $s "Z-35"
        $i = 0
        foreach ($e in @{ N = "front"; X = -160; Y = -150 }, @{ N = "back"; X = -160; Y = -100 }, @{ N = "left"; X = -200; Y = -125 }, @{ N = "right"; X = -120; Y = -125 }) {
            Click $w ($Picture + $i); $i++; Move-To $s "X$($e.X) Y$($e.Y)"; Invoke-GCode $s "G20 G91"; Read-Sim $s | Out-Null
            $r = Invoke-Cycle $w; $traffic = Read-Sim $s; $m = Get-MPos (Wait-State $s "Idle"); $modes = Invoke-Line $s '$G'
            Save-Shot $w "a_$($e.N)_$turn"
            $v = [regex]::Match($r, "angle (-?[0-9.]+), ([0-9.]+) out"); $a = [double]::Parse("0" + $v.Groups[1].Value.TrimStart("-"), $inv); if ($v.Groups[1].Value -like "-*") { $a = -$a }
            $out = [double]::Parse("0" + $v.Groups[2].Value, $inv)
            Check ((Test-Near $a $turn 0.015) -and (Test-Near $out (40 * [math]::Tan([math]::Abs($turn) * [math]::PI / 180)) 0.01)) "$($e.N) edge: $r"
            Check ((Test-Near $m[0] $e.X) -and (Test-Near $m[1] $e.Y) -and (Test-Near $m[2] -35) -and $modes -match "G20" -and $modes -match "G91" -and $traffic -notmatch "(?m)^(ok|error)") "ends where it started, G20 and G91 are back, no ok or error to the sender"
            Invoke-GCode $s "G21 G90"
        }
        if ($turn -eq 1.2) {
            $g = Get-G54 $s; [W]::PostMessageA([W]::GetDlgItem($w.H, $Zero), 0xF5, [IntPtr]::Zero, [IntPtr]::Zero) | Out-Null; Start-Sleep -Milliseconds 400
            Check ("$g" -eq "$(Get-G54 $s)") "an angle never changes the work zero"
            # 60 mm on an edge of 50: the first touch falls beside the workpiece
            Set-Field $w Spread "60"; $r = Invoke-Cycle $w; $m = Get-MPos (Wait-State $s "Idle"); Save-Shot $w "a_beside"
            Check ($r -match "nothing touched in X" -and (Test-Near $m[2] -35)) "touches too far apart: $r, back up"
            Set-Field $w Spread "900"; Touch-ByHand; $n = ([regex]::Matches((Get-LogText), "cycle started")).Count; Click $w $Start; Start-Sleep -Milliseconds 400
            Check (([regex]::Matches((Get-LogText), "cycle started")).Count -eq $n) "touches outside the travel are refused"
        }
        Stop-Bridge
    }
    }
    if ($Part -in "tool", "all") {
    "=== window: tool page, tool changer on, sensor at Z-60, face of the nut at Z-75.7: any tool measures 15.7 mm"
    [Environment]::SetEnvironmentVariable("GRBL2MACH_FAKE_TOOLSETTER", "5,$([int](-60 * 250 + 875))")
    Copy-Item (Join-Path $PSScriptRoot "..\macros\atc\*.macro") $sd
    $p600 = Join-Path $sd "P600.macro"
    function Set-P600([string]$name, [string]$v) { [IO.File]::WriteAllText($p600, [regex]::Replace([IO.File]::ReadAllText($p600), "(?m)^(#<$name> = )[-0-9.]+", "`${1}$v")) }
    Set-P600 _atc_nut_z "-75.7"; Set-P600 _atc_safe_z "-2"; Set-P600 _atc_measure_start_z "-30"; Set-P600 _atc_seek_feed "1500"; Set-P600 _atc_set_feed "200"
    $piece = @(-200, -150, -120, -100, -40)
    function Get-Tlo { [regex]::Match((Invoke-Line $s '$#'), "TLO:[-0-9.]+,[-0-9.]+,([-0-9.]+)").Groups[1].Value }
    function Get-Tool { [regex]::Match((Invoke-Line $s '$G'), " T(\d+)").Groups[1].Value }
    Start-Bridge $piece
    Invoke-Line $s '$H' | Out-Null; Wait-State $s "Idle" 60000 | Out-Null; Invoke-GCode $s "G10 L2 P9 X-60 Y-60"
    Click $w $Tab; Click $w $Setup; Set-Field $w Feed "1500"; Set-Field $w Slow "300"; Click $w $Tool; Start-Sleep -Milliseconds 600; Save-Shot $w "t_empty"
    Check ((Test-Enabled $w $ByHand) -and -not (Test-Enabled $w $Again)) "empty spindle: only a tool fitted by hand can be measured"
    Click $w $Category; Save-Shot $w "t_hint"; Touch-ByHand; Move-To $s "X-199.2 Y-149.4"; Move-To $s "Z-35"
    $r = Invoke-Cycle $w; Save-Shot $w "t_no_z"; Click $w $Zero; Start-Sleep -Milliseconds 300; $g = Get-G54 $s
    Check ($r -match "Z-40" -and (Test-Near $g[0] -200) -and (Test-Near $g[1] -150) -and $g[2] -eq 0) "probe not measured: X and Y zero set, not Z (G54 = $g)"
    Click $w ($Picture + $P.Top); Move-To $s "X-150 Y-125"; $r = Invoke-Cycle $w
    Check (-not (Test-Enabled $w $Zero)) "top alone: no zero at all ($r)"
    Click $w $Tool; Read-Sim $s | Out-Null; $r = Invoke-Cycle $w $ByHand; $traffic = Read-Sim $s; $m = Get-MPos (Wait-State $s "Idle"); Save-Shot $w "t_by_hand"
    Check ($r -match "done T99 length 15\.70" -and (Get-Tool) -eq "99" -and (Test-Near ([double](Get-Tlo)) 15.7) -and (Test-Near $m[2] -2)) "fitted by hand: $r, applied"
    Check ($traffic -notmatch "(?m)^(ok|error)") "the sender gets no ok or error it did not ask for"
    Click $w $Category; Touch-ByHand; Move-To $s "X-150 Y-125"; Move-To $s "Z-35"; $r = Invoke-Cycle $w; Click $w $Zero; Start-Sleep -Milliseconds 300; $g = Get-G54 $s
    Check ((Test-Near $g[2] -55.7 0.01)) "probe measured: Z zero set, less its length (G54 = $g)"
    Invoke-GCode $s "M61 Q1;G49"; Click $w $Tool; $r = Invoke-Cycle $w $Again
    Check ($r -match "done T1 length 15\.70" -and (Get-Tool) -eq "1") "same tool: the number is kept ($r)"
    Click $w $Category; Touch-ByHand; Move-To $s "X-150 Y-125"; Move-To $s "Z-35"; $r = Invoke-Cycle $w; Save-Shot $w "t_rack_tool"
    Check ($r -match "done Z-40" -and -not (Test-Enabled $w $Zero)) "T1 measured, but it is a tool of the rack: no Z zero with it"
    Click $w $Tool
    Set-P600 _atc_nut_z "-50"; Invoke-Line $s "G65 P600" | Out-Null; $r = Invoke-Cycle $w $Again; Save-Shot $w "t_no_touch"
    Check ($r -match "touched nothing" -and (Wait-State $s "Alarm.*") -match "Alarm") "no contact: $r"
    Set-P600 _atc_nut_z "-75.7"; Send-Sim $s ([string][char]0x18); Start-Sleep -Milliseconds 800; Invoke-Line $s '$X' | Out-Null; Invoke-Line $s "G65 P600" | Out-Null
    $r = Invoke-Cycle $w $Again; Start-Sleep -Milliseconds 500; $f = [IO.File]::ReadAllText($toolFile)
    Check ($r -match "done T1" -and $f -match "(?m)^1 15\.70") "measured again after the alarm, written in test.tool"
    Stop-Bridge

    "=== window: tool page, restarted with T1 in the spindle"
    Start-Bridge $piece -Again; Start-Sleep -Milliseconds 600; Save-Shot $w "t_question"
    Check ((Test-Enabled $w $Yes) -and (Get-LogText) -match "WARNING: T1 was in the spindle") "the window asks by itself"
    Invoke-Line $s '$H' | Out-Null; Wait-State $s "Idle" 60000 | Out-Null
    $r = Invoke-Line $s "G53 G0 X-100"; $j = Invoke-Line $s '$J=G91 G21 X-3 F500'; Wait-State $s "Idle" | Out-Null; Touch-ByHand
    Check ($r -match "error:15" -and $r -match "which tool" -and $j -match "ok") "a move of a program is refused, a jog runs"
    Click $w $Category; $off = -not (Test-Enabled $w $Start); Save-Shot $w "t_start_off"; Click $w $Tool
    Check $off "no probing cycle either"
    Start-Sleep -Milliseconds 1200; Click $w $Yes; Start-Sleep -Milliseconds 600; Save-Shot $w "t_restored"
    Check ((Get-Tool) -eq "1" -and (Test-Near ([double](Get-Tlo)) 15.7) -and (Invoke-Line $s "G53 G0 X-100") -match "ok") "Yes: T1 and its length are back, moves run"
    Wait-State $s "Idle" | Out-Null; Stop-Bridge

    Start-Bridge $piece -Again; Invoke-Line $s '$H' | Out-Null; Wait-State $s "Idle" 60000 | Out-Null
    $r = Invoke-Cycle $w $Again
    Check ($r -match "done T1 length 15\.70" -and -not (Test-Enabled $w $Yes) -and (Invoke-Line $s "G53 G0 X-100") -match "ok") "measured again instead of an answer: T1, moves run"
    Wait-State $s "Idle" | Out-Null; Stop-Bridge

    Start-Bridge $piece -Again; Click $w $Forget; Start-Sleep -Milliseconds 600; Invoke-Line $s '$H' | Out-Null; Wait-State $s "Idle" 60000 | Out-Null
    Check ((Get-Tool) -eq "0" -and [double](Get-Tlo) -eq 0 -and (Invoke-Line $s "G53 G0 X-100") -match "ok") "No: empty spindle, moves run"
    Wait-State $s "Idle" | Out-Null; Stop-Bridge
    Start-Bridge $piece -Again; Start-Sleep -Milliseconds 600
    Check (-not (Test-Enabled $w $Yes) -and (Get-LogText) -notmatch "was in the spindle") "not asked again at the next start"
    Stop-Bridge
    }
    if ($Part -in "calibration", "calibration_z", "all") {
    # The ball measures 2 mm, 0.04 mm off the spindle axis in X and 0.032 in Y; it is given as 2.06 mm.
    $turned = Join-Path $OutDir "turned"; $styli = Join-Path $sd "probe_styli.txt"
    function Set-Name([string]$v) { [W]::SendMessageA([W]::GetDlgItem($w.H, $Name), 0xC, [IntPtr]::Zero, $v) | Out-Null }
    function Get-Field([string]$name) { $b = New-Object Text.StringBuilder 64; [W]::SendMessageA([W]::GetDlgItem($w.H, $Field + $F[$name]), 0xD, [IntPtr]64, $b) | Out-Null; $b.ToString() }
    function Get-Calibration { $m = [regex]::Matches((Get-LogText), "\[probe\] calibration.*"); if ($m.Count) { $m[$m.Count - 1].Value.Trim() } }
    function Get-Stylus([string]$name) { $m = [regex]::Match([IO.File]::ReadAllText($styli), "(?m)^stylus (\S+) (\S+) (\S+) (\S+) (\S+) $name\r?$"); 1..5 | ForEach-Object { [double]::Parse("0" + $m.Groups[$_].Value, $inv) } }
    [Environment]::SetEnvironmentVariable("GRBL2MACH_FAKE_PROBE_OFF", "10,8,$turned"); Remove-Item $turned -ErrorAction SilentlyContinue
    if ($Part -ne "calibration_z") { foreach ($c in @{ N = "Bore"; I = 0; K = ",3"; X = -175, -145; Y = -140, -110; Size = @{ KnownD = "30" }; At = "X-159 Y-126"; Z = -45 },
                   @{ N = "Round part"; I = 1; K = ",2"; X = -175, -145; Y = -140, -110; Size = @{ KnownD = "30" }; At = "X-159 Y-126"; Z = -35 },
                   @{ N = "Block"; I = 2; K = ""; X = -200, -120; Y = -150, -100; Size = @{ KnownX = "80"; KnownY = "50" }; At = "X-161 Y-124"; Z = -35 }) {
        "=== window: calibration in X Y, $($c.N)"
        Start-Bridge @($c.X[0], $c.Y[0], $c.X[1], $c.Y[1], -40) $c.K
        Invoke-Line $s '$H' | Out-Null; Wait-State $s "Idle" 60000 | Out-Null
        Click $w $Tab; Click $w $Setup
        if ($c.I -eq 0) {
            Save-Shot $w "k_fresh"; Set-Name "Ruby 2 mm"; Set-Field $w Ball "2.06"; Set-Field $w Feed "1500"; Set-Field $w Slow "300"
            Click $w $New; Set-Name "Long 3 mm"; Set-Field $w Ball "3"; Click $w $Stylus
            Check ((Get-Field Ball) -eq "2.06" -and (Get-Stylus "Long 3 mm")[0] -eq 3) "two styli with a name, each with its ball"
        }
        foreach ($k in $c.Size.Keys) { Set-Field $w $k $c.Size[$k] }
        Click $w ($Shape + $c.I); Touch-ByHand; Move-To $s $c.At; Move-To $s "Z$($c.Z)"
        $r = Invoke-Cycle $w; Start-Sleep -Milliseconds 400; $one = Get-Calibration; Save-Shot $w "k_1_$($c.I)"
        $tol = if ($c.I -eq 2) { 0.009 } else { 0.02 }
        if ($c.I -eq 0) {
        New-Item -ItemType File -Force $turned | Out-Null; $r2 = Invoke-Cycle $w $HalfTurn; Start-Sleep -Milliseconds 400; $two = Get-Calibration; Save-Shot $w "k_2_$($c.I)"; Remove-Item $turned
        $v = [regex]::Match($two, "ball ([0-9.]+) x ([0-9.]+), off center by ([0-9.]+)"); $n = 1..3 | ForEach-Object { [double]::Parse("0" + $v.Groups[$_].Value, $inv) }
        Check (Test-Near $n[2] 0.0512 0.008) "half a turn: off center by $($n[2]) (0.051)"
        }
        $v = [regex]::Match($one, "ball ([0-9.]+) x ([0-9.]+)"); $n = 1..2 | ForEach-Object { [double]::Parse("0" + $v.Groups[$_].Value, $inv) }
        Check ((Test-Near $n[0] 2 $tol) -and (Test-Near $n[1] 2 $tol)) "ball given as 2.06: $one"
        Click $w $Save; $g = Get-Stylus "Ruby 2 mm"
        Check ((Test-Near $g[1] 2 $tol) -and (Test-Near $g[2] 2 $tol) -and $g[0] -eq 2.06 -and $g[4] -eq 300) "saved with the stylus: $g"
        if ($c.I -eq 0) {
            Set-Field $w KnownD "31"; Touch-ByHand; $r = Invoke-Cycle $w; Start-Sleep -Milliseconds 400; Save-Shot $w "k_wrong"
            Check ([regex]::Matches((Get-LogText), "\[probe\] calibration").Count -eq 2) "a known size 1 mm wrong is refused"
        }
        if ($c.I -eq 2) {
            Click $w $Dims; Set-Field $w Length "78"; $r = Invoke-Cycle $w; Save-Shot $w "k_used"
            $l = [double]::Parse("0" + [regex]::Match($r, "length ([0-9.]+)").Groups[1].Value, $inv)
            Check (Test-Near $l 80 0.009) "the other cycles use it: length $l of 80"
            Click $w $Setup; Set-Field $w Ball "2.5"; Click $w ($Stylus + 1); $g = Get-Stylus "Ruby 2 mm"
            Check ($g[0] -eq 2.5 -and $g[1] -eq 0) "another ball diameter: the calibration is dropped"
        }
        Stop-Bridge
    } }
    [Environment]::SetEnvironmentVariable("GRBL2MACH_FAKE_PROBE_OFF", $null)
    if ($Part -ne "calibration") {

    "=== window: calibration in Z, tool changer on, every tool measures 15.7 mm"
    [Environment]::SetEnvironmentVariable("GRBL2MACH_FAKE_TOOLSETTER", "5,$([int](-60 * 250 + 875))")
    Copy-Item (Join-Path $PSScriptRoot "..\macros\atc\*.macro") $sd
    $p600 = Join-Path $sd "P600.macro"; $text = [IO.File]::ReadAllText($p600)
    foreach ($k in @{ nut_z = "-75.7"; safe_z = "-2"; measure_start_z = "-30"; seek_feed = "1500"; set_feed = "200" }.GetEnumerator()) { $text = [regex]::Replace($text, "(?m)^(#<_atc_$($k.Key)> = )[-0-9.]+", "`${1}$($k.Value)") }
    [IO.File]::WriteAllText($p600, $text)
    Start-Bridge @(-200, -150, -120, -100, -40)
    Invoke-Line $s '$H' | Out-Null; Wait-State $s "Idle" 60000 | Out-Null; Invoke-GCode $s "G10 L2 P9 X-60 Y-60"
    Click $w $Tab; Click $w $Setup; Set-Name "Long 3 mm"; Set-Field $w Feed "1500"; Set-Field $w Slow "300"; Click $w $CalZ; Touch-ByHand; Move-To $s "X-150 Y-125"; Move-To $s "Z-35"
    Click $w $Surface; Start-Sleep -Milliseconds 500; Save-Shot $w "k_z_refused"
    Check ((Get-LogText) -notmatch "cycle started") "refused: the probe has not been measured"
    Click $w $Tool; $r = Invoke-Cycle $w $ByHand; Click $w $Setup; Touch-ByHand; Move-To $s "X-150 Y-125"; Move-To $s "Z-35"
    $r = Invoke-Cycle $w $Surface; Save-Shot $w "k_z_1"
    # the cutter: 0.15 mm above where the probe triggered, on a shim of 0.1
    Click $w $Tool; Invoke-GCode $s "M61 Q1"; $q = Invoke-Cycle $w $Again; Click $w $Setup; Set-Field $w Shim "0.1"
    Move-To $s "X-150 Y-90"; Click $w $ShimOn; Check ((Get-LogText) -notmatch "calibration in Z") "refused away from where the probe touched"
    Move-To $s "X-148 Y-125"; Move-To $s "Z-39.848"; Click $w $ShimOn; Save-Shot $w "k_z_2"; Click $w $Save
    Check ($r -match "done Z-40" -and $q -match "done T1" -and (Get-Calibration) -match "in Z: 0\.05[0-5]" -and (Test-Near (Get-Stylus "Long 3 mm")[3] 0.052 0.004)) "Z correction: $(Get-Calibration), saved with the stylus"
    Click $w $Category; Click $w ($Picture + $P.Top); Touch-ByHand; Move-To $s "X-150 Y-125 Z-35"; $r = Invoke-Cycle $w
    Check (Test-Near (Get-Result $r Z) -39.948 0.006) "the top is now read higher: $r"
    Stop-Bridge
    }
    }
} finally {
    Stop-Bridge
    foreach ($k in $fakeEnv.Keys) { [Environment]::SetEnvironmentVariable($k, $null) }
}
if ($script:failures -eq 0) { "RESULT: PASS"; exit 0 } else { "RESULT: FAIL ($script:failures)"; exit 1 }
