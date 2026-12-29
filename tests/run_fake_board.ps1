# run_fake_board.ps1 - RNR sink tests against the fake controller (GRBL2MACH, plan step C)
#
# Scenarios:
#   motion   : runs a G-code program, then checks the fake controller log: frame sequence
#              (connect, arm, run, end of run, disarm), total steps = expected = grblHAL MPos,
#              real-time pacing (controller buffer depth, no underrun), no protocol error.
#   watchdog : the fake controller stops reporting during a move: grblHAL must go to Alarm
#              and the bridge must send an e-stop.
#   reset    : a soft reset (Ctrl-X) during a long move: the controller must get a cancel at once,
#              must not execute the slices that were still queued and must stay armed.
#   estop    : the controller's own e-stop input during a move: grblHAL must raise ALARM:10, resync
#              to where the controller stopped and re-arm it for the next move after a reset.
#              Also pressed before the bridge starts, with a core that starts late: no crash.
#   outputs  : M3 / M8 / M5 M9 around two moves: spindle PWM and outputs switched in step with the
#              motion (before the first slice, between the runs, after the last one), slices carry them.
#   pins     : configuration frame input bytes computed from --rnr-in, compared with Mach3's frames.
#   atc      : macros\atc tool changer macros: pocket positions, tightening on the limiter (probe), no-trip pause.
#   sd       : emulated SD card (-d folder): $F listing, running a file, G65 macros, tc.macro on M6.
#
# Usage: powershell -File tests\run_fake_board.ps1 [-Scenario motion|watchdog|reset|estop|outputs|pins|all]
#                       [-GCode "G21 G91 G1 X10 F600"] [-Expect "2500,0,0"] [-OutDir folder] [-Immediate]

param(
    [ValidateSet("motion", "watchdog", "reset", "estop", "outputs", "pins", "home", "probe", "mach3", "pace", "jogs", "unplug", "client", "stop", "jog", "lead", "stall", "dwell", "sync", "sd", "atc", "long", "all")] [string]$Scenario = "all",
    [string]$GCode = "G21 G91 G1 X10 F600",
    [string]$Expect = "2500,0,0",
    [string]$OutDir = "$env:TEMP\grbl2mach_fake",
    [int]$Port = 23040,
    [switch]$Immediate     # reset scenario: unlock and move right after the reset, without waiting
)

$ErrorActionPreference = "Stop"
. (Join-Path $PSScriptRoot "sim_client.ps1")

$script:failures = 0
function Check([bool]$cond, [string]$what) {
    if ($cond) { "  ok   : $what" } else { "  FAIL : $what"; $script:failures++ }
}

# Parses the fake controller log: frames (time, op, seq, deltas) and the final statistics.
function Read-FakeLog([string]$path) {
    $frames = @(); $stats = @{}; $final = $null
    foreach ($l in Get-Content $path) {
        if ($l -match "^\s*([0-9.]+) op=0x([0-9A-F]{2}) seq=(\d+)(.*)$") {
            $f = [pscustomobject]@{ t = [double]$Matches[1]; op = [Convert]::ToInt32($Matches[2], 16); seq = [int]$Matches[3]; rest = $Matches[4]; d = $null }
            if ($f.rest -match " d=(-?\d+),(-?\d+),(-?\d+),(-?\d+)") { $f.d = @([int]$Matches[1], [int]$Matches[2], [int]$Matches[3], [int]$Matches[4]) }
            $frames += $f
        } elseif ($l -match "^# frames=") {
            foreach ($kv in ($l.Substring(2) -split " ")) { $p = $kv -split "="; $stats[$p[0]] = [int]$p[1] }
        } elseif ($l -match "^# final position X=(-?\d+) Y=(-?\d+) Z=(-?\d+) A=(-?\d+) state=(\d)") {
            $final = @([int]$Matches[1], [int]$Matches[2], [int]$Matches[3], [int]$Matches[4], [int]$Matches[5])
        }
    }
    return [pscustomobject]@{ Frames = $frames; Stats = $stats; Final = $final }
}

function Test-Motion {
    "=== motion: $GCode"
    $dir = Join-Path $OutDir "motion"; $log = Join-Path $dir "fake.log"
    $s = Start-Sim "-f `"$log`"" $dir $Port
    try {
        $spm = Get-StepsPerMm $s
        Invoke-Line $s '$X' | Out-Null
        $t0 = Get-Date
        Invoke-GCode $s $GCode
        $mpos = Get-MPos (Wait-State $s "Idle")
    } finally { Stop-Sim $s }

    $r = Read-FakeLog $log
    $ops = $r.Frames | ForEach-Object { $_.op }
    $slices = @($r.Frames | Where-Object { $_.op -eq 4 })
    $sum = @(0, 0, 0, 0); foreach ($f in $slices) { for ($a = 0; $a -lt 4; $a++) { $sum[$a] += $f.d[$a] } }
    $exp = $Expect.Split(",") | ForEach-Object { [int]$_ }
    $fromMpos = @(0, 1, 2) | ForEach-Object { [math]::Round($mpos[$_] * $spm[$_]) }
    $span = $slices[-1].t - $slices[0].t
    $expectedSpan = ($slices.Count - 1) * 5

    "  slices sent: $($slices.Count), over $([math]::Round($span)) ms (real time: $expectedSpan ms), stats: " + (($r.Stats.GetEnumerator() | Sort-Object Name | ForEach-Object { "$($_.Name)=$($_.Value)" }) -join " ")
    Check (($ops[0..4] -join ",") -eq "15,1,14,3,9") "connect sequence Configure, EStop, SpindlePwm, SetOutputs, SetPositions"
    $firstSlice = [array]::IndexOf($ops, 4)
    Check (($ops[($firstSlice - 4)..($firstSlice - 1)] -join ",") -eq "7,2,9,15") "arm like Mach3 before the first slice: PreReset, ClearEStop, SetPositions, Configure"
    Check (@($r.Frames | Where-Object { $_.op -in 5, 10 }).Count -eq 0) "program run made of GcodeSlice frames only (no StartJog, no JogSlice)"
    Check (@($r.Frames | Where-Object { $_.rest -notmatch "flags=0x00" }).Count -eq 0) "flags byte 0 in every frame, like Mach3"
    Check ($ops[-2] -eq 6 -and $ops[-1] -eq 1) "run closed with EndOfMotion, controller disarmed (EStop) at exit"
    for ($a = 0; $a -lt 3; $a++) {
        Check ($sum[$a] -eq $exp[$a] -and $sum[$a] -eq $fromMpos[$a]) "axis $a total $($sum[$a]) = expected $($exp[$a]) = MPos $($fromMpos[$a])"
    }
    Check ($r.Final[0] -eq $exp[0] -and $r.Final[1] -eq $exp[1] -and $r.Final[2] -eq $exp[2]) "controller executed every step (final position $($r.Final[0..3] -join ','))"
    Check ($r.Stats.max_depth -le 35) "real-time pacing: controller buffer depth $($r.Stats.max_depth) <= 35 slices (175 ms)"
    # the last slice goes out one lead (150 ms) before the end of the motion
    Check ([math]::Abs($span - $expectedSpan) -le [math]::Max(200, 0.05 * $expectedSpan)) "slices spread in real time ($([math]::Round($span)) ms for $expectedSpan ms)"
    Check ($r.Stats.starved -eq 0) "no underrun during the run"
    Check ($r.Stats.seq_errors -eq 0 -and $r.Stats.rejected -eq 0 -and $r.Stats.overflows -eq 0) "no sequence error, no slice rejected"
    $err = Get-Content (Join-Path $dir "sim_stderr.txt") -Raw
    Check ($err -match "position checks after runs: [1-9]\d* ok, 0 mismatch") "controller counters = steps sent after each run ($(([regex]::Match($err, 'position checks[^\r\n]*')).Value))"
    Check ($err -notmatch "resynced") "no resync needed in normal operation"
}

function Test-Watchdog {
    "=== watchdog: controller goes silent 300 ms into a move"
    $dir = Join-Path $OutDir "watchdog"; $log = Join-Path $dir "fake.log"
    $s = Start-Sim "-f `"$log`"" $dir ($Port + 1) @{ GRBL2MACH_FAKE_SILENT_MS = "300" }
    try {
        Invoke-Line $s '$X' | Out-Null
        Send-Sim $s "G21 G91 G1 X20 F600`n"
        $out = ""; for ($i = 0; $i -lt 40 -and $out -notmatch "ALARM:"; $i++) { Start-Sleep -Milliseconds 100; $out += Read-Sim $s }
        # The motor fault is latched: a reset must not clear it while the controller is lost
        Send-Sim $s ([string][char]0x18); Start-Sleep -Milliseconds 500; Read-Sim $s | Out-Null
        $afterReset = Wait-State $s "Alarm" 2000
    } finally { Stop-Sim $s }
    $r = Read-FakeLog $log
    $err = Get-Content (Join-Path $dir "sim_stderr.txt") -Raw
    $alarms = ([regex]::Matches($out, 'ALARM:\d+') | ForEach-Object { $_.Value }) -join ", "
    Check ($out -match "ALARM:17") "grblHAL raised ALARM:17 (motor fault); alarms seen: $alarms"
    Check ($afterReset -match "<Alarm") "still in Alarm after a reset (fault latched)"
    Check ($err -match "watchdog") "bridge reported the watchdog fault"
    $silentAt = ($r.Frames | Where-Object { $_.op -eq 4 } | Select-Object -First 1).t + 300
    $estop = $r.Frames | Where-Object { $_.op -eq 1 -and $_.t -gt $silentAt } | Select-Object -First 1
    Check ($null -ne $estop -and ($estop.t - $silentAt) -lt 800) "e-stop sent $([math]::Round($estop.t - $silentAt)) ms after the controller went silent"
}

function Test-Reset {
    "=== reset: Ctrl-X during a long move"
    $dir = Join-Path $OutDir "reset"; $log = Join-Path $dir "fake.log"
    $s = Start-Sim "-f `"$log`"" $dir ($Port + 2)
    try {
        $spm = Get-StepsPerMm $s
        Invoke-Line $s '$X' | Out-Null
        Invoke-GCode $s "G21 G91 G1 X50 F1200"
        Start-Sleep -Milliseconds 1500
        Send-Sim $s ([string][char]0x18)   # Ctrl-X: soft reset
        # Alarm 3 (position lost) is expected, but the upstream simulator sometimes misses it: its
        # mc_reset() runs on another thread than the core (race seen without GRBL2MACH code too).
        # What matters here is the position, checked below in both cases.
        $state = ([regex]::Match((Wait-State $s "Alarm|Idle" 5000), '<(\w+)\|')).Groups[1].Value
        if ($Immediate) {
            # Unlock and move at once: the move must still start from the resynced position
            Invoke-Line $s '$X' | Out-Null
            Invoke-GCode $s "G21 G91 G1 X1 F600"
            $afterReset = $null
        } else {
            Start-Sleep -Milliseconds 500   # resync task: waits for the controller's halted position
            $afterReset = Get-MPos (Wait-State $s "Alarm|Idle" 2000)
            Invoke-Line $s '$X' | Out-Null
            Invoke-GCode $s "G21 G91 G1 X1 F600"
        }
        $final = Get-MPos (Wait-State $s "Idle")
    } finally { Stop-Sim $s }
    $r = Read-FakeLog $log
    $err = Get-Content (Join-Path $dir "sim_stderr.txt") -Raw
    $cancel = $r.Frames | Where-Object { $_.op -eq 8 -and $_.rest -match "halted pos=(-?\d+)" } | Select-Object -First 1
    $null = $cancel.rest -match "halted pos=(-?\d+),(-?\d+),(-?\d+)"; $haltedX = [int]$Matches[1]
    $lastSliceBefore = $r.Frames | Where-Object { $_.op -eq 4 -and $_.t -lt $cancel.t } | Select-Object -Last 1
    $one = [math]::Round(1 * $spm[0])
    Check ($null -ne $cancel -and ($cancel.t - $lastSliceBefore.t) -lt 50) "cancel sent right after the last slice (+$([math]::Round($cancel.t - $lastSliceBefore.t)) ms), controller halted at X=$haltedX"
    $afterCancel = @($r.Frames | Where-Object { $_.t -gt $cancel.t } | ForEach-Object { $_.op })
    Check (($afterCancel -notcontains 7) -and ($afterCancel -notcontains 2)) "controller stayed armed after the cancel (no re-arming sequence)"
    Check ($err -match "position resynced from the machine: X-\d+") "bridge resynced the position: $(([regex]::Match($err, 'resynced[^\r\n]*')).Value)"
    if ($afterReset) {
        Check ([math]::Round($afterReset[0] * $spm[0]) -eq $haltedX) "grblHAL position after reset = controller halted position ($([math]::Round($afterReset[0] * $spm[0])) / $haltedX steps)"
    }
    Check ($r.Final[0] -eq $haltedX + $one) "controller ran exactly the extra 1 mm from where it halted (final X=$($r.Final[0]))"
    Check ([math]::Round($final[0] * $spm[0]) -eq $r.Final[0]) "grblHAL and controller agree at the end ($([math]::Round($final[0] * $spm[0])) / $($r.Final[0]) steps)"
    "  info : state after the reset: $state"
    Check ($r.Final[0] -lt 50 * 250) "controller stopped before the end of the long move"
    Check ($r.Stats.still_buffered -eq 0 -and $r.Stats.rejected -eq 0) "nothing left in the controller buffer, no slice rejected"
    Check ($err -match "position checks after runs: \d+ ok, 0 mismatch") "position check after the extra move"
}

function Test-EStop([bool]$Self) {
    $mode = if ($Self) { "e-stop declared in the configuration frame (default): the controller stops by itself" } else { "no input pins declared (--rnr-pins 0...): the controller only reports the input, the bridge stops it" }
    "=== estop: the e-stop input (IN1) is pressed 500 ms into a move, released 1 s later; $mode"
    $dir = Join-Path $OutDir $(if ($Self) { "estop_self" } else { "estop" }); $log = Join-Path $dir "fake.log"
    $simArgs = if ($Self) { "" } else { "--rnr-pins 00000000000000000000" }
    $s = Start-Sim "-f `"$log`" $simArgs" $dir ($Port + $(if ($Self) { 5 } else { 3 })) @{ GRBL2MACH_FAKE_ESTOP_MS = "500,1500" }
    try {
        $spm = Get-StepsPerMm $s
        Invoke-Line $s '$X' | Out-Null
        Send-Sim $s "G21 G91 G1 X50 F1200`n"
        $out = ""; for ($i = 0; $i -lt 30 -and $out -notmatch "ALARM:"; $i++) { Start-Sleep -Milliseconds 100; $out += Read-Sim $s }
        $whilePressed = Wait-State $s "Alarm" 2000
        Start-Sleep -Milliseconds 1500                     # input released meanwhile
        Send-Sim $s ([string][char]0x18); Start-Sleep -Milliseconds 500; Read-Sim $s | Out-Null
        $afterReset = Get-MPos (Wait-State $s "Alarm|Idle" 2000)
        Invoke-Line $s '$X' | Out-Null
        Invoke-GCode $s "G21 G91 G1 X1 F600"
        $final = Get-MPos (Wait-State $s "Idle")
    } finally { Stop-Sim $s }
    $r = Read-FakeLog $log
    $err = Get-Content (Join-Path $dir "sim_stderr.txt") -Raw
    $pressed = Select-String -Path $log -Pattern "E-STOP INPUT pressed" | Select-Object -First 1
    $tPress = [double]($pressed.Line.Trim() -split " ")[0]
    $estop = $r.Frames | Where-Object { $_.op -eq 1 -and $_.t -gt $tPress } | Select-Object -First 1
    $haltedX = [int]([regex]::Match($estop.rest, "halted pos=(-?\d+)").Groups[1].Value)
    $delay = [math]::Round($estop.t - $tPress)
    $one = [math]::Round(1 * $spm[0])
    $alarms = ([regex]::Matches($out, 'ALARM:\d+') | ForEach-Object { $_.Value }) -join ", "
    Check ($out -match "ALARM:10") "grblHAL raised ALARM:10 (e-stop); alarms seen: $alarms"
    Check ($whilePressed -match "<Alarm") "grblHAL in Alarm while the input is pressed"
    Check ($err -match "controller e-stop input at X=") "bridge saw the e-stop input"
    Check ($delay -le 120) "bridge sent EStop (0x01) $delay ms after the press, controller halted at X=$haltedX"
    $lateSlices = @($r.Frames | Where-Object { $_.op -eq 4 -and $_.t -gt $tPress -and $_.t -lt $tPress + 1500 }).Count
    Check ($lateSlices -le 20) "slices stopped after the e-stop ($lateSlices sent before the bridge saw it, rejected by the controller)"
    Check ([math]::Round($afterReset[0] * $spm[0]) -eq $haltedX) "grblHAL position after reset = where the controller stopped ($([math]::Round($afterReset[0] * $spm[0])) / $haltedX steps)"
    $rearm = $r.Frames | Where-Object { $_.t -gt $tPress + 1000 } | ForEach-Object { $_.op }
    $firstSlice = [array]::IndexOf(@($rearm), 4)
    Check ($firstSlice -ge 4 -and (($rearm[($firstSlice - 4)..($firstSlice - 1)]) -join ",") -eq "7,2,9,15") "controller re-armed (PreReset, ClearEStop, SetPositions, Configure) before the next move"
    Check ($r.Final[0] -eq $haltedX + $one) "controller ran exactly the extra 1 mm from where it stopped (final X=$($r.Final[0]))"
    Check ([math]::Round($final[0] * $spm[0]) -eq $r.Final[0]) "grblHAL and controller agree at the end ($([math]::Round($final[0] * $spm[0])) / $($r.Final[0]) steps)"
    Check ($err -match "position checks after runs: [1-9]\d* ok, 0 mismatch") "position check after the extra move"
}

function Test-EStopAtStart {
    "=== estop at start: the e-stop input is pressed before the bridge starts, the core starts late (slow PC), released 3 s later"
    $dir = Join-Path $OutDir "estop_start"; $log = Join-Path $dir "fake.log"
    $s = Start-Sim "-f `"$log`"" $dir ($Port + 41) @{ GRBL2MACH_FAKE_ESTOP_MS = "0,3000,open"; GRBL2MACH_FAKE_CORE_START_MS = "1500" }
    try {
        $pressed = Wait-State $s "Alarm" 5000
        $alive = -not $s.Process.HasExited
        Start-Sleep -Milliseconds 2000                     # input released meanwhile
        $unlockFirst = Invoke-Line $s '$X'
        Send-Sim $s ([string][char]0x18); Start-Sleep -Milliseconds 500; Read-Sim $s | Out-Null
        $unlock = Invoke-Line $s '$X'
        Invoke-GCode $s "G21 G91 G1 X1 F600"
        $final = Get-MPos (Wait-State $s "Idle")
    } finally { if (-not $s.Process.HasExited) { Stop-Sim $s } }
    $err = Get-Content (Join-Path $dir "sim_stderr.txt") -Raw
    Check $alive "bridge still running with the e-stop pressed at start"
    Check ($pressed -match "<Alarm") "grblHAL in Alarm while the input is pressed"
    Check ($err -match "machine e-stop: signalled to the core") "e-stop signalled once the core was ready"
    Check ($unlockFirst -match "error:79") "unlock refused until a reset after the release (error:79)"
    Check ($unlock -match "(?m)^ok") "unlocked after the reset"
    Check ([math]::Abs($final[0] - 1) -lt 0.01) "1 mm move after the e-stop (X=$($final[0]))"
}

function Test-Outputs {
    "=== outputs: M3 S12000, move, M8, move, M5 M9 (spindle on OUT1, flood on OUT2, `$30=24000)"
    $dir = Join-Path $OutDir "outputs"; $log = Join-Path $dir "fake.log"
    $s = Start-Sim "-f `"$log`" --rnr-out spindle=1,flood=2" $dir ($Port + 4)
    try {
        $spm = Get-StepsPerMm $s
        Invoke-Line $s '$30=24000' | Out-Null
        Invoke-Line $s '$X' | Out-Null
        Invoke-GCode $s "G21 G91;M3 S12000;G1 X5 F600;M8;G1 X5;M5 M9"
        Wait-State $s "Idle" | Out-Null
        Start-Sleep -Milliseconds 300       # outputs at rest are switched once the last move has run
    } finally { Stop-Sim $s }
    $r = Read-FakeLog $log
    $err = Get-Content (Join-Path $dir "sim_stderr.txt") -Raw
    $five = [math]::Round(5 * $spm[0])
    $ops = $r.Frames | ForEach-Object { $_.op }
    $changes = @(Select-String -Path $log -Pattern "OUTPUTS 0x([0-9A-F]{2}) -> 0x([0-9A-F]{2}) pwm=(\d+) pos=(-?\d+),.* buffered=(\d+)" | ForEach-Object {
        $g = $_.Matches[0].Groups; [pscustomobject]@{ from = $g[1].Value; to = $g[2].Value; pwm = [int]$g[3].Value; x = [int]$g[4].Value; buffered = [int]$g[5].Value } })
    $slices = @($r.Frames | Where-Object { $_.op -eq 4 })
    $firstSlice = [array]::IndexOf($ops, 4)
    $before = @($r.Frames[0..($firstSlice - 1)])
    $pwmOn = @($before | Where-Object { $_.op -eq 14 -and $_.rest -match "pwm=500/1000" })
    $outOn = @($before | Where-Object { $_.op -eq 3 -and $_.rest -match "outputs=0x01" })

    Check (($ops[0..4] -join ",") -eq "15,1,14,3,9") "connect sequence Configure, EStop, SpindlePwm(0), SetOutputs(0), SetPositions"
    Check ($pwmOn.Count -eq 1 -and $outOn.Count -eq 1 -and $pwmOn[0].seq -lt $outOn[0].seq) "M3 S12000: SpindlePwm 500/1000 then SetOutputs 0x01, before the first slice"
    $first = @($slices | Where-Object { $_.rest -match "out=0x01 " }); $second = @($slices | Where-Object { $_.rest -match "out=0x03 " })
    Check ($first.Count + $second.Count -eq $slices.Count) "every slice carries the outputs ($($first.Count) with 0x01, $($second.Count) with 0x03, $($slices.Count) slices)"
    $sum1 = ($first | ForEach-Object { $_.d[0] } | Measure-Object -Sum).Sum; $sum2 = ($second | ForEach-Object { $_.d[0] } | Measure-Object -Sum).Sum
    Check ($sum1 -eq $five -and $sum2 -eq $five) "first move ran with the spindle only, second one with spindle and flood ($sum1 / $sum2 steps)"
    $m8 = @($changes | Where-Object { $_.from -eq "01" -and $_.to -eq "03" })
    Check ($m8.Count -eq 1 -and $m8[0].x -eq $five -and $m8[0].buffered -eq 0) "M8 switched once the first move had run (X=$($m8[0].x), $($m8[0].buffered) slices buffered)"
    $iM8 = [array]::IndexOf(@($r.Frames | ForEach-Object { "$($_.op)$($_.rest)" -match "^3 .*outputs=0x03" }), $true)
    Check ($iM8 -gt 0 -and $r.Frames[$iM8 - 1].op -eq 6) "the run was closed (EndOfMotion) before SetOutputs 0x03"
    $off = $changes[-1]
    Check ($off.to -eq "00" -and $off.x -eq 2 * $five -and $off.buffered -eq 0 -and $off.pwm -eq 0) "M5 M9: spindle PWM 0 and outputs off once the last move had run (X=$($off.x), pwm=$($off.pwm))"
    Check ($changes[0].from -eq "00" -and $changes[0].to -eq "01" -and $changes[0].x -eq 0) "spindle started before any motion"
    Check ($r.Stats.starved -eq 0 -and $r.Stats.rejected -eq 0 -and $r.Stats.seq_errors -eq 0) "no underrun, no rejected slice, no sequence error"
    Check ($err -match "position checks after runs: 2 ok, 0 mismatch") "position check after each of the two runs"
}

function Test-SpindleDirection {
    "=== outputs: spindle direction from the Mach3 profile (SpinCW = Output8 -> OUT2, SpinCCW = Output10 -> OUT4)"
    $dir = Join-Path $OutDir "spindle_dir"; $log = Join-Path $dir "fake.log"
    New-Item -ItemType Directory -Force $dir | Out-Null
    Remove-Item (Join-Path $dir "MACH3.xml*") -ErrorAction SilentlyContinue
    $xml = Join-Path $dir "MACH3.xml"
    $text = [IO.File]::ReadAllText((Join-Path $PSScriptRoot "mach3_test.xml"), [Text.Encoding]::GetEncoding(28591))
    $text = $text -replace "<SpinCW>[^<]*</SpinCW>", "<SpinCW>8</SpinCW>" -replace "<SpinCCW>[^<]*</SpinCCW>", "<SpinCCW>10</SpinCCW>"
    [IO.File]::WriteAllText($xml, $text, [Text.Encoding]::GetEncoding(28591))
    $s = Start-Sim "-f `"$log`" --mach3 `"$xml`"" $dir ($Port + 43)
    try {
        foreach ($line in '$X', 'M3 S12000', 'M5', 'M4 S12000', 'M3', 'M4', 'M5') {
            Invoke-Line $s $line | Out-Null
            Start-Sleep -Milliseconds 300   # outputs at rest are switched after a short pause
        }
    } finally { Stop-Sim $s }
    $err = Get-Content (Join-Path $dir "sim_stderr.txt") -Raw
    $seq = (@(Select-String -Path $log -Pattern "OUTPUTS 0x([0-9A-F]{2}) -> 0x([0-9A-F]{2})" | ForEach-Object { $_.Matches[0].Groups[2].Value })) -join ","
    Check ($err -match "spindle OUT2 \(ccw OUT4\)") "profile read: spindle OUT2, ccw OUT4"
    Check ($seq -eq "02,00,08,02,08,00") "M3 = OUT2, M5 = off, M4 = OUT4 only, M3/M4 switch directly (got $seq)"
}

function Test-AuxOutputs {
    "=== outputs: auxiliary outputs M64/M65 P0..P3 = OUT1..OUT4 (spindle on OUT4, ccw on OUT3)"
    $dir = Join-Path $OutDir "aux_out"; $log = Join-Path $dir "fake.log"
    $s = Start-Sim "-f `"$log`" --rnr-out spindle=4,ccw=3" $dir ($Port + 44)
    $resp = @{}
    try {
        foreach ($line in '$X', 'M64 P1', 'M65 P1', 'M3 S12000', 'M64 P0', 'M65 P0', 'M5', 'M64 P3', 'M65 P3') {
            $resp[$line] = Invoke-Line $s $line
            Start-Sleep -Milliseconds 300   # outputs at rest are switched after a short pause
        }
        # an auxiliary output switched during a move does not stop it: it follows once the move is over
        Invoke-GCode $s "G21 G91;G1 X5 F600" | Out-Null
        Start-Sleep -Milliseconds 100
        Invoke-Line $s 'M64 P1' | Out-Null
        Wait-State $s "Idle" | Out-Null
        Start-Sleep -Milliseconds 300
        Invoke-Line $s 'M65 P1' | Out-Null
        Start-Sleep -Milliseconds 300
        # last: after an error grblHAL refuses every G-code line until a reset
        $resp['M64 P4'] = Invoke-Line $s 'M64 P4'
    } finally { Stop-Sim $s }
    $r = Read-FakeLog $log
    $err = Get-Content (Join-Path $dir "sim_stderr.txt") -Raw
    $changes = @(Select-String -Path $log -Pattern "OUTPUTS 0x([0-9A-F]{2}) -> 0x([0-9A-F]{2}) pwm=\d+ pos=(-?\d+)" | ForEach-Object {
        $g = $_.Matches[0].Groups; [pscustomobject]@{ to = $g[2].Value; x = [int]$g[3].Value } })
    $seq = ($changes | ForEach-Object { $_.to }) -join ","
    Check (($resp['M64 P1'] -match "(?m)^ok") -and ($resp['M64 P4'] -match "error:")) "M64 P1 accepted, M64 P4 refused (4 outputs: P0..P3)"
    Check ($seq -eq "02,00,08,09,08,00,02,00") "P1 = OUT2, P0 = OUT1 with the spindle on OUT4, P3 ignored (got $seq)"
    Check ($err -match "M64 P3 ignored: OUT4 is the spindle") "M64 P3 on the spindle output reported"
    $mid = @($changes | Select-Object -Skip 6 | Select-Object -First 1)
    $slices = @($r.Frames | Where-Object { $_.op -eq 4 }); $sum = ($slices | ForEach-Object { $_.d[0] } | Measure-Object -Sum).Sum
    Check ($mid.Count -eq 1 -and $mid[0].x -eq $sum -and $sum -gt 0 -and $r.Stats.starved -eq 0) "M64 during a move: OUT2 switched once the move had run ($sum steps, X=$($mid[0].x)), no underrun"
}

function Test-PwmRange {
    "=== outputs: spindle PWM range `$35/`$36 (`$30=24000, spindle on OUT1)"
    $dir = Join-Path $OutDir "pwm_range"; $log = Join-Path $dir "fake.log"
    $s = Start-Sim "-f `"$log`" --rnr-out spindle=1" $dir ($Port + 42)
    try {
        # A spindle setting written while the spindle turns stops it (the core selects the spindle
        # again): M5 before each setting, as an operator would
        foreach ($line in '$30=24000', '$31=0', '$35=0', '$36=100', '$X', 'M3 S12000', 'M5', '$36=80', 'M3 S24000', 'S12000', 'M5',
                          '$35=10', 'M3 S12000', 'M5', '$35=0', '$36=100') {
            Invoke-Line $s $line | Out-Null
            Start-Sleep -Milliseconds 300   # outputs at rest are switched after a short pause
        }
        $laser = Invoke-Line $s '$32=1'
        $mode = Invoke-Line $s '$32'
        $spindles = Invoke-Line $s '$spindles'
    } finally { Stop-Sim $s }
    $r = Read-FakeLog $log
    $duties = @($r.Frames | Where-Object { $_.op -eq 14 } | ForEach-Object { if ($_.rest -match "pwm=(\d+)/1000") { [int]$Matches[1] } })
    $seq = ($duties | Select-Object -Skip 1) -join ","     # the first one is the connect sequence's SpindlePwm(0)
    Check ($seq -eq "500,0,800,400,0,450,0") "S12000 = 500; `$36=80: S24000 = 800, S12000 = 400; `$35=10: S12000 = 450; M5 = 0 (got $seq)"
    Check ($laser -match "error:" -and $mode -match "\`$32=0") "laser mode refused: a milling spindle must not stop on G0 moves (`$32=1 -> $(($laser -split "`n")[0].Trim()))"
    Check ($spindles -match "0 - Spindle\b") "spindle listed as 'Spindle' ($(($spindles -split "`n")[0].Trim()))"
}

function Test-Pins {
    "=== pins: configuration frame input bytes computed from --rnr-in = Mach3's frames (USB captures 80, 81, 82)"
    # Reference machine as Mach3 declares it: limits not used but ticked active low, homes X/Y/Z on
    # IN3 active low, home A not used, probe on IN2, e-stop on IN1
    $ref = "x+=0low,x-=0low,xhome=3low,y+=0low,y-=0low,yhome=3low,z+=0low,z-=0low,zhome=3low,a+=0low,a-=0low,ahome=0low,probe=2"
    $cases = @(
        @("default (e-stop on IN1 only)", "", "00000000000000001000"),
        @("reference profile", "--rnr-in $ref", "00730073007300701200"),
        @("probe active low", "--rnr-in $ref,probe=2low", "00730073007300701210"),
        @("X home active high", "--rnr-in $ref,xhome=3", "00330073007300701200"),
        @("X home on IN4", "--rnr-in $ref,xhome=4low", "00740073007300701200"),
        @("A home on IN3", "--rnr-in $ref,ahome=3low", "00730073007300731200"),
        @("X++ on IN4", "--rnr-in $ref,x+=4low", "04730073007300701200"),
        @("X-- on IN4", "--rnr-in $ref,x-=4low", "40730073007300701200"),
        @("X++ and X-- on IN4", "--rnr-in $ref,x+=4low,x-=4low", "44730073007300701200"),
        @("e-stop on IN4", "--rnr-in $ref,estop=4", "00730073007300704200"),
        @("X++ active high", "--rnr-in $ref,x+=0", "00630073007300701200"),
        @("e-stop active low", "--rnr-in $ref --rnr-estop-in 1low", "00730073007300701220"),
        @("Y home active high", "--rnr-in $ref,yhome=3", "00730033007300701200"),
        @("Z home active high", "--rnr-in $ref,zhome=3", "00730073003300701200"),
        @("X-- active high", "--rnr-in $ref,x-=0", "00530073007300701200"),
        @("raw bytes", "--rnr-pins 0123456789ABCDEF0011", "0123456789ABCDEF0011"))
    $i = 0
    foreach ($c in $cases) {
        $dir = Join-Path $OutDir "pins$i"; $log = Join-Path $dir "fake.log"
        $s = Start-Sim "-f `"$log`" $($c[1])" $dir ($Port + 6)
        try { Invoke-Line $s '$I' | Out-Null } finally { Stop-Sim $s }
        $got = ([regex]::Match((Get-Content $log -Raw), "op=0x0F .*pins=([0-9A-F]{20})")).Groups[1].Value
        Check ($got -eq $c[2]) "$($c[0]): $got (expected $($c[2]))"
        $i++
    }
}

function Test-Home {
    "=== home: `$H with one axis per cycle (Z, X, Y), home switches on one input (IN3, active low) with 0.4 mm hysteresis, pull-off 0.5 mm"
    $dir = Join-Path $OutDir "home"; $log = Join-Path $dir "fake.log"
    $sw = @(2000, 1500, 1000)          # switch positions, steps (homes at the positive end)
    $s = Start-Sim "-f `"$log`" --rnr-in xhome=3low,yhome=3low,zhome=3low,probe=2" $dir ($Port + 7) @{ GRBL2MACH_FAKE_HOME = "$($sw[0]),$($sw[1]),$($sw[2]),99999999"; GRBL2MACH_FAKE_HOME_HYST = "120" }
    try {
        $spm = Get-StepsPerMm $s
        foreach ($l in '$22=1', '$23=0', '$44=4', '$45=1', '$46=2', '$24=50', '$25=300', '$27=0.5') { Invoke-Line $s $l | Out-Null }
        $out = Invoke-Line $s '$H'
        $homed = Get-MPos (Wait-State $s "Idle" 60000)
        Invoke-GCode $s "G21 G91 G1 X-1 Y-2 Z-3 F300"
        $moved = Get-MPos (Wait-State $s "Idle")
    } finally { Stop-Sim $s }
    $r = Read-FakeLog $log
    $err = Get-Content (Join-Path $dir "sim_stderr.txt") -Raw
    $pull = @(0, 1, 2) | ForEach-Object { [math]::Round(0.5 * $spm[$_]) }
    $arms = @($r.Frames | Where-Object { $_.op -eq 13 } | ForEach-Object { [int]([regex]::Match($_.rest, "axis=(\d)").Groups[1].Value) })
    $jogs = @($r.Frames | Where-Object { $_.op -eq 10 }).Count
    $switches = @(Select-String -Path $log -Pattern "HOME SWITCH").Count
    $homeFrames = $r.Frames | Where-Object { $_.t -ge ($r.Frames | Where-Object { $_.op -eq 13 } | Select-Object -First 1).t -and $_.t -le ($r.Frames | Where-Object { $_.op -eq 10 } | Select-Object -Last 1).t }
    "  `$H answered: $(($out -replace '\s+', ' ').Trim()); ArmHome axes: $($arms -join ','); stats: " + (($r.Stats.GetEnumerator() | Sort-Object Name | ForEach-Object { "$($_.Name)=$($_.Value)" }) -join " ")
    Check ($out -match "(?m)^ok") "`$H completed"
    Check (($arms -join ",") -eq "2,2,0,0,1,1") "ArmHome (0x0D) for seek and locate, one axis at a time, Z then X then Y"
    Check ($jogs -eq 6) "pull-offs as jogs (StartJog 0x0A): $jogs"
    Check ($switches -eq 6) "controller stopped by itself on the switch 6 times (seek and locate per axis): $switches"
    Check (@($homeFrames | Where-Object { $_.op -eq 4 }).Count -eq 0) "no program slice (0x04) during homing"
    $exp = @(0, 1, 2) | ForEach-Object { $sw[$_] - $pull[$_] }
    $fin = @(0, 1, 2) | ForEach-Object { $r.Final[$_] - [math]::Round(@(-1, -2, -3)[$_] * $spm[$_]) }
    Check (($fin -join ",") -eq ($exp -join ",")) "controller ended homing exactly at switch - pull-off on every axis ($($fin -join ',') steps)"
    $delta = @(0, 1, 2) | ForEach-Object { [math]::Round(($moved[$_] - $homed[$_]) * $spm[$_]) }
    $expDelta = (@(0, 1, 2) | ForEach-Object { [math]::Round(@(-1, -2, -3)[$_] * $spm[$_]) }) -join ","
    Check (($delta -join ",") -eq $expDelta) "move after homing: grblHAL and controller agree ($($delta -join ',') steps)"
    Check ($r.Stats.rejected -eq 0 -and $r.Stats.seq_errors -eq 0 -and $r.Stats.overflows -eq 0) "no rejected slice, no sequence error"
    Check ($err -match "mismatch" -and $err -notmatch "POSITION MISMATCH") "no position mismatch ($(([regex]::Match($err, 'position checks[^\r\n]*')).Value))"
}

function Test-HardLimits {
    "=== home: hard limits (`$21=1): homing works, then a move past the Z switch (soft limits off) stops with ALARM:1"
    $dir = Join-Path $OutDir "hardlimits"; $log = Join-Path $dir "fake.log"
    $sw = @(2000, 1500, 1000)
    $s = Start-Sim "-f `"$log`" --rnr-in xhome=3low,yhome=3low,zhome=3low,probe=2" $dir ($Port + 7) @{ GRBL2MACH_FAKE_HOME = "$($sw[0]),$($sw[1]),$($sw[2]),99999999"; GRBL2MACH_FAKE_HOME_HYST = "120" }
    try {
        $spm = Get-StepsPerMm $s
        foreach ($l in '$22=1', '$23=0', '$44=4', '$45=1', '$46=2', '$24=50', '$25=300', '$27=0.5', '$20=0', '$21=1') { Invoke-Line $s $l | Out-Null }
        $out = Invoke-Line $s '$H'
        $homed = Wait-State $s "Idle" 60000
        Send-Sim $s "G21 G91 G1 Z5 F300`n"
        $alarm = ""; for ($i = 0; $i -lt 60 -and $alarm -notmatch "ALARM:"; $i++) { Start-Sleep -Milliseconds 100; $alarm += Read-Sim $s }
        $stopped = Get-MPos (Wait-State $s "Alarm" 5000)
        Send-Sim $s ([string][char]0x18); Start-Sleep -Milliseconds 500; Read-Sim $s | Out-Null
        Invoke-Line $s '$X' | Out-Null
        Invoke-GCode $s "G91 G1 Z-2 F300"
        $away = Wait-State $s "Idle"
    } finally { Stop-Sim $s }
    $err = Get-Content (Join-Path $dir "sim_stderr.txt") -Raw
    $r = Read-FakeLog $log
    Check ($out -match "(?m)^ok" -and $homed -match "Idle") "`$H with `$21=1: completed (switches pressed during homing do not raise ALARM:1)"
    Check ($alarm -match "ALARM:1(\D|$)" -and $err -match "limit switch pressed") "move past the Z switch: ALARM:1 ($(($alarm -replace '\s+', ' ').Trim()))"
    # the switch is 0.5 mm above the end of homing: the machine must stop well before the 5 mm
    $zUp = $stopped[2] - (Get-MPos $homed)[2]
    Check ($zUp -gt 0.4 -and $zUp -lt 1.5) "machine stopped just past the switch (Z +$([math]::Round($zUp, 3)) mm of 5)"
    Check ($away -match "Idle") "`$X, then a move away from the switch runs"
    Check ($r.Stats.rejected -eq 0 -and $r.Stats.seq_errors -eq 0) "no rejected slice, no sequence error"
}

function Test-TravelChange {
    "=== home: max travel changed after homing: the axis stays homed and soft limits follow the new travel"
    $dir = Join-Path $OutDir "travel"; $log = Join-Path $dir "fake.log"
    $s = Start-Sim "-f `"$log`" --rnr-in xhome=3low,yhome=3low,zhome=3low" $dir ($Port + 49) @{ GRBL2MACH_FAKE_HOME = "2000,1500,1000,99999999" }
    $jogEnd = {
        Invoke-Line $s '$J=G21 G91 X-500 F3000' | Out-Null
        Start-Sleep -Milliseconds 300
        Get-MPos (Wait-State $s "Idle" 30000)
    }
    try {
        foreach ($l in '$22=9', '$23=0', '$44=4', '$45=1', '$46=2', '$24=50', '$25=600', '$27=0.5', '$21=0', '$20=1', '$40=1',
                       '$130=200', '$131=200', '$132=200') { Invoke-Line $s $l | Out-Null }
        # origin where homing ends ($22 bit 3)
        Invoke-Line $s '$22=9' | Out-Null
        Invoke-Line $s '$H' | Out-Null; Wait-State $s "Idle" 60000 | Out-Null
        Invoke-Line $s '$130=50' | Out-Null
        $h1 = Wait-State $s "Idle"; $x1 = & $jogEnd
        # origin not moved by homing, positive homing direction: coordinates do not depend on the travel
        Invoke-Line $s '$22=1' | Out-Null
        Invoke-Line $s '$H' | Out-Null; Wait-State $s "Idle" 60000 | Out-Null
        Invoke-Line $s '$130=60' | Out-Null
        $h2 = Wait-State $s "Idle"; $x2 = & $jogEnd
    } finally { Stop-Sim $s }
    $err = Get-Content (Join-Path $dir "sim_stderr.txt") -Raw
    Check ($err -match "max travel of X changed after homing: still homed" -and $h1 -notmatch "Alarm") "origin at the end of homing: X still homed after `$130=50"
    Check ([math]::Abs($x1[0] + 50) -lt 0.01) "jog clipped to the new travel (X $($x1[0]), expected -50)"
    Check ([math]::Abs($x2[0] + 60) -lt 0.01 -and $h2 -notmatch "Alarm") "positive homing, origin not moved: still homed, jog clipped to the new travel (X $($x2[0]), expected -60)"
}

function Test-TwoProbes {
    "=== probe: main probe on IN2 (contact at Z = -500 steps), toolsetter on IN5 (`$450=5, contact at Z = -300 steps)"
    $dir = Join-Path $OutDir "two_probes"; $log = Join-Path $dir "fake.log"
    $fakeEnv = @{ GRBL2MACH_FAKE_PROBE_Z = "-500"; GRBL2MACH_FAKE_PROBE_PIN = "2"; GRBL2MACH_FAKE_TOOLSETTER = "5,-300" }
    $s = Start-Sim "-f `"$log`" --rnr-in probe=2" $dir ($Port + 45) $fakeEnv
    $alarm = {
        param($line)
        Send-Sim $s "$line`n"
        $out = ""; for ($i = 0; $i -lt 80 -and $out -notmatch "ALARM:"; $i++) { Start-Sleep -Milliseconds 100; $out += Read-Sim $s }
        Wait-State $s "Alarm" 5000 | Out-Null
        Send-Sim $s ([string][char]0x18); Start-Sleep -Milliseconds 500; Read-Sim $s | Out-Null
        Invoke-Line $s '$X' | Out-Null
        $out
    }
    try {
        $spm = Get-StepsPerMm $s
        Invoke-Line $s '$X' | Out-Null
        $same = Invoke-Line $s '$450=2'
        Invoke-Line $s '$450=5' | Out-Null
        $p1 = Invoke-Line $s "G21 G91 G38.2 P1 Z-10 F100"
        Wait-State $s "Idle" | Out-Null
        Invoke-GCode $s "G91 G0 Z2"; Wait-State $s "Idle" | Out-Null
        # P0 (main probe) from above the toolsetter: the toolsetter touches first
        $other = & $alarm "G91 G38.2 Z-10 F100"
        Invoke-GCode $s "G91 G0 Z2"; Wait-State $s "Idle" | Out-Null
        $noGuard = Invoke-Line $s "G91 G1 Z-0.2 F200"     # touches nothing yet: no protection needed
        Wait-State $s "Idle" | Out-Null
        Invoke-Line $s '$452=1' | Out-Null
        $touched = & $alarm "G91 G1 Z-10 F200"
        Invoke-Line $s '$452=0' | Out-Null
        Invoke-Line $s '$450=0' | Out-Null
        Invoke-GCode $s "G91 G0 Z2"; Wait-State $s "Idle" | Out-Null
        $none = & $alarm "G91 G38.2 P1 Z-10 F100"
        $p0 = Invoke-Line $s "G91 G38.2 Z-10 F100"
        Wait-State $s "Idle" | Out-Null
    } finally { Stop-Sim $s }
    $err = Get-Content (Join-Path $dir "sim_stderr.txt") -Raw
    $zOf = { param($text) $m = [regex]::Match($text, "\[PRB:[-0-9.]+,[-0-9.]+,([-0-9.]+)(,[-0-9.]+)*:(\d)\]"); if ($m.Success -and $m.Groups[3].Value -eq "1") { [math]::Round([double]$m.Groups[1].Value * $spm[2]) } else { $null } }
    $cfgs = @(Select-String -Path $log -Pattern "op=0x0F .*pins=([0-9A-F]{20})" | ForEach-Object { $_.Matches[0].Groups[1].Value.Substring(16, 2) })
    Check ($same -match "error:") "`$450 refused on the main probe input (IN2)"
    Check ((& $zOf $p1) -eq -300) "G38.2 P1: stopped on the toolsetter (Z=$(& $zOf $p1) steps)"
    Check ($cfgs -contains "15" -and $cfgs[-1] -eq "12") "controller configured for IN5, then back to IN2 (probe bytes: $($cfgs -join ','))"
    Check ($other -match "ALARM:13" -and $err -match "toolsetter touched during a main probe probing move") "toolsetter touched while probing with the main probe: ALARM:13"
    Check ($noGuard -match "(?m)^ok") "a move that touches nothing runs"
    Check ($touched -match "ALARM:13" -and $err -match "touched during a move at") "`$452=1: toolsetter touched during a G1: ALARM:13"
    Check ($none -match "ALARM:13" -and $err -match "toolsetter, which has no input") "`$450=0: G38.2 P1 dropped with ALARM:13"
    Check ((& $zOf $p0) -eq -500) "G38.2 (main probe) after all that: contact at Z=$(& $zOf $p0) steps"
}

function Test-ProbeAfterMove {
    "--- probe: probing right after moves of many lengths (some end on slices without steps: the run must still close)"
    $dir = Join-Path $OutDir "probe_after_move"; $log = Join-Path $dir "fake.log"
    $s = Start-Sim "-f `"$log`" --rnr-in probe=2" $dir ($Port + 56) @{ GRBL2MACH_FAKE_PROBE_Z = "-90000" }
    $inv = [Globalization.CultureInfo]::InvariantCulture; $rnd = New-Object Random 3; $n = 0; $stuck = ""
    try {
        foreach ($l in '$X', '$452=0', '$110=5000', '$111=5000', '$112=5000', '$120=200', '$121=200') { Invoke-Line $s $l | Out-Null }
        while ($n -lt 25 -and -not $stuck) {
            $x = ($rnd.Next(-300, 300) / 100).ToString($inv); $y = ($rnd.Next(-300, 300) / 100).ToString($inv)
            $z = if ($n % 2) { "0.2" } else { "-0.2" }
            Send-Sim $s "G90 G0 X$x Y$y`nG91 G38.3 Z$z F600`n"
            $out = ""; for ($i = 0; $i -lt 200 -and $out -notmatch "PRB"; $i++) { Start-Sleep -Milliseconds 25; $out += Read-Sim $s }
            if ($out -match "PRB") { $n++ } else { $stuck = "X$x Y$y" }
        }
        if ($stuck) { Send-Sim $s ([string][char]0x18); Start-Sleep -Milliseconds 500; Read-Sim $s | Out-Null }
    } finally { Stop-Sim $s }
    Check ($n -eq 25) "25 moves followed by a probing move$(if ($stuck) { ": never started after the move to $stuck" })"
}

function Test-ProbeSwitchSpindle {
    "=== probe: spindle turning while the probe input is switched (tool changer tightening): speed and output sent again"
    $dir = Join-Path $OutDir "probe_spindle"; $log = Join-Path $dir "fake.log"
    $fakeEnv = @{ GRBL2MACH_FAKE_PROBE_Z = "-50000"; GRBL2MACH_FAKE_PROBE_PIN = "2"; GRBL2MACH_FAKE_TOOLSETTER = "5,-50000" }
    $s = Start-Sim "-f `"$log`" --rnr-in probe=2" $dir ($Port + 51) $fakeEnv
    try {
        Invoke-Line $s '$X' | Out-Null
        Invoke-Line $s '$450=5' | Out-Null
        # the first move arms the controller; each probing move then switches the probe input
        Invoke-GCode $s "G21 G91;M3 S500;G1 X1 F600"; Wait-State $s "Idle" | Out-Null
        Invoke-GCode $s "G38.3 P1 Z-1 F300"; Wait-State $s "Idle" | Out-Null
        Invoke-GCode $s "G38.3 P0 Z-1 F300"; Wait-State $s "Idle" | Out-Null
        Invoke-GCode $s "M5;G4 P0.2"
    } finally { Stop-Sim $s }
    $f = (Read-FakeLog $log).Frames
    $on = 0; while ($on -lt $f.Count -and -not ($f[$on].op -eq 14 -and $f[$on].rest -notmatch "pwm=0/")) { $on++ }
    $total = 0; $restored = 0
    for ($i = $on; $i -lt $f.Count; $i++) {
        if ($f[$i].op -ne 15) { continue }
        $total++
        $pwm = $false; $out = $false
        for ($k = $i + 1; $k -lt $f.Count -and $f[$k].op -notin 4, 5, 12; $k++) {
            if ($f[$k].op -eq 14 -and $f[$k].rest -notmatch "pwm=0/") { $pwm = $true }
            if ($f[$k].op -eq 3 -and $f[$k].rest -notmatch "outputs=0x00") { $out = $true }
        }
        if ($pwm -and $out) { $restored++ }
    }
    Check ($total -eq 2 -and $restored -eq 2) "spindle speed and output sent again after each configuration, before the move ($restored of ${total}: toolsetter, main probe)"
}

function Test-Probe {
    "=== probe: G38.2 with contact (probe at Z = -2 mm), then without contact (ALARM:5)"
    $dir = Join-Path $OutDir "probe"; $log = Join-Path $dir "fake.log"
    $s = Start-Sim "-f `"$log`" --rnr-in probe=2" $dir ($Port + 8) @{ GRBL2MACH_FAKE_PROBE_Z = "-500" }
    try {
        $spm = Get-StepsPerMm $s
        Invoke-Line $s '$X' | Out-Null
        $prb = Invoke-Line $s "G21 G91 G38.2 Z-10 F100"
        $atContact = Get-MPos (Wait-State $s "Idle")
        Invoke-GCode $s "G91 G0 Z5"
        $up = Get-MPos (Wait-State $s "Idle")
        # gSender's tool length probe: up by some distance, then a slow probe down by the same
        # distance. The contact comes at the very end of the move, after the core (ahead of the
        # machine) has finished it
        $prbEnd = Invoke-Line $s "G91 G38.2 Z-5 F60"
        try { Wait-State $s "Idle" 5000 | Out-Null } catch { Invoke-Line $s "$X" | Out-Null }   # old behaviour: ALARM:5
        Invoke-GCode $s "G91 G0 Z5"
        Wait-State $s "Idle" | Out-Null
        Send-Sim $s "G91 G38.2 Z-1 F100`n"
        $out = ""; for ($i = 0; $i -lt 50 -and $out -notmatch "ALARM:"; $i++) { Start-Sleep -Milliseconds 100; $out += Read-Sim $s }
        $noContact = Get-MPos (Wait-State $s "Alarm" 5000)
    } finally { Stop-Sim $s }
    $r = Read-FakeLog $log
    $err = Get-Content (Join-Path $dir "sim_stderr.txt") -Raw
    $zc = [regex]::Match($prb, "\[PRB:[-0-9.]+,[-0-9.]+,([-0-9.]+)(,[-0-9.]+)*:(\d)\]")
    $contacts = @(Select-String -Path $log -Pattern "PROBE CONTACT").Count
    "  G38.2 answered: $(($prb -replace '\s+', ' ').Trim()); stats: " + (($r.Stats.GetEnumerator() | Sort-Object Name | ForEach-Object { "$($_.Name)=$($_.Value)" }) -join " ")
    $ze = [regex]::Match($prbEnd, "\[PRB:[-0-9.]+,[-0-9.]+,([-0-9.]+)(,[-0-9.]+)*:(\d)\]")
    Check (@($r.Frames | Where-Object { $_.op -eq 12 }).Count -eq 3) "ArmProbe (0x0C) sent for each G38.2"
    Check ($contacts -eq 2) "controller stopped by itself on contact"
    Check ($prbEnd -notmatch "ALARM" -and $ze.Success -and $ze.Groups[3].Value -eq "1" -and [math]::Round([double]$ze.Groups[1].Value * $spm[2]) -eq -500) "contact on the last step of the move: probe succeeded (answer: $(($prbEnd -replace '\s+', ' ').Trim()))"
    Check ($zc.Success -and $zc.Groups[3].Value -eq "1" -and [math]::Round([double]$zc.Groups[1].Value * $spm[2]) -eq -500) "probe position from the controller's latch, to the step (PRB Z=$($zc.Groups[1].Value))"
    Check ([math]::Round($atContact[2] * $spm[2]) -eq -500) "grblHAL position after probing = where the controller stopped (Z=$($atContact[2]))"
    Check ([math]::Round(($up[2] - $atContact[2]) * $spm[2]) -eq [math]::Round(5 * $spm[2])) "move after probing starts from there"
    Check ($out -match "ALARM:5") "no contact: ALARM:5 (probe fail, no contact)"
    Check ([math]::Round($noContact[2] * $spm[2]) -eq $r.Final[2]) "no contact: whole move run, grblHAL and controller agree (Z=$($r.Final[2]) steps)"
    Check ($r.Stats.rejected -eq 0 -and $r.Stats.seq_errors -eq 0) "no rejected slice, no sequence error"
    Check ($err -notmatch "POSITION MISMATCH") "no position mismatch ($(([regex]::Match($err, 'position checks[^\r\n]*')).Value))"
}

function Test-Mach3 {
    "=== mach3: machine profile -> grblHAL settings and controller configuration; settings changes -> profile"
    $dir = Join-Path $OutDir "mach3"
    New-Item -ItemType Directory -Force $dir | Out-Null
    Remove-Item (Join-Path $dir "MACH3.xml*") -ErrorAction SilentlyContinue
    $src = Join-Path $PSScriptRoot "mach3_test.xml"; $xml = Join-Path $dir "MACH3.xml"; $log = Join-Path $dir "fake.log"
    Copy-Item $src $xml
    foreach ($i in 1..11) { Set-Content (Join-Path $dir ("MACH3.xml.2000-01-{0:D2}_00-00-00.bak" -f $i)) "old" }   # only 10 must stay
    $tag = { param($name) [regex]::Match([IO.File]::ReadAllText($xml), "<$name>([^<]*)</$name>").Groups[1].Value }

    # 1. Start-up from the profile, then settings changed by the sender
    $s = Start-Sim "-f `"$log`" --mach3 `"$xml`"" $dir ($Port + 9)
    try {
        $set = Invoke-Line $s '$$'
        foreach ($l in '$100=802', '$110=900', '$27=1') { Invoke-Line $s $l | Out-Null }
        Start-Sleep -Seconds 4      # written 2 s after the last change
    } finally { Stop-Sim $s }
    $err = Get-Content (Join-Path $dir "sim_stderr.txt") -Raw
    $val = { param($id) [regex]::Match($set, "(?m)^\`$$id=([-0-9.]+)").Groups[1].Value }
    $got = (@(100, 101, 102, 103, 110, 112, 120, 121, 130, 131, 132, 2, 3, 20, 21, 22, 23, 27, 30, 40, 190, 192, 676) | ForEach-Object { "`$$_=$(& $val $_)" }) -join " "
    "  settings: $got"
    Check ([double](& $val 100) -eq 801.5 -and [double](& $val 101) -eq 806.5 -and [math]::Abs([double](& $val 102) - 803.9) -lt 0.001) "steps/mm from Steps0..2"
    Check ([double](& $val 110) -eq 799.8 -and [double](& $val 112) -eq 499.98 -and [double](& $val 121) -eq 35) "max rates from Vel0..2 (mm/s x 60), accelerations from Acc0..2"
    Check ([double](& $val 130) -eq 285 -and [double](& $val 131) -eq 376 -and [double](& $val 132) -eq 50) "max travel from the soft limits (Max - Min)"
    Check ((& $val 2) -eq "15" -and (& $val 3) -eq "8" -and (& $val 20) -eq "1" -and (& $val 22) -eq "655" -and (& $val 23) -eq "0") "step/dir inversion, soft limits, homing on (single axis, per-axis rates, required before moves, origin 0 where homing ends, 128 = `$676 bit 0 cleared), homing direction"
    Check (((& $val 676) -band 1) -eq 0) "homed state kept after a reset during motion (`$676=$(& $val 676), bit 0 cleared)"
    Check ((& $val 21) -eq "1" -and (& $val 40) -eq "1") "hard limits on, jogs clipped to the travel (`$21=$(& $val 21), `$40=$(& $val 40))"
    Check ([double](& $val 190) -eq 639.8 -and [double](& $val 192) -eq 400 -and [double](& $val 27) -eq 0.5 -and [double](& $val 30) -eq 24000) "homing seek = RefSpeed % of the max rate, pull-off from the plugin, spindle max from the pulley"
    $cfg = Select-String -Path $log -Pattern "op=0x0F .*" | Select-Object -First 1
    Check ($cfg.Line -match "khz=100 slice_ms=5 invert=0x8F pins=00730073007300701200") "configuration frame identical to Mach3's (invert 0x8F, 100 kHz, pins)"
    Check ((& $tag "Steps0") -eq "802." -and (& $tag "Vel0") -eq "15." -and (& $tag "XPullOff") -eq "1.000" -and (& $tag "RefSpeed0") -eq "71") "changed settings written back (Steps0=802. Vel0=15. XPullOff=1.000, RefSpeed0=71 keeps the homing speed)"
    $norm = { param($bytes) [regex]::Replace([Text.Encoding]::GetEncoding(28591).GetString($bytes), "<(Steps0|Vel0|RefSpeed0|XPullOff|YPullOff|ZPullOff)>[^<]*<", '<$1>#<') }
    Check ((& $norm ([IO.File]::ReadAllBytes($src))) -eq (& $norm ([IO.File]::ReadAllBytes($xml)))) "every other byte of the profile unchanged (Latin-1 accent, layout, other tags)"
    $baks = @(Get-ChildItem $dir -Filter "MACH3.xml.*.bak" | Sort-Object Name)
    Check ($baks.Count -eq 10 -and [Linq.Enumerable]::SequenceEqual([IO.File]::ReadAllBytes($baks[-1].FullName), [IO.File]::ReadAllBytes($src))) "one backup of the previous file, the 10 most recent kept ($($baks.Count))"
    Check (@([regex]::Matches($err, "profile updated")).Count -eq 1) "one write for the batch of 3 changes"

    # 2. Restart from the updated profile: the changed settings come back, nothing is written
    $s = Start-Sim "-f `"$log`" --mach3 `"$xml`"" $dir ($Port + 9)
    try {
        $set = Invoke-Line $s '$$'
        Start-Sleep -Seconds 3
        # 3. The file is changed on disk while the bridge runs: it must not be overwritten
        Add-Content $xml "<!-- edited by hand -->"
        Invoke-Line $s '$100=803' | Out-Null
        Start-Sleep -Seconds 4
    } finally { Stop-Sim $s }
    $err = Get-Content (Join-Path $dir "sim_stderr.txt") -Raw
    Check ([double](& $val 100) -eq 802 -and [double](& $val 110) -eq 900 -and [double](& $val 27) -eq 1) "restart: settings read back from the updated profile (round trip)"
    Check ($err -match "changed on disk" -and (& $tag "Steps0") -eq "802.") "profile changed on disk meanwhile: not overwritten, reported"

    # 4. No profile: refused, with a message saying what to do
    $p = Start-Process $script:SimExe -ArgumentList "-n -f `"$log`" --mach3 `"$dir\missing.xml`"" -PassThru -Wait -WindowStyle Hidden `
            -RedirectStandardOutput (Join-Path $dir "missing_stdout.txt") -RedirectStandardError (Join-Path $dir "missing_stderr.txt")
    $msg = Get-Content (Join-Path $dir "missing_stdout.txt") -Raw
    Check ($p.ExitCode -ne 0 -and $msg -match "no Mach3 profile") "missing profile: refused ($(($msg -replace '\s+', ' ').Trim()))"
}

function Test-Pace {
    "=== pace: controller 1 % slower than its nominal 5 ms per slice (the real one: 0.4 %), 10 s move"
    $dir = Join-Path $OutDir "pace"; $log = Join-Path $dir "fake.log"
    $s = Start-Sim "-f `"$log`"" $dir ($Port + 10) @{ GRBL2MACH_FAKE_SLICE_US = "5050" }
    try {
        $spm = Get-StepsPerMm $s
        Invoke-Line $s '$X' | Out-Null
        Invoke-GCode $s "G21 G91 G1 X100 F600"
        $mpos = Get-MPos (Wait-State $s "Idle" 60000)
    } finally { Stop-Sim $s }
    $r = Read-FakeLog $log
    $err = Get-Content (Join-Path $dir "sim_stderr.txt") -Raw
    $steps = [math]::Round(100 * $spm[0])
    "  stats: " + (($r.Stats.GetEnumerator() | Sort-Object Name | ForEach-Object { "$($_.Name)=$($_.Value)" }) -join " ")
    Check ($r.Stats.max_depth -le 35) "controller buffer kept at the bridge's lead: at most $($r.Stats.max_depth) slices"
    Check ($r.Stats.starved -eq 0) "no underrun"
    Check ($r.Final[0] -eq $steps -and [math]::Round($mpos[0] * $spm[0]) -eq $steps) "every step run, grblHAL and controller agree ($($r.Final[0]) steps)"
    Check ($err -match "position checks after runs: [1-9]\d* ok, 0 mismatch") "position check after the run"
}

function Test-Sync {
    "=== sync: G4 waits for the end of a 10 s move with the next lines already received; then 300 short lines in one burst"
    $dir = Join-Path $OutDir "sync"; $log = Join-Path $dir "fake.log"
    $s = Start-Sim "-f `"$log`"" $dir ($Port + 40)
    try {
        $spm = Get-StepsPerMm $s
        Invoke-Line $s '$X' | Out-Null
        Invoke-GCode $s "G21 G91 G1 X100 F600"
        Send-Sim $s "G4 P0.1`nG1 X1`nG1 X1`n"
        Start-Sleep -Milliseconds 1000
        $s.Process.Refresh(); $c0 = $s.Process.TotalProcessorTime; $t0 = Get-Date
        Start-Sleep -Milliseconds 5000
        $s.Process.Refresh(); $load = ($s.Process.TotalProcessorTime - $c0).TotalSeconds / ((Get-Date) - $t0).TotalSeconds
        Wait-State $s "Idle" 60000 | Out-Null

        $t0 = Get-Date
        Send-Sim $s (("G1 X0.01 F6000`n") * 300)
        $acc = ""
        for ($i = 0; $i -lt 400 -and ([regex]::Matches($acc, "(?m)^ok")).Count -lt 300; $i++) { $acc += Read-Sim $s }
        $burst = ((Get-Date) - $t0).TotalSeconds
        $oks = ([regex]::Matches($acc, "(?m)^ok")).Count
        $mpos = Get-MPos (Wait-State $s "Idle" 60000)
    } finally { Stop-Sim $s }
    $r = Read-FakeLog $log
    $steps = [math]::Round(105 * $spm[0])
    "  CPU while G4 waits: {0:P0} of one core; burst of 300 lines answered in {1:N2} s" -f $load, $burst
    Check ($load -lt 0.6) "the core sleeps while it waits for the end of the motion ($([math]::Round($load * 100)) % of one core)"
    Check ($oks -eq 300) "the burst of short lines is read to the end: $oks ok"
    Check ($r.Stats.starved -eq 0) "no underrun"
    Check ($r.Final[0] -eq $steps -and [math]::Round($mpos[0] * $spm[0]) -eq $steps) "every step run, grblHAL and controller agree ($($r.Final[0]) steps)"
}

function Test-Long {
    "=== long: one 6-minute run (more than 65536 frames: the 16-bit sequence numbers wrap), controller 0.4 % slow"
    $dir = Join-Path $OutDir "long"; $log = Join-Path $dir "fake.log"
    $s = Start-Sim "-f `"$log`"" $dir ($Port + 12) @{ GRBL2MACH_FAKE_SLICE_US = "5020" }
    try {
        $spm = Get-StepsPerMm $s
        Invoke-Line $s '$X' | Out-Null
        Invoke-GCode $s "G21 G91 G1 F600"
        for ($i = 0; $i -lt 18; $i++) {
            Invoke-GCode $s "X100"
            Invoke-GCode $s "X-100"
        }
        $mpos = Get-MPos (Wait-State $s "Idle" 450000)
    } finally { Stop-Sim $s }
    $r = Read-FakeLog $log
    $err = Get-Content (Join-Path $dir "sim_stderr.txt") -Raw
    "  stats: " + (($r.Stats.GetEnumerator() | Sort-Object Name | ForEach-Object { "$($_.Name)=$($_.Value)" }) -join " ")
    Check ($r.Stats.frames -gt 66000) "the run went past a sequence wrap ($($r.Stats.frames) frames)"
    Check ($r.Stats.max_depth -le 35) "controller buffer kept at the bridge's lead all along: at most $($r.Stats.max_depth) slices"
    Check ($r.Stats.starved -eq 0) "no underrun"
    Check ($r.Final[0] -eq 0 -and [math]::Round($mpos[0] * $spm[0]) -eq 0) "back to the start, grblHAL and controller agree ($($r.Final[0]) steps)"
    Check ($err -match "position checks after runs: [1-9]\d* ok, 0 mismatch") "position check after the run"
}

function Test-Unplug([bool]$PowerCycle) {
    $what = if ($PowerCycle) { "powered up again when plugged back (counters at 0)" } else { "kept powered (counters kept)" }
    "=== unplug: USB unplugged 300 ms into a move, plugged back 1.5 s later; controller $what"
    $name = if ($PowerCycle) { "unplug_reset" } else { "unplug" }
    $dir = Join-Path $OutDir $name; $log = Join-Path $dir "fake.log"
    $envs = @{ GRBL2MACH_FAKE_UNPLUG_MS = "300,1800" }
    if ($PowerCycle) { $envs.GRBL2MACH_FAKE_UNPLUG_RESET = "1" }
    $s = Start-Sim "-f `"$log`"" $dir ($Port + 13 + [int]$PowerCycle) $envs
    try {
        $spm = Get-StepsPerMm $s
        Invoke-Line $s '$X' | Out-Null
        Send-Sim $s "G21 G91 G1 X20 F600`n"
        $out = ""; for ($i = 0; $i -lt 40 -and $out -notmatch "ALARM:17"; $i++) { Start-Sleep -Milliseconds 100; $out += Read-Sim $s }
        $lostAlarm = $out -match "ALARM:17"
        # plugged back at 1.8 s: the bridge reconnects (next attempt within 1 s) and resets the core
        $out2 = ""; for ($i = 0; $i -lt 50 -and $out2 -notmatch "reconnected"; $i++) { Start-Sleep -Milliseconds 100; $out2 += Read-Sim $s }
        Start-Sleep -Milliseconds 300; $out2 += Read-Sim $s
        $stateAfter = Wait-State $s "Alarm" 3000
        Invoke-Line $s '$X' | Out-Null
        $before = Get-MPos (Wait-State $s "Idle" 3000)
        Invoke-GCode $s "G21 G91 G1 X5 F600"
        $mpos = Get-MPos (Wait-State $s "Idle" 10000)
    } finally { Stop-Sim $s }
    $r = Read-FakeLog $log
    $err = Get-Content (Join-Path $dir "sim_stderr.txt") -Raw
    $moved = [math]::Round(($mpos[0] - $before[0]) * $spm[0])
    Check $lostAlarm "unplugged: grblHAL raised ALARM:17 (motor fault)"
    Check ($err -match "controller reconnected") "bridge reconnected to the controller once plugged back"
    Check ($out2 -match "MSG:.*reconnected") "user told: $(([regex]::Match($out2, '\[MSG:[^\]]*reconnected[^\]]*\]')).Value)"
    Check ($stateAfter -match "<Alarm") "after the reconnection: Alarm (ALARM:17 cleared by a reset, unlock or home to go on)"
    Check ($moved -eq [math]::Round(5 * $spm[0])) "move after unlocking: grblHAL moved 5 mm ($moved steps)"
    Check ([math]::Round($mpos[0] * $spm[0]) -eq $r.Final[0]) "grblHAL and controller agree after the reconnection (grblHAL X=$($mpos[0]) mm = $([math]::Round($mpos[0] * $spm[0])) steps, controller X=$($r.Final[0]))"
    Check ($r.Stats.seq_errors -eq 0 -and $r.Stats.rejected -eq 0) "no sequence error, no rejected slice"
}

function Test-UnplugSoftReset {
    "=== unplug: soft reset (Ctrl-X) sent while the controller is away, then plugged back"
    $dir = Join-Path $OutDir "unplug_ctrlx"; $log = Join-Path $dir "fake.log"
    $s = Start-Sim "-f `"$log`"" $dir ($Port + 22) @{ GRBL2MACH_FAKE_UNPLUG_MS = "300,2300" }
    try {
        Invoke-Line $s '$X' | Out-Null
        Send-Sim $s "G21 G91 G1 X20 F600`n"
        $out = ""; for ($i = 0; $i -lt 30 -and $out -notmatch "ALARM:17"; $i++) { Start-Sleep -Milliseconds 100; $out += Read-Sim $s }
        Start-Sleep -Milliseconds 400
        Send-Sim $s ([string][char]0x18)
        $out2 = ""; for ($i = 0; $i -lt 50 -and $out2 -notmatch "reconnected"; $i++) { Start-Sleep -Milliseconds 100; $out2 += Read-Sim $s }
        Start-Sleep -Milliseconds 300; $out2 += Read-Sim $s
        Invoke-Line $s '$X' | Out-Null
        $status = ""; try { $status = Wait-State $s "Idle" 3000 } catch { $status = "$_" }
    } finally { Stop-Sim $s }
    Check ($out -match "ALARM:17") "unplugged: ALARM:17"
    Check ($out2 -match "MSG:.*reconnected") "reconnected and user told, in spite of the reset"
    Check ($status -match "<Idle") "unlocked: Idle ($($status.Substring(0, [math]::Min(50, $status.Length))))"
}

function Test-UnplugIdle {
    "=== unplug at rest: USB unplugged with the machine idle, plugged back 1.5 s later"
    $dir = Join-Path $OutDir "unplug_idle"; $log = Join-Path $dir "fake.log"
    # times count from the first slice: a 0.1 s move, then unplugged 1 s later
    $s = Start-Sim "-f `"$log`"" $dir ($Port + 15) @{ GRBL2MACH_FAKE_UNPLUG_MS = "1000,2500" }
    try {
        Invoke-Line $s '$X' | Out-Null
        Invoke-GCode $s "G21 G91 G1 X1 F600"
        Wait-State $s "Idle" | Out-Null
        $out = ""; for ($i = 0; $i -lt 30 -and $out -notmatch "ALARM:17"; $i++) { Start-Sleep -Milliseconds 100; $out += Read-Sim $s }
        $out2 = ""; for ($i = 0; $i -lt 40 -and $out2 -notmatch "reconnected"; $i++) { Start-Sleep -Milliseconds 100; $out2 += Read-Sim $s }
        Invoke-Line $s '$X' | Out-Null
        $mpos = Get-MPos (Wait-State $s "Idle" 3000)
    } finally { Stop-Sim $s }
    $r = Read-FakeLog $log
    Check ($out -match "ALARM:17") "unplugged at rest: grblHAL raised ALARM:17 at once (no motion needed to notice)"
    Check ($out2 -match "MSG:.*reconnected") "reconnected and user told"
    Check ($null -ne $mpos -and $r.Final[0] -gt 0) "unlocked: Idle again (controller X=$($r.Final[0]))"
}

# Steps of the slices of the first run (op 0x04), up to its end of motion (op 0x06): the ramp.
function Get-FirstRunSlices($frames) {
    $slices = @()
    foreach ($f in $frames) {
        if ($f.op -eq 6 -and $slices.Count) { break }
        if ($f.op -eq 4 -and $f.d) { $slices += $f.d[0] }
    }
    return $slices
}

# The motion must end on a ramp: small last slices, no sudden drop in speed
function Check-Ramp($slices) {
    $last = @($slices | Select-Object -Last 60)
    $maxDrop = 0
    for ($i = 1; $i -lt $last.Count; $i++) { $maxDrop = [math]::Max($maxDrop, $last[$i - 1] - $last[$i]) }
    Check ($slices.Count -gt 100 -and ($slices | Measure-Object -Maximum).Maximum -ge 8) "the move was at speed ($($slices.Count) slices)"
    Check ($last[-1] -le 3 -and $maxDrop -le 2) "stopped on a ramp: last slice $($last[-1]) steps, largest drop between two slices $maxDrop steps"
}

function Test-ClientLost([bool]$Abort) {
    $how = if ($Abort) { "crash (connection reset)" } else { "clean disconnection" }
    "=== client lost during a move, spindle on: $how"
    $name = if ($Abort) { "client_reset" } else { "client_close" }
    $dir = Join-Path $OutDir $name; $log = Join-Path $dir "fake.log"; $p = $Port + 16 + [int]$Abort
    $s = Start-Sim "-f `"$log`"" $dir $p
    $n = $s
    try {
        $spm = Get-StepsPerMm $s
        Invoke-Line $s '$X' | Out-Null
        Invoke-GCode $s "M3 S1000; G21 G91 G1 X100 F600"
        Start-Sleep -Milliseconds 2000
        Close-Client $s $Abort
        Start-Sleep -Seconds 3
        $alive = -not $s.Process.HasExited
        $n = Connect-Sim $s.Process $p
        Start-Sleep -Milliseconds 400
        $greeting = Read-Sim $n
        $status = Wait-State $n "Idle" 3000
        $at = Get-MPos $status
        Start-Sleep -Milliseconds 1500
        $later = Get-MPos (Wait-State $n "Idle" 3000)
        Invoke-GCode $n "G21 G91 G1 X5 F600"
        $moved = Get-MPos (Wait-State $n "Idle" 10000)
    } finally { Stop-Sim $n }
    $r = Read-FakeLog $log
    $err = Get-Content (Join-Path $dir "sim_stderr.txt") -Raw
    $off = Select-String -Path $log -Pattern "OUTPUTS 0x01 -> 0x00" | Select-Object -First 1
    Check $alive "the bridge survives"
    Check ($err -match "\[tcp\] client gone") "the loss is logged"
    Check-Ramp (Get-FirstRunSlices $r.Frames)
    Check ($null -ne $off) "spindle switched off"
    Check ($greeting -match "Grbl") "the new client gets the welcome message"
    Check ($status -match "<Idle") "next client finds the machine Idle, no alarm"
    Check ($at[0] -gt 5 -and $at[0] -lt 95 -and $at[0] -eq $later[0]) "the move does not resume: X stays at $($at[0]) mm"
    Check ([math]::Round(($moved[0] - $at[0]) * $spm[0]) -eq [math]::Round(5 * $spm[0])) "a new move from there: +5 mm"
    Check ([math]::Round($moved[0] * $spm[0]) -eq $r.Final[0]) "grblHAL and controller agree (controller X=$($r.Final[0]))"
    Check ($r.Stats.seq_errors -eq 0 -and $r.Stats.rejected -eq 0) "no sequence error, no rejected slice"
}

function Test-ClientLostIdle {
    "=== client lost at rest: nothing to do with nothing running; spindle on: switched off"
    $dir = Join-Path $OutDir "client_idle"; $log = Join-Path $dir "fake.log"; $p = $Port + 18
    $s = Start-Sim "-f `"$log`"" $dir $p
    $n = $s
    try {
        Invoke-Line $s '$X' | Out-Null
        Invoke-GCode $s "G91"
        Close-Client $s $false
        Start-Sleep -Seconds 1
        $n = Connect-Sim $s.Process $p
        Start-Sleep -Milliseconds 400
        Read-Sim $n | Out-Null
        $modal = Invoke-Line $n '$G'
        Invoke-GCode $n "M3 S500"
        Start-Sleep -Milliseconds 300
        Close-Client $n $false
        Start-Sleep -Seconds 1
        $n = Connect-Sim $s.Process $p
        Start-Sleep -Milliseconds 400
        Read-Sim $n | Out-Null
        $status = Wait-State $n "Idle" 3000
    } finally { Stop-Sim $n }
    $err = Get-Content (Join-Path $dir "sim_stderr.txt") -Raw
    Check ($modal -match "G91") "no reset when nothing was running: the modal state stays (G91)"
    Check ((Select-String -Path $log -Pattern "OUTPUTS 0x01 -> 0x00" | Measure-Object).Count -ge 1) "spindle on at rest: switched off"
    Check ($status -match "<Idle") "next client finds the machine Idle"
    Check ($err -notmatch "feed hold") "no feed hold at rest"
}

function Test-CtrlC {
    "=== program closed (Ctrl-C) during a move, spindle on"
    $dir = Join-Path $OutDir "ctrl_c"; $log = Join-Path $dir "fake.log"
    $s = Start-Sim "-f `"$log`"" $dir ($Port + 19)
    try {
        Invoke-Line $s '$X' | Out-Null
        Invoke-GCode $s "M3 S1000; G21 G91 G1 X100 F600"
        Start-Sleep -Milliseconds 2000
        $helper = Join-Path $PSScriptRoot "send_ctrl_c.ps1"
        $h = Start-Process powershell -ArgumentList "-NoProfile -ExecutionPolicy Bypass -File `"$helper`" -TargetPid $($s.Process.Id)" -PassThru -Wait -WindowStyle Hidden
        $exited = $s.Process.WaitForExit(8000)
    } finally {
        if (-not $s.Process.HasExited) { Stop-Process $s.Process -Force }
        $s.Client.Close()
    }
    $r = Read-FakeLog $log
    $err = Get-Content (Join-Path $dir "sim_stderr.txt") -Raw
    Check ($h.ExitCode -eq 0 -and $exited) "Ctrl-C ends the program"
    Check-Ramp (Get-FirstRunSlices $r.Frames)
    Check ((Select-String -Path $log -Pattern "OUTPUTS 0x01 -> 0x00" | Measure-Object).Count -ge 1) "spindle switched off"
    Check ($err -match "controller disarmed") "controller disarmed before the end"
    Check (@($r.Frames | Where-Object { $_.op -eq 1 }).Count -ge 1) "e-stop frame sent to the controller"
}

function Test-StopCommand {
    "=== stop command (0x19, gSender's Stop button) during a move, spindle on"
    $dir = Join-Path $OutDir "stop_cmd"; $log = Join-Path $dir "fake.log"
    $s = Start-Sim "-f `"$log`"" $dir ($Port + 20)
    try {
        $spm = Get-StepsPerMm $s
        Invoke-Line $s '$X' | Out-Null
        Invoke-GCode $s "M3 S1000; G21 G91 G1 X100 F600"
        Start-Sleep -Milliseconds 2000
        Read-Sim $s | Out-Null
        $t = [Diagnostics.Stopwatch]::StartNew()
        Send-Sim $s ([string][char]0x19)
        $status = Wait-State $s "Idle" 5000
        $ms = $t.ElapsedMilliseconds
        $at = Get-MPos $status
        Start-Sleep -Milliseconds 1500
        $out = Read-Sim $s
        $later = Get-MPos (Wait-State $s "Idle" 3000)
        Invoke-GCode $s "G21 G91 G1 X5 F600"
        $moved = Get-MPos (Wait-State $s "Idle" 10000)
    } finally { Stop-Sim $s }
    $r = Read-FakeLog $log
    Check ($ms -lt 3000) "back to Idle in $ms ms"
    Check-Ramp (Get-FirstRunSlices $r.Frames)
    Check ((Select-String -Path $log -Pattern "OUTPUTS 0x01 -> 0x00" | Measure-Object).Count -ge 1) "spindle switched off"
    Check ($out -notmatch "ALARM") "no alarm"
    Check ($at[0] -eq $later[0]) "the motion does not resume: X stays at $($at[0]) mm"
    Check ([math]::Round(($moved[0] - $at[0]) * $spm[0]) -eq [math]::Round(5 * $spm[0])) "a new move from there: +5 mm"
    Check ([math]::Round($moved[0] * $spm[0]) -eq $r.Final[0]) "grblHAL and controller agree (controller X=$($r.Final[0]))"
}

function Test-InputFull {
    "=== input buffer full: realtime commands still get through, waiting lines dropped by a reset"
    $dir = Join-Path $OutDir "input_full"; $log = Join-Path $dir "fake.log"
    $s = Start-Sim "-f `"$log`"" $dir ($Port + 21)
    try {
        Invoke-Line $s '$X' | Out-Null
        Invoke-GCode $s "G21 G91 F30"
        # about 100 blocks for the planner, then more than the input buffer holds
        $text = ""; for ($i = 0; $i -lt 400; $i++) { $text += "G1 X0.10$($i % 10) Y0.1`n" }
        Send-Sim $s $text
        Start-Sleep -Milliseconds 1500
        $slowest = 0
        for ($i = 0; $i -lt 12; $i++) {
            Read-Sim $s | Out-Null
            $t = [Diagnostics.Stopwatch]::StartNew(); Send-Sim $s "?"; $reply = ""
            while ($reply -notmatch "<\w+\|" -and $t.ElapsedMilliseconds -lt 5000) { $reply += Read-Sim $s }
            $slowest = [math]::Max($slowest, $t.ElapsedMilliseconds)
            Start-Sleep -Milliseconds 250
        }
        Send-Sim $s ([string][char]0x18)
        Start-Sleep -Milliseconds 800
        Read-Sim $s | Out-Null
        Invoke-Line $s '$X' | Out-Null
        $at = Get-MPos (Wait-State $s "Idle" 3000)
        Start-Sleep -Milliseconds 1500
        $later = Get-MPos (Wait-State $s "Idle" 3000)
    } finally { Stop-Sim $s }
    Check ($slowest -lt 1000) "status report while the input is full: $slowest ms at worst"
    Check ($at[0] -eq $later[0]) "after a reset, the lines that were waiting do not run (X stays at $($at[0]) mm)"
}

function Test-JogCancel {
    "=== continuous jog of one axis, released: the controller drops what it holds, then the ramp"
    $dir = Join-Path $OutDir "jog_cancel"; $log = Join-Path $dir "fake.log"
    $s = Start-Sim "-f `"$log`"" $dir ($Port + 23)
    try {
        $spm = Get-StepsPerMm $s
        Invoke-Line $s '$X' | Out-Null
        foreach ($i in 1, 2) {
            Invoke-Line $s '$J=G21G91 X100 F600' | Out-Null
            Start-Sleep -Milliseconds 1500
            $t = [Diagnostics.Stopwatch]::StartNew()
            $s.Stream.Write([byte[]](0x85), 0, 1)      # (not Send-Sim: ASCII has no 0x85)
            $status = Wait-State $s "Idle" 5000
            if ($i -eq 1) { $ms = $t.ElapsedMilliseconds; $first = Get-MPos $status }
            Start-Sleep -Milliseconds 500
        }
        $mid = Get-MPos (Wait-State $s "Idle" 3000)
        Start-Sleep -Milliseconds 800
        $later = Get-MPos (Wait-State $s "Idle" 3000)
        # two axes at once: no StopJog, as before
        Invoke-Line $s '$J=G21G91 X5 Y5 F600' | Out-Null
        $end = Get-MPos (Wait-State $s "Idle" 8000)
    } finally { Stop-Sim $s }
    $r = Read-FakeLog $log
    $err = Get-Content (Join-Path $dir "sim_stderr.txt") -Raw
    $opens = @($r.Frames | Where-Object { $_.op -eq 0x0A }).Count
    $stops = @(Select-String -Path $log -Pattern "op=0x10 .*dropped=(\d+)" | ForEach-Object { [int]$_.Matches[0].Groups[1].Value })
    # Every release: the slices after StopJog, until the end of the run
    $ramps = @(); $current = $null
    foreach ($f in $r.Frames) {
        if ($f.op -eq 0x10) { $current = New-Object Collections.ArrayList }
        elseif ($null -ne $current -and $f.op -eq 5 -and $f.d) { [void]$current.Add($f.d[0]) }
        elseif ($null -ne $current -and $f.op -eq 6) { $ramps += ,@($current.ToArray()); $current = $null }
    }
    $withRamp = @($ramps | Where-Object { $_.Count -gt 5 })
    $badRamp = 0
    foreach ($ramp in $withRamp) {
        $maxDrop = 0; for ($i = 1; $i -lt $ramp.Count; $i++) { $maxDrop = [math]::Max($maxDrop, $ramp[$i - 1] - $ramp[$i]) }
        if ($ramp[-1] -gt 3 -or $maxDrop -gt 2) { $badRamp++ }
    }
    Check ($opens -eq 2) "each jog opened as a jog run ($opens)"
    Check ($stops.Count -eq 2) "StopJog sent on each release, buffered slices dropped ($($stops -join ', '))"
    Check ($withRamp.Count -eq $ramps.Count -and $badRamp -eq 0) "a clean ramp on every release ($($withRamp.Count) of $($ramps.Count))"
    Check ($ms -lt 2000) "back to Idle in $ms ms (this fake controller's default acceleration makes a 0.85 s ramp)"
    Check ($first[0] -gt 5 -and $first[0] -lt 50) "stopped at X=$($first[0]) mm"
    Check ($mid[0] -eq $later[0]) "does not move any more (X=$($mid[0]) mm)"
    Check ([math]::Round($end[0] * $spm[0]) -eq $r.Final[0]) "grblHAL and controller agree (grblHAL X=$($end[0]) mm, controller X=$($r.Final[0]))"
    Check ($err -notmatch "POSITION MISMATCH") "no position mismatch reported"
    Check ($r.Stats.seq_errors -eq 0 -and $r.Stats.rejected -eq 0) "no sequence error, no rejected slice"
}

function Test-LeadOption {
    "=== --rnr-lead: how far ahead the controller is kept"
    foreach ($case in @(@(75, 20), @(300, 65))) {
        $dir = Join-Path $OutDir "lead$($case[0])"; $log = Join-Path $dir "fake.log"
        $s = Start-Sim "-f `"$log`" --rnr-lead $($case[0])" $dir ($Port + 24)
        try {
            Invoke-Line $s '$X' | Out-Null
            Invoke-GCode $s "G21 G91 G1 X30 F600"
            Wait-State $s "Run" 5000 | Out-Null
            Wait-State $s "Idle" 15000 | Out-Null
        } finally { Stop-Sim $s }
        $r = Read-FakeLog $log
        $wanted = [math]::Round($case[0] / 5)
        Check ($r.Stats.max_depth -ge $wanted - 2 -and $r.Stats.max_depth -le $case[1]) "--rnr-lead $($case[0]): controller buffer reaches $($r.Stats.max_depth) slices (lead $wanted)"
        Check ($r.Stats.starved -eq 0 -and $r.Stats.rejected -eq 0) "--rnr-lead $($case[0]): no underrun, no rejected slice"
    }
    foreach ($bad in "30", "500", "abc") {
        $dir = Join-Path $OutDir "lead_bad"; New-Item -ItemType Directory -Force $dir | Out-Null
        $p = Start-Process $script:SimExe -ArgumentList "-n -e `"$dir\t.eep`" -b NUL -s NUL -p 23999 -f `"$dir\fake.log`" --rnr-lead $bad" -PassThru -Wait -WindowStyle Hidden `
                -RedirectStandardOutput (Join-Path $dir "o.txt") -RedirectStandardError (Join-Path $dir "e.txt")
        Check ($p.ExitCode -ne 0 -and (Get-Content (Join-Path $dir "o.txt") -Raw) -match "--rnr-lead") "--rnr-lead $bad refused with a message"
    }
}

function Test-CoreStall([bool]$AtRest) {
    $what = if ($AtRest) { "at rest" } else { "during a move" }
    "=== the core keeps the interrupt lock for 400 ms, $what"
    $name = if ($AtRest) { "stall_rest" } else { "stall_move" }
    $dir = Join-Path $OutDir $name; $log = Join-Path $dir "fake.log"
    $envs = @{ GRBL2MACH_FAKE_CORE_STALL_MS = "400" }
    if ($AtRest) { $envs.GRBL2MACH_FAKE_CORE_STALL_REST = "1" }
    $s = Start-Sim "-f `"$log`"" $dir ($Port + 25 + [int]$AtRest) $envs
    try {
        $spm = Get-StepsPerMm $s
        Invoke-Line $s '$X' | Out-Null
        $out = ""
        if ($AtRest) {
            for ($i = 0; $i -lt 30; $i++) { Start-Sleep -Milliseconds 100; $out += Read-Sim $s }
        } else {
            Send-Sim $s "G21 G91 G1 X50 F600`n"
            for ($i = 0; $i -lt 50 -and $out -notmatch "ALARM:17"; $i++) { Start-Sleep -Milliseconds 100; $out += Read-Sim $s }
            Start-Sleep -Milliseconds 500; $out += Read-Sim $s
            Send-Sim $s ([string][char]0x18)
            Start-Sleep -Milliseconds 800; Read-Sim $s | Out-Null
            Invoke-Line $s '$X' | Out-Null
        }
        $at = Get-MPos (Wait-State $s "Idle" 3000)
        Invoke-GCode $s "G21 G91 G1 X5 F600"
        $moved = Get-MPos (Wait-State $s "Idle" 10000)
    } finally { Stop-Sim $s }
    $r = Read-FakeLog $log
    $err = Get-Content (Join-Path $dir "sim_stderr.txt") -Raw
    Check ($err -match "\[irq-lock\] the core thread has kept") "the stall is reported"
    Check ($err -notmatch "lock disabled") "the lock is not given up"
    if ($AtRest) {
        Check ($out -notmatch "ALARM") "no alarm at rest"
    } else {
        Check ($err -match "the core stalled during motion") "machine stopped"
        Check (@($r.Frames | Where-Object { $_.op -eq 8 }).Count -ge 1) "cancel frame sent to the controller"
        Check ($out -match "ALARM:17") "ALARM:17 raised"
        Check ($out -match "MSG:.*stalled") "user told: $(([regex]::Match($out, '\[MSG:[^\]]*stalled[^\]]*\]')).Value)"
        Check ($r.Final[0] -lt 50 * $spm[0]) "the move did not finish"
    }
    Check ([math]::Round(($moved[0] - $at[0]) * $spm[0]) -eq [math]::Round(5 * $spm[0])) "a new move works: +5 mm"
    Check ([math]::Round($moved[0] * $spm[0]) -eq $r.Final[0]) "grblHAL and controller agree (controller X=$($r.Final[0]))"
}

function Test-Dwell {
    "=== G4: real duration"
    $dir = Join-Path $OutDir "dwell"; $log = Join-Path $dir "fake.log"
    $s = Start-Sim "-f `"$log`"" $dir ($Port + 27)
    try {
        Invoke-Line $s '$X' | Out-Null
        $t = [Diagnostics.Stopwatch]::StartNew()
        Send-Sim $s "G4 P3`n"       # (not Invoke-Line: Read-Sim adds its 200 ms read timeout)
        $reply = ""
        while ($reply -notmatch "ok" -and $t.ElapsedMilliseconds -lt 8000) {
            if ($s.Stream.DataAvailable) { $n = $s.Stream.Read($s.Buffer, 0, $s.Buffer.Length); $reply += [Text.Encoding]::ASCII.GetString($s.Buffer, 0, $n) } else { Start-Sleep -Milliseconds 2 }
        }
        $ms = $t.ElapsedMilliseconds
    } finally { Stop-Sim $s }
    Check ($ms -ge 2960 -and $ms -le 3120) "G4 P3 lasted $ms ms"
}

function Test-Jogs {
    "=== jogs: short Z moves one after the other (step jogs), each new run starting while the last one ends"
    $dir = Join-Path $OutDir "jogs"; $log = Join-Path $dir "fake.log"
    $s = Start-Sim "-f `"$log`"" $dir ($Port + 11)
    try {
        $spm = Get-StepsPerMm $s
        Invoke-Line $s '$X' | Out-Null
        $gaps = @(0, 20, 40, 60, 80, 100, 130, 160, 200, 250)
        foreach ($g in $gaps) {
            Invoke-GCode $s "G21 G91 G1 Z-0.5 F600"
            Wait-State $s "Idle" | Out-Null
            Start-Sleep -Milliseconds $g
        }
        $mpos = Get-MPos (Wait-State $s "Idle")
    } finally { Stop-Sim $s }
    $r = Read-FakeLog $log
    $err = Get-Content (Join-Path $dir "sim_stderr.txt") -Raw
    $expect = -[math]::Round(0.5 * $gaps.Count * $spm[2])
    "  stats: " + (($r.Stats.GetEnumerator() | Sort-Object Name | ForEach-Object { "$($_.Name)=$($_.Value)" }) -join " ")
    Check ($r.Stats.rejected -eq 0) "no slice rejected (a new run is opened only once the controller is ready again)"
    Check ($r.Final[2] -eq $expect -and [math]::Round($mpos[2] * $spm[2]) -eq $expect) "every jog run: controller Z = grblHAL Z = $expect steps (controller: $($r.Final[2]))"
    Check ($err -notmatch "POSITION MISMATCH") "no position mismatch ($(([regex]::Match($err, 'position checks[^;\r\n]*')).Value))"
}

function Test-SdCard {
    "--- sd: emulated SD card (-d folder): `$F listing, file run, G65 macros, tc.macro on M6"
    $dir = Join-Path $OutDir "sd"; $log = Join-Path $dir "fake.log"; $sd = Join-Path $dir "SD"
    Remove-Item $sd -Recurse -Force -ErrorAction SilentlyContinue
    New-Item -ItemType Directory -Force $sd | Out-Null
    Set-Content (Join-Path $sd "prog.nc") "G21 G91`nG1 X2 F600`nM30" -Encoding ascii
    Set-Content (Join-Path $sd "P100.macro") "G91 G1 X[#7] F600`nG90`nM99" -Encoding ascii
    Set-Content (Join-Path $sd "P101.macro") "#100=[#1*2]`nG91 G1 X[#100/10] F600`nM99" -Encoding ascii
    Set-Content (Join-Path $sd "tc.macro") "G91 G1 Y1 F600`nM61 Q#<_selected_tool>`nM99" -Encoding ascii
    # M101 after a move: the move ends, then the alarm stops the macro before its second move
    Set-Content (Join-Path $sd "P102.macro") "M3 S1000`nG91 G1 X5 F600`n(print, check failed)`nM101`nG1 X5`nM99" -Encoding ascii
    $s = Start-Sim "-f `"$log`" -d `"$sd`"" $dir ($Port + 46)
    try {
        Invoke-Line $s '$X' | Out-Null
        $info = Invoke-Line $s '$I'
        $mount = Invoke-Line $s '$FM'
        $list = Invoke-Line $s '$F'; "  `$F: " + ($list -replace "\r?\n", " | ")
        Invoke-Line $s '$F=/prog.nc' | Out-Null
        Start-Sleep -Milliseconds 500
        $p1 = Get-MPos (Wait-State $s "Idle")
        Invoke-GCode $s "G65 P100 D1;G4 P0"
        $p2 = Get-MPos (Wait-State $s "Idle")
        Invoke-GCode $s "G65 P101 A5;G4 P0"
        $p3 = Get-MPos (Wait-State $s "Idle")
        Invoke-GCode $s "T2 M6;G4 P0"
        $p4 = Get-MPos (Wait-State $s "Idle")
        $tool = Invoke-Line $s '$G'
        # M101: alarm raised by a macro
        Invoke-Line $s '$C' | Out-Null
        $check = Invoke-Line $s "M101"; Start-Sleep -Milliseconds 300; $check += Read-Sim $s
        Invoke-Line $s '$C' | Out-Null; Start-Sleep -Milliseconds 500; Read-Sim $s | Out-Null
        Invoke-Line $s '$X' | Out-Null
        $p5 = Get-MPos (Wait-State $s "Idle")
        Send-Sim $s "G65 P102`n"
        $alarm = ""; for ($i = 0; $i -lt 100 -and $alarm -notmatch "ALARM:50"; $i++) { Start-Sleep -Milliseconds 100; $alarm += Read-Sim $s }
        $p6 = Get-MPos (Wait-State $s "Alarm" 10000)
        $refused = Invoke-Line $s "G91 G1 X1 F600"
        $unlock = Invoke-Line $s '$X'; $idle = Wait-State $s "Idle" 5000
        $after = Invoke-Line $s '$G'
        $desc = Invoke-Line $s '$EA'
    } finally { Stop-Sim $s }
    Check ($info -match "ATC=1") "`$I reports ATC=1 when tc.macro is on the card"
    Check ($mount -match "ok" -and $mount -notmatch "error") "`$FM (sent by gSender) is accepted: the card is always mounted"
    Check ($list -match "prog\.nc" -and $list -match "tc\.macro") "`$F lists the card's files"
    Check ($p1[0] -eq 2) "`$F=/prog.nc ran the file (X=$($p1[0]))"
    Check ($p2[0] -eq 3) "G65 P100 D1 ran P100.macro, D read as #7 (X=$($p2[0]))"
    Check ($p3[0] -eq 4) "G65 P101 A5 ran P101.macro with an expression on its argument (X=$($p3[0]))"
    Check ($p4[1] -eq 1) "T2 M6 ran tc.macro (Y=$($p4[1]))"
    Check ($tool -match "T2") "tool 2 in the spindle after the change ($(($tool -split "`n")[0].Trim()))"
    Check ($check -notmatch "ALARM") "M101 does nothing in check mode (`$C)"
    Check ($alarm -match "check failed" -and $alarm -match "ALARM:50") "M101 in a macro: message, then ALARM:50"
    Check ($p6[0] -eq $p5[0] + 5) "the move before M101 completed, the one after it did not run (X $($p5[0]) -> $($p6[0]))"
    Check ($refused -match "error:") "G-code refused while in alarm"
    Check ($unlock -match "ok" -and $idle -match "<Idle\|" -and $after -match " M5 ") "`$X clears the alarm, spindle off (M5)"
    Check ($desc -match "50.*M101") "`$EA describes ALARM:50"
}

function Test-Atc {
    "--- atc: tc.macro + P600.macro from macros\atc (rack of 3, single pocket, limiter not tripping)"
    $dir = Join-Path $OutDir "atc"; $log = Join-Path $dir "fake.log"; $sd = Join-Path $dir "SD"
    Remove-Item $sd -Recurse -Force -ErrorAction SilentlyContinue
    New-Item -ItemType Directory -Force $sd | Out-Null
    Copy-Item (Join-Path $PSScriptRoot "..\macros\atc\*.macro") $sd
    # the 3D probe (and the torque limiter wired with it) triggers below Z = -22 mm (250 steps/mm)
    $s = Start-Sim "-f `"$log`" -d `"$sd`" --rnr-in probe=2" $dir ($Port + 47) @{ GRBL2MACH_FAKE_PROBE_Z = "-5500" }
    $msgs = ""
    try {
        $spm = Get-StepsPerMm $s
        Invoke-Line $s '$X' | Out-Null
        Invoke-Line $s '$452=0' | Out-Null      # the fake probe is a Z threshold: it would trip the unload strokes
        $early = Invoke-Line $s "T1 M6"
        Invoke-Line $s '$G' | Out-Null      # clears the error, as a sender does
        $msgs += Invoke-Line $s "G65 P600"
        Invoke-GCode $s ("#<_atc_pockets>=3;#<_atc_p1_x>=10;#<_atc_p1_y>=20;#<_atc_pn_x>=30;#<_atc_pn_y>=40;" +
                         "#<_atc_entry_z>=-15;#<_atc_lock_z>=-25;#<_atc_thread_z>=-20;#<_atc_load_travel>=3;#<_atc_spin_above>=5;#<_atc_safe_z>=-2;" +
                         "#<_atc_load_spin_wait>=0;#<_atc_unload_spin_wait>=0;#<_atc_unload_dwell>=0.5;#<_atc_feed>=2000;#<_atc_check>=0;#<_atc_measure>=0;#<_atc_no_trip_pause>=1")
        $msgs += Invoke-Line $s "T2 M6"; $msgs += Invoke-Line $s "G4 P0"
        $p2 = Get-MPos (Wait-State $s "Idle"); $t2 = Invoke-Line $s '$G'
        $msgs += Invoke-Line $s "T3 M6"; $msgs += Invoke-Line $s "G4 P0"
        $p3 = Get-MPos (Wait-State $s "Idle"); $t3 = Invoke-Line $s '$G'
        # single pocket: the last pocket is ignored
        Invoke-GCode $s "M61 Q0;#<_atc_pockets>=1;#<_atc_pn_x>=99;#<_atc_pn_y>=99"   # tool 3 would have no pocket left
        $msgs += Invoke-Line $s "T1 M6"; $msgs += Invoke-Line $s "G4 P0"
        $p1 = Get-MPos (Wait-State $s "Idle"); $t1 = Invoke-Line $s '$G'
        # pocket higher than the probe: the limiter does not trip, the macro pauses
        Invoke-GCode $s "#<_atc_pockets>=2;#<_atc_pn_x>=30;#<_atc_pn_y>=40;#<_atc_thread_z>=-10"
        Send-Sim $s "T2 M6`n"
        $hold = ""; for ($i = 0; $i -lt 100 -and $hold -notmatch "did not trip"; $i++) { Start-Sleep -Milliseconds 100; $hold += Read-Sim $s }
        Wait-State $s "Hold:0|Hold:1|Hold" 10000 | Out-Null
        Send-Sim $s "~"
        $msgs += $hold + (Invoke-Line $s "G4 P0")
        $p4 = Get-MPos (Wait-State $s "Idle"); $t4 = Invoke-Line $s '$G'
        # same place, limiter off: plain move to the full travel, neither pause nor message
        Invoke-GCode $s "M61 Q0;#<_atc_limiter>=0"
        $plain = Invoke-Line $s "T1 M6"; $plain += Invoke-Line $s "G4 P0"
        Wait-State $s "Idle" | Out-Null; $t5 = Invoke-Line $s '$G'
    } finally { Stop-Sim $s }
    $r = Read-FakeLog $log
    "  messages: " + ((($msgs -split "`n") | Where-Object { $_ -match "MSG|error" } | ForEach-Object { $_.Trim() }) -join " | ")
    Check ($early -match "ATC settings loaded" -and $early -match "heights not set" -and $early -match "error") "first M6: P600.macro loaded by tc.macro, change refused while the heights are 0 ($(($early -replace '\s+', ' ').Trim()))"
    Check ($msgs -notmatch "error:") "no error during the changes"
    Check ($p2[0] -eq 20 -and $p2[1] -eq 30 -and $p2[2] -eq -2 -and $t2 -match "T2 ") "T2 loaded from pocket 2, halfway between pocket 1 and 3 (X$($p2[0]) Y$($p2[1]) Z$($p2[2]))"
    Check ($p3[0] -eq 30 -and $p3[1] -eq 40 -and $t3 -match "T3 ") "T3 loaded from the last pocket (X$($p3[0]) Y$($p3[1]))"
    Check ($p1[0] -eq 10 -and $p1[1] -eq 20 -and $t1 -match "T1 ") "single pocket: T1 at pocket 1, last pocket ignored (X$($p1[0]) Y$($p1[1]))"
    Check ($hold -match "did not trip" -and $t4 -match "T2 ") "limiter not tripped: pause with a message, change completed after cycle start"
    Check ($plain -notmatch "did not trip|PRB:|error:|ALARM" -and $t5 -match "T1 ") "limiter off: loaded without a probing move, no pause"
    Check ($msgs -match "Tool 2\.000 in the spindle") "macro messages reach the sender"
    Check ($r.Stats.rejected -eq 0 -and $r.Stats.seq_errors -eq 0) "no rejected slice, no sequence error"
}

function Test-AtcCheck {
    "--- atc: spindle checks and tool length on the toolsetter (G59.3), failed checks raise ALARM:50 (M101)"
    $dir = Join-Path $OutDir "atc_check"; $log = Join-Path $dir "fake.log"; $sd = Join-Path $dir "SD"
    Remove-Item $sd -Recurse -Force -ErrorAction SilentlyContinue
    New-Item -ItemType Directory -Force $sd | Out-Null
    Copy-Item (Join-Path $PSScriptRoot "..\macros\atc\*.macro") $sd
    # toolsetter (IN5) touches at Z -40 mm whatever is in the spindle: the checks are steered by the
    # heights given to the macro. The 3D probe (limiter) at Z -60 mm never trips.
    $fakeEnv = @{ GRBL2MACH_FAKE_PROBE_Z = "-15000"; GRBL2MACH_FAKE_PROBE_PIN = "2"; GRBL2MACH_FAKE_TOOLSETTER = "5,-10000" }
    $s = Start-Sim "-f `"$log`" -d `"$sd`" --rnr-in probe=2" $dir ($Port + 48) $fakeEnv
    $base = "#<_atc_pockets>=2;#<_atc_p1_x>=10;#<_atc_p1_y>=20;#<_atc_pn_x>=30;#<_atc_pn_y>=40;" +
            "#<_atc_entry_z>=-15;#<_atc_lock_z>=-25;#<_atc_thread_z>=-20;#<_atc_load_travel>=3;#<_atc_spin_above>=5;#<_atc_safe_z>=-2;" +
            "#<_atc_load_spin_wait>=0;#<_atc_unload_spin_wait>=0;#<_atc_feed>=2000;#<_atc_no_trip_pause>=0;" +
            "#<_atc_load_retries>=0;#<_atc_unload_retries>=0;#<_atc_check>=1;#<_atc_measure>=1;#<_atc_length_tol>=0.5;#<_atc_seek_feed>=2000;#<_atc_set_feed>=200"
    # sends a tool change that must end in ALARM:50, returns its messages, then reset and unlock
    $alarm = {
        param($line)
        Send-Sim $s "$line`n"
        $out = ""; for ($i = 0; $i -lt 200 -and $out -notmatch "ALARM:"; $i++) { Start-Sleep -Milliseconds 100; $out += Read-Sim $s }
        Wait-State $s "Alarm" 5000 | Out-Null
        Send-Sim $s ([string][char]0x18); Start-Sleep -Milliseconds 500; $out += Read-Sim $s
        Invoke-Line $s '$X' | Out-Null
        $out
    }
    $msgs = ""
    try {
        Invoke-Line $s '$X' | Out-Null
        Invoke-GCode $s '$452=0;$450=5;G10 L2 P9 X50 Y50 Z0'
        Invoke-GCode $s "G65 P600;$base"
        # tool 1 loaded: spindle empty before (bare nose at -40), tool found 10 mm below the nut face (-50)
        Invoke-GCode $s "#<_atc_empty_z>=-40;#<_atc_nut_z>=-50"
        $msgs += Invoke-Line $s "T1 M6"; $msgs += Invoke-Line $s "G4 P0"
        $ok1 = Invoke-Line $s '$G'; $len1 = Invoke-Line $s "(print, last length #1611)"
        # same tool measured 2 mm longer: slipped cutter or badly screwed nut
        Invoke-GCode $s "M61 Q0;#<_atc_nut_z>=-52"
        $slip = & $alarm "T1 M6"
        $slipTool = Invoke-Line $s '$G'
        # tool 1 in the spindle, change to 2: the sensor touches 10 mm above the bare nose
        Invoke-GCode $s "G65 P600;$base;#<_atc_empty_z>=-50;#<_atc_nut_z>=-50;M61 Q1"
        $still = & $alarm "T2 M6"
        $stillTool = Invoke-Line $s '$G'
        # bare nose expected at -30: the sensor (at -40) never answers
        Invoke-GCode $s "G65 P600;$base;#<_atc_empty_z>=-30;#<_atc_nut_z>=-20;M61 Q1"
        $dead = & $alarm "T2 M6"
        # tool 2 not taken: the sensor touches at the height of the bare nut
        Invoke-GCode $s "G65 P600;$base;#<_atc_empty_z>=-40;#<_atc_nut_z>=-40.5;M61 Q0"
        $none = & $alarm "T2 M6"
        $noneTool = Invoke-Line $s '$G'
        # Z travel shorter than the sensor height (30 mm, sensor at -40), nut face far below it:
        # the checks stop at the lowest Z instead of failing on the soft limit; the spindle-empty
        # check passes, the load check sees no tool
        Invoke-GCode $s '$132=30'
        Invoke-GCode $s "G65 P600;$base;#<_atc_empty_z>=0;#<_atc_nut_z>=-5000;M61 Q0"
        $low = & $alarm "T1 M6"
        Invoke-GCode $s '$132=200'
    } finally { Stop-Sim $s }
    $r = Read-FakeLog $log
    "  messages: " + ((($msgs -split "`n") | Where-Object { $_ -match "MSG|error" } | ForEach-Object { $_.Trim() }) -join " | ")
    Check ($msgs -notmatch "error:|ALARM" -and $ok1 -match " T1 " -and $msgs -match "length 10\.000") "tool 1 loaded: spindle empty before, tool found and measured 10 mm below its nut"
    Check ($ok1 -match "G43\.1") "length offset active (G43.1)"
    Check ($len1 -match "last length 10\.000") "length remembered in #1611 ($(([regex]::Match($len1, 'last length [-0-9.]+')).Value))"
    Check ($slip -match "measures 12\.000, 10\.000 last time" -and $slip -match "ALARM:50") "tool 2 mm longer than last time: ALARM:50"
    Check ($still -match "still in the spindle" -and $still -match "ALARM:50") "tool still in the spindle after unload: ALARM:50 before going to the rack"
    Check ($stillTool -match " T1 ") "tool number unchanged after that alarm (T1)"
    Check ($dead -match "no answer from the tool length sensor" -and $dead -match "ALARM:50") "sensor not answering: ALARM:50"
    Check ($none -match "no tool in the spindle after loading tool 2" -and $none -match "ALARM:50") "tool not taken: ALARM:50"
    Check ($noneTool -match " T0 ") "tool number 0 after a failed load"
    Check ($low -notmatch "error:" -and $low -notmatch "still in the spindle" -and $low -match "no tool in the spindle after loading tool 1") "sensor below the Z travel: checks bounded by `$132 (no soft limit error), nothing reached: no tool"
    Check ($r.Stats.rejected -eq 0 -and $r.Stats.seq_errors -eq 0) "no rejected slice, no sequence error"
}

function Test-AtcHardLimits {
    "--- atc: homed machine with hard limits (`$21=1): soft limits end `$27 above the travel, the checks must stop there"
    $dir = Join-Path $OutDir "atc_limits"; $log = Join-Path $dir "fake.log"; $sd = Join-Path $dir "SD"
    Remove-Item $sd -Recurse -Force -ErrorAction SilentlyContinue
    New-Item -ItemType Directory -Force $sd | Out-Null
    Copy-Item (Join-Path $PSScriptRoot "..\macros\atc\*.macro") $sd
    # toolsetter below the Z travel (never reached), 3D probe (limiter) lower still
    $fakeEnv = @{ GRBL2MACH_FAKE_HOME = "2000,1500,1000,99999999"; GRBL2MACH_FAKE_PROBE_Z = "-15000"; GRBL2MACH_FAKE_PROBE_PIN = "2"; GRBL2MACH_FAKE_TOOLSETTER = "5,-10000" }
    $s = Start-Sim "-f `"$log`" -d `"$sd`" --rnr-in xhome=3low,yhome=3low,zhome=3low,probe=2" $dir ($Port + 50) $fakeEnv
    try {
        foreach ($l in '$22=9', '$23=0', '$44=4', '$45=1', '$46=2', '$24=50', '$25=600', '$27=1', '$20=1', '$21=1', '$40=1',
                       '$130=200', '$131=200', '$132=30', '$452=0', '$450=5') { Invoke-Line $s $l | Out-Null }
        $homing = Invoke-Line $s '$H'; $homed = Wait-State $s "Idle" 60000
        Invoke-Line $s '$J=G21 G91 Z-500 F3000' | Out-Null; Start-Sleep -Milliseconds 300
        $low = Get-MPos (Wait-State $s "Idle" 30000)
        Invoke-GCode $s "G21 G90 G53 G0 Z-2;G10 L2 P9 X-50 Y-50 Z0"
        Invoke-GCode $s ("G65 P600;#<_atc_pockets>=1;#<_atc_p1_x>=-10;#<_atc_p1_y>=-20;" +
                         "#<_atc_entry_z>=-15;#<_atc_lock_z>=-25;#<_atc_thread_z>=-20;#<_atc_load_travel>=3;#<_atc_spin_above>=5;#<_atc_safe_z>=0;" +
                         "#<_atc_load_spin_wait>=0;#<_atc_feed>=2000;#<_atc_no_trip_pause>=0;" +
                         "#<_atc_load_retries>=0;#<_atc_check>=1;#<_atc_measure>=1;#<_atc_seek_feed>=2000;#<_atc_empty_z>=0;#<_atc_nut_z>=-5000;M61 Q0")
        Send-Sim $s "T1 M6`n"
        $out = ""; for ($i = 0; $i -lt 300 -and $out -notmatch "ALARM:|error:"; $i++) { Start-Sleep -Milliseconds 100; $out += Read-Sim $s }
    } finally { Stop-Sim $s }
    Check ($homing -match "(?m)^ok" -and $homed -match "Idle") "homed with hard limits on"
    Check ([math]::Abs($low[2] + 29) -lt 0.01) "jog down clipped `$27 above the travel (Z $($low[2]), expected -29)"
    Check ($out -match "no tool in the spindle after loading tool 1" -and $out -match "ALARM:50") "checks stay inside the soft limits: spindle-empty check passed, then no tool: ALARM:50 ($(($out -replace '\s+', ' ').Trim()))"
}

function Test-AtcMeasure {
    "--- atc: G65 P602 measures a tool fitted by hand"
    $dir = Join-Path $OutDir "atc_measure"; $log = Join-Path $dir "fake.log"; $sd = Join-Path $dir "SD"
    Remove-Item $sd -Recurse -Force -ErrorAction SilentlyContinue
    New-Item -ItemType Directory -Force $sd | Out-Null
    Copy-Item (Join-Path $PSScriptRoot "..\macros\atc\*.macro") $sd
    $fakeEnv = @{ GRBL2MACH_FAKE_PROBE_Z = "-15000"; GRBL2MACH_FAKE_PROBE_PIN = "2"; GRBL2MACH_FAKE_TOOLSETTER = "5,-10000" }
    $s = Start-Sim "-f `"$log`" -d `"$sd`" --rnr-in probe=2" $dir ($Port + 52) $fakeEnv
    try {
        Invoke-Line $s '$X' | Out-Null
        Invoke-GCode $s '$452=0;$450=5;G10 L2 P1 X3 Y4 Z-5;G10 L2 P9 X10 Y10 Z0'
        Invoke-GCode $s "G65 P600;#<_atc_nut_z>=-50;#<_atc_safe_z>=-2;#<_atc_measure_start_z>=-30;#<_atc_seek_feed>=2000;#<_atc_set_feed>=200;G91"
        $one = Invoke-Line $s "G65 P602"; $one += Invoke-Line $s "G4 P0"
        $at = Get-MPos (Wait-State $s "Idle"); $g1 = Invoke-Line $s '$G'; $tlo = Invoke-Line $s '$#'
        Invoke-GCode $s "M61 Q1"
        $two = Invoke-Line $s "G65 P602"; $two += Invoke-Line $s "G4 P0"; Wait-State $s "Idle" | Out-Null; $g2 = Invoke-Line $s '$G'
        # the sensor is never reached
        Invoke-GCode $s "#<_atc_nut_z>=-35"
        Send-Sim $s "G65 P602`n"
        $none = ""; for ($i = 0; $i -lt 100 -and $none -notmatch "ALARM:|error:"; $i++) { Start-Sleep -Milliseconds 100; $none += Read-Sim $s }
    } finally { Stop-Sim $s }
    Check ($one -match "measured: length 10\.000" -and $one -notmatch "error:" -and $tlo -match "TLO:0\.000,0\.000,10\.000") "tool fitted by hand: length 10 mm measured and applied, work offset ignored"
    Check ($g1 -match " T99 " -and $g1 -match "G43\.1" -and $g1 -match " G91 ") "T0 becomes T99 (no pocket), G43.1 on, G91 restored"
    Check ($at[0] -eq 10 -and $at[1] -eq 10 -and $at[2] -eq -2) "ends at the safe Z above the sensor (X$($at[0]) Y$($at[1]) Z$($at[2]))"
    Check ($two -match "Tool 1\.000 measured: length 10\.000" -and $g2 -match " T1 ") "known tool measured again: same length, number kept"
    Check ($none -match "touched nothing" -and $none -match "ALARM:50") "no contact: message, then ALARM:50"
}

function Test-AtcRetry {
    "--- atc: retries: tool not taken (2 retries, then success on the second attempt), tool still in the spindle (1 retry)"
    $dir = Join-Path $OutDir "atc_retry"; $log = Join-Path $dir "fake.log"; $sd = Join-Path $dir "SD"
    Remove-Item $sd -Recurse -Force -ErrorAction SilentlyContinue
    New-Item -ItemType Directory -Force $sd | Out-Null
    Copy-Item (Join-Path $PSScriptRoot "..\macros\atc\*.macro") $sd
    # The fake tool never changes: with _t_fix set, the retry message is followed by a lower nut
    # reference (the tool is then found, 10 mm long)
    $tc = Join-Path $sd "tc.macro"; $text = [IO.File]::ReadAllText($tc)
    $text = [regex]::Replace($text, "(\(print, Tool #<new> not taken[^\r\n]*)", "`$1`n#<_atc_nut_z> = [#<_atc_nut_z> - #<_t_fix>]")
    [IO.File]::WriteAllText($tc, $text)
    $fakeEnv = @{ GRBL2MACH_FAKE_PROBE_Z = "-15000"; GRBL2MACH_FAKE_PROBE_PIN = "2"; GRBL2MACH_FAKE_TOOLSETTER = "5,-10000" }
    $s = Start-Sim "-f `"$log`" -d `"$sd`" --rnr-in probe=2" $dir ($Port + 53) $fakeEnv
    $run = {
        param($line)
        Send-Sim $s "$line`n"
        $out = ""; for ($i = 0; $i -lt 400 -and $out -notmatch "ALARM:|error:|in the spindle\]"; $i++) { Start-Sleep -Milliseconds 100; $out += Read-Sim $s }
        if ($out -match "ALARM:") { Send-Sim $s ([string][char]0x18); Start-Sleep -Milliseconds 500; Read-Sim $s | Out-Null; Invoke-Line $s '$X' | Out-Null }
        else { Wait-State $s "Idle" | Out-Null }
        $out
    }
    try {
        Invoke-Line $s '$X' | Out-Null
        Invoke-GCode $s '$452=0;$450=5;$675=1;G10 L2 P9 X5 Y5 Z0'
        Invoke-GCode $s ("G65 P600;#<_atc_pockets>=1;#<_atc_p1_x>=2;#<_atc_p1_y>=2;#<_atc_entry_z>=-25;#<_atc_lock_z>=-27;#<_atc_thread_z>=-25;" +
                         "#<_atc_load_travel>=1;#<_atc_spin_above>=1;#<_atc_safe_z>=-20;#<_atc_measure_start_z>=-30;#<_atc_load_spin_wait>=0;#<_atc_unload_spin_wait>=0;" +
                         "#<_atc_feed>=2000;#<_atc_seek_feed>=2000;#<_atc_set_feed>=400;#<_atc_check>=1;#<_atc_measure>=1;#<_atc_no_trip_pause>=0;#<_atc_empty_z>=-40;#<_atc_nut_z>=-40.5;#<_t_fix>=0")
        $default = Invoke-Line $s "(print, retries #<_atc_load_retries> #<_atc_unload_retries>)"
        $never = & $run "T1 M6"; $neverTool = Invoke-Line $s '$G'
        Invoke-GCode $s "#<_t_fix>=9.5"
        $second = & $run "T1 M6"; $secondTool = Invoke-Line $s '$G'
        Invoke-GCode $s "#<_atc_empty_z>=-50;#<_atc_unload_retries>=1"
        $stuck = & $run "T0 M6"; $stuckTool = Invoke-Line $s '$G'
        Invoke-GCode $s "#<_atc_unload_retries>=0"
        $stuck0 = & $run "T0 M6"
        # sensor expected right at the bare nose: spindle empty. T0 then T1: one check only,
        # unless the machine has moved in between
        Invoke-GCode $s "#<_atc_empty_z>=-40;M61 Q1"
        $drop = & $run "T0 M6"
        $next = & $run "T1 M6"
        Invoke-GCode $s "M61 Q1"
        $drop2 = & $run "T0 M6"
        Invoke-GCode $s "G91 G0 X1;G90"
        $moved = & $run "T1 M6"
        # limiter switch never trips, pause asked: retries as before when no tool is found; a tool
        # found at the sensor is checked by the operator, then measured again
        Invoke-GCode $s "#<_atc_no_trip_pause>=1;#<_t_fix>=0;#<_atc_nut_z>=-40.5;#<_atc_load_retries>=1;M61 Q0"
        $noNut = & $run "T1 M6"
        Invoke-GCode $s "#<_atc_nut_z>=-50;M61 Q0"
        Send-Sim $s "T1 M6`n"
        $loose = ""; for ($i = 0; $i -lt 300 -and $loose -notmatch "may not be tight|ALARM:|error:"; $i++) { Start-Sleep -Milliseconds 100; $loose += Read-Sim $s }
        $held = Wait-State $s "Hold:0|Hold:1|Hold" 10000
        Send-Sim $s "~"
        for ($i = 0; $i -lt 200 -and $loose -notmatch "in the spindle\]|ALARM:|error:"; $i++) { Start-Sleep -Milliseconds 100; $loose += Read-Sim $s }
        Wait-State $s "Idle" | Out-Null; $looseTool = Invoke-Line $s '$G'
    } finally { Stop-Sim $s }
    $count = { param($t, $w) [regex]::Matches($t, $w).Count }
    Check ($default -match "retries 2\.000 0\.000") "defaults: 2 retries for loading, 0 for unloading"
    Check ((& $count $never "not taken") -eq 2 -and (& $count $never "screwed to the full travel") -eq 3 -and $never -match "no tool in the spindle after loading tool 1" -and $never -match "ALARM:50" -and $neverTool -match " T0 ") "never taken: 3 attempts, then ALARM:50, tool 0"
    Check ((& $count $second "not taken") -eq 1 -and $second -match "measured: length 10\.000" -and $second -notmatch "ALARM|error:" -and $secondTool -match " T1 ") "taken on the second attempt: measured, change completed"
    Check ((& $count $stuck "unloading it again") -eq 1 -and $stuck -match "still in the spindle, sensor" -and $stuck -match "ALARM:50" -and $stuckTool -match " T1 ") "tool stuck, 1 retry: unloaded twice, then ALARM:50, tool number kept"
    # touches reported by the change: spindle empty check 1, tool measure 2
    Check ((& $count $drop "PRB:[^\]]*:1\]") -eq 1 -and (& $count $next "PRB:[^\]]*:1\]") -eq 2 -and $next -match "measured") "T0 then T1: spindle not checked a second time"
    Check ((& $count $moved "PRB:[^\]]*:1\]") -eq 3 -and $moved -match "measured") "machine moved after T0: checked again before loading"
    Check ((& $count $noNut "not taken") -eq 1 -and $noNut -notmatch "may not be tight" -and $noNut -match "ALARM:50") "switch not tripped, no tool at the sensor: loaded again, no pause"
    Check ($held -match "Hold" -and (& $count $loose "measured: length 10\.000") -eq 2 -and $loose -notmatch "ALARM:|error:" -and $looseTool -match " T1 .*G43\.1|G43\.1.* T1 ") "switch not tripped, tool at the sensor: pause, measured again after cycle start"
    Check ((& $count $stuck0 "unloading it again") -eq 0 -and $stuck0 -match "ALARM:50") "0 retry: ALARM:50 at once"
}

function Test-MacroLoops {
    "--- sd: loops in macros, LF and CRLF line ends"
    $dir = Join-Path $OutDir "loops"; $sd = Join-Path $dir "SD"
    New-Item -ItemType Directory -Force $sd | Out-Null
    $macro = "#<n> = 0`no1 while [#<n> LT 3]`n  #<n> = [#<n> + 1]`n  G65 P211`n  (print, pass #<n>)`no1 endwhile`n(print, loop end)`nM99`n"
    [IO.File]::WriteAllText((Join-Path $sd "P210.macro"), $macro)
    [IO.File]::WriteAllText((Join-Path $sd "P212.macro"), $macro.Replace("`n", "`r`n"))
    [IO.File]::WriteAllText((Join-Path $sd "P211.macro"), "(print, inner)`nM99`n")
    $s = Start-Sim "-f `"$(Join-Path $dir 'fake.log')`" -d `"$sd`"" $dir ($Port + 54)
    try {
        Invoke-Line $s '$X' | Out-Null
        $lf = Invoke-Line $s "G65 P210"; Start-Sleep -Milliseconds 300; $lf += Read-Sim $s
        $crlf = Invoke-Line $s "G65 P212"; Start-Sleep -Milliseconds 300; $crlf += Read-Sim $s
    } finally { Stop-Sim $s }
    foreach ($t in @(@("LF", $lf), @("CRLF", $crlf))) {
        Check ([regex]::Matches($t[1], "pass \d").Count -eq 3 -and [regex]::Matches($t[1], "inner").Count -eq 3 -and $t[1] -match "loop end" -and $t[1] -notmatch "error") "while loop with a nested macro run 3 times ($($t[0]))"
    }
}

if ($Scenario -in "motion", "all") { Test-Motion }
if ($Scenario -in "watchdog", "all") { Test-Watchdog }
if ($Scenario -in "reset", "all") { Test-Reset }
if ($Scenario -in "estop", "all") { Test-EStop $false; Test-EStop $true; Test-EStopAtStart }
if ($Scenario -in "outputs", "all") { Test-Outputs; Test-SpindleDirection; Test-AuxOutputs; Test-PwmRange }
if ($Scenario -in "pins", "all") { Test-Pins }
if ($Scenario -in "home", "all") { Test-Home; Test-HardLimits; Test-TravelChange }
if ($Scenario -in "probe", "all") { Test-Probe; Test-TwoProbes; Test-ProbeSwitchSpindle; Test-ProbeAfterMove }
if ($Scenario -in "mach3", "all") { Test-Mach3 }
if ($Scenario -in "pace", "all") { Test-Pace }
if ($Scenario -in "jogs", "all") { Test-Jogs }
if ($Scenario -in "unplug", "all") { Test-Unplug $false; Test-Unplug $true; Test-UnplugIdle; Test-UnplugSoftReset }
if ($Scenario -in "client", "all") { Test-ClientLost $false; Test-ClientLost $true; Test-ClientLostIdle; Test-CtrlC }
if ($Scenario -in "stop", "all") { Test-StopCommand; Test-InputFull }
if ($Scenario -in "jog", "all") { Test-JogCancel }
if ($Scenario -in "lead", "all") { Test-LeadOption }
if ($Scenario -in "stall", "all") { Test-CoreStall $false; Test-CoreStall $true }
if ($Scenario -in "dwell", "all") { Test-Dwell }
if ($Scenario -in "sync", "all") { Test-Sync }
if ($Scenario -in "sd", "all") { Test-SdCard; Test-MacroLoops }
if ($Scenario -in "atc", "all") { Test-Atc; Test-AtcCheck; Test-AtcHardLimits; Test-AtcMeasure; Test-AtcRetry }
if ($Scenario -eq "long") { Test-Long }     # 6 minutes: not part of "all"

if ($script:failures -eq 0) { "RESULT: PASS"; exit 0 } else { "RESULT: FAIL ($script:failures)"; exit 1 }
