# gui_client.ps1 - helpers shared by the tests of the GRBL2MACH window (dot-source it after sim_client.ps1)
#
# The window is driven through its controls (ids: see gui_win.c and the gui_*.c pages). The test
# defines $OutDir (screenshots) and $Port.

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
  [DllImport("user32.dll")] public static extern bool IsIconic(IntPtr h);
  [DllImport("user32.dll")] public static extern bool ShowWindow(IntPtr h, int cmd);
  [DllImport("user32.dll")] public static extern bool SetProcessDPIAware();
  [DllImport("user32.dll")] public static extern bool PrintWindow(IntPtr h, IntPtr dc, uint f);
  [DllImport("user32.dll")] public static extern bool GetWindowRect(IntPtr h, out R r);
  public struct R { public int l, t, r, b; }
}
"@
[W]::SetProcessDPIAware() | Out-Null     # whole window in the screenshots
$script:failures = 0
function Check([bool]$cond, [string]$what) { if ($cond) { "  ok   : $what" } else { "  FAIL : $what"; $script:failures++ } }
function Get-Window([uint32]$NotPid = 0) {
    for ($i = 0; $i -lt 150; $i++) {
        $h = [W]::FindWindowA("GRBL2MACH.Window", [NullString]::Value); $p = [uint32]0
        if ($h -ne [IntPtr]::Zero) { [W]::GetWindowThreadProcessId($h, [ref]$p) | Out-Null; if ($p -ne $NotPid) { return @{ H = $h; Pid = $p } } }
        Start-Sleep -Milliseconds 100
    }
    throw "No GRBL2MACH window"
}
# The user may minimize the window meanwhile: its buttons then have no size and miss the clicks
function Restore-Window($w) { if ([W]::IsIconic($w.H)) { [W]::ShowWindow($w.H, 4) | Out-Null; Start-Sleep -Milliseconds 300 } }
function Click($w, [int]$id) { Restore-Window $w; [W]::PostMessageA([W]::GetDlgItem($w.H, $id), 0xF5, [IntPtr]::Zero, [IntPtr]::Zero) | Out-Null; Start-Sleep -Milliseconds 400 }
function Answer-Ok {   # OK in the question box
    for ($i = 0; $i -lt 50; $i++) {
        $d = [W]::FindWindowA("#32770", "GRBL2MACH")
        if ($d -ne [IntPtr]::Zero) { [W]::PostMessageA($d, 0x111, [IntPtr]1, [IntPtr]::Zero) | Out-Null; return $true }
        Start-Sleep -Milliseconds 100
    }
    return $false
}
function Save-Shot($w, [string]$name) {
    Restore-Window $w
    $r = New-Object W+R; [W]::GetWindowRect($w.H, [ref]$r) | Out-Null
    $bmp = New-Object Drawing.Bitmap ($r.r - $r.l), ($r.b - $r.t); $g = [Drawing.Graphics]::FromImage($bmp); $dc = $g.GetHdc()
    [W]::PrintWindow($w.H, $dc, 2) | Out-Null; $g.ReleaseHdc($dc); $bmp.Save((Join-Path $OutDir "$name.png")); $g.Dispose(); $bmp.Dispose()
}
function Connect-Bridge { for ($i = 0; $i -lt 100; $i++) { try { $c = Connect-Sim $null $Port; Start-Sleep -Milliseconds 500; Read-Sim $c | Out-Null; return $c } catch { Start-Sleep -Milliseconds 100 } }; throw "Bridge not reachable" }
function Move-To($s, [string]$xyz) { Invoke-GCode $s "G21 G90;G53 G0 $xyz;G4 P0"; Wait-State $s "Idle" 60000 | Out-Null; Start-Sleep -Milliseconds 400 }
