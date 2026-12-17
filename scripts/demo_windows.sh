#!/usr/bin/env bash
# Place the Gazebo and RViz windows for recording, without the mouse (WSL2 + WSLg only:
# the windows are Windows windows, moved with the Win32 API through powershell.exe).
# Usage: ./scripts/demo_windows.sh [side|gazebo|rviz]; waits up to 60 s for the windows
#   side    Gazebo on the left, RViz next to it on the right (default)
#   gazebo  Gazebo over the whole screen, RViz minimised behind it
#   rviz    RViz over the whole screen
set -euo pipefail
LAYOUT="${1:-side}"
case "$LAYOUT" in side|gazebo|rviz) ;; *) echo "Unknown layout $LAYOUT"; exit 2 ;; esac
command -v powershell.exe > /dev/null || { echo "powershell.exe not found (not WSL?)"; exit 1; }

WIN_TEMP="$(wslpath "$(powershell.exe -NoProfile -Command '[IO.Path]::GetTempPath()' \
    | tr -d '\r')")"
SCRIPT="$WIN_TEMP/uav_demo_windows.ps1"
cat > "$SCRIPT" <<'POWERSHELL'
param([string]$Layout)
Add-Type @"
using System; using System.Text; using System.Runtime.InteropServices;
public class DemoWindows {
  public delegate bool EnumProc(IntPtr h, IntPtr l);
  [DllImport("user32.dll")] public static extern bool EnumWindows(EnumProc p, IntPtr l);
  [DllImport("user32.dll")] public static extern int GetWindowText(IntPtr h, StringBuilder s, int n);
  [DllImport("user32.dll")] public static extern bool IsWindowVisible(IntPtr h);
  [DllImport("user32.dll")] public static extern bool ShowWindow(IntPtr h, int c);
  [DllImport("user32.dll")] public static extern bool MoveWindow(IntPtr h, int x, int y, int w, int ht, bool r);
  [DllImport("user32.dll")] public static extern bool SetWindowPos(IntPtr h, IntPtr after, int x, int y, int w, int ht, uint flags);
  [StructLayout(LayoutKind.Sequential)] public struct Rect { public int L, T, R, B; }
  [DllImport("user32.dll")] public static extern bool GetWindowRect(IntPtr h, out Rect r);
  [DllImport("user32.dll")] public static extern bool SetProcessDPIAware();
  public static IntPtr Find(string part) { IntPtr found = IntPtr.Zero;
    EnumWindows((h, l) => { if (!IsWindowVisible(h)) return true; var sb = new StringBuilder(512);
      GetWindowText(h, sb, 512); var t = sb.ToString();
      if (t.Contains(part) && t.Contains("(Ubuntu")) { found = h; return false; } return true; }, IntPtr.Zero);
    return found; }
}
"@
# Physical pixels everywhere (the screen may be scaled, e.g. 125 %).
[DemoWindows]::SetProcessDPIAware() | Out-Null
Add-Type -AssemblyName System.Windows.Forms
$area = [System.Windows.Forms.Screen]::PrimaryScreen.WorkingArea
$deadline = (Get-Date).AddSeconds(60)
do {
  $gazebo = [DemoWindows]::Find("Gazebo Sim")
  $rviz = [DemoWindows]::Find("RViz")
  $ready = ($Layout -eq 'rviz' -or $gazebo -ne [IntPtr]::Zero) -and
           ($Layout -eq 'gazebo' -or $rviz -ne [IntPtr]::Zero)
  if (-not $ready) { Start-Sleep -Milliseconds 500 }
} until ($ready -or (Get-Date) -gt $deadline)
# Keeps the size of the window (set in its own config: WSLg crops a window resized from
# Windows) and moves its visible corner to ($x, top); $margin is the invisible WSLg border.
$margin = 32
$rect = New-Object DemoWindows+Rect
function Raise($h) {
  # To the top of the window stack without taking the keyboard focus: topmost, then normal
  # (flags: no move, no size, no activation). WSLg does not draw covered windows.
  foreach ($order in -1, -2) {
    [DemoWindows]::SetWindowPos($h, [IntPtr]$order, 0, 0, 0, 0, 0x13) | Out-Null
  }
}
function Place($h, $x) {
  if ($h -eq [IntPtr]::Zero) { return }
  [DemoWindows]::ShowWindow($h, 9) | Out-Null          # SW_RESTORE (leave maximised state)
  # WSLg applies a move late or drops it while the window is busy drawing: repeat until it fits.
  for ($try = 0; $try -lt 15; $try++) {
    # 0x15: no size, no z-order, no activation
    [DemoWindows]::SetWindowPos($h, [IntPtr]::Zero, $x - $margin, $area.Y - $margin, 0, 0, 0x15) | Out-Null
    Start-Sleep -Milliseconds 700
    [DemoWindows]::GetWindowRect($h, [ref]$rect) | Out-Null
    if ([Math]::Abs($rect.L + $margin - $x) -lt 10) { break }
  }
  Raise $h
  "window x " + ($rect.L + $margin) + ".." + ($rect.R - $margin) + ", y " + ($rect.T + $margin) + ".." + ($rect.B - $margin)
}
function Maximise($h) {
  if ($h -eq [IntPtr]::Zero) { return }
  [DemoWindows]::ShowWindow($h, 3) | Out-Null
  Raise $h
}
switch ($Layout) {
  'side'   { Place $gazebo $area.X
             if ($gazebo -ne [IntPtr]::Zero) {
               [DemoWindows]::GetWindowRect($gazebo, [ref]$rect) | Out-Null
               Place $rviz ($rect.R - $margin)
             } else { Place $rviz $area.X } }
  'gazebo' { if ($rviz -ne [IntPtr]::Zero) { [DemoWindows]::ShowWindow($rviz, 6) | Out-Null }
             Maximise $gazebo }
  'rviz'   { Maximise $rviz }
}
"gazebo=" + ($gazebo -ne [IntPtr]::Zero) + " rviz=" + ($rviz -ne [IntPtr]::Zero)
POWERSHELL
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "$(wslpath -w "$SCRIPT")" "$LAYOUT" \
    | tr -d '\r'
