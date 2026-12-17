#!/usr/bin/env bash
# Open the Gazebo window on the GPU when the GPU driver works, otherwise on the CPU.
# Usage: ./scripts/gui_window.sh GUI_CONFIG [auto|gpu|software]   (called by start_sim.sh)
#   auto      check the GPU driver first; the window uses the GPU only if the check passes
#   gpu       skip the check and try the GPU
#   software  software OpenGL (the CPU)
# If the GPU window crashes, it is opened again with software OpenGL.
# WSL2: Mesa 25 silently renders on the CPU (llvmpipe) unless GALLIUM_DRIVER=d3d12 is set,
# so the GPU is requested explicitly. Native Linux: the default driver.
set -uo pipefail
CONFIG="${1:?GUI config required}"
MODE="${2:-auto}"
GPU_ENV=(LIBGL_ALWAYS_SOFTWARE=0)
if grep -qi microsoft /proc/version; then
    GPU_ENV+=(GALLIUM_DRIVER=d3d12)
fi

gpu_works() {
    local device status
    if ! command -v glxinfo > /dev/null || ! command -v glxgears > /dev/null; then
        echo "GPU check: glxinfo/glxgears not found (package mesa-utils)"
        return 1
    fi
    device="$(env "${GPU_ENV[@]}" timeout 20 glxinfo -B 2>/dev/null | sed -n 's/^ *Device: //p')"
    if [ -z "$device" ] || [[ "$device" == *llvmpipe* ]]; then
        echo "GPU check: no GPU renderer (${device:-none})"
        return 1
    fi
    # The simplest OpenGL program: it must still be running when timeout stops it (124).
    (ulimit -c 0; env "${GPU_ENV[@]}" timeout 4 glxgears > /dev/null 2>&1)
    status=$?
    if [ "$status" -ne 124 ]; then
        echo "GPU check: glxgears crashes on $device (exit code $status)"
        return 1
    fi
    echo "GPU check: $device works"
}

if [ "$MODE" = auto ]; then
    if gpu_works; then MODE=gpu; else MODE=software; fi
fi
if [ "$MODE" = gpu ]; then
    echo "Gazebo window rendering: GPU (${GPU_ENV[*]})"
    env "${GPU_ENV[@]}" gz sim -v4 -g --gui-config "$CONFIG"
    status=$?
    # 0: closed by the user; 130, 143: stopped (Ctrl+C, stop_sim.sh)
    case "$status" in 0|130|143) exit 0 ;; esac
    echo "The GPU window has crashed (exit code $status), opening it on the CPU"
fi
echo "Gazebo window rendering: software (CPU)"
LIBGL_ALWAYS_SOFTWARE=1 gz sim -v4 -g --gui-config "$CONFIG"
