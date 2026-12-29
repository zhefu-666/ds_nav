#!/usr/bin/env bash
set -euo pipefail
# Launch Gazebo Fortress 3D GUI forced onto NVIDIA discrete GPU (RTX 4070) to avoid CPU llvmpipe lag.
export DISPLAY="${DISPLAY:-:0}"
if [[ -z "${XAUTHORITY:-}" && -f /run/user/1000/gdm/Xauthority ]]; then
  export XAUTHORITY=/run/user/1000/gdm/Xauthority
fi
if [[ -f /usr/share/glvnd/egl_vendor.d/10_nvidia.json ]]; then
  export __NV_PRIME_RENDER_OFFLOAD=1
  export __GLX_VENDOR_LIBRARY_NAME=nvidia
  export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
fi
export IGN_IP="${IGN_IP:-127.0.0.1}"
export GZ_IP="${GZ_IP:-127.0.0.1}"
export DBUS_SESSION_BUS_ADDRESS="${DBUS_SESSION_BUS_ADDRESS:-unix:path=/run/user/1000/bus}"

PART="${1:-}"
if [[ -z "$PART" ]]; then
  GZ_PID=$(pgrep -f "ign gazebo -r -s" | head -n 1 || true)
  if [[ -n "$GZ_PID" ]]; then
    PART=$(tr '\0' '\n' < "/proc/$GZ_PID/environ" 2>/dev/null | grep '^IGN_PARTITION=' | cut -d= -f2 || true)
  fi
fi
if [[ -n "$PART" ]]; then
  export IGN_PARTITION="$PART"
  export GZ_PARTITION="$PART"
  echo "[gazebo_gui_gpu] Attaching to IGN_PARTITION=$IGN_PARTITION on NVIDIA GPU..."
else
  echo "[gazebo_gui_gpu] No active Gazebo server found; opening standalone GUI on NVIDIA GPU..."
fi
exec ign gazebo -g
