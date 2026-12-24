#!/usr/bin/env bash
set -euo pipefail
preview_root="$(cd -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")" && pwd)"
if ! command -v ign >/dev/null 2>&1; then
    echo "Fortress's ign command is not available in this terminal." >&2
    exit 1
fi
for material in {1..15}; do
    if [[ ! -r "$preview_root/meshes/colored/material_${material}.stl" ]]; then
        echo "Missing field mesh: material_${material}.stl" >&2
        exit 1
    fi
done
# Locate the bundled models and meshes wherever this folder is checked out.
robot_models_root="$(cd -- "$preview_root/../Gazebo_FT_Robots_Elements/models" && pwd)"
export IGN_GAZEBO_RESOURCE_PATH="$preview_root:$preview_root/models:$robot_models_root${IGN_GAZEBO_RESOURCE_PATH:+:$IGN_GAZEBO_RESOURCE_PATH}"
echo "Opening the field with floor/perimeter collisions and the basic rectangle robot. Detailed meshes may take time to load."
echo "Robot parameters are provisional; traction and sensor behavior are not calibrated."
# Select NVIDIA, WSLg, or macOS Docker (CPU rendering) for the current display.
gazebo_render_mode="${GAZEBO_RENDER_MODE:-nvidia}"
case "$gazebo_render_mode" in
    nvidia)
        unset LIBGL_ALWAYS_SOFTWARE
        export __NV_PRIME_RENDER_OFFLOAD=1
        export __GLX_VENDOR_LIBRARY_NAME=nvidia
        ;;
    wslg)
        unset LIBGL_ALWAYS_SOFTWARE
        unset __NV_PRIME_RENDER_OFFLOAD
        unset __GLX_VENDOR_LIBRARY_NAME
        ;;
    macos)
        gazebo_render_mode=macos
        unset __NV_PRIME_RENDER_OFFLOAD
        unset __GLX_VENDOR_LIBRARY_NAME
        export LIBGL_ALWAYS_SOFTWARE=1
        ;;
    *)
        echo "GAZEBO_RENDER_MODE must be nvidia, wslg, or macos." >&2
        exit 1
        ;;
esac
# Fortress uses GLX; use XWayland when the desktop session is Wayland.
unset WAYLAND_DISPLAY
export QT_QPA_PLATFORM=xcb
echo "Rendering mode: $gazebo_render_mode"
export IGN_PARTITION=ghost_override_field_preview
# Keep the close distance available without activating Follow at startup.
echo "Click Follow in Gazebo for a view 0.8 m behind and 0.5 m above the target."
bash "$preview_root/set_follow_distance.sh" "$$" &
exec ign gazebo -v 3 --gui-config "$preview_root/gui.config" "$preview_root/worlds/override_field.sdf"