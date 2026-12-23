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
export IGN_GAZEBO_RESOURCE_PATH="$preview_root:$preview_root/models${IGN_GAZEBO_RESOURCE_PATH:+:$IGN_GAZEBO_RESOURCE_PATH}"
echo "Opening colored field preview with source AprilTag artwork. Detailed meshes may take time to load."
echo "This preview has no collision geometry or calibrated sensor behavior yet."
# NVIDIA render offload applies only to this Gazebo process and its children.
export __NV_PRIME_RENDER_OFFLOAD=1
export __GLX_VENDOR_LIBRARY_NAME=nvidia
# Fortress uses GLX; use XWayland when the desktop session is Wayland.
unset WAYLAND_DISPLAY
echo "Requesting NVIDIA rendering for this Gazebo launch."
export IGN_PARTITION=ghost_override_field_preview
exec ign gazebo -v 3 --gui-config "$preview_root/gui.config" "$preview_root/worlds/override_field.sdf"
