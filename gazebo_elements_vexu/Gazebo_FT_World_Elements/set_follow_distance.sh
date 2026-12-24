#!/usr/bin/env bash
set -eu

# Gazebo’s process identification number and what position to set the camera 
gazebo_pid="${1:?Pass the launcher process ID.}"
follow_offset='x: -0.8, y: 0, z: 0.5'

# this is so that the code doesn't keep running for no reason
gazebo_running() {
    local process_status
    kill -0 "$gazebo_pid" 2>/dev/null || return 1
    IFS= read -r process_status < "/proc/$gazebo_pid/stat" 2>/dev/null || return 1
    process_status="${process_status##*) }"
    [[ "${process_status:0:1}" != Z && "${process_status:0:1}" != X ]]
}

# checks to see if gazebo running and change the camera position
while gazebo_running; do
    timeout 3s ign service -s /gui/follow/offset \
        --reqtype ignition.msgs.Vector3d --reptype ignition.msgs.Boolean \
        --timeout 1000 --req "$follow_offset" || true
    sleep 1
done
