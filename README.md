# ghost_visualization_assets

Laptop preview launchers and robot and field geometry for GHOST visualization.
This repository is also a
ROS 2 `ament_cmake` package, cloned and built separately on the visualization
laptop. It is not a VEXU_GHOST submodule and is not needed on the robot.

## Baby Jerry

`baby_jerry/urdf/baby_jerry.urdf` defines the links, joints, and mesh placement.
`baby_jerry/meshes/` contains binary STL meshes, with coordinates in meters.
The model uses the reduced meshes and excludes the tank canister visual.
Its three continuous joints are `revolute_1`, `revolute_2`, and `revolute_3`.
A provisional rectangular lift adds the prismatic joint `lift_slide` (0–0.60 m).

The chassis and wheel geometry uses four merged meshes: `chassis_merged.stl` (everything that
never moves, on the `root` link) and one STL per moving group
(`revolute_1_merged.stl`, `revolute_2_merged.stl`, `revolute_3_merged.stl`, on
each joint's child link). The other links remain in the URDF as empty frames so
TF, joints, and inertials are unchanged. The individual part STLs were removed
from the working tree once merged; they remain in git history. To regenerate the
merged files, check out the pre-merge commit's `baby_jerry/` directory and run
`tools/merge_static_meshes.py` (numpy only) on its URDF.

Meshes use Git LFS. Install Git LFS before checking out this repository, then run:

```bash
git lfs install --local
git lfs pull
```

## Field

`field_assembly/urdf/field_assembly.urdf` draws the field as six merged STLs
(`field_assembly/meshes/field_merged_<rrggbb>.stl`), one per color so the red
and blue goals stay distinguishable. Nothing on the field moves, so every part
is merged onto the `field_origin` link. Generated with:

```bash
python3 tools/merge_static_meshes.py field_assembly/urdf/field_assembly.urdf \
  --root field_origin --static-name field --by-color --out-urdf <new.urdf>
```

## Laptop setup (ROS 2 Humble)

This preview is self-contained; it does not require a VEXU_GHOST checkout.
For a checkout at `~/ghost_visualization_assets`, install the preview
dependencies on the laptop:

```bash
sudo apt-get install git-lfs ros-humble-ament-index-python ros-humble-launch \
  ros-humble-launch-ros ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher ros-humble-joint-state-publisher-gui \
  ros-humble-foxglove-bridge
git -C ~/ghost_visualization_assets lfs install --local
git -C ~/ghost_visualization_assets lfs pull
```

Build the visualization package in a separate laptop workspace:

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/ghost_visualization_ws
cd ~/ghost_visualization_ws
colcon build --base-paths "$HOME/ghost_visualization_assets" \
  --packages-select ghost_visualization_assets
source install/setup.bash
ros2 launch ghost_visualization_assets baby_jerry_preview.launch.py gui:=true
```

In another laptop terminal, start Foxglove Bridge:

```bash
source /opt/ros/humble/setup.bash
source ~/ghost_visualization_ws/install/setup.bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```

Connect Foxglove to `ws://localhost:8765` and select `/robot_description` as
the URDF source. This is a local preview; robot telemetry integration is a
separate step.

The preview launcher starts robot_state_publisher and wheel sliders. Use
`publish_joint_states:=false` when another node supplies real joint feedback.
Start Foxglove Bridge from the same sourced workspace so it can resolve mesh
`package://` URLs. For the local preview, use `root` as the 3D display frame
and Z as the mesh up axis. The preview does not publish an odometry connection.

## Rough lift telemetry preview

The Foxglove URDF now includes two gray rails and an orange carriage made of
boxes. The carriage moves vertically on `lift_slide`; its shape and location
are placeholders on the existing Baby Jerry model, using Clyde's lift feedback.
The Webots URDF is unchanged.

`scripts/lift_joint_state_publisher.py` reads `/v5/sensor_update`, finds the motor
by `device_header.name == "lift1_motor"`, and publishes `/visualization/joint_states`.
It uses measured `curr_position`, not commanded stages, so transitions move
continuously. The existing three wheel joints are held at zero in this preview.
The state publisher consumes that separate visualization topic and publishes TF.
This follows [robot_state_publisher's joint-state interface](https://github.com/ros/robot_state_publisher/tree/humble).

The provisional conversion is:

```text
height_m = clamp((curr_position_deg - motor_zero_deg) * meters_per_degree, 0, 0.60)
```

Defaults are `motor_zero_deg:=132.0` and `meters_per_degree:=0.0003` for the
inspected `clyde_11_09_2026_7_1_G` recording. The 132-degree base is an estimate,
not the controller's confirmed startup zero. Relative positions 0, 200, 1000,
and 1700 degrees map to 0, 0.06, 0.30, and 0.51 meters. Real lift travel is not
yet calibrated. The bag begins with the lift already raised, so do not zero on
its first message.

Source the existing GHOST installation to make `ghost_msgs` available, then
build this visualization package in its own workspace:

```bash
source /opt/ros/humble/setup.bash
source ~/VEXU_GHOST/install/setup.bash
mkdir -p ~/ghost_visualization_ws
cd ~/ghost_visualization_ws
colcon build --base-paths "$HOME/ghost_visualization_assets" \
  --packages-select ghost_visualization_assets
source install/setup.bash
ros2 launch ghost_visualization_assets baby_jerry_lift.launch.py use_sim_time:=true
```

In a second terminal, source the same environments and replay the recording.
Filtering out the recorded `/robot_description` lets the new model remain the
URDF source; the recorded TF still places the robot in the field:

```bash
source /opt/ros/humble/setup.bash
source ~/VEXU_GHOST/install/setup.bash
source ~/ghost_visualization_ws/install/setup.bash
ros2 bag play /home/giovonnie/Other/bags/clyde_11_09_2026_7_1_G --clock \
  --topics /v5/sensor_update /tf /tf_static
```

Start Foxglove Bridge from another terminal with those environments sourced:

```bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```

Connect Foxglove to `ws://localhost:8765`. In the 3D panel, select
`/visualization/robot_description` as the URDF source and enable `/tf` and
`/tf_static`. Use `base_link` as the display frame for a lift-only inspection,
or the recorded map frame to see the robot's motion. Do not run the ordinary
preview launcher at the same time: it also publishes this model's transforms.
The inspected bag's sensor feedback starts about 2.19 seconds into the recording.

For live feedback, launch without `use_sim_time:=true` and set `motor_zero_deg`
to the measured fully lowered reading. Alternatively, start fully lowered and
use `zero_on_first_message:=true`. Change `meters_per_degree` when physical
measurements become available. These tools only publish visualization state;
they never send motor commands. Nothing in `VEXU_GHOST` needs editing.

## Simplification tool

`tools/simplify_meshes.py` makes a separate preview copy, reduces the three
largest meshes, and writes size and geometry comparison reports. It preserves
mesh coordinates and leaves the input files untouched. Supply the original
full-resolution model directory, containing `meshes/` and exactly one URDF
under `urdf/`; the checked-in model is already reduced.

Install its optional dependencies in a Python virtual environment:

```bash
python3 -m venv .venv
.venv/bin/pip install -r tools/requirements.txt
.venv/bin/python tools/simplify_meshes.py --help
```

Future `main_robot/` and `field/` directories will also be installed by this
package when added.
