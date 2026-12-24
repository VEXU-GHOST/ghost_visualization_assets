software enviornment by GAZEBO FORTRESS FIELD

Start from a desktop terminal at the repository root (~/ghost_visualization_assets$) for ubuntu 22.04:
  bash gazebo_elements_vexu/Gazebo_FT_World_Elements/launch.sh

for WSL (Docker Setup):
  GAZEBO_RENDER_MODE=wslg bash gazebo_elements_vexu/Gazebo_FT_World_Elements/launch.sh

for Macos Linux (Docker Setup):
  GAZEBO_RENDER_MODE=macos bash gazebo_elements_vexu/Gazebo_FT_World_Elements/launch.sh

You can also run launch.sh by its full path from any working directory.
The launcher finds its own folder and adds it and its models directory to
Gazebo's resource search path. The world loads model://override_field, and the
model loads meshes/colored/ files through that search path.
Keep this folder's internal structure together when moving or copying it.
No username-specific paths or CMake build are required.

Runtime files:
  launch.sh                       Starts the field preview.
  gui.config                      Gazebo window and camera settings.
  worlds/override_field.sdf        World, lighting, floor and walls collisions, and field placement.
  models/override_field/           Static field model and its colors.
  models/field_collisions/         Immovable collision objects for the floor and four perimeter walls.
  meshes/colored/material_1.stl through material_15.stl
                                  Field geometry, including AprilTag artwork.

As of 12/23/2026:
This is a static visual field. Collisions, movable-object masses, robot physics,
and sensors have not been added. AprilTag detection through a simulated camera
has not yet been verified. Exported tag artwork is preserved as supplied.

Original CAD exports remain in the separate CAD_Models folder.(this on gio computer since these files are too big to upload on github)

As of 12/24/2026:
Added collsions to the perimeter (walls) and floor in which an object that can collide with them won't be able to clip through them. 

With help of Chatgpt added a basic robot that helps test collisions and other needed stuff.