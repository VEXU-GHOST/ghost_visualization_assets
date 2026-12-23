GAZEBO FORTRESS FIELD

Start from a desktop terminal:
  bash /home/giovonnie/Gazebo_Elements_VEXU/Gazebo_FT_World_Elements/launch.sh

Runtime files:
  launch.sh                       Starts the field preview.
  gui.config                      Gazebo window and camera settings.
  worlds/override_field.sdf        World, lighting, and field placement.
  models/override_field/           Static field model and its colors.
  meshes/colored/material_1.stl through material_15.stl
                                  Field geometry, including AprilTag artwork.

As of 12/23/2026:
This is a static visual field. Collisions, movable-object masses, robot physics,
and sensors have not been added. AprilTag detection through a simulated camera
has not yet been verified. Exported tag artwork is preserved as supplied.

Original CAD exports remain in the separate CAD_Models folder.