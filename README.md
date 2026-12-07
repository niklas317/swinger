# Swinger

Swinger is a modified version of the [SO-101 robotic arm](https://github.com/TheRobotStudio/SO-ARM100), designed to swing and wave a flag. The original gripper is replaced by a custom-designed, 3D-printed flagpole attachment, resulting in a robotic arm with five active degrees of freedom.

## Development

The mechanical design is based on the original [SO-101 STEP files](https://github.com/TheRobotStudio/SO-ARM100/tree/main/STEP/SO101).

- Custom flagpole attachment designed in [FreeCAD](https://www.freecad.org/) and manufactured using 3D printing.
- Visual meshes derived from the original CAD assembly and the custom flagpole geometry.
- Robot model assembled in [Blender](https://www.blender.org/) using the [LinkForge](https://github.com/arounamounchili/linkforge) extension.
- URDF generated with joint definitions, collision geometry, estimated masses, centers of mass, inertia tensors and a dedicated Tool Center Point (TCP).
- ROS 2 Jazzy description package created and successfully visualized and tested in RViz2.
- Reproducible development environment provided through Docker and VS Code Dev Containers.

## To Be Done

- Implement the servo hardware interface.
- Calibrate the physical robot.
- Validate real-world robot control.
- Implement TCP-based motion control.
- Develop automated flag-waving trajectories.

## Kinematics

`swinger_kinematics` provides a C++ library and a MoveIt plugin for the flagpole tip.
Use `find_package(swinger_kinematics REQUIRED)` and link to
`swinger_kinematics::swinger_kinematics`. Construct `swinger_kinematics::Kinematics`
from the expanded Swinger URDF. Joint angles are in radians, in the order returned
by `jointNames()`. FK returns poses relative to `base_link`, with `tcp_link` as
the default. IK takes a full TCP pose and a seed. It returns a joint configuration
when the position and rotation errors meet the configured tolerances. An exhausted
search does not establish that the target is unreachable.

The MoveIt demo uses this solver for `full_arm`. Launch it with
`ros2 launch swinger_moveit_config demo.launch.py` and select `full_arm` for TCP
planning on mock hardware. Add `use_rviz:=false` for a headless run.
