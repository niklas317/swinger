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

- Define mechanical joint limits and velocity limits.
- Convert URDF to Xacro.
- Configure MoveIt 2.
- Generate and validate the self-collision matrix.
- Implement and validate forward and inverse kinematics.
- Configure motion and trajectory planning.
- Integrate ros2_control with mock hardware.
- Implement the servo hardware interface.
- Calibrate the physical robot.
- Validate real-world robot control.
- Implement TCP-based motion control.
- Develop automated flag-waving trajectories.