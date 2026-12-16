# Warehouse robot — source package

EE 457 Robotics Fundamentals, University of North Dakota. Cristian J. Segarra Marcucci.

The ROS 2 package contains the warehouse simulation, delivery controllers, test scripts and experiment runners. The main README explains how to build and run it. The maintainer email is a placeholder. Use GitHub Issues for questions.

## Runtime requirements

Ubuntu 24.04 LTS, ROS 2 Jazzy, Gazebo Harmonic, ROS–Gazebo bridge, system Python 3, NumPy, colcon, and the Gazebo Python bindings `gz.transport13` and `gz.msgs10`. Install ROS/Gazebo following their official instructions. The Gazebo bindings are external runtime dependencies and are not installed by pip or by this source package. Check the imports first; install optional bindings only if needed. The main README describes the steps.

```bash
source /opt/ros/jazzy/setup.bash
python3 -c "import rclpy, numpy; from gz.transport13 import Node; from gz.msgs10.contacts_pb2 import Contacts; from gz.msgs10.pose_pb2 import Pose"
```

Official environment references: https://gazebosim.org/docs/harmonic/ros_installation/ and https://gazebosim.org/api/transport/13/python.html

## Use and output directories

Place `warehouse_robot/` in the workspace `src/` directory. Build using `colcon build --symlink-install --packages-select warehouse_robot` and source the workspace setup file. Keep the source tree available because the executable scripts resolve resources relative to the source directory. Use `python3 scripts/<script>.py` from the package root, not `ros2 run`; the archived package does not register console-script entry points. The detailed submission README documents individual experiment commands and settings.

`results/` starts empty. Some scripts overwrite fixed output filenames on repeated execution. Preserve important results elsewhere before restarting. Start a fresh Gazebo world between individual experiments; automated matched-trial runners manage their own world lifecycle. Do not run the simulated controllers on a physical robot.

## License status

No project-wide open-source license has been selected by the author. `LicenseRef-NotSpecified` records this status; it does not grant reuse rights. Existing third-party license notices in the ROS-generated test files have been preserved.
