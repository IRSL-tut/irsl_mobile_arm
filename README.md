# Simple Move (ROS 2 Jazzy)

Mobile base and arm sample ported to ROS 2 Jazzy. It uses `ros_gz_sim` (Gazebo Harmonic), `gz_ros2_control`, Nav2, and `slam_toolbox`.

## Build

```bash
mkdir -p ~/irsl_ws/src
cd ~/irsl_ws/src
git clone https://github.com/IRSL-tut/irsl_mobile_arm.git
cd ~/irsl_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select irsl_mobile_arm
source install/setup.bash
```

Install the Jazzy packages required for simulation and navigation if `rosdep` cannot resolve them in your environment:

```bash
sudo apt install ros-jazzy-ros-gz-sim ros-jazzy-gz-ros2-control \
    ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
    ros-jazzy-teleop-twist-joy ros-jazzy-joy ros-jazzy-rosbridge-server \
    ros-jazzy-urg-node ros-jazzy-usb-cam python3-scipy
```

## Run

Start the mobile base simulation, robot state publisher, dummy odometry, and Nav2 localization:

```bash
ros2 launch irsl_mobile_arm run_base.launch.py
```

Start the arm configuration and ROS 2 controllers:

```bash
ros2 launch irsl_mobile_arm run_base.launch.py use_arm:=true
```

Use SLAM instead of a saved map:

```bash
ros2 launch irsl_mobile_arm run_base.launch.py making_map:=true
```

For a physical robot with a Hokuyo URG:

```bash
ros2 launch irsl_mobile_arm run_realrobot.launch.py
```

The trajectory endpoint is `/omni_base_controller/follow_joint_trajectory`. The Nav2 planning sample is available through:

```bash
ros2 run irsl_mobile_arm make_plan_sample.py
```

## Migration Notes

The original XML `*.launch` files remain in this repository as ROS 1 references. Use the `*.launch.py` files with ROS 2.

`simple_move.urdf`, generated `base_arm.urdf`, and `gazebo_plugins.xacro` still contain Gazebo Classic `libgazebo_ros_*` sensor and planar-motion plugins. Gazebo Harmonic does not load those plugins. The Jazzy launch uses `ros_gz_sim` for world/model spawning and `gz_ros2_control` for the arm, but laser, camera, and planar base motion need `gz-sim` system plugins plus `ros_gz_bridge` mappings before simulated sensor data and physical base motion are available. The `dummy_odom_node.py` remains suitable for topic-level Nav2 testing only; it does not move the Gazebo model.

The physical serial base driver (`com_serial/sub_twist_node.py`) was not part of this package and needs its own ROS 2 port.
