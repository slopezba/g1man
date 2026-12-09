# G1 Unitree Robot Manipulation and Navigation Workspace

This repository contains a ROS 2 workspace for the Unitree G1 humanoid robot. It provides tools, controllers, and scripts for upper-body manipulation, camera streaming, and simulation.

![G1 Robot](assets/tell_me_more.jpg)

## Repository Structure

- **`camera/`**: Client-server architecture for streaming the G1's internal RealSense and external USB cameras over the network using ZeroMQ.
- **`manipulation/`**: Forward and Inverse Kinematics (FK/IK) controllers, workspace mapping, and computer vision integration for arm manipulation.
- **`fastlio2_exp/`**: Scripts for generating a pointcloud of the environment using a LiDAR and recording ROS 2 topics (Requires Docker).
- **`mujoco/`**: Simulation environment using the Holosoma FastSAC Locomotion Policy for the G1, including camera and teleoperation scripts.
- **`g1_pilot_exp/`**: Guide and configuration for operating the robot wirelessly via Zenoh Bridge without an Ethernet tether.
- **`src/`**: ROS 2 packages including `g1pilot`, `unitree_ros2`, and `livox_ros_driver2`.

## Prerequisites

Before using this workspace, ensure you have the following installed on your local machine:
- **OS:** Ubuntu 22.04 (Recommended)
- **ROS 2:** Humble Hawksbill
- **Python:** 3.10+
- **Unitree SDK2:** Properly installed and sourced in your environment.

## Installation and Setup

To run the scripts natively (without Docker), clone the repository and build the ROS 2 workspace:

```bash
# 1. Source your ROS 2 installation
source /opt/ros/humble/setup.bash

# 2. Navigate to the root of this workspace
cd path/to/robot_ws

# 3. Install dependencies (rosdep)
rosdep update
rosdep install --from-paths src --ignore-src -r -y

# 4. Build the workspace
colcon build

# 5. Source the workspace
source install/setup.bash
```

Please refer to the individual README.md files inside each subdirectory for specific execution instructions.


## MuJoCo simulation for ros2_control

The simulation build in this repository includes `g1_sim` and the `unitree_api`, `unitree_go`, and `unitree_hg` message packages. See the [MuJoCo setup guide](mujoco/README.md) for the pip dependencies, editable Unitree SDK install, and DDS configuration. The simulator defaults to `ROS_DOMAIN_ID=1`. Leave `G1_DDS_INTERFACE` unset or empty to use `CYCLONEDDS_URI` or automatic interface selection, or set it to an explicit interface name.

Start the installed simulation with `ros2 launch g1_sim g1_sim.launch.py`. The FastSAC policy owns the legs and waist. Publish arm commands to `/arm_sdk` for joints 15–28 with the blend weight in `motor_cmd[29].q`, and send pelvis-frame base velocity as a Twist on `/g1/cmd_vel`.

### Dex3 simulation

The default `scene:=dex3` runs the G1 with Dex3 hands on a plain floor.
Use `scene:=zip_tie` to start with the Dex3 fingers pinching the head on the
left and the strip 10 cm from the free tip on the right. Set
`grasp_assist:=true` to enable the optional welds for this scene. Select
`scene:=legacy` for the original rubber-hand scene with objects and terrain.

Each side uses `rt/dex3/<side>/cmd` and `rt/dex3/<side>/state`, where
`<side>` is `left` or `right`. DDS slots 0–6 are `thumb_0`, `thumb_1`,
`thumb_2`, `middle_0`, `middle_1`, `index_0`, `index_1`. The matching
MuJoCo indices are 29–35 on the left and 36–42 on the right. Finger positions
are also available on `/joint_states`. See the [simulator README](mujoco/README.md).

### Bimanual zip tie and G1 GCS

With the workspace sourced in both terminals and the same DDS settings, run the
robot stack and ground-control station separately.

```bash
ros2 launch g1_bringup g1_tpik.launch.py scene:=zip_tie
ros2 launch g1_bringup g1_gcs.launch.py scene:=zip_tie
```

The GCS starts RViz, interactive hand targets, joystick teleop, and Controller
Manager rqt for `/controller_manager`. Set `rqt_controller_manager:=false` to
disable that window. The task-priority rqt panel is skipped until it supports
the G1 profile. Set `task_priority_rqt:=false` to suppress the skip notice.

RB + Y toggles TPIK. RB + D-pad left/right enables and selects a hand, and
LB + D-pad left/right disables it. RT closes and LT opens the selected hand.
The sticks command XYZ and yaw. Hold LB for roll and pitch.
See the [G1 teleop button map](src/g1_teleop/README.md) and
[zip tie asset and offline check instructions](src/g1_bringup/README.md#bimanual-zip-tie-and-ground-control-station).

## ros2_control / TPIK

Build and source `g1_ros2_control`, `g1_bringup`, and `g1_teleop` in the Humble
workspace with `task_priority_kinematic_control` and its dependencies.
Use the same [DDS settings](mujoco/README.md) in the launch and CLI terminals.

```bash
export ROS_DOMAIN_ID=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 launch g1_bringup g1_tpik.launch.py
```

Use `start_sim:=false` to connect to an existing G1 transport or
`use_mock:=true start_sim:=false` to run offline. The joint and IMU
broadcasters start active and TPIK starts inactive. Activate it from a
second terminal with the same workspace and DDS environment.

```bash
ros2 control switch_controllers --activate task_priority_controller
```

Deactivating TPIK leaves the `G1System` hardware active. After the
activation ramp, the arm blend weight stays at 1 and the arms hold
their last commanded pose. To hand the arms back to the locomotion
policy, deactivate TPIK first, then deactivate the hardware. This
ramps the blend weight to 0 while holding the last targets.

```bash
ros2 control switch_controllers --deactivate task_priority_controller
ros2 control set_hardware_component_state G1System inactive
```

To take control again, reactivate the hardware first. It starts from
the measured arm pose and ramps the weight back up. Then activate TPIK.

```bash
ros2 control set_hardware_component_state G1System active
ros2 control switch_controllers --activate task_priority_controller
```

Send left-hand targets as `geometry_msgs/msg/PoseStamped` on
`/task_priority/tasks/left_pose/target`. The right-hand topic is
`/task_priority/tasks/right_pose/target`. Choose a pose within the arm's
workspace. In phase 1, `world` is the fixed torso reference supplied
by the static Navigator.

```bash
ros2 topic pub --once /task_priority/tasks/left_pose/target geometry_msgs/msg/PoseStamped \
  '{header: {frame_id: world}, pose: {position: {x: 0.30, y: 0.22, z: 0.03}, orientation: {w: 1.0}}}'
```

See [g1_bringup](src/g1_bringup/README.md) for launch options and
[g1_ros2_control](src/g1_ros2_control/README.md) for hardware parameters.
