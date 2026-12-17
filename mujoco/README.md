# Unitree G1 MuJoCo simulation

The FastSAC policy runs at 50 Hz and controls the legs and waist to balance and walk. It also supplies the default arm motion. The simulator publishes Unitree state on `/lowstate`.

![MuJoCo simulation with FastSAC](../assets/robot_mujoco.png)

## Setup and launch

With ROS 2 Humble sourced, install the Python dependencies using the Python 3.10 environment that runs ROS. Run the editable SDK install from the repository root.

```bash
python3 -m pip install mujoco onnxruntime pyzmq opencv-python numpy pygame cyclonedds==0.10.2
python3 -m pip install -e src/unitree_sdk2_python
```

The Unitree message packages require `ros-humble-rosidl-generator-dds-idl`, and the DDS configuration below uses `ros-humble-rmw-cyclonedds-cpp`. From the colcon workspace root, build and source the four packages.

```bash
colcon build --packages-select unitree_api unitree_go unitree_hg g1_sim --parallel-workers 2
source install/setup.bash
```

Use the same DDS domain and network interface for the simulator and its ROS clients. The simulator defaults to `ROS_DOMAIN_ID=1`. With `G1_DDS_INTERFACE` unset or empty, the SDK uses `CYCLONEDDS_URI` when provided and otherwise lets Cyclone DDS select an interface automatically. Set these exports in each terminal, including terminals running controllers and the ROS CLI.

```bash
export ROS_DOMAIN_ID=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 launch g1_sim g1_sim.launch.py
```

To pin the SDK to an interface, set `G1_DDS_INTERFACE` to an explicit name such as `wlp49s0` or `lo`, and configure ROS clients to use the same interface via `CYCLONEDDS_URI`. Loopback can prevent multicast discovery. To share a custom Cyclone DDS configuration between the SDK and ROS, leave `G1_DDS_INTERFACE` unset or empty and set `CYCLONEDDS_URI` in both environments.

Launch arguments are `cmd_vel_topic` (default `/g1/cmd_vel`), `legacy_udp_arms`, `publish_joint_states`, `perception_bridge`, and `headless`. All boolean arguments default to `false`. With ros2_control, let the joint state broadcaster publish the body joints. Headless mode runs the physics and DDS bridge without the viewer or camera streams. With the viewer running, `perception_bridge:=true` publishes `/camera/depth/color/points` from the simulated camera, and `python3 mujoco/vision.py` displays the RGB stream.

To start MuJoCo and the policy directly from the repository root, run `python3 mujoco/run_sim_ai_g1.py`. The script accepts the corresponding CLI options, such as `--headless` and `--cmd-vel-topic /cmd_vel`. The policy node also declares the ROS parameter `cmd_vel_topic` for startup configuration.

## Arm and base commands

- Publish `unitree_hg/msg/LowCmd` to `/arm_sdk` (DDS `rt/arm_sdk`). Put the blend weight in `motor_cmd[29].q` and the arm commands in joints 15–28. Weight 0 gives the policy full control and weight 1 gives the SDK full control of the arms. The policy always controls joints 0–14. Refresh the command faster than the 0.2 s timeout. After the timeout, the weight ramps down at two units per second.
- Publish `geometry_msgs/msg/Twist` to `/g1/cmd_vel`. The policy uses pelvis-frame `linear.x`, `linear.y`, and `angular.z`. These are clipped to [−0.4, 0.6] m/s, [−0.3, 0.3] m/s, and [−0.6, 0.6] rad/s, respectively. A first-order filter smooths the command, and the target returns to zero 0.5 s after the last Twist.
- TCP port 6000 still accepts `w`, `a`, `s`, `d`, `q`, `e`, and `stop` from the keyboard client in `camera/g1_client_mujoco.py`. The latest input source sets the velocity target. Keyboard commands persist until another input or a reset.
- Existing IK and emotion scripts can send arm targets to UDP port 9876 with `legacy_udp_arms:=true`. A positive arm SDK weight takes priority over UDP.


## Dex3 hands and scenes

Use `scene:=dex3` (the default) for the G1 with Dex3 hands on a plain floor.
`scene:=zip_tie` starts with the left Dex3 fingers pinching the head and the
right fingers pinching the strip 15 cm from the free tip. Set
`grasp_assist:=true` (direct simulator flag `--grasp-assist`) to enable
capture and release. It defaults to off. `scene:=legacy` selects the rubber-hand robot with the
original objects and terrain. The direct simulator takes the same scene names
with `--scene`.

The zip-tie scene uses the Stonefish `articulated_24` meshes at their original
metre scale. The rigid head assembly includes the 25 × 35 × 25 mm red
support and the white buckle and strip inside it. The assembled tie measures
618.14 mm when straight, including 593.14 mm of flexible strip in 24 segments.
The collision meshes are the Stonefish convex hulls, with density 1140 kg/m³.
The grip distance is measured along the undeformed strip. The grip falls
22.999 mm into the 18th segment, leaving a 150 mm free tail at reset.
`/g1/brida/tip_pose` follows the material tip (`brida_tip`), at the end of
the 24th segment, in `right_grasping_frame` (as the Stonefish `tip_pose`, in
the right tool frame).

### Mapping the CIRTESUB pinch

The Stonefish extension in `cirtesub_cirtesu_zip_tie_pbd_bimanual_insertion.scn`
positions the white head origin at
`[77, 0, 9]` mm in the left Alpha palm (`rs1_124L`). Its scene uses
`Rz(3.139475) Ry(-0.006674) Rx(0.307295)` from the asset to the palm. The
Alpha jaws pivot about palm Y and close across palm Z, which is almost asset Z
(`[0.007, 0.302, 0.953]` in asset coordinates). This places the support's
25 mm Z faces between the jaws. The white buckle origin is at
`[0.028, -12.998, -3.722]` mm relative to the red support center. The strip
leaves the support's negative Z face near its negative Y edge and points
toward the right hand, approximately `[-0.007, -0.302, -0.953]` in the Alpha
palm, transverse to the forearm's X axis. The CIRTESUB right jaw holds the
strip by its broad faces, with 100 mm continuing past the grip.

On the G1, the left thumb pad is on the support's positive Z face and the
index and middle pads are on its negative Z face. Those two pads leave
clearance where the strip exits between them, toward the right hand. The
Dex3's three pads oppose each other on an oblique axis. The strip leaves
mostly along negative palm Y, with unit direction `[0.275, -0.856, -0.438]`.
The support center and buckle origin in the left palm are
`[120.97, -36.05, 7.44]` mm and `[114.43, -45.87, 14.05]` mm,
respectively. `brida_head_grip` identifies the same buckle origin used in
Stonefish. `brida_head` remains at the red support center for the pose and
marker. The right thumb opposes the index and middle pads across the strip's
1.5 mm thickness, with the grip at `[89.95, 36.23, 16.71]` mm in its palm.

The fitted arc from the strip root to the right grip is 443.14 mm long with
a 391.41 mm chord. Its fitted hinge angles are the spring rest angles, so the
strip starts without elastic preload. The right pads retain the 6 N nominal
contact preload per side. Run `python3 mujoco/simulator/check_zip_tie.py` from
the sourced workspace to replay the 20-second holds and release checks.

### Capture and release

With assist enabled, each hand holds its assigned feature independently. The
left hand captures the support center, and the right hand captures the strip
grasp site. Closure is the measured seven-joint projection onto the same
open-to-grasp interpolation used by teleop, clamped to [0, 1]. RT closes the
selected hand. At closure ≥ 0.65 the feature must be inside the hand's capture
box and within 18 mm of its center. LT opens the selected hand, releasing its
assist when measured closure falls below 0.60. A later close can recapture a
feature that is still in reach. The fitted pads, friction and strip preload
are active with either setting.

| Hand | Box center in palm XYZ (mm) | Half extents XYZ (mm) |
|---|---|---|
| Left | 120.97, −36.05, 7.44 | 16, 18, 13 |
| Right | 89.93, 36.23, 16.70 | 20, 14, 10 |

Both welds start engaged at setup and on UDP `reset` (localhost port 6005).
Each engagement records the current relative pose and anchors the weld at the
grasped feature. Each weld contributes up to 100 N and 2 N·m at its anchor.
On a saturated step the simulator uses the capped wrench, then resumes the
weld solve on the next step. The closure thresholds, box dimensions, distance,
force limits and initial-grasp setting are constants in
[`zip_tie.py`](simulator/zip_tie.py).

`/g1/brida/assist` publishes a transient-local `std_msgs/msg/String` on
startup and on state changes, for example `left=true right=false`.
Run `PYTHONDONTWRITEBYTECODE=1 python3 mujoco/simulator/check_zip_tie.py --grasp-assist`
to verify hold drift, one-hand release, recapture, full drop and reset
through the production physics step without DDS.

`rt/lowcmd` and `rt/lowstate` use the 29 body motors at indices 0–28.
Each Dex3 hand subscribes to `rt/dex3/<side>/cmd` (`HandCmd_`) and publishes
`rt/dex3/<side>/state` (`HandState_`) at the low-state rate. Use `left` or
`right` for `<side>`. Slots 0–6 per hand are `thumb_0`, `thumb_1`, `thumb_2`,
`middle_0`, `middle_1`, `index_0`, `index_1`. The MuJoCo actuator indices
are 29–35 for the left hand and 36–42 for the right. After 0.5 s without
a command, each hand returns to its scene's PD target. The `zip_tie` scene
uses the grasp pose and the `dex3` scene uses the slightly open pose.

The simulator publishes the 14 finger positions on `/joint_states` at
about 30 Hz. Pass `--no-hand-joint-states` to the simulator or
`no_hand_joint_states:=true` to the launch file to disable this publisher.
