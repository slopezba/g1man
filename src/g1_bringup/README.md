# G1 TPIK bringup

With the workspace sourced and the [simulator DDS settings](../../mujoco/README.md)
exported, launch MuJoCo, ros2_control, and the arms-only TPIK stack.

```bash
ros2 launch g1_bringup g1_tpik.launch.py
```

Set `start_sim:=false` when connecting to an existing G1 LowState and
arm SDK transport. For offline use, run with `use_mock:=true start_sim:=false`.
Use `headless:=true` for MuJoCo without a viewer or `rviz:=true` for the
world-rooted RViz robot model and interactive hand targets. Markers start with
RViz by default; override with `markers:=false`. Phase 1 publishes the identity
dynamic `world -> pelvis` transform (`publish_world_tf:=false` disables it for phase 2).
It is computed as the inverse of the robot-state-publisher `pelvis -> torso_link`
transform, so `world` coincides with the TPIK anchor without giving `torso_link`
a second TF parent.

Use `hang:=true` to simulate the robot hanging from a rigid harness: the pelvis
is welded to the world (the free joint stays, so every index is unchanged) and
the legs and arms move freely. It is meant to validate kinematics without
balance, and works with every scene. The default (`false`) is unchanged.

The joint and IMU broadcasters start active. The hardware starts its
arm blend ramp and holds measured arm positions while TPIK is inactive.
Once ready, activate TPIK explicitly.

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

Publish `geometry_msgs/msg/PoseStamped` with `header.frame_id: world`
to `/task_priority/tasks/left_pose/target` or
`/task_priority/tasks/right_pose/target`. This phase's TPIK world is at
the fixed torso pose supplied by `/g1/navigator`. See the [root README](../../README.md)
for a command example.

The static Navigator publishes at 50 Hz and accepts the startup
parameters `topic`, `rate`, `position` (XYZ in metres) and `rpy`
(roll, pitch, yaw in radians). The message has no header. TPIK checks
freshness using the receive time. The KDL base is `torso_link`.
TPIK has zero active base DOFs and publishes a zero Twist on
`/g1/cmd_vel` while active.

### Arm limits and capsule clearances

`joint_limits` runs at priority 0 and `self_collision_avoidance` at
priority 1, ahead of the two pose tasks. Position limits use the intersection
of the Dex3 URDF and MuJoCo ranges, including MuJoCo's rounding of the wrist
roll limits to ±1.97222 rad. The URDF specifies 37 rad/s and 25 N·m through
wrist roll, and 22 rad/s and 5 N·m for wrist pitch and yaw. TPIK caps the
command at 0.6 rad/s on every arm joint to reduce fast center-of-mass
shifts during standing teleop. Joint-limit repulsion enters 0.10 rad before
the bound and targets 0.15 rad inside it, using the CIRTESUB gain of 1 s⁻¹
for gentle recovery and hysteresis around the activation threshold.

The controller checks 9 capsules covering the upper arms, forearms, wrists,
chest, head and pelvis. The Dex3 hands have no capsule, so they can touch the
body or the other hand freely (the `*_hand_capsule_*` frames remain in the URDF
but are unused). Connected volumes at the shoulders, elbows and wrists are excluded where
their capsules overlap by design. The pelvis capsule is fixed to
`torso_link` at neutral waist.

Repulsion starts at 45 mm of surface clearance and releases at about 60 mm.
This leaves 25 mm of approach margin before the 20 mm diagnostic safety
distance while allowing the nominal bimanual posture. Separation requests
use a gain of 1.2 s⁻¹ and are capped at 0.08 m/s. Clearance depends on the
configured capsule approximation and the velocity hierarchy. In RViz,
enable **G1 Self-Collision Capsules** to view the
`/task_priority_controller/self_collision_avoidance/capsules` marker array
in `torso_link`. Active pairs are highlighted red.

Launch renders the URDF once and supplies it to both robot_state_publisher
and TPIK. On Humble the YAML parser cannot infer a type for `active_base_dofs: []`.
The build generates a launch parameter file with that entry omitted.
Bringup loads TPIK, sets a typed empty integer array on its parameter
service, then configures it to inactive.


## Dex3 description and simulation

The robot description uses the Dex3 URDF. Each arm's seven-joint TPIK chain
runs from `torso_link` to `left_grasping_frame` or `right_grasping_frame`.
ros2_control provides the 29 body joints. The Dex3 simulator adds the finger
positions to `/joint_states` at about 30 Hz. Set `no_hand_joint_states:=true`
to disable that publisher.

The default `scene:=dex3` has the robot and a floor. Select `scene:=zip_tie`
to add the tie or `scene:=legacy` for the older rubber-hand simulation with
objects and terrain. Bringup uses the Dex3 description across these choices.

Send `HandCmd_` on `rt/dex3/left/cmd` or `rt/dex3/right/cmd` and read
`HandState_` on `rt/dex3/left/state` or `rt/dex3/right/state`. The seven
slots on each side are `thumb_0`, `thumb_1`, `thumb_2`, `middle_0`,
`middle_1`, `index_0`, `index_1`. Their MuJoCo actuator indices are 29–35
on the left and 36–42 on the right, after the 29 body actuators.

## Bimanual zip tie and ground-control station

Run these commands in separate terminals with the same workspace and DDS settings.

```bash
ros2 launch g1_bringup g1_tpik.launch.py scene:=zip_tie
ros2 launch g1_bringup g1_gcs.launch.py scene:=zip_tie
```

By default (`fixed_grasp:=true`) both hands hold the tie rigidly by software:
the left hand holds the head and the right hand the strip 8 cm from its free
tip, with welds that never release and no finger contact physics. The arm
standing poses are solved so that the head insertion axes equal
`left_grasping_frame` rotated 180 deg about Y (X and Z reversed), at its origin, with the head
+Z pointing at `right_grasping_frame`, and the strip direction toward its free
tip equal to the `+Z` of `right_grasping_frame`
(`check_zip_tie.py --fixed` verifies it and a 100 N pull). `grasp_assist:=true`
has no effect while `fixed_grasp:=true`. The arm defaults,
`ARC_ROLL` and the `left_nominal` / `right_nominal` targets changed accordingly. With
`fixed_grasp:=false` the finger-contact grip is used instead, but its pads were
fitted to the previous head orientation and no longer match it.
Set `grasp_assist:=true` on
`g1_tpik.launch.py` or `g1_sim.launch.py` (together with `fixed_grasp:=false`) to enable per-hand capture and release.
Both grasps start engaged at reset. Each hand releases below 0.60 measured
closure and can recapture above 0.65 if the feature is inside the palm's
box and within 18 mm of its nominal position. The transient-local topic
`/g1/brida/assist` reports both states. See the [simulator README](../../mujoco/README.md#capture-and-release)
for the capture geometry and force limits. RViz shows the tie, the robot and
the two interactive targets. Use RB + Y to toggle TPIK, RB + D-pad
left/right to select and enable a hand, and LB + D-pad left/right to disable
it. RT closes the selected hand and LT opens it. The sticks command XYZ and
yaw, and LB + right stick commands roll and
pitch. See the [G1 teleop README](../g1_teleop/README.md) for the full map.

The GCS opens Controller Manager and Task Priority Control when a display is
available. Use `rqt_controller_manager:=false` or `task_priority_rqt:=false`
to disable either window. For headless use, also pass `rviz:=false`. An explicit
`QT_QPA_PLATFORM=offscreen` allows Qt testing without a display.

Select `/controller_manager` in Controller Manager and activate
`task_priority_controller` before using the task table. The table lists
the ten configured G1 tasks and supports enable, disable and reorder.
The GCS launches the installed `task_priority_kinematic_control_rqt` plugin
with the G1 description profile and empty namespace. The panel uses root
services such as `/list_tasks`, G1 grasping frames and the world reference
frame for its Cartesian planning tabs.

MuJoCo loads the meshes from the installed `cirtesub_stonefish` share. If the
share lacks the assets, set `G1_ZIP_TIE_ASSET_DIR` to the source
`data/zip_tie/articulated_24` directory. The simulator publishes the head and
tip poses and the RViz markers in `pelvis` under `/g1/brida/`. TPIK bringup
waits for `world -> pelvis` and stamps each new sample with the available
transform time. RViz uses `world` as its Fixed Frame and keeps the markers
attached to `pelvis`. Standalone `g1_sim` can display the markers with
`pelvis` as its Fixed Frame.

The contact grasp uses MuJoCo's implicit finger velocity damping at 200 Hz.
The bridge smooths the 20 Hz teleop position samples and transitions back to
the fitted pinch after a 0.5 s command timeout. The right pads apply a nominal
6 N normal preload on each side of the strip near the closed pose. Opening
backs off the preload. Elliptic contact friction handles sliding and twisting
as the strip flexes between the hands.

The offline check uses the simulator's bridge step and 5 ms timestep with
FastSAC and no pelvis support. It checks the published brida feature frames and
insertion axes, reports the initial grasping-frame separation, slot-to-tip distance
and pad penetration, then
measures palm-relative drift, finger velocity RMS, minimum pelvis height and
MuJoCo warnings during 20 seconds each of standing and repeated arm motion.
The release trials open each hand while checking the opposite grasp, then
replay RT to check recapture. With assist enabled, the check also opens both
hands and verifies that the head falls to the floor. Each trial prints the
head height in the pelvis frame every two seconds.

```bash
python3 mujoco/simulator/check_zip_tie.py
python3 mujoco/simulator/check_zip_tie.py --grasp-assist
python3 mujoco/simulator/check_zip_tie.py --trial standing --standing-seconds 20
```

### Facing control

```bash
ros2 launch g1_bringup g1_tpik.launch.py scene:=zip_tie facing:=true
```

`facing` defaults to `false` and can be enabled in any scene.
Bringup enables the four facing tasks with both offset flags false. The
tasks operate directly on the fixed grasping frames. It starts with
`left_pose` and `right_pose` disabled, with their offset flags false as well.
Activate TPIK as above. The existing Cartesian markers command the pose
tasks. Use the Task Priority Control facing controls or publish a
`FacingTarget` on `/task_priority/tasks/<id>/facing_target` to command pointing,
roll and distance. These tasks wait for their first target. For insertion,
choose left pointing −Z and right pointing +Z.

| Priority | Task | Mode |
|---|---|---|
| 0 | `joint_limits` | Joint limits |
| 1 | `self_collision_avoidance` | Capsule clearance |
| 2 | `Facing_max_distance` | Set-based, activates at 0.53 m, holds 0.51 m, limit 0.58 m |
| 3 | `left_pose` | Cartesian pose |
| 4 | `right_pose` | Cartesian pose |
| 5 | `Facing_pointing` | Equality |
| 6 | `Facing_roll` | Set-based, activates at 25°, holds 20° |
| 7 | `Facing_distance` | Euclidean equality |
| 8 | `left_nominal` | Joint nominal |
| 9 | `right_nominal` | Joint nominal |

The simulator continues publishing `/g1/brida/head_insertion_pose` in
`left_grasping_frame` and `/g1/brida/tip_pose` in
`right_grasping_frame` for geometry diagnostics. Facing control uses the
grasping-frame origins and orientations directly, so the distance targets
refer to separation between the hands.

The fixed grasping-frame origins in the palm are (0.131408, -0.051200,
-0.005638) m on the left and (0.101430, 0.043836, 0.002559) m on the right.
They are the midpoint of the two non-thumb pad capsule centres: average each
GRASP_PADS endpoint pair, apply the Dex3 middle/index joint transforms at
GRASP_ANGLES in standing_pose.py, then average the two palm-relative centres.
They lie about 22 mm and 20 mm from the physical grip locations.
The planning markers render the Dex3 hand in the fitted pinch relative
to these frames. Both planning markers and Cartesian goals use world.

## Cartesian planning

Start the pose planner alongside TPIK with the installed Dex3 MoveIt
description. Activate TPIK as above before sending an execution goal.

```bash
ros2 launch g1_bringup g1_tpik.launch.py planning:=true
ros2 control switch_controllers --activate task_priority_controller
```

The planner lifecycle server configures and activates automatically.
Use `left_arm` or `right_arm` and a reachable grasping-frame pose in `world`.
For example, adjust the position and orientation below to the measured
starting pose from `ros2 run tf2_ros tf2_echo world left_grasping_frame`.

```bash
ros2 action send_goal /manipulation/plan_cartesian_trajectory \
  sura_manipulation_actions/action/PlanCartesianTrajectory \
  "{arm: left_arm, target_pose: {header: {frame_id: world}, pose: {position: {x: 0.25, y: 0.20, z: 0.0}, orientation: {w: 1.0}}}, execution_backend: pose, use_stpik: true, execute: true}"
```

For the zip-tie facing tasks, start both planners and activate TPIK.

```bash
ros2 launch g1_bringup g1_tpik.launch.py scene:=zip_tie facing:=true planning:=true
ros2 control switch_controllers --activate task_priority_controller
ros2 action send_goal /manipulation/plan_bimanual_cartesian_trajectory \
  sura_manipulation_actions/action/PlanBimanualCartesianTrajectory \
  "{left_pointing_axis: {z: -1.0}, right_pointing_axis: {z: 1.0}, roll_angle: 0.0, distance: 0.20, pointing_tolerance: 0.10, roll_tolerance: 0.15, distance_tolerance: 0.02, execution_backend: facing, use_stpik: true, execute: true}"
```

The facing planner uses the grasping frames directly on all four facing tasks.
The pose tasks are disabled in facing mode. For either action,
`execute: false` requests a plan before execution.
The controller caps arm velocity at 0.6 rad/s and the planners use
conservative velocity and acceleration scaling.

Planning target markers and path visualization start by default with
`planning:=true` in TPIK bringup. Set `planning_markers:=false` to disable
them. Launch `ros2 launch g1_bringup g1_gcs.launch.py` to
view the Cartesian and bimanual planning targets and paths in RViz.
