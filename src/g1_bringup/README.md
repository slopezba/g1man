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

Launch renders the URDF once and supplies it to both robot_state_publisher
and TPIK. On Humble the YAML parser cannot infer a type for `active_base_dofs: []`.
The build generates a launch parameter file with that entry omitted.
Bringup loads TPIK, sets a typed empty integer array on its parameter
service, then configures it to inactive.


## Dex3 description and simulation

The robot description uses the Dex3 URDF. Each arm's seven-joint TPIK chain
runs from `torso_link` to `left_hand_palm_link` or `right_hand_palm_link`.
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

The left Dex3 fingers pinch the zip tie head, and the right fingers pinch
the strip 10 cm from its free tip. Set `grasp_assist:=true` on
`g1_tpik.launch.py` to enable grip welds. RViz shows the tie, the robot and
the two interactive targets. Use RB + Y to toggle TPIK, RB + D-pad
left/right to select and enable a hand, and LB + D-pad left/right to disable
it. RT closes the selected hand and LT opens it. The sticks command XYZ and
yaw, and LB + right stick commands roll and
pitch. See the [G1 teleop README](../g1_teleop/README.md) for the full map.

The GCS opens Controller Manager rqt when `DISPLAY` or `WAYLAND_DISPLAY` is
available. Select `/controller_manager` in the window to manage the robot's
controllers. Both rqt launch arguments default to `true`. Use
`rqt_controller_manager:=false` to disable that window and
`task_priority_rqt:=false` to suppress the Task Priority panel skip notice.
For headless use, also pass `rviz:=false`.

The installed Task Priority panel resolves its setup through
`TASK_PRIORITY_RQT_ROBOT_NAMESPACE` and `TASK_PRIORITY_RQT_DESCRIPTION_PROFILE`.
A robot namespace requires a matching bringup description. The empty namespace
falls back to the Alpha setup with `/alpha/controller/task_priority_controller`,
`/alpha/controller/task_priority/tasks` and
`/alpha/controller/task_priority/output`, plus `base_link` and the
`alpha_left/standard_jaws_tool` and `alpha_right/standard_jaws_tool` frames.
The G1 uses `/task_priority_controller`, `/task_priority/tasks`,
`/task_priority/output`, `torso_link`, and the two `*_hand_palm_link` frames.
The Solver tab can change the node used for parameter requests. Task topics
and arm frames still come from the profile, so the GCS skips the panel.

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
FastSAC and no pelvis support. It measures palm-relative drift and drops during
eight seconds of standing and a separate eight-second run with sinusoidal arm
motion starting at two seconds. In the contact scene, it also checks whether
the right hand retains the strip over a 20-second trial that opens the left
hand. The standing trial prints the head height in the pelvis frame every two
seconds.

```bash
python3 mujoco/simulator/check_zip_tie.py
python3 mujoco/simulator/check_zip_tie.py --grasp-assist
python3 mujoco/simulator/check_zip_tie.py --trial standing --standing-seconds 20
```
