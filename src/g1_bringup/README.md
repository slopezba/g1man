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


## Interactive targets and joystick

RViz hand markers publish targets in `world` to the left and right TPIK pose tasks.
**Teleop does not work in phase 1.** Although `teleop:=true` starts `joy_node` and
the installed `sura_teleop` node with the G1 parameter profile, the stock node
requires a base pose task in addition to the arm pose tasks. G1 phase 1 has no base
pose task. Support is planned for phase 2. Keep `teleop:=false` in phase 1.
The profile also names nominal tasks `left_nominal` and `right_nominal`.
The G1 profile maps both controller-manager clients to `/controller_manager`,
disables vehicle and legacy arm controller names, and uses `/joint_states`.

Xbox style mapping (indices match the configured `joy_node` message):

- Left stick button enters arm mode; right stick button exits to AUV mode.
- RB + D-pad left/right enables the left/right pose task; RB + D-pad down enables
  the base pose task. LB + the same D-pad directions disables the corresponding task.
- D-pad left/right without a modifier selects the left/right task for stick feedforward.
- X toggles the left nominal task; B toggles the right nominal task.
- With a hand selected, left stick axes 0/1 and right stick axes 3/4 provide
  Cartesian feedforward; triggers (axes 2 and 5) command the selected hand gripper
  when supported by the configured controllers.

Controller layout can vary by joystick driver; check `ros2 topic echo /joy` if
these indices do not match the device.
