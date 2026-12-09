# G1 joystick teleoperation

Start the robot stack and the ground-control station in separate terminals with
the same sourced ROS workspace and DDS environment.

```bash
ros2 launch g1_bringup g1_tpik.launch.py scene:=zip_tie
ros2 launch g1_bringup g1_gcs.launch.py scene:=zip_tie
```

| Xbox-style input | Action |
|---|---|
| RB + Y | Toggle the task-priority controller |
| RB + D-pad left / right | Enable and select the left / right hand task |
| LB + D-pad left / right | Disable the left / right hand task |
| Right stick up/down and left/right | Move the selected hand along X and Y |
| Left stick up/down and left/right | Move along Z and rotate in yaw |
| LB + right stick left/right and up/down | Rotate in roll and pitch |
| RT | Close the selected hand |
| LT | Open the selected hand |

The two hand tasks can stay enabled together. Changing the selected hand clears
the previous hand's feedforward and leaves its target in place. Holding both
bumpers suppresses D-pad actions. Feedforward is expressed in `torso_link` and
goes to zero after 0.5 seconds without a joystick message.

At full trigger press, closure changes by 1.0 per second by default. Each
hand starts at the closed end of its pose range in the `zip_tie` scene.
The scene's closed poses match the simulator's left Z-face support pinch
and right strip pinch 15 cm from the free tip.
After its first trigger command, the node keeps publishing that hand's
command even when the trigger is released or the other hand is selected.
The topics are `/dex3/left/cmd` and `/dex3/right/cmd`.

The GCS runs RViz, interactive hand markers, and joystick teleop by default.
It also opens both rqt panels when a display is available.
Use `joy_device:=1` for the second joystick, or `rviz:=false`,
`markers:=false` and `teleop:=false` to disable individual components.
The indices, scales, gains and ROS interfaces are in
[`config/g1_teleop.yaml`](config/g1_teleop.yaml). Use `ros2 topic echo /joy` to
check the layout reported by the joystick driver.
