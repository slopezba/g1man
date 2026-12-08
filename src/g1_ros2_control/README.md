# G1 ros2_control hardware

`g1_ros2_control/G1Sdk2System` reads `unitree_hg/msg/LowState` on
`/lowstate`. It exports position, velocity, and estimated effort for
all 29 motors, plus quaternion, gyro, and accelerometer data.
Only the 14 arm motors export commands. Each can be claimed in
position or velocity mode. Velocity mode integrates from the measured
position at the switch and both modes respect the configured position
limits. An unset (NaN) command holds the last target.

The plugin publishes `unitree_hg/msg/LowCmd` on `/arm_sdk`. The CRC
uses the Unitree HG layout and the blend weight occupies motor slot 29.
Hardware activation waits up to 5 seconds for fresh state and ramps in
from the measured arm pose. Hardware deactivation holds the last
targets while ramping the blend down to zero. A stale LowState causes a
read error and stops the normal command stream.

Hardware parameters are `lowstate_topic` (default `/lowstate`),
`arm_sdk_topic` (default `/arm_sdk`), `lowstate_timeout` (default
0.2 s), and `weight_ramp_time` (default 1.0 s). Each joint needs a
unique `motor_index`. Arm joints also need `kp`, `kd`, and position
command limits. See [g1_bringup](../g1_bringup/README.md) for the ready-to-use configuration.
