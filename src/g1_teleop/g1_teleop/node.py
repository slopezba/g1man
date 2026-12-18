"""G1 joystick control of the two TPIK pose tasks."""

from time import monotonic

import rclpy
from controller_manager_msgs.srv import ConfigureController, ListControllers, SwitchController
from geometry_msgs.msg import TwistStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Joy, JointState
from task_priority_kinematic_control.msg import TaskState
from rclpy.task import Future
from task_priority_kinematic_control.srv import ListTasks, SetTaskEnabled

from unitree_hg.msg import HandCmd, MotorCmd

from .mapping import (
    AXES, BUTTONS, SCALES, ZERO, HandClosure, JoyMapping, NominalControl,
    NOMINAL_ARM_AXES, NOMINAL_ARM_SCALES, NOMINAL_WRIST_AXES, NOMINAL_WRIST_SCALES,
)

LEFT_OPEN = (0., 0.314159, 0.523599, -0.471239, -0.523599, -0.471239, -0.523599)
RIGHT_OPEN = tuple(-angle for angle in LEFT_OPEN)
LEFT_CLOSED = (0.11202, 0.64378, 0.997048, -0.835114, -1.195131, -0.721917, -1.366926)
RIGHT_CLOSED = (-0.040689, -0.624559, -1.088481, 0.834313, 0.837935, 0.678682, 1.74389)
# Keep the zip-tie endpoints aligned with g1_sim standing_pose.py.
ZIP_TIE_LEFT_CLOSED = (-0.18695814, 1.04719755, 0.94719369, -0.14226136,
                       -1.32679801, -0.86516510, -0.00000141)
ZIP_TIE_RIGHT_CLOSED = (-0.26806372, -0.26002416, -1.53996340, 0.29412204,
                        1.74532925, 0.00390246, 1.74532925)


class G1Teleop(Node):
    def __init__(self):
        super().__init__('g1_teleop')

        def param(name, default):
            return self.declare_parameter(name, default).value

        self.mapping = JoyMapping(
            axes={key: param(f'axes.{key}', value) for key, value in AXES.items()},
            buttons={key: param(f'buttons.{key}', value) for key, value in BUTTONS.items()},
            scales={key: param(f'scales.{key}', value) for key, value in SCALES.items()},
            linear_gain=param('feedforward_linear_gain', 0.2),
            angular_gain=param('feedforward_angular_gain', 0.2),
            timeout=param('joy_timeout', 0.5),
        )
        self.task_ids = param('task_ids', ['left_pose', 'right_pose'])
        if len(self.task_ids) != 2 or len(set(self.task_ids)) != 2:
            raise ValueError('task_ids must specify two distinct pose tasks in left, right order')
        self.frame = param('command_frame', 'torso_link')
        self.controller = param('controller', 'task_priority_controller')
        self.service_timeout = param('service_timeout', 3.0)
        prefix = param('task_topic_prefix', '/task_priority/tasks').rstrip('/')
        self.publishers_by_task = {
            task: self.create_publisher(TwistStamped, f'{prefix}/{task}/feedforward', 1)
            for task in self.task_ids
        }
        zip_tie = param('scene', 'dex3') == 'zip_tie'
        initial_closure = float(zip_tie)
        closed_poses = (ZIP_TIE_LEFT_CLOSED, ZIP_TIE_RIGHT_CLOSED) if zip_tie else (LEFT_CLOSED, RIGHT_CLOSED)
        self.hand_closure_rate = param('hand_closure_rate', 1.0)
        self.hand_kp = param('hand_kp', 8.0)
        self.hand_kd = param('hand_kd', 0.1)
        self.hands = {}
        self.hand_publishers = {}
        for task, side, open_pose, closed_pose in zip(
                self.task_ids, ('left', 'right'), (LEFT_OPEN, RIGHT_OPEN), closed_poses):
            self.hands[task] = HandClosure(
                param(f'hand_open_pose.{side}', list(open_pose)),
                param(f'hand_closed_pose.{side}', list(closed_pose)), initial_closure)
            self.hand_publishers[task] = self.create_publisher(HandCmd, f'/dex3/{side}/cmd', 1)
        self.nominal_ids = param('nominal_task_ids', ['left_nominal', 'right_nominal'])
        self.nominal_arm_axes = param('nominal_arm_axes', list(NOMINAL_ARM_AXES))
        self.nominal_arm_scales = param('nominal_arm_scales', list(NOMINAL_ARM_SCALES))
        self.nominal_wrist_axes = param('nominal_wrist_axes', list(NOMINAL_WRIST_AXES))
        self.nominal_wrist_scales = param('nominal_wrist_scales', list(NOMINAL_WRIST_SCALES))
        self.nominal_deadzone = param('nominal_deadzone', 0.05)
        if len(self.nominal_ids) != 2 or len(set(self.nominal_ids)) != 2:
            raise ValueError('Two distinct nominal task IDs required')
        if (len(self.nominal_arm_axes) != 4 or len(self.nominal_arm_scales) != 4 or
                len(self.nominal_wrist_axes) != 3 or len(self.nominal_wrist_scales) != 3):
            raise ValueError('Nominal mapping requires four arm and three wrist axes and scales')
        self.nominals = {}
        self.nominal_publishers = {}
        self.nominal_selected = None
        self.restore_wait = None
        for task, side, roll in zip(self.nominal_ids, ('left', 'right'), (0.2, -0.2)):
            names = [f'{side}_{joint}_joint' for joint in (
                'shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow',
                'wrist_roll', 'wrist_pitch', 'wrist_yaw')]
            self.nominals[task] = NominalControl(
                param(f'nominal_joint_names.{side}', names),
                param(f'nominal_target.{side}', [0.2, roll, 0., 0.6, 0., 0., 0.]))
            self.nominal_publishers[task] = self.create_publisher(
                JointState, f'{prefix}/{task}/joint_command', 1)
            self.create_subscription(TaskState, f'{prefix}/{task}/state',
                                     self.on_nominal_state, 10)
        self.create_subscription(JointState, param('joint_states_topic', '/joint_states'),
                                 self.on_joint_state, qos_profile_sensor_data)
        self.last_tick = monotonic()
        self.list_controllers = self.create_client(
            ListControllers, param('list_controllers_service', '/controller_manager/list_controllers'))
        self.configure = self.create_client(
            ConfigureController, param('configure_controller_service', '/controller_manager/configure_controller'))
        self.switch = self.create_client(
            SwitchController, param('switch_controller_service', '/controller_manager/switch_controller'))
        self.list_tasks = self.create_client(ListTasks, param('list_tasks_service', '/list_tasks'))
        self.set_enabled = self.create_client(SetTaskEnabled, param('set_task_enabled_service', '/set_task_enabled'))

        self.active = False
        self.selected = None
        self.operation = None
        self.pending = None
        self.create_subscription(Joy, param('joy_topic', '/joy'), self.on_joy, qos_profile_sensor_data)
        self.create_timer(1 / param('rate', 20.0), self.tick)

    def publish(self, task, values=ZERO):
        if task is None:
            return
        message = TwistStamped()
        message.header.frame_id = self.frame  # A zero stamp selects the latest TF.
        (message.twist.linear.x, message.twist.linear.y, message.twist.linear.z,
         message.twist.angular.x, message.twist.angular.y, message.twist.angular.z) = values
        self.publishers_by_task[task].publish(message)

    def on_joy(self, message):
        edges = self.mapping.ingest(message.axes, message.buttons, monotonic())
        if self.operation is not None:
            return
        if edges.toggle:
            self.operation = self.toggle_controller()
        elif self.active and edges.nominal is not None:
            self.operation = self.toggle_nominal(self.nominal_ids[edges.nominal])
        elif self.active and edges.hand is not None:
            self.operation = self.change_task(self.task_ids[edges.hand], edges.enable)
        if self.operation is not None:
            self.stop_nominal()
            self.publish(self.selected)
            self.advance_operation()

    def advance_operation(self, response=None):
        try:
            client, request = self.operation.send(response)
            if client is None:
                self.pending = (None, request, monotonic() + self.service_timeout)
                return
            if not client.service_is_ready():
                raise RuntimeError(f'{client.srv_name} unavailable')
            self.pending = (client, client.call_async(request), monotonic() + self.service_timeout)
        except StopIteration:
            self.operation = self.pending = None
        except RuntimeError as error:
            self.fail_operation(error)

    def fail_operation(self, error):
        self.get_logger().warning(str(error))
        self.restore_wait = None
        self.operation.close()
        self.operation = self.pending = None

    def tick(self):
        now = monotonic()
        elapsed = now - self.last_tick
        self.last_tick = now
        hand_task = self.selected
        if self.nominal_selected is not None:
            hand_task = self.task_ids[self.nominal_ids.index(self.nominal_selected)]
        if self.active and self.pending is None and hand_task is not None:
            fresh_elapsed = min(elapsed, self.mapping.timeout)
            self.hands[hand_task].advance(
                self.mapping.hand_velocity(now) * self.hand_closure_rate * fresh_elapsed)
        for task, hand in self.hands.items():
            if hand.commanded:
                message = HandCmd()
                message.motor_cmd = [MotorCmd(mode=1, q=q, kp=self.hand_kp, kd=self.hand_kd)
                                     for q in hand.positions()]
                self.hand_publishers[task].publish(message)

        if self.pending is not None:
            client, future, deadline = self.pending
            if future.done():
                try:
                    self.advance_operation(future.result())
                except Exception as error:
                    self.fail_operation(error)
            elif monotonic() >= deadline:
                if client is not None:
                    client.remove_pending_request(future)
                self.fail_operation(f'{client.srv_name if client else "Nominal target confirmation"} timed out')
            return
        if self.active:
            if self.nominal_selected is not None:
                task = self.nominal_selected
                velocity = self.mapping.joint_velocity(
                    now, self.nominal_arm_axes, self.nominal_arm_scales,
                    self.nominal_wrist_axes, self.nominal_wrist_scales, self.nominal_deadzone)
                self.publish_nominal(task, self.nominals[task].command(
                    velocity, now, self.mapping.timeout))
            else:
                self.publish(self.selected, self.mapping.velocity(now))

    def toggle_controller(self):
        response = yield self.list_controllers, ListControllers.Request()
        state = next((item.state for item in response.controller if item.name == self.controller), None)
        self.active = state == 'active'
        self.selected = None
        self.nominal_selected = None
        if state == 'unconfigured':
            response = yield self.configure, ConfigureController.Request(name=self.controller)
            if not response.ok:
                raise RuntimeError(f'Could not configure {self.controller}')
        elif state not in ('active', 'inactive'):
            raise RuntimeError(f'{self.controller} is unavailable (state {state})')
        request = SwitchController.Request(strictness=SwitchController.Request.STRICT)
        request.timeout.sec = 2
        if self.active:
            request.deactivate_controllers = [self.controller]
        else:
            request.activate_controllers = [self.controller]
        response = yield self.switch, request
        if not response.ok:
            raise RuntimeError(f'Could not switch {self.controller}')
        self.active = not self.active
        if self.active:
            for task in self.nominal_ids:
                response = yield self.set_enabled, SetTaskEnabled.Request(task_id=task, enabled=False)
                if not response.success:
                    raise RuntimeError(response.message)
        self.get_logger().info(f'{self.controller}: {"active" if self.active else "inactive"}')

    def change_task(self, task_id, enable):
        response = yield self.list_tasks, ListTasks.Request()
        if not response.success:
            raise RuntimeError(response.message)
        task = next((item for item in response.tasks if item.id == task_id), None)
        if task is None:
            raise RuntimeError(f'Pose task {task_id} unavailable')
        if task.enabled != enable:
            request = SetTaskEnabled.Request(task_id=task_id, enabled=enable)
            response = yield self.set_enabled, request
            if not response.success:
                raise RuntimeError(response.message)
        if enable:
            self.nominal_selected = None
            self.selected = task_id
            self.get_logger().info(f'Selected {task_id}')
        elif self.selected == task_id:
            self.selected = None


    def on_joint_state(self, message):
        now = monotonic()
        positions = message.position
        if message.header.stamp.sec or message.header.stamp.nanosec:
            age = (self.get_clock().now() - Time.from_msg(message.header.stamp)).nanoseconds / 1e9
            if age < -0.05 or age > self.mapping.timeout:
                positions = []
        for task in self.nominals.values():
            task.feedback(list(message.name), positions, now)

    def on_nominal_state(self, message):
        if self.restore_wait is not None:
            task, future = self.restore_wait
            if message.id == task and list(message.target) == self.nominals[task].preset:
                self.restore_wait = None
                future.set_result(True)

    def publish_nominal(self, task, command):
        if command is not None:
            target, velocity = command
            message = JointState()
            message.header.stamp = self.get_clock().now().to_msg()
            message.name = self.nominals[task].names
            message.position = target
            message.velocity = velocity
            self.nominal_publishers[task].publish(message)

    def stop_nominal(self):
        if self.nominal_selected is not None:
            task = self.nominal_selected
            self.publish_nominal(task, self.nominals[task].command(
                [0.] * 7, monotonic(), self.mapping.timeout))

    def toggle_nominal(self, task):
        response = yield self.list_tasks, ListTasks.Request()
        if not response.success:
            raise RuntimeError(response.message)
        state = next((item for item in response.tasks if item.id == task), None)
        if state is None:
            raise RuntimeError(f'Nominal task {task} unavailable')
        enable = not state.enabled
        if not enable:
            response = yield self.set_enabled, SetTaskEnabled.Request(task_id=task, enabled=False)
            if not response.success:
                raise RuntimeError(response.message)
            if self.nominal_selected == task:
                self.nominal_selected = None
        future = Future()
        self.restore_wait = (task, future)
        self.publish_nominal(task, self.nominals[task].restore())
        yield None, future
        if enable:
            response = yield self.set_enabled, SetTaskEnabled.Request(task_id=task, enabled=True)
            if not response.success:
                raise RuntimeError(response.message)
            self.selected = None
            self.nominal_selected = task
        self.get_logger().info(f'{task}: {"enabled" if enable else "disabled"}')


def main():
    rclpy.init()
    node = G1Teleop()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.publish(node.selected)
            node.stop_nominal()
        node.destroy_node()
        rclpy.try_shutdown()
