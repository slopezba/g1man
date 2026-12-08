import argparse
import json
import math
import os
import signal
import socket
import subprocess
import sys
import threading
import time
from contextlib import ExitStack

import numpy as np
import onnxruntime as ort
import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from unitree_sdk2py.core.channel import ChannelPublisher, ChannelSubscriber
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_

from simulator.config import DOMAIN_ID, initialize_dds

ARM_JOINTS = range(15, 29)
ARM_WEIGHT_INDEX = 29
ARM_TIMEOUT = 0.2
ARM_RELEASE_TIME = 0.5
VX_RANGE = (-0.4, 0.6)
VY_RANGE = (-0.3, 0.3)
YAW_RANGE = (-0.6, 0.6)
TWIST_TIMEOUT = 0.5
VELOCITY_TIME_CONSTANT = 0.2


class BaseVelocity:
    def __init__(self):
        self.lock = threading.Lock()
        self.target = np.zeros(3)
        self.filtered = np.zeros(3)
        self.twist_received_at = None

    def set_twist(self, msg):
        with self.lock:
            self.target[:] = (
                np.clip(msg.linear.x, *VX_RANGE),
                np.clip(msg.linear.y, *VY_RANGE),
                np.clip(msg.angular.z, *YAW_RANGE),
            )
            self.twist_received_at = time.monotonic()

    def set_key(self, key):
        keyboard_commands = {
            'w': (0, VX_RANGE[1]), 's': (0, VX_RANGE[0]),
            'a': (1, VY_RANGE[1]), 'd': (1, VY_RANGE[0]),
            'q': (2, YAW_RANGE[1]), 'e': (2, YAW_RANGE[0]),
        }
        with self.lock:
            if key == 'stop':
                self.target.fill(0)
            elif key in keyboard_commands:
                if self.twist_received_at is not None and time.monotonic() - self.twist_received_at > TWIST_TIMEOUT:
                    self.target.fill(0)
                axis, value = keyboard_commands[key]
                self.target[axis] = value
            else:
                return
            self.twist_received_at = None

    def step(self, now, dt):
        with self.lock:
            if self.twist_received_at is not None and now - self.twist_received_at > TWIST_TIMEOUT:
                self.target.fill(0)
                self.twist_received_at = None
            self.filtered += (1 - math.exp(-dt / VELOCITY_TIME_CONSTANT)) * (self.target - self.filtered)
            return dict(zip(('vx', 'vy', 'yaw'), self.filtered))

    def reset(self):
        with self.lock:
            self.target.fill(0)
            self.filtered.fill(0)
            self.twist_received_at = None


class PolicyNode(Node):
    def __init__(self, base_velocity, cmd_vel_topic, publish_joint_states):
        super().__init__('g1_sim_policy')
        topic = self.declare_parameter('cmd_vel_topic', cmd_vel_topic).value
        self.subscription = self.create_subscription(Twist, topic, base_velocity.set_twist, 10)
        self.pub = None
        if not publish_joint_states:
            return
        self.pub = self.create_publisher(JointState, '/joint_states', 10)
        # Nombres exactos del URDF de Unitree G1
        self.names = [
            "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint", "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
            "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint", "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
            "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint",
            "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint", "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint",
            "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint", "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint", "right_wrist_yaw_joint"
        ]

    def publish_state(self, q_list):
        if self.pub is None:
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.names
        msg.position = [float(x) for x in q_list]
        self.pub.publish(msg)

class HolosomaLocomotion:
    def __init__(self, model_path):
        self.session = ort.InferenceSession(model_path)
        self.input_name = self.session.get_inputs()[0].name
        
        self.default_angles = np.zeros(29, dtype=np.float32)
        self.default_angles[[0, 6]] = -0.312    
        self.default_angles[[3, 9]] = 0.669     
        self.default_angles[[4, 10]] = -0.363   
        self.default_angles[[15, 22]] = 0.2     
        self.default_angles[16] = 0.2           
        self.default_angles[23] = -0.2          
        self.default_angles[[18, 25]] = 0.6     

        self.last_action = np.zeros(29, dtype=np.float32)
        self.control_freq = 50 
        self.gait_period = 1.0 
        self.phase_dt = 2 * math.pi / (self.control_freq * self.gait_period)
        self.phase = np.array([0.0, math.pi], dtype=np.float32) 

    def get_target_positions(self, state, cmd, external_targets):
        cmd_mag = math.sqrt(cmd['vx']**2 + cmd['vy']**2 + cmd['yaw']**2)
        if cmd_mag < 0.01:
            self.phase = np.array([math.pi, math.pi], dtype=np.float32)
        else:
            self.phase = (self.phase + self.phase_dt) % (2 * math.pi)

        fake_joint_pos = np.array(state['joint_pos'])
        fake_joint_vel = np.array(state['joint_vel'])
        
        for i in range(29):
            if i in external_targets:
                fake_joint_pos[i] = self.default_angles[i] + (self.last_action[i] * 0.25)
                fake_joint_vel[i] = 0.0

        obs = np.zeros(100, dtype=np.float32)
        obs[0:29] = self.last_action                                  
        obs[29:32] = np.array(state['gyro']) * 0.25                   
        obs[32] = cmd['yaw']                                          
        obs[33:35] = [cmd['vx'], cmd['vy']]                           
        obs[35:37] = np.cos(self.phase)                               
        obs[37:66] = (fake_joint_pos - self.default_angles) 
        obs[66:95] = fake_joint_vel * 0.05              
        obs[95:98] = np.array(state['gravity'])                       
        obs[98:100] = np.sin(self.phase)                              
        
        action = self.session.run(None, {self.input_name: np.expand_dims(obs, axis=0)})[0].squeeze() 
        self.last_action = action
        return self.default_angles + (action * 0.25)


low_state = None
latest_arm_command = (None, 0.0)
external_arm_targets = {}


def state_callback(msg):
    global low_state
    low_state = msg


def arm_callback(msg):
    global latest_arm_command
    latest_arm_command = (msg, time.monotonic())


def quaternion_to_gravity(q):
    w, x, y, z = q[0], q[1], q[2], q[3]
    gx = -2 * (x*z - w*y)
    gy = -2 * (y*z + w*x)
    gz = -(1 - 2 * (x*x + y*y))
    return [gx, gy, gz]

def locomotion_listener(base_velocity, should_stop):
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(('0.0.0.0', 6000))
        server.listen(5)
        server.settimeout(0.1)
        while not should_stop():
            try:
                conn, _ = server.accept()
            except socket.timeout:
                continue
            with conn:
                conn.settimeout(0.1)
                try:
                    data = conn.recv(1024).decode('utf-8')
                    if data:
                        base_velocity.set_key(data)
                        conn.sendall(b"OK")
                except (OSError, UnicodeError):
                    continue


def external_arm_listener(should_stop):
    global external_arm_targets
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(('127.0.0.1', 9876))
        sock.settimeout(0.1)
        while not should_stop():
            try:
                data, _ = sock.recvfrom(1024)
                incoming_targets = json.loads(data.decode('utf-8'))
                external_arm_targets = {
                    i: float(incoming_targets[str(i)]) for i in ARM_JOINTS if str(i) in incoming_targets
                }
            except (OSError, ValueError, TypeError):
                continue


def spin_ros(executor, should_stop):
    while not should_stop():
        executor.spin_once(timeout_sec=0.1)


def stop_process(process):
    process.terminate()
    try:
        process.wait(timeout=0.5)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()


def main():
    parser = argparse.ArgumentParser(description="Run the G1 FastSAC locomotion policy.")
    parser.add_argument('--cmd-vel-topic', default='/g1/cmd_vel')
    parser.add_argument('--legacy-udp-arms', action='store_true')
    parser.add_argument('--publish-joint-states', action='store_true')
    parser.add_argument('--perception-bridge', action='store_true')
    parser.add_argument('--policy-only', action='store_true', help="Connect to an already running simulator.")
    parser.add_argument('--headless', action='store_true', help="Start MuJoCo without a viewer.")
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    def should_stop():
        return stopping

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    with ExitStack() as cleanup:
        try:
            run_policy(args, should_stop, cleanup)
        finally:
            stopping = True


def run_policy(args, should_stop, cleanup):
    script_dir = os.path.dirname(os.path.abspath(__file__))
    sim_dir = os.path.join(script_dir, 'simulator')
    model_path = os.path.join(script_dir, 'fastsac_g1_29dof.onnx')
    if not args.policy_only:
        sim_cmd = [sys.executable, 'unitree_mujoco.py']
        if args.headless:
            sim_cmd.append('--headless')
        sim_process = subprocess.Popen(sim_cmd, cwd=sim_dir)
        cleanup.callback(stop_process, sim_process)
        time.sleep(1.0)
        if should_stop():
            return

    os.environ.setdefault('ROS_DOMAIN_ID', str(DOMAIN_ID))
    initialize_dds()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    cleanup.callback(rclpy.try_shutdown)
    base_velocity = BaseVelocity()
    node = PolicyNode(base_velocity, args.cmd_vel_topic, args.publish_joint_states)
    cleanup.callback(node.destroy_node)
    executor = SingleThreadedExecutor()
    cleanup.callback(executor.shutdown)
    executor.add_node(node)
    ros_thread = threading.Thread(target=spin_ros, args=(executor, should_stop), daemon=True)
    ros_thread.start()
    cleanup.callback(ros_thread.join)

    if args.perception_bridge:
        process = subprocess.Popen([sys.executable, 'perception_bridge.py'], cwd=sim_dir)
        cleanup.callback(stop_process, process)

    keyboard_thread = threading.Thread(target=locomotion_listener, args=(base_velocity, should_stop), daemon=True)
    keyboard_thread.start()
    cleanup.callback(keyboard_thread.join)
    if args.legacy_udp_arms:
        udp_thread = threading.Thread(target=external_arm_listener, args=(should_stop,), daemon=True)
        udp_thread.start()
        cleanup.callback(udp_thread.join)

    state_sub = ChannelSubscriber("rt/lowstate", LowState_)
    state_sub.Init(state_callback, 10)
    arm_sub = ChannelSubscriber("rt/arm_sdk", LowCmd_)
    arm_sub.Init(arm_callback, 10)
    pub = ChannelPublisher("rt/lowcmd", LowCmd_)
    pub.Init()

    controller = HolosomaLocomotion(model_path=model_path)
    dt = 1.0 / controller.control_freq
    kp = [40.18, 99.10, 40.18, 99.10, 28.50, 28.50]*2 + [40.18, 28.50, 28.50] + [14.25, 14.25, 14.25, 14.25, 16.78, 16.78, 16.78]*2
    kd = [2.56, 6.31, 2.56, 6.31, 1.81, 1.81]*2 + [2.56, 1.81, 1.81] + [0.91, 0.91, 0.91, 0.91, 1.07, 1.07, 1.07]*2

    print("[INFO] Esperando conexión con la simulación...")
    while low_state is None and not should_stop():
        time.sleep(0.1)
    if should_stop():
        return

    print("[INFO] ¡Control activo!")
    arm_weight = 0.0
    smoothed_arm_targets = {}
    while not should_stop():
        t_start = time.monotonic()
        state = low_state
        q_actual = [state.motor_state[i].q for i in range(29)]
        observation = {
            'gyro': state.imu_state.gyroscope,
            'gravity': quaternion_to_gravity(state.imu_state.quaternion),
            'joint_pos': q_actual,
            'joint_vel': [state.motor_state[i].dq for i in range(29)],
        }
        node.publish_state(q_actual)

        arm_msg, arm_received_at = latest_arm_command
        if arm_msg is not None and t_start - arm_received_at <= ARM_TIMEOUT:
            arm_weight = float(np.clip(arm_msg.motor_cmd[ARM_WEIGHT_INDEX].q, 0, 1))
        else:
            arm_weight = max(0.0, arm_weight - dt / ARM_RELEASE_TIME)

        if observation['gravity'][2] > -0.5:
            print("Caída detectada. Reseteando...")
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reset_socket:
                reset_socket.sendto(b"reset", ("127.0.0.1", 6005))
            base_velocity.reset()
            time.sleep(0.1)
            controller.phase = np.array([0.0, math.pi], dtype=np.float32)
            continue

        udp_targets = external_arm_targets
        masked_joints = ARM_JOINTS if arm_weight > 0 else udp_targets
        targets = controller.get_target_positions(observation, base_velocity.step(t_start, dt), masked_joints)

        cmd_msg = unitree_hg_msg_dds__LowCmd_()
        for i in range(29):
            motor = cmd_msg.motor_cmd[i]
            motor.mode = 1
            motor.q = targets[i]
            motor.dq = 0.0
            motor.kp = kp[i]
            motor.kd = kd[i]
            motor.tau = 0.0

            if i in ARM_JOINTS and arm_weight > 0:
                arm = arm_msg.motor_cmd[i]
                w = arm_weight
                motor.q = w * arm.q + (1 - w) * targets[i]
                motor.dq = w * arm.dq
                motor.kp = w * arm.kp + (1 - w) * kp[i] if arm.kp != 0 else kp[i]
                motor.kd = w * arm.kd + (1 - w) * kd[i] if arm.kp != 0 else kd[i]
                motor.tau = w * arm.tau
                smoothed_arm_targets.pop(i, None)
            elif i in udp_targets:
                previous = smoothed_arm_targets.get(i, q_actual[i])
                motor.q = smoothed_arm_targets[i] = 0.2 * previous + 0.8 * udp_targets[i]
            elif i in smoothed_arm_targets:
                motor.q = smoothed_arm_targets[i] = 0.95 * smoothed_arm_targets[i] + 0.05 * targets[i]
                if abs(motor.q - targets[i]) < 0.05:
                    del smoothed_arm_targets[i]

        pub.Write(cmd_msg)
        time.sleep(max(0.0, dt - (time.monotonic() - t_start)))


if __name__ == "__main__":
    main()
