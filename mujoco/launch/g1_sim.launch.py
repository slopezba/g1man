import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration


def start_simulation(context):
    share_dir = get_package_share_directory('g1_sim')
    simulator_dir = os.path.join(share_dir, 'simulator')
    sim_cmd = [
        sys.executable, 'unitree_mujoco.py', '--scene', LaunchConfiguration('scene').perform(context),
        '--brida-fixed-frame', LaunchConfiguration('brida_fixed_frame').perform(context),
    ]
    policy_cmd = [
        sys.executable, 'run_sim_ai_g1.py', '--policy-only',
        '--cmd-vel-topic', LaunchConfiguration('cmd_vel_topic').perform(context),
    ]

    if IfCondition(LaunchConfiguration('grasp_assist')).evaluate(context):
        sim_cmd.append('--grasp-assist')

    if IfCondition(LaunchConfiguration('fixed_grasp')).evaluate(context):
        sim_cmd.append('--fixed-grasp')

    if IfCondition(LaunchConfiguration('hang')).evaluate(context):
        sim_cmd.append('--hang')

    if IfCondition(LaunchConfiguration('headless')).evaluate(context):
        sim_cmd.append('--headless')

    if IfCondition(LaunchConfiguration('no_hand_joint_states')).evaluate(context):
        sim_cmd.append('--no-hand-joint-states')

    for option in ('legacy_udp_arms', 'perception_bridge', 'publish_joint_states'):
        if IfCondition(LaunchConfiguration(option)).evaluate(context):
            policy_cmd.append('--' + option.replace('_', '-'))

    process_env = {'PYTHONUNBUFFERED': '1'}
    simulator = ExecuteProcess(cmd=sim_cmd, cwd=simulator_dir, output='screen', additional_env=process_env)
    policy = ExecuteProcess(cmd=policy_cmd, cwd=share_dir, output='screen', additional_env=process_env)
    return [simulator, TimerAction(period=1.0, actions=[policy])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('cmd_vel_topic', default_value='/g1/cmd_vel'),
        DeclareLaunchArgument('legacy_udp_arms', default_value='false'),
        DeclareLaunchArgument('perception_bridge', default_value='false'),
        DeclareLaunchArgument('publish_joint_states', default_value='false'),
        DeclareLaunchArgument('grasp_assist', default_value='false',
                              description='Enable capture and release in the zip-tie scene.'),
        DeclareLaunchArgument('brida_fixed_frame', default_value='pelvis'),
        DeclareLaunchArgument('scene', default_value='dex3', choices=['dex3', 'zip_tie', 'legacy']),
        DeclareLaunchArgument('no_hand_joint_states', default_value='false'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('fixed_grasp', default_value='true',
                              description='Hold the zip tie rigidly by software in the zip-tie scene.'),
        DeclareLaunchArgument('hang', default_value='false',
                              description='Weld the G1 pelvis to the world to validate kinematics.'),
        OpaqueFunction(function=start_simulation),
    ])
