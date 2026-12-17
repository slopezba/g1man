from pathlib import Path
import subprocess
from tempfile import NamedTemporaryFile

import yaml
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.logging import get_logger
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


FACING_TASKS = ('Facing_max_distance', 'Facing_pointing', 'Facing_roll', 'Facing_distance')
TASK_TOPIC_PREFIX = '/task_priority/tasks'


def launch_setup(context):
    facing = IfCondition(LaunchConfiguration('facing')).evaluate(context)
    if facing and LaunchConfiguration('scene').perform(context) != 'zip_tie':
        raise RuntimeError('facing:=true requires scene:=zip_tie')

    bringup = Path(FindPackageShare('g1_bringup').perform(context))
    xacro = bringup / 'urdf' / 'g1_ros2_control.urdf.xacro'
    controllers = bringup / 'config' / 'g1_controllers_humble.yaml'
    use_mock = LaunchConfiguration('use_mock').perform(context)
    world_tf = IfCondition(LaunchConfiguration('publish_world_tf')).evaluate(context)
    description = subprocess.check_output(
        [FindExecutable(name='xacro').perform(context), str(xacro), f'use_mock:={use_mock}'],
        text=True,
    )

    # TPIK needs a local copy before configure runs inside the controller manager executor.
    parameters = yaml.safe_load(controllers.read_text(encoding='utf-8'))
    tpik_parameters = parameters['task_priority_controller']['ros__parameters']
    tpik_parameters['robot_description'] = description
    facing_nodes = []
    if facing:
        for task in FACING_TASKS:
            tpik_parameters[f'tasks.{task}.enabled'] = True
        for task in ('left_pose', 'right_pose'):
            tpik_parameters[f'tasks.{task}.enabled'] = False
        facing_nodes.extend([
            Node(
                package='sura_manipulation_actions', executable='facing_offset_relay.py',
                name='zip_tie_facing_offsets', output='screen',
                parameters=[{
                    'task_topic_prefix': TASK_TOPIC_PREFIX,
                    'head_insertion_pose_topic': '/g1/brida/head_insertion_pose',
                    'tip_pose_topic': '/g1/brida/tip_pose',
                    # As in the submarines, both poses are in the controlled hand frame
                    # (here the grasping frames).
                    'insertion_shift': 0.11,
                }],
            ),
            Node(
                package='sura_manipulation_actions', executable='enable_task_offsets.py',
                output='screen',
                parameters=[{
                    'controller_node': '/task_priority_controller',
                    'parameters': [f'tasks.{task}.use_{side}_offset'
                                   for task in FACING_TASKS for side in ('left', 'right')],
                }],
            ),
        ])
    with NamedTemporaryFile(
        mode='w', encoding='utf-8', prefix='g1_controllers_', suffix='.yaml', delete=False,
    ) as stream:
        yaml.safe_dump(parameters, stream)
        runtime_parameters = Path(stream.name)

    def cleanup_parameters(_context):
        runtime_parameters.unlink(missing_ok=True)
        return []

    def spawner(name, *options):
        return Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                name, '--controller-manager', '/controller_manager',
                '--param-file', str(runtime_parameters), *options,
            ],
            output='screen',
        )

    tpik_loader = spawner('task_priority_controller', '--load-only')

    def configure_tpik(event, _context):
        if event.returncode != 0:
            get_logger('g1_bringup').error('TPIK could not be loaded')
            return []
        return [Node(package='g1_bringup', executable='configure_tpik.py', output='screen')]

    planners = []
    if IfCondition(LaunchConfiguration('planning')).evaluate(context):
        for mode, backend in [('single_arm', 'pose')] + ([('bimanual', 'facing')] if facing else []):
            planners.append(GroupAction(actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(PathJoinSubstitution([
                        FindPackageShare('sura_manipulation_actions'), 'launch',
                        'manipulation_cartesian_actions.launch.py',
                    ])),
                    launch_arguments={
                        'description_profile': 'g1',
                        'robot_namespace': '',
                        'xacro_arguments': f'use_mock:={use_mock}',
                        'planner_mode': mode,
                        'execution_backend': backend,
                        'autostart': 'true',
                        'launch_marker_visualization': LaunchConfiguration('planning_markers'),
                        'launch_planning_markers': LaunchConfiguration('planning_markers'),
                        # Both modes share one marker server and visualization relay.
                        'launch_shared_marker_nodes': 'false' if facing and mode == 'single_arm' else 'true',
                    }.items(),
                ),
            ]))

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup_parameters)])),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('g1_sim'), 'launch', 'g1_sim.launch.py',
            ])),
            condition=IfCondition(LaunchConfiguration('start_sim')),
            launch_arguments={
                'headless': LaunchConfiguration('headless'),
                'scene': LaunchConfiguration('scene'),
                'grasp_assist': LaunchConfiguration('grasp_assist'),
                'brida_fixed_frame': 'world' if world_tf else 'pelvis',
                'no_hand_joint_states': LaunchConfiguration('no_hand_joint_states'),
            }.items(),
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': ParameterValue(description, value_type=str)}],
            output='screen',
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[str(controllers)],
            remappings=[('~/robot_description', '/robot_description')],
            output='screen',
        ),
        Node(package='g1_bringup', executable='static_navigator.py', output='screen'),
        Node(
            package='g1_bringup', executable='world_frame_publisher.py',
            name='world_frame_publisher',
            parameters=[{
                'world_frame': 'world',
                'root_frame': 'pelvis',
                'anchor_frame': 'torso_link',
                'rate': 50.0,
            }],
            condition=IfCondition(LaunchConfiguration('publish_world_tf')),
            output='screen',
        ),
        spawner('joint_state_broadcaster'),
        spawner('imu_sensor_broadcaster'),
        RegisterEventHandler(OnProcessExit(target_action=tpik_loader, on_exit=configure_tpik)),
        tpik_loader,
        *facing_nodes,
        *planners,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('task_priority_kinematic_control'), 'launch',
                'task_priority_target_markers.launch.py',
            ])),
            launch_arguments={
                'config_file': str(bringup / 'config' / 'g1_target_markers.yaml'),
                'world_frame': 'world',
                'task_topic_prefix': TASK_TOPIC_PREFIX,
            }.items(),
            condition=IfCondition(LaunchConfiguration('markers')),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', str(bringup / 'config' / 'g1.rviz')],
            condition=IfCondition(LaunchConfiguration('rviz')),
            output='screen',
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_mock', default_value='false'),
        DeclareLaunchArgument('start_sim', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('markers', default_value=LaunchConfiguration('rviz')),
        DeclareLaunchArgument('publish_world_tf', default_value='true'),
        DeclareLaunchArgument('grasp_assist', default_value='false',
                              description='Enable capture and release in the zip-tie scene.'),
        DeclareLaunchArgument('scene', default_value='dex3', choices=['dex3', 'zip_tie', 'legacy']),
        DeclareLaunchArgument('facing', default_value='false',
                              description='Enable the bimanual facing tasks in the zip-tie scene.'),
        DeclareLaunchArgument('planning', default_value='false',
                              description='Start and activate the Cartesian planning action servers.'),
        DeclareLaunchArgument('planning_markers', default_value='true',
                              description='Start planning markers when planning is enabled.'),
        DeclareLaunchArgument('no_hand_joint_states', default_value='false'),
        DeclareLaunchArgument('headless', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])
