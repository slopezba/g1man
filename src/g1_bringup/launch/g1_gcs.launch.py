from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.logging import get_logger
from launch.substitutions import FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def launch_rqt(context):
    log = get_logger('g1_gcs')
    task_panel = IfCondition(LaunchConfiguration('task_priority_rqt')).evaluate(context)
    manager_panel = IfCondition(LaunchConfiguration('rqt_controller_manager')).evaluate(context)
    if not (task_panel or manager_panel):
        return []
    offscreen = context.environment.get('QT_QPA_PLATFORM') in ('offscreen', 'minimal')
    if not offscreen and not any(context.environment.get(name) for name in ('DISPLAY', 'WAYLAND_DISPLAY')):
        log.info('rqt panels skipped because no display is available.')
        return []
    actions = []
    if manager_panel:
        actions.append(Node(package='rqt_controller_manager', executable='rqt_controller_manager',
                            name='rqt_controller_manager', output='screen'))
    if task_panel:
        actions.append(ExecuteProcess(
            cmd=[FindExecutable(name='rqt'), '--standalone',
                 'task_priority_kinematic_control_rqt/TaskPriorityPanel'],
            additional_env={
                'TASK_PRIORITY_RQT_ROBOT_NAMESPACE': '',
                'TASK_PRIORITY_RQT_DESCRIPTION_PROFILE': 'g1',
            },
            name='task_priority_rqt', output='screen',
        ))
    return actions


def generate_launch_description():
    bringup = FindPackageShare('g1_bringup')
    teleop = IfCondition(LaunchConfiguration('teleop'))
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('markers', default_value='true'),
        DeclareLaunchArgument('teleop', default_value='true'),
        DeclareLaunchArgument('rqt_controller_manager', default_value='true',
                              description='Open the Controller Manager rqt when a display is available'),
        DeclareLaunchArgument('task_priority_rqt', default_value='true',
                              description='Open the Task Priority rqt when a display is available'),
        DeclareLaunchArgument('scene', default_value='dex3', choices=['dex3', 'zip_tie', 'legacy']),
        DeclareLaunchArgument('joy_device', default_value='0'),
        Node(
            package='rviz2', executable='rviz2',
            arguments=['-d', PathJoinSubstitution([bringup, 'config', 'g1.rviz'])],
            condition=IfCondition(LaunchConfiguration('rviz')), output='screen',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('task_priority_kinematic_control'), 'launch',
                'task_priority_target_markers.launch.py',
            ])),
            launch_arguments={
                'config_file': PathJoinSubstitution([bringup, 'config', 'g1_target_markers.yaml']),
                'world_frame': 'world',
                'task_topic_prefix': '/task_priority/tasks',
            }.items(),
            condition=IfCondition(LaunchConfiguration('markers')),
        ),
        Node(
            package='joy', executable='joy_node', name='joy_node',
            parameters=[{
                'device_id': ParameterValue(LaunchConfiguration('joy_device'), value_type=int),
                'deadzone': 0.05, 'autorepeat_rate': 20.0,
            }],
            condition=teleop, output='screen',
        ),
        Node(
            package='g1_teleop', executable='g1_teleop',
            parameters=[PathJoinSubstitution([
                FindPackageShare('g1_teleop'), 'config', 'g1_teleop.yaml',
            ]), {'scene': LaunchConfiguration('scene')}],
            condition=teleop, output='screen',
        ),
        OpaqueFunction(function=launch_rqt),
    ])
