import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction, IncludeLaunchDescription
from launch.conditions import UnlessCondition, IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    use_gazebo = LaunchConfiguration('use_gazebo')
    map_name = LaunchConfiguration('map_name')
    use_external_control = LaunchConfiguration('use_external_control')
    launch_control = LaunchConfiguration('launch_control')

    # Optional auto-inclusion of the control_test launch file (PID + Pure Pursuit)
    control_launch_action = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('control_test'),
                'launch',
                'control_launch.py'
            )
        ),
        launch_arguments={'use_gazebo': use_gazebo}.items(),
        condition=IfCondition(launch_control)
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_gazebo',
            default_value='false',
            description='Set to true when running with Ignition Gazebo (disables fake_localization so Gazebo /odom is used)'
        ),
        DeclareLaunchArgument(
            'use_external_control',
            default_value='false',
            description='Set to true when using an external controller (e.g. control_test) to disable fake_control'
        ),
        DeclareLaunchArgument(
            'launch_control',
            default_value='false',
            description='Set to true to launch control_test (PID + Pure Pursuit) together with the planner'
        ),
        DeclareLaunchArgument(
            'map_name',
            default_value='map1',
            description='Track map to load in fake_perception: "map1" (New Shell Circuit Alpha), "map2" (New Shell Circuit Beta), or "gazebo" (Exact Gazebo track.dae)'
        ),

        # 1. Fake Perception (Publishes selected track & cylinder obstacles)
        Node(
            package='shell_test_nodes',
            executable='fake_perception',
            name='fake_perception',
            parameters=[{'map_name': map_name}],
            output='screen'
        ),

        # 2. Fake Localization (Only runs in standalone RViz mode; disabled when use_gazebo:=true)
        Node(
            package='shell_test_nodes',
            executable='fake_localization',
            name='fake_localization',
            condition=UnlessCondition(use_gazebo)
        ),

        # 3. Ackermann Path-Tracking Controller (Follows /planned_path using /odom -> publishes /cmd_vel)
        # Disabled when use_external_control:=true OR launch_control:=true
        Node(
            package='shell_test_nodes',
            executable='fake_control',
            name='fake_control',
            condition=UnlessCondition(use_external_control),
            output='screen'
        ),

        # 4. Global Planner (The Brain) - output='screen' shows logs
        Node(
            package='shell_planning',
            executable='global_planner',
            name='global_planner',
            output='screen'
        ),

        # 5. Planner Visualizer (Markers for RViz)
        Node(
            package='shell_visualization',
            executable='planner_visualizer',
            name='planner_visualizer'
        ),

        # 6. Optional Control Package Inclusion
        control_launch_action,

        # 7. Fake Supervisor (Sends Start Signal)
        TimerAction(
            period=3.0,
            actions=[
                Node(
                    package='shell_test_nodes',
                    executable='fake_supervisor',
                    name='fake_supervisor',
                    output='screen'
                )
            ]
        )
    ])