import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    use_gazebo = LaunchConfiguration('use_gazebo')
    map_name = LaunchConfiguration('map_name')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_gazebo',
            default_value='false',
            description='Set to true when running with Ignition Gazebo (disables fake_localization so Gazebo /odom is used)'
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
        Node(
            package='shell_test_nodes',
            executable='fake_control',
            name='fake_control',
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

        # 6. Fake Supervisor (Sends Start Signal)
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