from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    use_gazebo = LaunchConfiguration('use_gazebo')
    state_topic = PythonExpression(["'/odom' if '", use_gazebo, "' == 'true' else '/state'"])
    state_remappings = [('/state', state_topic)]

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_gazebo',
            default_value='false',
            choices=['true', 'false'],
            description='Use odometry and velocity commands from the Gazebo simulator interface.',
        ),

        # 1. Path Publisher Node (The Track)
        # Node(
        #     package='control_test',
        #     executable='path_node',
        #     name='path_node'
        # ),
        
        # 2. PID Longitudinal Node (Throttle Control)
        Node(
            package='control_test',
            executable='pid_node',
            name='pid_node',
            parameters=[{'use_gazebo': ParameterValue(use_gazebo, value_type=bool)}],
            remappings=state_remappings,
        ),
        
        # 3. Pure Pursuit Lateral Node (Steering Control)
        Node(
            package='control_test',
            executable='pure_node',
            name='pure_node',
            parameters=[{'use_gazebo': ParameterValue(use_gazebo, value_type=bool)}],
            remappings=state_remappings,
        ),

        # 4. Odometry & Physics Node (The "Virtual" Car)
        # This node provides the TF transform to solve the Fixed Frame issue
        Node(
            package='control_test',
            executable='odom_node',
            name='odom_node',
            condition=UnlessCondition(use_gazebo),
        ),

        # Node(
        #     package='control_test',
        #     executable='pid_tuner',
        #     name='pid_tuner',
        #     remappings=state_remappings,
        #     output='screen'
        # ),

        # 5. Open RViz2 automatically
        ExecuteProcess(
            cmd=['rviz2'],
            output='screen'
        )
    ])


""" 
cd shellsim/Shell-AI-control
colcon build --packages-select control_test
source install/setup.bash
ros2 launch control_test control_launch.py



"""
