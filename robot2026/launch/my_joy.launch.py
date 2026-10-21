from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess

def generate_launch_description():
    return LaunchDescription([
        # 1. オムニホイール制御ノード (omni_node) を起動
        Node(
            package='robot2026', 
            executable='omni_node',
            name='omni_node',
            output='screen'
        ),

        # 2. /joy トピックのデータを別端末を開いて画面に流す
        ExecuteProcess(
            cmd=['gnome-terminal', '--', 'ros2', 'topic', 'echo', '/joy'],
            output='screen'
        ),

        # 3. micro_ros_agentを別端末で最後に起動
        ExecuteProcess(
            cmd=[
                'gnome-terminal', '--',
                'ros2', 'run', 'micro_ros_agent', 'micro_ros_agent', 
                'serial', '--dev', '/dev/ttyUSB0'
            ],
            output='screen'
        )
    ])
