import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    del_sim_dir = get_package_share_directory('del_sim')
    del_ctrl_dir = get_package_share_directory('del_ctrl')

    params_file = os.path.join(del_ctrl_dir, 'config', 'bot_params.yaml')

    # 1. Include Gazebo simulation launch from del_sim
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(del_sim_dir, 'launch', 'sim.launch.py')
        )
    )

    # 2. Navigation Service Node (/go_to)
    nav_node = Node(
        package='del_ctrl',
        executable='nav_service_node',
        name='nav_service_node',
        output='screen',
        parameters=[params_file]
    )

    # 3. Cargo Action Node (/cargo_transfer)
    cargo_node = Node(
        package='del_ctrl',
        executable='cargo_action_node',
        name='cargo_action_node',
        output='screen',
        parameters=[params_file]
    )
    
    #4 gui 
    gui_node = Node(
        package='del_ctrl',
        executable='gui_node',
        name='bot_gui_node',
        output='screen'
   )

    return LaunchDescription([
        sim_launch,
        nav_node,
        cargo_node,
        gui_node
    ])
