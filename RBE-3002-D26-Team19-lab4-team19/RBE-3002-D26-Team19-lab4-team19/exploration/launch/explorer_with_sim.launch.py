import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import launch_ros.actions
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution

def generate_launch_description():

    rviz_config_path = os.path.join(
        get_package_share_directory('planning'),
        'rviz',
        'lab3_config.rviz')

    # launch rviz2
    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_path], 
        parameters = [{'use_sim_time': True}],

    )

    pathplanner = Node(
        package = 'planning',
        executable = 'path_planner.py',
        name = 'path_planner',
        output = 'screen',
        parameters = [{'use_sim_time': True}],

    )

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('simulation'), 'launch'), '/world_test.launch.py']),
        launch_arguments = [
            ('use_sim_time', 'True')
        ]
    )
    
    controller = Node(
        package = 'control',
        executable = 'controller.py',
        name = 'controller',
        output = 'screen',
        parameters = [{'use_sim_time': True}],
        remappings = [('/move_base_simple/goal', '/robot_path')]
    )

    explorer = Node(
        package='exploration',
        executable= 'explorer.py',
        name= 'explorer',
        output= 'screen', 
        parameters = [{'use_sim_time': True}],

    )

    # /opt/ros/jazzy/share/slam_toolbox/config

    # slam = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         PathJoinSubstitution([
    #             FindPackageShare('nav2_bringup'),
    #             'launch',
    #             'slam_launch.py', 
                

    #         ])
    #     )
    # )    
    
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('slam_toolbox'), 'launch/'), 
            'online_async_launch.py', ]
        ), 
        launch_arguments= [
            ('slam_params_file', './src/RBE-3002-D26-Team19/exploration/mapper_params_localization.yaml'), 
            ('use_sim_time', 'True')
        ]
    )



    # map file path for simple_map
    map_file_path = os.path.join(
        get_package_share_directory('exploration'), 
        'ros2_map.yaml'
    )
    # map_server node
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{'yaml_filename':map_file_path}]
    )


        # path planner client node
    dummy_client = Node(
        package='planning',
        executable='dummy_planner_client.py',
        name='dummy_planner_client',
        output='screen',
    )




    return LaunchDescription([ # return all of the launch function
        gz_sim, 
        rviz2,
        pathplanner,
        controller,
        explorer,
        slam, 
        map_server,
        # dummy_client,  
    ])