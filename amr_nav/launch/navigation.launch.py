from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration,PathJoinSubstitution
from launch.actions import IncludeLaunchDescription,DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.conditions import IfCondition
import os

def generate_launch_description():
    pkg_amr_nav=get_package_share_directory("amr_nav")
    pkg_nav2_bringup=get_package_share_directory("nav2_bringup")
    pkg_collision_monitor=get_package_share_directory("nav2_collision_monitor")
    path_yaml= os.path.join(pkg_amr_nav, 'maps', 'machine_shop.yaml')
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    with_rviz = LaunchConfiguration('with_rviz', default='true')
    rviz_config=os.path.join(pkg_amr_nav,"config","nav_rviz.rviz")
    map_yaml_file_name = LaunchConfiguration('map',
                default=os.path.join(pkg_amr_nav, 'maps', 'machine_shop.yaml'))
    nav2_config_file = LaunchConfiguration('params', 
                    default=os.path.join(pkg_amr_nav, 'params', 'nav2_params.yaml'))
    map_yaml_file= PathJoinSubstitution([pkg_amr_nav, 'maps', map_yaml_file_name ])

    nav2_bringup_launch_file = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_nav2_bringup,"launch","bringup_launch.py")),
        launch_arguments={
            "map":map_yaml_file,
            "params_file":nav2_config_file,
            "use_sim_time":use_sim_time,
            "num_threads": "8",
            # 'use_composition': "False"
        }.items()
    )
    rviz = Node(package='rviz2',
                executable='rviz2',
                name='rviz',
    #				output='screen',
                arguments=['-d' + rviz_config],
                condition=IfCondition(with_rviz)
                )
    nav2_collision_monitor = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_collision_monitor,"launch","collision_monitor_node.launch.py")),
        launch_arguments={
            # "map":map_yaml_file,
            "params_file":nav2_config_file,
            "use_sim_time":use_sim_time,
            # "num_threads": "8"
        }.items()
    )
    
    return LaunchDescription([
        DeclareLaunchArgument("map",default_value=os.path.join(pkg_amr_nav, 'maps', 'machine_shop.yaml') ,description="map.yaml file"),
        DeclareLaunchArgument("params_file",default_value=nav2_config_file,description="params for nav2"),
        DeclareLaunchArgument("use_sim_time",default_value=use_sim_time,description="sim_time true or false"),
        nav2_bringup_launch_file,
        nav2_collision_monitor
    ])
