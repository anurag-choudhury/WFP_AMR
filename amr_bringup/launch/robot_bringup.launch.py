import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource  # Make sure both are imported
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import FrontendLaunchDescriptionSource

def generate_launch_description():
    # Paths to individual launch files
    motor_driver_launch = os.path.join(
        get_package_share_directory('blvr_diffbot_bringup'),
        'launch',
        'blvr_diffbot.launch.py'
    )

    lidar_driver_launch = os.path.join(
        get_package_share_directory('rplidar_ros'),
        'launch',
        'rplidar_t1_launch.py'
    )
    battery_bms_launch = os.path.join(
        get_package_share_directory('daly_bms'),
        'launch',
        'daly_bms.launch.xml'
    )
    # realsense_launch = os.path.join(
    #     get_package_share_directory('realsense2_camera'),
    #     'launch',
    #     'rs_launch.py'
    # )
    # odom_ekf_filter_launch = os.path.join(
    #     get_package_share_directory('amr_nav'),
    #     "launch","odom_filter.launch.py"
    # )
    # ui_launch_file= os.path.join(
    #     get_package_share_directory('ui_package'),
    #     "launch","ui.launch.py"
    # )
    # nav_launch_file= os.path.join(
    #     get_package_share_directory("amr_nav"),
    #     "launch","navigation.launch.py"
    # )
    # realsense_camera = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(realsense_launch),
    #     launch_arguments={
    #         'enable_depth': 'false',
    #         'enable_color': 'false',
    #         'enable_infra1': 'false',
    #         'enable_infra2': 'false',
    #         'enable_gyro': 'true',
    #         'enable_accel': 'true',
    #         'unite_imu_method': '1'
    #     }.items()
    # )
    # Include individual launch files
    motor_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(motor_driver_launch)
    )

    lidar_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(lidar_driver_launch)
    )
    battery_bms = IncludeLaunchDescription(
        FrontendLaunchDescriptionSource(battery_bms_launch),  # Wrap XML file with LaunchDescriptionSource
        launch_arguments={'port': "/dev/ttyUSB0"}.items()  # Pass arguments correctly
    )
    
    # odom_fused = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(odom_ekf_filter_launch)
    # )
    # nav_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(nav_launch_file)
    # )
    
    # filtered_laser_scan = Node(
    #     package='filtered_laser_scan',
    #     executable='bounding_box_laser',
    #     name="filtered_laser_scan"
    # )
    # obstacle_stop_node =Node(
    #     package='amr_nav',
    #     executable="obstacle_stop.py",
    #     name="obstacle_stop_node"
    # )
    # ui_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(ui_launch_file)
    # )
    

    return LaunchDescription([
        motor_driver,
        lidar_driver,
        battery_bms
    ])