import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource  # Make sure both are imported
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import FrontendLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare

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
    imu_launch = os.path.join(
        get_package_share_directory('bno085_uart_rvc'),
        'launch',
        'bno085.launch.py'
    )
    fls_cfg = os.path.join(
        get_package_share_directory('filtered_laser_scan'), 'config', 'laser_filter.yaml'
    )
    lidar_odom_pkg = os.path.join(
        get_package_share_directory('rf2o_laser_odometry'), 'launch', 'rf2o_laser_odometry.launch.py'
    )
    ui_pkg = os.path.join(
        get_package_share_directory('ui_package'), 'launch', 'ui.launch.py'
    )
    nav_pkg = os.path.join(
        get_package_share_directory('amr_nav'), 'launch', 'navigation.launch.py'
    )
    cloud_filter_cfg = os.path.join(
        get_package_share_directory('cloud_filter'), 'config', 'cloud_filter.yaml'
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
    imu_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(imu_launch)
    )
    battery_bms = IncludeLaunchDescription(
        FrontendLaunchDescriptionSource(battery_bms_launch),  # Wrap XML file with LaunchDescriptionSource
        launch_arguments={'port': "/dev/bms"}.items()  # Pass arguments correctly
    )
    filtered_laser_scan = Node(
        package='filtered_laser_scan',
        executable='bounding_box_laser',
        name="filtered_laser_scan"
    )
    obstacle_stop_node =Node(
        package='amr_nav',
        executable="obstacle_stop.py",
        name="obstacle_stop_node",
        parameters=[{
              "lidar_frame":"laser" ,
  "robot_length":0.62 ,
  "robot_width":0.57
        }]
    )
    icp_odometry_node = Node(
    package='rtabmap_odom',
    executable='icp_odometry',
    name='icp_odometry',
    output='screen',
    parameters=[{
        'publish_tf': False,
        'frame_id': 'base_link',
        'odom_frame_id': 'odom',
        
        # --- FIX: Convert numerical parameters to strings ---
        'Icp/VoxelSize': '0.08',                            # Convert float to string
        'Icp/MaxCorrespondenceDistance': '0.35',             # Convert float to string
        'Icp/Iterations': '30',                             # Convert integer to string
        'Icp/PointToPlane': 'true',                         # Convert boolean to string (use lowercase)
        # 'log_to_rosout_level': '3',                       # Keep as string
        'wait_for_transform': 2.4,                        # Convert float to string
        # 'guess_frame_id': 'odom',
        
        # --- Add Reg/Force3DoF as previously recommended (as string) ---
        'Reg/Force3DoF': 'true', 
    }],
    remappings=[('/odom',"lidar/odom"),('/scan','/filtered_scan')],
    arguments=['--ros-args', '--log-level', 'warn'],
    )
    odom_ekf_filter_launch = os.path.join(
        get_package_share_directory('amr_nav'),
        "launch","odom_filter.launch.py"
    )
    odom_fused = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(odom_ekf_filter_launch)
    )
    lidar_odom = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(lidar_odom_pkg)
    )
    ui_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(ui_pkg)
    )
    nav_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav_pkg)
    )
    realsense_launch = IncludeLaunchDescription(
    PythonLaunchDescriptionSource([
        FindPackageShare('realsense2_camera'), '/launch/rs_launch.py'
    ]),
    launch_arguments={
        # keep IMU if you like (not used by VO)
        'enable_gyro': 'true',
        'enable_accel': 'true',
        'unite_imu_method': '2',
        'gyro_fps': '200',
        'accel_fps': '200',

        # frames
        'base_frame_id': 'base_link',

        # depth-only cloud & no-texture warnings gone
        'enable_depth': 'true',
        'enable_color': 'true',
        'pointcloud.enable': 'true',
        # 'pointcloud.stream_filter':'1',
        # 'pointcloud.allow_no_texture_points': 'true',
        # 'pointcloud.texture_stream': 'RS2_STREAM_ANY',
        'align_depth.enable': 'true',

        # lighter, stable profiles
        'depth_module.depth_profile': '640x480x6',
        'rgb_camera.color_profile': '640x480x6',
        # 'depth_fps':'10',
        # 'color_fps':'10',
        'depth_qos':"SENSOR_DATA",
        'pointcloud.pointcloud_qos':'SENSOR_DATA',
        'imu_qos':"PARAMETER_EVENTS",
        "gyro_qos":"PARAMETER_EVENTS",
        "accel_qos":"PARAMETER_EVENTS",

        # built-in denoising (helps floor speckle)
        # 'decimation_filter.enable': 'true',
        # 'decimation_filter.filter_magnitude': '2',   # 2 or 4; higher = sparser
        # 'spatial_filter.enable': 'true',
        # 'temporal_filter.enable': 'true',
        # 'hole_filling_filter.enable': 'true',

        # clip far junk (meters, 0 disables)
        # 'clip_distance': '4.0',

        # projector / exposure (optional)
        # 'depth_module.emitter_enabled': '2',   # 0=off,1=on,2=auto
        # 'depth_module.enable_auto_exposure': 'true',
    }.items()
)
    # blvr_stop_server=Node(
    #     package='amr_nav',
    #     executable="obstacle_stop.py",
    #     name="obstacle_stop_node"
    # )
    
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
    filtered_laser_scan_node = Node(
        package='filtered_laser_scan',
        executable='bounding_box_laser',
        name='filtered_laser_scan',
        output='screen',
        parameters=[fls_cfg],
        remappings=[
            ('scan', '/scan'),
            ('scan_filtered', '/filtered_scan'),
        ],
        arguments=['--ros-args', '--log-level', 'info']
    )

    bno_uart_node = Node(
        package='amr_bringup',
        executable='bno_uart.py',
        name='bno_uart',
        output='screen',
        arguments=['--ros-args', '--log-level', 'info']
    )
    telescopic_rod_node = Node(
        package='rod_lift_controller',
        executable='lift_controller_node',
        name='rod_lift_controller',
        output='screen',
        arguments=['--ros-args', '--log-level', 'info']
    )
    # -------- NEW: cloud_filter node (equivalent to your ros2 run command) --------
    cloud_filter_node = Node(
        package='cloud_filter',
        executable='cloud_filter_node',
        name='cloud_filter_node',
        output='screen',
        parameters=[cloud_filter_cfg],
        # no remaps needed unless you want to change topics from YAML
        arguments=['--ros-args','--log-level', 'info']
    )

    return LaunchDescription([
        motor_driver,
        lidar_driver,
        battery_bms,
        filtered_laser_scan_node,
        cloud_filter_node,
        obstacle_stop_node,
        # icp_odometry_node,
        odom_fused,
        realsense_launch,
        # lidar_odom,
        # imu_driver,
        bno_uart_node,
        telescopic_rod_node,
        ui_launch,
        # nav_launch
        
    ])