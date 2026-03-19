from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import SetRemap

def generate_launch_description():

    rtabmap_launch = GroupAction(
        actions=[
            # Intercepts 'map' and pushes it to the absolute global '/map' topic
            SetRemap(src='/rtabmap/map', dst='/map'),
            
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    FindPackageShare('rtabmap_launch').find('rtabmap_launch') + '/launch/rtabmap.launch.py'
                ),
                launch_arguments={
                    'rgb_topic': '/camera/camera/color/image_raw',
                    'depth_topic': '/camera/camera/aligned_depth_to_color/image_raw',
                    'camera_info_topic': '/camera/camera/aligned_depth_to_color/camera_info',
                    'imu_topic': '/imu/data',
                    'qos_imu': '2',
                    'subscribe_scan': 'true',
                    'scan_topic': '/filtered_scan',
                    'odom_frame_id': 'odom',
                    'odom_topic': '/odom',
                    'frame_id': 'base_link',
                    'approx_sync': 'true',
                    'approx_sync_max_interval': '0.1',
                    'rtabmap_viz': 'false',
                    'wait_imu_to_init': 'false',
                    'visual_odometry': 'false',
                    'use_sim_time': 'false',
                    'wait_for_transform': '1.0',
                    'map_topic': '/map',  # Failsafe: explicitly tell RTAB-Map to use the global /map
                    'rtabmap_args': """--delete_db_on_start 
--RGBD/OptimizeMaxError 4.5 
--Reg/Force3DoF true 
--Reg/Strategy 1 
--Icp/PointToPlane true 
--Icp/VoxelSize 0.05
--Icp/MaxTranslation 0.3
--Icp/CorrespondenceRatio 0.3 
--RGBD/NeighborLinkRefining true 
--Vis/MaxFeatures 600 
--RGBD/LoopClosureThreshold 0.1 
--RGBD/LinearUpdate 0.15 
--RGBD/AngularUpdate 0.15 
--RGBD/ProximityBySpace false 
--Optimizer/Iterations 15 
--Mem/STMSize 40"""
                }.items()
            )
        ]
    )

    return LaunchDescription([
        rtabmap_launch
    ])