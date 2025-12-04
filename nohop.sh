nohup bash -lc '
    source /opt/ros/humble/setup.bash
    source ~/wfp_amr_ws/install/setup.bash
    ros2 launch amr_bringup robot_bringup.launch.py 
     ' > ~/bringup.out 2>&1 < /dev/null &


nohup bash -lc '
    source /opt/ros/humble/setup.bash
    source ~/wfp_amr_ws/install/setup.bash
    ros2 launch amr_nav navigation.launch.py 
     ' > ~/navigation.out 2>&1 < /dev/null &

nohup bash -lc '
    source /opt/ros/humble/setup.bash
    source ~/wfp_amr_ws/install/setup.bash
    ros2 run amr_bringup endurance_uptime_runner.py 
     ' > ~/endurance.out 2>&1 < /dev/null &


