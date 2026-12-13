# ros_morobot
1) Für die Verwendung in robot_bringup/config/bridge.yaml den Port und ip für microcotroller ändern.
2) Dann:
    source install/setup.bash
    colcon build --packages-select robot_bridge robot_bringup 
    ros2 launch robot_bringup bringup.launch.py 

3) Turbowrapper extension verwenden davor den server starten