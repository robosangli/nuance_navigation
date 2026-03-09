# GPS-IMU Sensor Fusion for Vehicle Position Estimation
This repo contains the ROS2 package for a system developed for Northeastern University's ECEE 5554 - Robotic Sensing and Navigation class in the Fall of 2025.  This was developed using ROS2 Jazzy.

The system serves to determine the path of a moving car through inertial odometry.

Collaborators: Ananda, Ben, Jack.

## Data Collection
4 sets of data were collected as ROSbags: idle car, idle with engine on, driving in a small circle (as calibration), and driving around the city through traffic.


| Data             | Description                                            |
| ---------------- | ------------------------------------------------------ |
| `circle_data`    | Driving in a circle for magnetometer calibration       |
| `driving_data`   | Driving around Boston through traffic and signals      |
| `engine_on`      | Stationary with the engine on, accounting for vibration|
| `idle_car`       | Stationary with engine off for baseline                |


## Starting the System

For regular use, run
```bash
ros2 launch naunce_bringup nuance_system.launch.py
```

For testing the GPS driver, run
```bash
ros2 launch gps_driver gps_driver.launch.py
```
and for the VN IMU driver, run
```bash
ros2 launch vn_driver vn_driver.launch.py
```
