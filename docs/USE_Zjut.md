    `
## ROS1 Final version tested in ZJUT

- bagfile is in [baidu drive](https://pan.baidu.com/s/1xAwPbsR4RCdY3j87bdZfeQ )(`code: nam6 `)
- pointcloud and vector map files are in release
- Yunle chassis has no URDF model, so I used hunter chassis. The parameter has been changed to Yunle
- I didn't write the conditional judgment. The relevant sensor driver code is currently commented to adjust whether it is a real car or a simulation.
- My car does not have Odom, so I tried two methods: one is to use the speed integral, and the other is to use the EKF filter in the ros package robot localization to fuse the Odom with IMU and twist.Details on attending two roslaunches under the driver folder:/driver/odom/launch/xxx.launch

```bash
$ roslaunch autoware_launch autoware.launch vehicle_model:=hunter sensor_model:=zjut_robot map_path:=/path/to/Zjut_map
$ rosbag play --clock xxx.bag /rslidar_points:=sensing/lidar/pointcloud /imu_data:=/sensing/imu/imu_data
```

