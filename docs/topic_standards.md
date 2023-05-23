# Sensor topics standards

## Image
* traffic light camera
```
/sensing/camera/traffic_light/image_raw
/sensing/camera/traffic_light/camera_info
```

## Lidar
```
/sensing/lidar/pointcloud
```

## IMU
```
/sensing/imu/imu_data
```

## GNSS
```
/sensing/gnss/ublox/nav_sat_fix
```

## radar
raw radar outputs:
```
/detection/radar/objects
```
filter radar outputs:
```
/detection/radar/objects_filtered
```


## ultra sonic sensor

### Front raw sensor_msgs/Range (assuming 4 sensors)

```
input_ultra_sonic_left_outer   /sensing/range0
input_ultra_sonic_left_center  /sensing/range1
input_ultra_sonic_right_center /sensing/range2
input_ultra_sonic_right_outer  /sensing/range3
```

### Converted ros topic
