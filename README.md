# AutowareArchitectureProposal.zjut
A new architecture based on autoware, testing in ZJUT.

## Table of Contents (will update tmr)

1. [Compile](#Compile)
2. [Tutorials](#Tutorials)

## Compile

### How to build and Compile
* Prerequisites enviorments ([Guide](docs/setup.md))  for details

* If you encounter boost [problem](https://github.com/PointCloudLibrary/pcl/issues/5052) (during PCL realted compile) after update libboost 

for x86_64 (tested on intel 10700K + 10900k )
```
catkin build -DBoost_LIBRARY_DIR_RELEASE=/usr/lib/x86_64-linux-gnu/ -DCMAKE_BUILD_TYPE=Release -DCATKIN_WHITELIST_PACKAGES="" -DCATKIN_ENABLE_TESTING=0 --summarize
```
for aarch64
```
catkin build -DBoost_LIBRARY_DIR_RELEASE=/usr/lib/aarch64-linux-gnu -DCMAKE_BUILD_TYPE=Release -DCATKIN_WHITELIST_PACKAGES="" -DCATKIN_ENABLE_TESTING=0 --summarize
```

## Tutorials 
(please see https://github.com/tier4/AutowareArchitectureProposal.proj/tree/ros1)
### Test only perception
```
roslaunch autoware_launch perception.launch vehicle_model:=hunter sensor_model:=waterloo map_path:=./src/ca_new_archi/configs/map/dr_yu
```
### Rosbag simulation demo
```
roslaunch autoware_launch logging_simulator.launch map_path:=/home/bruce/Downloads/new_arch_demo vehicle_model:=lexus sensor_model:=aip_xx1 rosbag:=true
```
### Planning Simulator
```
roslaunch autoware_launch planning_simulator.launch map_path:=/home/bruce/Downloads/new_arch_demo vehicle_model:=lexus sensor_model:=aip_xx1
```

## Auto run on boot ref (chinese)

```
https://blog.csdn.net/sj775973722/article/details/115267517
```
## Useful script
rosrun
```
rosrun image_transport republish compressed in:=(in_base_topic) raw out:=(out_base_topic)
```
roslaunch
```
<node name="republish" type="republish" pkg="image_transport" output="screen" args="compressed in:=/axis_camera raw out:=/axis_camera/image_raw" />
```

## Warning

* Be patient when using rqt_graph (way too many nodes and topics)
* Please be careful with Jetson AGX memory, CPU and GPU usage (launch modules seperately? testing in progress)
* turn the fan on using jtop (under ctrl tab select manual mode, and set fan to desired percentage)
