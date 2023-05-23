
# Setup for Ubuntu 18

## Install CUDA, CUDNN, TensorRT (only needed for laptop and desktop)
CUDA 10.2, cuDNN 8.0, TensorRT 7.1.3 (Jetpack 4.5.1)
* please use the deb method for laptop/desktop
* use``` sudo apt-get install cuda-toolkit-10-2 ``` (using ``` install cuda ```can break your GPU driver) 

## Cmake 3.16.8 (required for CUDA compile, Please do NOT use cmake version > 3.20)
Build from source
```
sudo apt-get install build-essential libssl-dev
wget https://cmake.org/files/v3.16/cmake-3.16.8.tar.gz
tar xf cmake-3.16.8.tar.gz
cd cmake-3.16.8/  
./configure  
sudo make install  
```
Or install the latest cmake using APT:
https://apt.kitware.com/


## Install OSQP solver
ref: https://osqp.org/docs/get_started/sources.html
````
cd osqp
mkdir build
cd build
cmake -G "Unix Makefiles" ..
cmake --build .
sudo cmake --build . --target install
````


## remove opencv4 and install opencv3 (Jetson only)
```
sudo apt-get purge libopencv-dev
sudo gedit /etc/apt/sources.list.d/nvidia-l4t-apt-source.list
comment the two lines (this will set the default opencv version to 3)
sudo apt update
sudo apt-get install libopencv-dev
```
## Other dependencies
```
sudo apt install libfmt-dev libcpprest-dev
sudo apt-get install libnl-3-dev pkg-config libhwloc5 libhwloc-dev libnl-genl-3-dev
sudo apt install geographiclib-tools

sudo apt-get install python3-pip python3-yaml
pip3 install rospkg catkin_pkg
sudo apt-get install python-catkin-tools python3-dev python3-numpy python3-catkin-tools
```


## Download egm2008-1 file for GPS height calculation
```
wget https://sourceforge.net/projects/geographiclib/files/geoids-distrib/egm2008-1.tar.bz2
```
extract the file manually and move the geoids folder
```
sudo mv <extracted geoids folder path>/geoids/ /usr/share/GeographicLib/
```

## Install glog (google logging)
```
git clone https://github.com/google/glog.git
cd glog
cmake -S . -B build -G "Unix Makefiles"
cmake --build build
sudo cmake --build build --target install

```

##  install eigen3
```
cd && wget https://gitlab.com/libeigen/eigen/-/archive/3.3.7/eigen-3.3.7.tar.gz \
mkdir eigen && tar --strip-components=1 -xzvf eigen-3.3.7.tar.gz -C eigen #Decompress\
cd eigen && mkdir build && cd build && cmake .. && make && sudo make install #Build and install\
cd && rm -rf 3.3.7.tar.gz && rm -rf eigen #Remove downloaded and temporary files
```
# python pkgs
```
sudo apt update
sudo apt install python-pip python3-pip
pip install --upgrade pip
pip3 install --upgrade pip
pip install gdown
```
# ROS pkgs
## ROS melodic
### install link:http://wiki.ros.org/melodic/Installation/Ubuntu

## ROS pkgs
```
sudo apt-get install ros-$ROS_DISTRO-jsk-common ros-$ROS_DISTRO-jsk-recognition-msgs ros-$ROS_DISTRO-gps-common ros-$ROS_DISTRO-jsk-rviz-plugins libgeographic-dev ros-$ROS_DISTRO-geographic-msgs libpugixml-dev ros-$ROS_DISTRO-nmea-msgs libeigen3-dev ros-$ROS_DISTRO-grid-map ros-$ROS_DISTRO-cmake-modules libglew-dev libpcap-dev ros-$ROS_DISTRO-autoware-* ros-$ROS_DISTRO-lanelet2 ros-$ROS_DISTRO-tf2* ros-$ROS_DISTRO-unique-id ros-$ROS_DISTRO-ublox* ros-$ROS_DISTRO-pacmod-msgs ros-$ROS_DISTRO-automotive-* ros-$ROS_DISTRO-joy* ros-$ROS_DISTRO-usb-cam libcanberra-gtk-module libcanberra-gtk3-module ros-$ROS_DISTRO-tf2-sensor-msgs ros-$ROS_DISTRO-lanelet2-core ros-$ROS_DISTRO-lanelet2-io ros-$ROS_DISTRO-lanelet2-maps ros-$ROS_DISTRO-lanelet2-projection ros-$ROS_DISTRO-lanelet2-* ros-$ROS_DISTRO-unique-id ros-$ROS_DISTRO-can-msgs ros-$ROS_DISTRO-socketcan-bridge ros-$ROS_DISTRO-velodyne-* ros-$ROS_DISTRO-roswww ros-$ROS_DISTRO-joint-state-publisher-gui ros-$ROS_DISTRO-nmea-navsat-driver ros-$ROS_DISTRO-mavros ros-$ROS_DISTRO-mavros-extras
```
## If Lord IMU:
```
sudo apt install ros-melodic-microstrain-mips-dbgsym
```
to tether udv.

## If velodyne:
```
sudo apt-get install ros-$ROS_DISTRO-velodyne
```
## If Intel Realsense
```
sudo apt-get install ros-$ROS_DISTRO-realsense2-camera \
sudo apt-get install librealsense2*  (ref: https://m.tqwba.com/x_d/jishu/351157.html)
```
## If Hesai:
```
sudo apt install libpcap-dev libyaml-cpp-dev
```
## If Livox:
Install Livox-sdk from https://github.com/Livox-SDK/Livox-SDK


## Jackal setup
https://www.clearpathrobotics.com/assets/guides/melodic/jackal/jetson_xavier.html


## Sino M900 setup:
### check satellite connections:
On Browser, login on 192.168.1.112 with username "admin" and password "admin"

### Set data enncoding format
Choose "GPGGA" and "GPTRA"


### If error "Could not open port /dev/ttyUSB0: Permission denied: '/dev/ttyUSB0'" 
1. Fix it using: "sudo gpasswd --add ${USER} dialout"
2. If error still occurs, create a dianout group using: "newgrp dialout", then rerun #1.
(ref: https://askubuntu.com/questions/210177/serial-port-terminal-cannot-open-dev-ttys0-permission-denied)


### udev setup

````
sudo cp ./udev/sinan.rules /etc/udev/rules.d
sudo cp ./udev/ublox.rules /etc/udev/rules.d
sudo cp ./udev/smartcase.rules /etc/udev/rules.d
sudo cp ./udev/uvccam.rules /etc/udev/rules.d
sudo service udev reload
sudo service udev restart
````
