cmake_minimum_required(VERSION 2.8.3)
project(sensing_launch)

find_package(catkin REQUIRED)

# Force Tier IV's fork version
find_package(velodyne_driver)
find_package(velodyne_pointcloud)

catkin_package()

install(
  DIRECTORY
    launch
    config
    data
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
