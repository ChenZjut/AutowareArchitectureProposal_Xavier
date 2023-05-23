cmake_minimum_required(VERSION 3.0.2)
project(image_projection_based_fusion)

add_compile_options(-std=c++14 -O3)

find_package(catkin REQUIRED COMPONENTS
  autoware_perception_msgs
  nodelet
  pcl_conversions
  pcl_ros
  roscpp
  sensor_msgs
  tf2
  tf2_sensor_msgs
  tf2_ros
  message_filters
  image_transport
  cv_bridge
)

find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)

catkin_package(
  INCLUDE_DIRS
    include
  LIBRARIES
    roi_detected_object_fusion
  CATKIN_DEPENDS
    autoware_perception_msgs
    nodelet
    pcl_conversions
    pcl_ros
    roscpp
    sensor_msgs
    tf2
    tf2_sensor_msgs
    tf2_ros
    message_filters
    image_transport
    cv_bridge
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
)

add_library(roi_detected_object_fusion src/roi_detected_object_fusion/roi_detected_object_fusion_nodelet.cpp)
target_link_libraries(roi_detected_object_fusion
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)
add_dependencies(roi_detected_object_fusion ${catkin_EXPORTED_TARGETS})

add_executable(roi_detected_object_fusion_node src/roi_detected_object_fusion/roi_detected_object_fusion_node.cpp)
target_link_libraries(roi_detected_object_fusion_node
  roi_detected_object_fusion
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)
add_dependencies(roi_detected_object_fusion_node ${catkin_EXPORTED_TARGETS})

install(
  TARGETS
    roi_detected_object_fusion_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(
  TARGETS
    roi_detected_object_fusion
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(FILES nodelets.xml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(
  DIRECTORY
    launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
