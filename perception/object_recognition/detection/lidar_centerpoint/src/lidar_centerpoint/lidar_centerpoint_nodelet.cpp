// Copyright 2021 Tier IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "lidar_centerpoint/lidar_centerpoint_nodelet.hpp"

#include <lidar_centerpoint/centerpoint_config.hpp>
#include <lidar_centerpoint/preprocess/pointcloud_densification.hpp>
#include <lidar_centerpoint/ros_utils.hpp>
#include <lidar_centerpoint/utils.hpp>
#include <pcl_ros/transforms.h>

#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <memory>
#include <string>
#include <vector>

namespace
{
template <class T>
T getParam(const ros::NodeHandle & nh, const std::string & key, const T & default_value)
{
    T value;
    nh.param<T>(key, value, default_value);
    return value;
}
}

namespace centerpoint
{
LidarCenterPointNode::LidarCenterPointNode() {}

void LidarCenterPointNode::onInit()
{
    nh_ = getNodeHandle();
    private_nh_ = getPrivateNodeHandle();

    const float score_threshold =
            static_cast<float>(private_nh_.param<double>("score_threshold", 0.4));
    const float circle_nms_dist_threshold =
            static_cast<float>(private_nh_.param<double>("circle_nms_dist_threshold", 1.5));
    const std::string densification_world_frame_id = private_nh_.param<std::string>("densification_world_frame_id", "map");
    const int densification_num_past_frames = private_nh_.param<int>("densification_num_past_frames", 1);
    const std::string trt_precision = private_nh_.param<std::string>("trt_precision", "fp16");
    const std::string encoder_onnx_path = private_nh_.param<std::string>("encoder_onnx_path", " ");
    const std::string encoder_engine_path =
            private_nh_.param<std::string>("encoder_engine_path", " ");
    const std::string head_onnx_path = private_nh_.param<std::string>("head_onnx_path", " ");
    const std::string head_engine_path = private_nh_.param<std::string>("head_engine_path", " ");
    class_names_ = private_nh_.param<std::vector<std::string>>("class_names", {});
    rename_car_to_truck_and_bus_ = private_nh_.param<bool>("rename_car_to_truck_and_bus", true);
    has_twist_ = private_nh_.param<bool>("has_twist", false);

    const std::size_t point_feature_size =
            static_cast<std::size_t>(private_nh_.param<int>("point_feature_size", 4));
    const std::size_t max_voxel_size =
            static_cast<std::size_t>(private_nh_.param<int>("max_voxel_size", 40000));
    const auto point_cloud_range = private_nh_.param<std::vector<double>>("point_cloud_range", {-89.6, -89.6, -3.0, 89.6, 89.6, 5.0});
    const auto voxel_size = private_nh_.param<std::vector<double>>("voxel_size", {0.32, 0.32, 8.0});
    const std::size_t downsample_factor =
            static_cast<std::size_t>(private_nh_.param<int>("downsample_factor", 1));
    const std::size_t encoder_in_feature_size =
            static_cast<std::size_t>(private_nh_.param<int>("encoder_in_feature_size", 9));
    if (point_cloud_range.size() != 6) {
        ROS_WARN(
                "lidar_centerpoint", "The size of point_cloud_range != 6: use the default parameters.");
    }
    if (voxel_size.size() != 3) {
        ROS_WARN(
                "lidar_centerpoint", "The size of voxel_size != 3: use the default parameters.");
    }

    NetworkParam encoder_param(encoder_onnx_path, encoder_engine_path, trt_precision);
    NetworkParam head_param(head_onnx_path, head_engine_path, trt_precision);
    DensificationParam densification_param(
            densification_world_frame_id, densification_num_past_frames);

    CenterPointConfig config(
            class_names_.size(), point_feature_size, max_voxel_size, point_cloud_range, voxel_size,
            downsample_factor, encoder_in_feature_size, score_threshold, circle_nms_dist_threshold);
    detector_ptr_ =
            std::make_unique<CenterPointTRT>(encoder_param, head_param, densification_param, config);
    tf_listener_ptr_ = std::make_shared<tf2_ros::TransformListener>(tf_buffer_);

    pointcloud_sub_ =
            private_nh_.subscribe("input/pointcloud", 10, &LidarCenterPointNode::pointCloudCallback, this);
    objects_pub_ = private_nh_.advertise<autoware_perception_msgs::DynamicObjectWithFeatureArray>(
            "output/objects", 1);
}

void LidarCenterPointNode::pointCloudCallback(const sensor_msgs::PointCloud2::ConstPtr input_pointcloud_msg)
{
//    const auto objects_sub_count = objects_pub_.getNumSubscribers();
//    if (objects_sub_count < 1) {
//        return;
//    }

    std::vector<Box3D> det_boxes3d;
    bool is_success = detector_ptr_->detect(*input_pointcloud_msg, tf_buffer_, det_boxes3d);
    if (!is_success) {
        return ;
    }
    autoware_perception_msgs::DynamicObjectWithFeatureArray output_msg;
    output_msg.header = input_pointcloud_msg->header;
    for (const auto & box3d : det_boxes3d) {
        autoware_perception_msgs::DynamicObjectWithFeature obj;
        box3DToDetectedObject(box3d, class_names_, rename_car_to_truck_and_bus_, has_twist_, obj);
        output_msg.feature_objects.emplace_back(obj);
    }
    objects_pub_.publish(output_msg);
//    if (objects_sub_count > 0) {
//        objects_pub_.publish(output_msg);
//    }
}

} // namespace centerpoint

PLUGINLIB_EXPORT_CLASS(centerpoint::LidarCenterPointNode, nodelet::Nodelet)