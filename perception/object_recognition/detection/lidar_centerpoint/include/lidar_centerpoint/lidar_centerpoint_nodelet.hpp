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

#ifndef LIDAR_CENTERPOINT__NODE_HPP_
#define LIDAR_CENTERPOINT__NODE_HPP_

#include <lidar_centerpoint/centerpoint_trt.hpp>

#include <ros/ros.h>
#include <nodelet/nodelet.h>
#include <pluginlib/class_list_macros.h>
#include <autoware_perception_msgs/DynamicObjectWithFeature.h>
#include <autoware_perception_msgs/DynamicObjectWithFeatureArray.h>
#include <sensor_msgs/PointCloud2.h>
#include "message_filters/pass_through.h"
#include "message_filters/subscriber.h"
#include "message_filters/sync_policies/approximate_time.h"
#include "message_filters/synchronizer.h"

#include <tf2/LinearMath/Transform.h>
#include <tf2/convert.h>
#include <tf2/transform_datatypes.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <memory>
#include <string>

namespace centerpoint
{
class LidarCenterPointNode : public nodelet::Nodelet
{
public:
    explicit LidarCenterPointNode();

private:
    virtual void onInit();
    void pointCloudCallback(const sensor_msgs::PointCloud2::ConstPtr input_pointcloud_msg);

    ros::NodeHandle nh_, private_nh_;
    tf2_ros::Buffer tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_ptr_;

    ros::Publisher objects_pub_;
    ros::Subscriber pointcloud_sub_;

    float score_threshold_{0.0};
    std::vector<std::string> class_names_;
    bool rename_car_to_truck_and_bus_{false};
    bool has_twist_{false};

    std::unique_ptr<CenterPointTRT> detector_ptr_{nullptr};
};
}  // namespace centerpoint

#endif  // LIDAR_CENTERPOINT__NODE_HPP_
