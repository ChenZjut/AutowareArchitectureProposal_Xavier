// Copyright 2022 TIER IV, Inc.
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

#ifndef LIDAR_CENTERPOINT__ROS_UTILS_HPP_
#define LIDAR_CENTERPOINT__ROS_UTILS_HPP_

// ros packages cannot be included from cuda.

#include <lidar_centerpoint/utils.hpp>

#include <ros/ros.h>
#include <autoware_perception_msgs/DynamicObjectWithFeature.h>
#include <autoware_perception_msgs/DynamicObjectWithFeatureArray.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <string>
#include <vector>

inline geometry_msgs::Quaternion createQuaternionFromYaw(const double yaw)
{
    tf2::Quaternion q;
    q.setRPY(0, 0, yaw);
    return tf2::toMsg(q);
}

inline geometry_msgs::Vector3 createTranslation(const double x, const double y, const double z)
{
    geometry_msgs::Vector3 v;
    v.x = x;
    v.y = y;
    v.z = z;
    return v;
}

namespace centerpoint
{

void box3DToDetectedObject(
  const Box3D & box3d, const std::vector<std::string> & class_names,
  const bool rename_car_to_truck_and_bus, const bool has_twist,
  autoware_perception_msgs::DynamicObjectWithFeature & obj);

uint8_t getSemanticType(const std::string & class_name);

bool isCarLikeVehicleLabel(const uint8_t label);

}  // namespace centerpoint

#endif  // LIDAR_CENTERPOINT__ROS_UTILS_HPP_
