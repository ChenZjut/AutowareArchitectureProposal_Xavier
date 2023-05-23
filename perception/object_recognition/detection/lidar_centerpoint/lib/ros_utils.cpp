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

#include "lidar_centerpoint/ros_utils.hpp"

#include <autoware_utils/geometry/geometry.h>
#include <autoware_utils/math/constants.h>

namespace centerpoint
{

using  Label = autoware_perception_msgs::Semantic;

void box3DToDetectedObject(
  const Box3D & box3d, const std::vector<std::string> & class_names,
  const bool rename_car_to_truck_and_bus, const bool has_twist,
  autoware_perception_msgs::DynamicObjectWithFeature & obj)
{
  // TODO(yukke42): the value of classification confidence of DNN, not probability.
  obj.object.semantic.confidence = box3d.score;

  // classification
  autoware_perception_msgs::Semantic semantic;
  semantic.confidence = box3d.score;
  if (box3d.label >= 0 && static_cast<size_t>(box3d.label) < class_names.size()) {
    semantic.type = getSemanticType(class_names[box3d.label]);
  } else {
    semantic.type = Label::UNKNOWN;
    ROS_WARN("Unexpected label: UNKNOWN is set.");
  }

  float l = box3d.length;
  float w = box3d.width;
  if (semantic.type == Label::CAR && rename_car_to_truck_and_bus) {
    // Note: object size is referred from multi_object_tracker
    if ((w * l > 2.2 * 5.5) && (w * l <= 2.5 * 7.9)) {
      semantic.type = Label::TRUCK;
    } else if (w * l > 2.5 * 7.9) {
      semantic.type = Label::BUS;
    }
  }

  if (isCarLikeVehicleLabel(semantic.type)) {
    obj.object.state.orientation_reliable = true;
  }

  obj.object.semantic = semantic;

  // pose and shape
  // mmdet3d yaw format to ros yaw format
  float yaw = -box3d.yaw - autoware_utils::pi / 2;
  obj.object.state.pose_covariance.pose.position =
    autoware_utils::createPoint(box3d.x, box3d.y, box3d.z);
  obj.object.state.pose_covariance.pose.orientation =
    createQuaternionFromYaw(yaw);
  obj.object.shape.type = autoware_perception_msgs::Shape::BOUNDING_BOX;
  obj.object.shape.dimensions =
    createTranslation(box3d.length, box3d.width, box3d.height);

  // twist
  float vel_x = box3d.vel_x;
  float vel_y = box3d.vel_y;
  geometry_msgs::Twist twist;
  twist.linear.x = std::sqrt(std::pow(vel_x, 2) + std::pow(vel_y, 2));
  twist.angular.z = 2 * (std::atan2(vel_y, vel_x) - yaw);
  obj.object.state.twist_covariance.twist = twist;
  obj.object.state.twist_reliable = has_twist;
}

uint8_t getSemanticType(const std::string & class_name)
{
  if (class_name == "CAR") {
    return Label::CAR;
  } else if (class_name == "TRUCK") {
    return Label::TRUCK;
  } else if (class_name == "BUS") {
    return Label::BUS;
  } else if (class_name == "BICYCLE") {
    return Label::BICYCLE;
  } else if (class_name == "MOTORBIKE") {
    return Label::MOTORBIKE;
  } else if (class_name == "PEDESTRIAN") {
    return Label::PEDESTRIAN;
  } else {
    return Label::UNKNOWN;
  }
}

bool isCarLikeVehicleLabel(const uint8_t label)
{
  return label == Label::CAR || label == Label::TRUCK || label == Label::BUS;
}

}  // namespace centerpoint
