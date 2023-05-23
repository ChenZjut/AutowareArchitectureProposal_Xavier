/*
 * @Description: 
 * @Author: ubuntu
 * @Date: 2022/4/14 下午8:32
 * @LastEditors: ubuntu
 * @LastEditTime: 2022/4/14 下午8:32
 * @Version 1.0
 */

#ifndef ODOM_PUBLISHER_ODOM_PUBLISHER_H
#define ODOM_PUBLISHER_ODOM_PUBLISHER_H
using namespace std;

#include <iostream>

#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <can_msgs/vehicle_status.h>
#include <tf/transform_broadcaster.h>
#include <geometry_msgs/TwistWithCovarianceStamped.h>


namespace odom_publisher{
class OdomPublisher{
public:
    OdomPublisher();
    ~OdomPublisher();

    // Param Init
    void onInit();

    // Callback
    void VehicleStatusCallback(const can_msgs::vehicle_statusConstPtr& input_msg);

    void run();
private:
    ros::NodeHandle nh_;
    ros::NodeHandle pnh_;
    ros::Subscriber vehicle_statuss_sub_;
    ros::Publisher odom_pub_;

    nav_msgs::Odometry odom;
    geometry_msgs::TwistWithCovarianceStamped twist_;

    // Data for twist
    double cur_speed_;
    double cur_steer_;
    double wheel_tread_;

    // Data for odom
    double x;
    double y;
    double th;
};
}

#endif //ODOM_PUBLISHER_ODOM_PUBLISHER_H
