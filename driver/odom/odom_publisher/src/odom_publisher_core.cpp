/*
 * @Description: 
 * @Author: ubuntu
 * @Date: 2022/4/14 下午8:33
 * @LastEditors: ubuntu
 * @LastEditTime: 2022/4/14 下午8:33
 * @Version 1.0
 */
#include <odom_publisher/odom_publisher.h>

namespace odom_publisher{
OdomPublisher::OdomPublisher()
    : nh_()
    , pnh_("~")
    , wheel_tread_(0.54)
    , x(0.0)
    , y(0.0)
    , th(0.0)
{
    onInit();
}

OdomPublisher::~OdomPublisher()
{

}

void OdomPublisher::onInit()
{
    twist_.header.frame_id = "base_link";
    twist_.twist.covariance = {
            1e-3, 0, 0, 0, 0, 0,
            0, 1e-3, 0, 0, 0, 0,
            0, 0, 1e-3, 0, 0, 0,
            0, 0, 0, 1e-1, 0, 0,
            0, 0, 0, 0, 1e-1, 0,
            0, 0, 0, 0, 0, 1e-1
    };
    vehicle_statuss_sub_ = nh_.subscribe("vehicle_status", 10, &OdomPublisher::VehicleStatusCallback, this);
    odom_pub_ = nh_.advertise<nav_msgs::Odometry>("odom", 10);
}

void OdomPublisher::VehicleStatusCallback(const can_msgs::vehicle_statusConstPtr &input_msg)
{
    cur_speed_ = input_msg->cur_speed;
    cur_steer_ = input_msg->cur_steer;
    if (input_msg->shift_level == 3){
        cur_speed_ = -cur_speed_;
    }
    twist_.header.stamp = ros::Time::now();
    twist_.twist.twist.linear.x = cur_speed_;
    twist_.twist.twist.angular.z = cur_speed_ * tan(cur_steer_) / wheel_tread_;

}

void OdomPublisher::run()
{
    ros::Time current_time, last_time;
    current_time = ros::Time::now();
    last_time = ros::Time::now();

    ros::Rate loop_rate(10);
    while (ros::ok()){
        ros::spinOnce();
        current_time = ros::Time::now();

        //compute odometry in a typical way given the velocities of the robot
        double dt = (current_time - last_time).toSec();
        double delta_x = (twist_.twist.twist.linear.x * cos(th) - twist_.twist.twist.linear.y * sin(th)) * dt;
        double delta_y = (twist_.twist.twist.linear.x * sin(th) - twist_.twist.twist.linear.y * cos(th)) * dt;
        double delta_th = twist_.twist.twist.angular.z * dt;

        // calculate the x, y ,th
        x += delta_x;
        y += delta_y;
        th += delta_th;

        geometry_msgs::Quaternion quaternion = tf::createQuaternionMsgFromYaw(th);

        nav_msgs::Odometry odom;
        odom.header.stamp = current_time;
        odom.header.frame_id = "odom";

        odom.pose.pose.position.x = x;
        odom.pose.pose.position.y = y;
        odom.pose.pose.position.z = 0.0;
        odom.pose.pose.orientation = quaternion;

        odom.child_frame_id  = "base_link";
        odom.twist = twist_.twist;
        odom_pub_.publish(odom);
        last_time = current_time;
        loop_rate.sleep();
    }
}
}