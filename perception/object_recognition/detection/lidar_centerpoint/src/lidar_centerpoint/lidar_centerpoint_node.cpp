/*
 * @Description: 
 * @Author: ubuntu
 * @Date: 2022/7/12 上午8:44
 * @LastEditors: ubuntu
 * @LastEditTime: 2022/7/12 上午8:44
 * @Version 1.0
 */

#include <nodelet/loader.h>
#include <ros/ros.h>

int main(int argc, char ** argv)
{
    ros::init(argc, argv, "lidar_centerpoint_node");
    ros::NodeHandle private_nh("~");

    nodelet::Loader nodelet;
    nodelet::M_string remap(ros::names::getRemappings());
    nodelet::V_string nargv;
    std::string nodelet_name = ros::this_node::getName();
    nodelet.load(nodelet_name, "lidar_centerpoint/lidar_centerpoint_nodelet", remap, nargv);

    ros::spin();
    return 0;
}