/*
 * @Description: 
 * @Author: ubuntu
 * @Date: 2022/4/14 下午8:33
 * @LastEditors: ubuntu
 * @LastEditTime: 2022/4/14 下午8:33
 * @Version 1.0
 */
#include <odom_publisher/odom_publisher.h>

int main (int argc, char** argv){
    ros::init(argc, argv, "odom_publisher_node");
    odom_publisher::OdomPublisher app;
    app.run();
    return 0;
}