#include <ros/ros.h>

#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TwistStamped.h>
#include <geometry_msgs/PoseWithCovariance.h>
#include <geometry_msgs/TwistWithCovariance.h>

#include "std_msgs/Header.h"
#include "std_msgs/Bool.h"

#include "nav_msgs/Odometry.h"

#include "autoware_vehicle_msgs/Steering.h"
#include "autoware_vehicle_msgs/ControlMode.h"

#include "hunter_msgs/HunterStatus.h"

// Old logic
float linx; // longitude speed [m/s]
bool cc_swtich; // cruise control swtich  on

// new logic
bool fcw_switch;
int decel_state;

float t_ttc;
float t_fcw;
float t_pb1;
float t_pb2;
float t_fb;


// void filterVelocityCallback(const geometry_msgs::Twist& msg)
// {
//    //Using the callback function just for subscribing  
//    //Subscribing the message and storing it in 'linx' 
//    linx = msg.linear.x;      
// }
// void switchCallback(const std_msgs::Bool::ConstPtr& msg)
// {
//    //Using the callback function just for subscribing  
//    //Subscribing the message and storing it in 'linx' and 'angZ'
//    cc_swtich=msg->data;
// }

void accCallback(const almon_msgs::Acc& msg)
{
   fcw_switch=msg.fcw_activate;
   decel_state=msg.decel;
   t_ttc=msg.ttc_time;
   t_fcw=msg.fcw_time;
   t_pb1=msg.pb1_time;
   t_pb2=msg.pb2_time;
   t_fb=msg.fb_time;

}




int main(int argc, char **argv){
  ros::init(argc, argv, "acc_node");
  ros::NodeHandle nh;
//   ros::Subscriber sub = nh.subscribe("almon/req_vel",1, &filterVelocityCallback);
//   ros::Subscriber switch_sub = nh.subscribe("almon/acc_switch",1, switchCallback);
  ros::Subscriber acc_sub = nh.subscribe("almon/acc_ttc",1, accCallback);

  ros::Publisher pub = nh.advertise<geometry_msgs::Twist>("/acc_cmd_vel", 1);
  ros::Rate rate(30);

  while(ros::ok()){
     geometry_msgs::Twist msg;
     msg.linear.x = 10;
   //   msg.angular.z = angZ;  // will be used for lateral control in the future


        pub.publish(msg);   //publishes to '/raw_long_vel'
     } 


   
     rate.sleep();
     ros::spinOnce();      //Notice this
  } 