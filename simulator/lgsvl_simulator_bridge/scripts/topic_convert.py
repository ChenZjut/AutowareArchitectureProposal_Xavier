#! /usr/bin/python
# -*- coding: utf-8 -*-
import rospy
import time
import math
from rospy.core import rospyinfo
from sensor_msgs.msg import Joy
from std_msgs.msg import Header
from geometry_msgs.msg import Twist, TwistStamped, PoseWithCovariance, TwistWithCovariance, Pose
from nav_msgs.msg import Odometry
from autoware_control_msgs.msg import ControlCommand, ControlCommandStamped
from autoware_vehicle_msgs.msg import Steering, ControlMode
from autoware_msgs.msg import VehicleCmd
from lgsvl_msgs.msg import VehicleOdometry

NODE_NAME = "lgsvl_convert"
QUEUE_SIZE = 1



class Vel_Con:
    def __init__(self):
        rospy.init_node(NODE_NAME, anonymous=True)

        self.steering_ang = None
        self.velocity = None
        self.odom_msg = None
        # self.hunter_msg_park_mode = None
        # self.hunter_msg_control_mode = None
        self.lg_odom_lin_velocity = None
        self.lg_odom_steer_angle = None
        self.autoware_cmd_msg = None
        
        # pub vehicle msgs from odom
        self.steering_pub_msg_from_odom = None
        self.engage_pub_msg_from_odom = None
        self.twist_pub_msg_from_odom = None


        # you can set topic by changing param in roslaunch file
        self.SUB_TOPIC_TWIST = rospy.get_param("~input_ctrl_cmd", '/control/control_cmd')
        self.SUB_TOPIC_ODOM = rospy.get_param("~input_odom",'/odom')
        self.SUB_TOPIC_lg_odom = rospy.get_param("~input_vehicle_odom",'/vehicle_odom')


        # control final cmd_vel
        self.PUB_TOPIC_TWIST = rospy.get_param("~output_twist_topic",'/vehicle_cmd')
        # vehicle steering generated from odom
        self.PUB_TOPIC_vehicle_steering = rospy.get_param("~steering_topic",'/vehicle/status/steering')
        # vehicle twist generated from odom
        self.PUB_TOPIC_vehicle_twist = rospy.get_param("~twist_from_odom_topic",'/vehicle/status/twist')
        # vehicle engage
        self.PUB_TOPIC_vehicle_engage = rospy.get_param("~vehicle_engage_topic",'/vehicle/status/control_mode')


        self.pub_cmd_twist = rospy.Publisher(self.PUB_TOPIC_TWIST, VehicleCmd, queue_size=QUEUE_SIZE)
        self.pub_vehicle_steering = rospy.Publisher(self.PUB_TOPIC_vehicle_steering,Steering, queue_size=QUEUE_SIZE)
        self.pub_vehicle_twist = rospy.Publisher(self.PUB_TOPIC_vehicle_twist,TwistStamped, queue_size=QUEUE_SIZE)
        self.pub_vehicle_engage = rospy.Publisher(self.PUB_TOPIC_vehicle_engage,ControlMode, queue_size=QUEUE_SIZE)


    def _listener(self):
        rospy.Subscriber(self.SUB_TOPIC_TWIST, ControlCommandStamped, self._callback_ctrl_cmd, queue_size=QUEUE_SIZE)
        rospy.Subscriber(self.SUB_TOPIC_ODOM, Odometry, self._callback_odom, queue_size=QUEUE_SIZE)
        rospy.Subscriber(self.SUB_TOPIC_lg_odom,VehicleOdometry, self._callback_lg_odom, queue_size=QUEUE_SIZE)


        rate = rospy.Rate(30)
        while not rospy.is_shutdown():
            self._pub_ctrl_msg()
            rate.sleep()

    def _callback_ctrl_cmd(self,data):
        # we ignore the steering angle velocity and longitudinal acceleration for now
        self.autoware_cmd_msg=data
        self.steering_ang = data.control.steering_angle
        self.velocity= data.control.velocity
    
    def _callback_odom(self,data):
        self.odom_msg = data

    def _callback_lg_odom(self,data):
        # self.hunter_msg_park_mode = data.park_mode
        # self.hunter_msg_control_mode = data.control_mode
        self.lg_odom_lin_velocity = data.velocity # m/s
        self.lg_odom_steer_angle = data.front_wheel_angle # rad

    def _pub_ctrl_msg(self):
        
        lgsvl_cmd_msg= VehicleCmd()
       # pub engage msg
        engage_msg = ControlMode()
        engage_msg.header=Header()
        engage_msg.header.frame_id = "base_link"
        # auto if steering_ang or velocity msg is NOT None (meaning that it received first control_cmd from autoware modules)
        # manual otherwise

        engage_msg.data= 0
        # allow you to back up in new arch (will add a parking mode check)
        # pub cmd_vel converted from control mode
        if not (self.steering_ang is None) or not (self.velocity is None):
            engage_msg.data = 1
            lgsvl_cmd_msg.header= self.autoware_cmd_msg.header
            lgsvl_cmd_msg.twist_cmd.twist.linear.x= self.velocity*math.cos(self.steering_ang)
            lgsvl_cmd_msg.twist_cmd.twist.angular.z= self.velocity*math.sin(self.steering_ang)
            self.pub_cmd_twist.publish(lgsvl_cmd_msg)

        self.pub_vehicle_engage.publish(engage_msg)

        # pub steering msg from hunter msg hunter status
        if not (self.lg_odom_steer_angle is None):
            odom_steer = Steering()
            # steering's data is float
            odom_steer.data = float(self.lg_odom_steer_angle)
            odom_steer.header.frame_id = "base_link"
            self.pub_vehicle_steering.publish(odom_steer)

        # pub twist msg from lgsvl odom
        if not (self.odom_msg is None):
            twist_odom = TwistStamped()
            twist_odom.header = self.odom_msg.header
            # need to check /vehicle/status/twist in the demo
            twist_odom.twist = self.odom_msg.twist.twist
            self.pub_vehicle_twist.publish(twist_odom)



    def main(self):
        try:
            self._listener()
        except rospy.ROSInterruptException:
            rospy.loginfo("Shutting down node %s", NODE_NAME)


if __name__ == '__main__':
    node = Vel_Con()
    node.main()