#!/usr/bin/env python2
# -*- coding: utf-8 -*-

import rospy
import time
import math
import numpy as np
from rospy.core import rospyinfo
from sensor_msgs.msg import Joy, Range
from std_msgs.msg import Header
from geometry_msgs.msg import Twist, TwistStamped, PoseWithCovariance, TwistWithCovariance, Pose
# from autoware_msgs.msg import ControlCommand, VehicleCmd
from autoware_control_msgs.msg import ControlCommand, ControlCommandStamped
from nav_msgs.msg import Odometry
from autoware_vehicle_msgs.msg import Steering, ControlMode
from hunter_msgs.msg import HunterStatus

NODE_NAME = "vel_convert"
QUEUE_SIZE = 1
VERBOSE = False



class Vel_Con:
    def __init__(self):
        self.steering_ang = None
        self.velocity = None
        self.odom_msg = None
        self.hunter_msg_park_mode = None
        self.hunter_msg_control_mode = None
        self.hunter_msg_lin_velocity = None
        self.hunter_msg_steer_angle = None
        self.ultra_sonic_left_outer_msg = None
        self.ultra_sonic_left_center_msg = None
        self.ultra_sonic_right_center_msg = None
        self.ultra_sonic_right_outer_msg = None

        # pub vehicle msgs from odom
        self.steering_pub_msg_from_odom = None
        self.engage_pub_msg_from_odom = None
        self.twist_pub_msg_from_odom = None
        

        # you can set topic by changing param in roslaunch file
        self.SUB_TOPIC_TWIST = rospy.get_param("~input_ctrl_cmd", '/control/control_cmd')
        self.SUB_TOPIC_ODOM = rospy.get_param("~input_odom",'/odom')
        self.SUB_TOPIC_hunter = '/hunter_status'

        # four ultra sonic sensor for now (front left outer, front left center, front right center, front right outer)
        self.SUB_TOPIC_ULTRA_sonic_left_outer = rospy.get_param("~input_ultra_sonic_left_outer",'/sensing/ultra_sonic/front/left_outer')
        self.SUB_TOPIC_ULTRA_sonic_left_center = rospy.get_param("~input_ultra_sonic_left_center",'/sensing/ultra_sonic/front/left_center')
        self.SUB_TOPIC_ULTRA_sonic_right_center = rospy.get_param("~input_ultra_sonic_right_center",'/sensing/ultra_sonic/front/right_center')
        self.SUB_TOPIC_ULTRA_sonic_right_outer = rospy.get_param("~input_ultra_sonic_right_outer",'/sensing/ultra_sonic/front/right_outer')

        # ultra sonic sensor slow and stop distance (vehicle will slow down or stop when it is within this distance)
        self.ultra_stop_threshold = rospy.get_param("~ultra_stop_threshold",0.2)
        self.ultra_slow_threshold = rospy.get_param("~ultra_slow_threshold",0.5)

        # control final cmd_vel
        self.PUB_TOPIC_TWIST = rospy.get_param("~output_twist_topic",'/cmd_vel')
        # vehicle steering generated from odom
        self.PUB_TOPIC_vehicle_steering = rospy.get_param("~steering_topic",'/vehicle/status/steering')
        # vehicle twist generated from odom
        self.PUB_TOPIC_vehicle_twist = rospy.get_param("~twist_from_odom_topic",'/vehicle/status/twist')
        # vehicle engage
        self.PUB_TOPIC_vehicle_engage = rospy.get_param("~vehicle_engage_topic",'/vehicle/status/control_mode')
        # use ultra sonic sensor flag
        self.use_ultra_sensor_flag = rospy.get_param("~use_ultra_sensor",'True')
  
        self.pub_cmd_twist = rospy.Publisher(self.PUB_TOPIC_TWIST, Twist, queue_size=QUEUE_SIZE)
        self.pub_vehicle_steering = rospy.Publisher(self.PUB_TOPIC_vehicle_steering,Steering, queue_size=QUEUE_SIZE)
        self.pub_vehicle_twist = rospy.Publisher(self.PUB_TOPIC_vehicle_twist,TwistStamped, queue_size=QUEUE_SIZE)
        self.pub_vehicle_engage = rospy.Publisher(self.PUB_TOPIC_vehicle_engage,ControlMode, queue_size=QUEUE_SIZE)


    def _listener(self):
        rospy.init_node(NODE_NAME, anonymous=True)
        rospy.Subscriber(self.SUB_TOPIC_TWIST, ControlCommandStamped, self._callback_ctrl_cmd, queue_size=QUEUE_SIZE)
        rospy.Subscriber(self.SUB_TOPIC_ODOM, Odometry, self._callback_odom, queue_size=QUEUE_SIZE)
        rospy.Subscriber(self.SUB_TOPIC_hunter,HunterStatus, self._callback_hunter_mode, queue_size=QUEUE_SIZE)

        rospy.Subscriber(self.SUB_TOPIC_ULTRA_sonic_left_outer, Range, self._callback_ultra_sonic_left_outer, queue_size=QUEUE_SIZE)
        rospy.Subscriber(self.SUB_TOPIC_ULTRA_sonic_left_center, Range, self._callback_ultra_sonic_left_center, queue_size=QUEUE_SIZE)
        rospy.Subscriber(self.SUB_TOPIC_ULTRA_sonic_right_center, Range, self._callback_ultra_sonic_right_center, queue_size=QUEUE_SIZE)
        rospy.Subscriber(self.SUB_TOPIC_ULTRA_sonic_right_outer, Range, self._callback_ultra_sonic_right_outer, queue_size=QUEUE_SIZE)



        rate = rospy.Rate(30)
        while not rospy.is_shutdown():
            self._pub_ctrl_msg()
            rate.sleep()

    def _callback_ctrl_cmd(self,data):
        # we ignore the steering angle velocity and longitudinal acceleration for now
        self.steering_ang = data.control.steering_angle
        self.velocity= data.control.velocity
    
    def _callback_odom(self,data):
        self.odom_msg = data

    def _callback_hunter_mode(self,data):
        self.hunter_msg_park_mode = data.park_mode
        self.hunter_msg_control_mode = data.control_mode
        self.hunter_msg_lin_velocity = data.linear_velocity
        self.hunter_msg_steer_angle = data.steering_angle
    
    # callback for front ultra sonic sensors
    # msg type is sensor msg / range for now
    # ideally, it should be published as a float32 arrary
    def _callback_ultra_sonic_left_outer(self,data):
        self.ultra_sonic_left_outer_msg = data.range

    def _callback_ultra_sonic_left_center(self,data):
        self.ultra_sonic_left_center_msg = data.range
    
    def _callback_ultra_sonic_right_center(self,data):
        self.ultra_sonic_right_center_msg = data.range
    
    def _callback_ultra_sonic_right_outer(self,data):
        self.ultra_sonic_right_outer_msg = data.range

    def _pub_ctrl_msg(self):
        # skip if any of the msgs are none
        # if (self.steering_ang is None) or (self.velocity is None):
        #     rospy.loginfo("NO MSG")
            
        
        # allow you to back up in new arch (will add a parking mode check)

        # #  Under autonomous mode, backup is not allowed! If backing up, setting the longitidunal speed to 0
        # if (self.twist_msg.linear.x < 0):
        #     self.twist_msg.linear.x = 0
        # else:
        #     self.pub_twist.publish(self.twist_msg)

        # pub cmd_vel converted from control mode
        # convert from velocity and steering angle to longitudinal and laterals velocity
        if not (self.steering_ang is None) or not (self.velocity is None):
            twist_msg= Twist()

            # if NOT use ultra sonic sensor
            if (self.use_ultra_sensor_flag == 'false'):
                twist_msg.linear.x = self.velocity
                twist_msg.angular.z = self.steering_ang
                self.pub_cmd_twist.publish(twist_msg)

            # add ultra sonic sensor logic here temporarily
            # if ultra sonic sensors values are not none
            elif not (self.ultra_sonic_left_outer_msg is None) or not (self.ultra_sonic_left_center_msg is None) or not (self.ultra_sonic_right_center_msg is None) or not (self.ultra_sonic_right_outer_msg is None):
                # construct a np arrary to store the values, otherwise return
                ultra_sonic_arr = np.array([self.ultra_sonic_left_outer_msg,self.ultra_sonic_left_center_msg,self.ultra_sonic_right_center_msg,self.ultra_sonic_right_outer_msg])
                # if any of the values are none, return
                if np.any(ultra_sonic_arr == None):
                    return
                for distance in ultra_sonic_arr:
                    if distance < self.ultra_stop_threshold:
                    # stop if within the stop threshold
                        twist_msg.linear.x = 0
                        twist_msg.angular.z = 0
                    elif distance < self.ultra_slow_threshold:
                        # slow down if within the slow threshold (# percentage of cmd velocity)
                        twist_msg.linear.x = self.velocity * (distance-self.ultra_stop_threshold)/(self.ultra_slow_threshold-self.ultra_stop_threshold)  
                        twist_msg.angular.z = self.steering_ang # same steering angle
                    else:
                        # publish regular velocity if distance is greater than slow threshold
                        twist_msg.linear.x= self.velocity # *math.cos(self.steering_ang)
                        twist_msg.angular.z= self.steering_ang

                self.pub_cmd_twist.publish(twist_msg)
        else:
            rospy.loginfo("NO CMD VEL MSG")

        
        # pub steering msg from hunter msg hunter status
        if not (self.hunter_msg_steer_angle is None):
            odom_steer = Steering()
            odom_steer.data = float(self.hunter_msg_steer_angle)
            odom_steer.header.frame_id = "base_link"
            self.pub_vehicle_steering.publish(odom_steer)
        else:
            rospy.loginfo("NO HUNTER steering MSG")

        # pub twist msg from hunter /twist
        if not (self.odom_msg is None):
            twist_odom = TwistStamped()
            twist_odom.header = self.odom_msg.header
            twist_odom.header.frame_id = "base_link"
            # need to check /vehicle/status/twist in the demo
            twist_odom.twist = self.odom_msg.twist.twist
            self.pub_vehicle_twist.publish(twist_odom)
        else:
            rospy.loginfo("NO HUNTER ODOM MSG")

        if not (self.hunter_msg_control_mode is None):
            # pub engage msg
            engage_msg = ControlMode()
            engage_msg.header=Header()
            engage_msg.header.frame_id = "base_link"
            # auto if control_mode is 0
            # manual otherwise (park_mode is neglected for now, will check datasheet to confirm)
            if (self.hunter_msg_control_mode == 0):
                engage_msg.data = 1
            else: 
                engage_msg.data= 0
            self.pub_vehicle_engage.publish(engage_msg)
        else:
            rospy.loginfo("NO HUNTER CONTROl MODE MSG")

    def main(self):
        try:
            self._listener()
        except rospy.ROSInterruptException:
            rospy.loginfo("Shutting down node %s", NODE_NAME)


if __name__ == '__main__':
    node = Vel_Con()
    node.main()