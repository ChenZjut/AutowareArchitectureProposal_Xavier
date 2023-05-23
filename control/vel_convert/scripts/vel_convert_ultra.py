#!/usr/bin/env python2
# -*- coding: utf-8 -*-

import rospy
import time
import math
from rospy.core import rospyinfo
from sensor_msgs.msg import Joy
from std_msgs.msg import Header, Bool
from geometry_msgs.msg import Twist, TwistStamped, PoseWithCovariance, TwistWithCovariance, Pose
# from autoware_msgs.msg import ControlCommand, VehicleCmd
from autoware_control_msgs.msg import ControlCommand, ControlCommandStamped
from nav_msgs.msg import Odometry
from autoware_vehicle_msgs.msg import Steering, ControlMode
from hunter_msgs.msg import HunterStatus
from loopx_msgs.msg import UltraSensor

NODE_NAME = "vel_convert"
QUEUE_SIZE = 1



class Vel_Con:
    def __init__(self):
        self.steering_ang = None
        self.velocity = None
        self.odom_msg = None
        self.hunter_msg_park_mode = None
        self.hunter_msg_control_mode = None
        self.hunter_msg_lin_velocity = None
        self.hunter_msg_steer_angle = None
        self.ultra_msg = None
        
        # pub vehicle msgs from odom
        self.steering_pub_msg_from_odom = None
        self.engage_pub_msg_from_odom = None
        self.twist_pub_msg_from_odom = None

        # debug switch
        self.debug_switch = False
        

        # you can set topic by changing param in roslaunch file
        self.SUB_TOPIC_TWIST = rospy.get_param("~input_ctrl_cmd", '/control/control_cmd')
        self.SUB_TOPIC_ODOM = rospy.get_param("~input_odom",'/odom')
        self.SUB_TOPIC_hunter = '/hunter_status'
        self.SUB_TOPIC_ultra = rospy.get_param("~input_ultra",'sensing/ultrasonic/front/ultra_sensor')

        # control final cmd_vel
        self.PUB_TOPIC_TWIST = rospy.get_param("~output_twist_topic",'/cmd_vel')
        # vehicle steering generated from odom
        self.PUB_TOPIC_vehicle_steering = rospy.get_param("~steering_topic",'/vehicle/status/steering')
        # vehicle twist generated from odom
        self.PUB_TOPIC_vehicle_twist = rospy.get_param("~twist_from_odom_topic",'/vehicle/status/twist')
        # vehicle engage
        self.PUB_TOPIC_vehicle_engage = rospy.get_param("~vehicle_engage_topic",'/vehicle/status/control_mode')
        # get param for slow threshold of ultra sensor
        self.SLOW_THRESHOLD = rospy.get_param("~slow_threshold",0.5)
        # get param for stop threshold of ultra sensor
        self.STOP_THRESHOLD = rospy.get_param("~stop_threshold",0.3)


        self.pub_cmd_twist = rospy.Publisher(self.PUB_TOPIC_TWIST, Twist, queue_size=QUEUE_SIZE)
        self.pub_vehicle_steering = rospy.Publisher(self.PUB_TOPIC_vehicle_steering,Steering, queue_size=QUEUE_SIZE)
        self.pub_vehicle_twist = rospy.Publisher(self.PUB_TOPIC_vehicle_twist,TwistStamped, queue_size=QUEUE_SIZE)
        self.pub_vehicle_engage = rospy.Publisher(self.PUB_TOPIC_vehicle_engage,ControlMode, queue_size=QUEUE_SIZE)

        # publish autoware engage boolen 
        self.pub_autoware_engage_bool = rospy.Publisher('/autoware/engage',Bool, queue_size=QUEUE_SIZE)
        # publish vehicle engage boolen
        self.pub_vehicle_engage_bool = rospy.Publisher('/vehicle/engage',Bool, queue_size=QUEUE_SIZE)


    def _listener(self):
        rospy.init_node(NODE_NAME, anonymous=True)
        rospy.Subscriber(self.SUB_TOPIC_TWIST, ControlCommandStamped, self._callback_ctrl_cmd, queue_size=QUEUE_SIZE)
        rospy.Subscriber(self.SUB_TOPIC_ODOM, Odometry, self._callback_odom, queue_size=QUEUE_SIZE)
        rospy.Subscriber(self.SUB_TOPIC_hunter,HunterStatus, self._callback_hunter_mode, queue_size=QUEUE_SIZE)
        rospy.Subscriber(self.SUB_TOPIC_ultra,UltraSensor, self._callback_ultra, queue_size=QUEUE_SIZE)


        rate = rospy.Rate(30)
        while not rospy.is_shutdown():
            self._pub_ctrl_msg()
            rate.sleep()

    def _callback_ctrl_cmd(self,data):
        # we ignore the steering angle velocity and longitudinal acceleration for now
        self.steering_ang = data.control.steering_angle
        self.velocity= data.control.velocity
    
    def _callback_ultra(self,data):
        self.ultra_msg = data.range_array

    def _callback_odom(self,data):
        self.odom_msg = data

    def _callback_hunter_mode(self,data):
        self.hunter_msg_park_mode = data.park_mode
        self.hunter_msg_control_mode = data.control_mode
        self.hunter_msg_lin_velocity = data.linear_velocity
        self.hunter_msg_steer_angle = data.steering_angle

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
        if self.ultra_msg is None:
            return
        
        elif (not (self.steering_ang is None)) or (not (self.velocity is None)):
            twist_msg= Twist()
            # update velocity and steering angle based on ulta sensor msg
            
                # update stop and slow velocity and steering angle based on ultra sensor msg 
                # if any of the ultra sensor msg is small using a for loop to check all the ultra sensor msg
            dist_min = min(self.ultra_msg)
            if dist_min < self.STOP_THRESHOLD:
                twist_msg.linear.x = 0.0
                twist_msg.angular.z = 0.0
            elif dist_min < self.SLOW_THRESHOLD:
                twist_msg.linear.x = self.velocity * (dist_min - self.STOP_THRESHOLD)/(self.SLOW_THRESHOLD - self.STOP_THRESHOLD)
                # if debug is enabled, print the distance
                if self.debug_switch:
                    print("self.velocity: %f",self.velocity)
                    print("dist_min: %f",dist_min)
                    
                twist_msg.angular.z = 0.0
            else:
                twist_msg.linear.x = self.velocity
                twist_msg.angular.z = self.steering_ang
            self.pub_cmd_twist.publish(twist_msg)
        else:
            return

        
        # pub steering msg from hunter msg hunter status
        if not (self.hunter_msg_steer_angle is None):
            odom_steer = Steering()
            odom_steer.data = float(self.hunter_msg_steer_angle)
            odom_steer.header.frame_id = "base_link"
            self.pub_vehicle_steering.publish(odom_steer)


        # pub twist msg from hunter /twist
        if not (self.odom_msg is None):
            twist_odom = TwistStamped()
            twist_odom.header = self.odom_msg.header
            twist_odom.header.frame_id = "base_link"
            # need to check /vehicle/status/twist in the demo
            twist_odom.twist = self.odom_msg.twist.twist
            self.pub_vehicle_twist.publish(twist_odom)

        if not (self.hunter_msg_control_mode is None):
            # pub engage msg
            engage_msg = ControlMode()
            engage_msg.header=Header()
            engage_msg.header.frame_id = "base_link"
            
            # engage bool msg for vehicle and autoware
            # engage_vehicle_autoware_msg = Bool()

            # set to auto mode amd engage autoware and vehicle if control_mode is 0
            # manual otherwise (park_mode is neglected for now)
            # if (self.hunter_msg_control_mode == 0):
            #     engage_msg.data = 1
            #     engage_vehicle_autoware_msg.data = True
            # else: 
            #     engage_msg.data= 0
            #     engage_vehicle_autoware_msg.data = False
            
            # pub msgs
            # self.pub_autoware_engage_bool.publish(engage_vehicle_autoware_msg)
            # self.pub_vehicle_engage_bool.publish(engage_vehicle_autoware_msg)
            self.pub_vehicle_engage.publish(engage_msg)
        
        

    def main(self):
        try:
            self._listener()
        except rospy.ROSInterruptException:
            rospy.loginfo("Shutting down node %s", NODE_NAME)


if __name__ == '__main__':
    node = Vel_Con()
    node.main()