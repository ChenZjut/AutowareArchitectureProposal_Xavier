#!/usr/bin/env python2
# -*- coding: utf-8 -*-

import re
import rospy
import time
import math

from std_msgs.msg import Header, Int8
from geometry_msgs.msg import Twist, TwistStamped, PoseWithCovariance, TwistWithCovariance, Pose
from loopx_msgs.msg import UltraSensor
from autoware_control_msgs.msg import ControlCommand, ControlCommandStamped

NODE_NAME = "vel_convert"
QUEUE_SIZE = 1
VERBOSE = False

class ultra_logic:
    def __init__(self):
        self.ultra_sonic_msg = None
        self.ultra_logic_flag = 0 # 0: normal, 1: slow, 2: stop
        self.ultra_logic_flag_old = 0 # storage for previous ultra_logic_flag
        self.ultra_logic_flag_count = 0 # count for ultra_logic_flag
        self.ultra_logic_flag_count_max = 10 # max count for ultra_logic_flag

        # you can set topic by changing param in roslaunch file
        self.SUB_TOPIC_TWIST = rospy.get_param("~input_ctrl_cmd", '/control/control_cmd')
        self.SUB_TOPIC_ULTRA = rospy.get_param("~input_ultra_sensor", '/ultra_sensor')

        # ultra sonic sensor slow and stop distance (vehicle will slow down or stop when it is within this distance)
        self.ultra_stop_threshold = rospy.get_param("~ultra_stop_threshold",0.2)
        self.ultra_slow_threshold = rospy.get_param("~ultra_slow_threshold",0.5)

        # get ultra sonic cmd vel topic
        ultra_output_cmd_vel = rospy.get_param("~ultra_output_cmd_vel", '/control/ultra/control_cmd')
        # get ultra sonic logic status topic
        ultra_logic_status = rospy.get_param("~ultra_logic_status", '/control/ultra/status')

        self.pub_ctrl_msg = rospy.Publisher(ultra_output_cmd_vel, Twist, queue_size=QUEUE_SIZE)
        self.pub_status_msg = rospy.Publisher(ultra_logic_status, Int8, queue_size=QUEUE_SIZE)

    def _listener(self):
        rospy.init_node(NODE_NAME, anonymous=True)
        rospy.Subscriber(self.SUB_TOPIC_TWIST, ControlCommandStamped, self._callback_ctrl_cmd, queue_size=QUEUE_SIZE)
        rospy.Subscriber(self.SUB_TOPIC_ULTRA, UltraSensor, self._callback_ultra_sensor, queue_size=QUEUE_SIZE)


        rate = rospy.Rate(30)
        while not rospy.is_shutdown():
            self._pub_ctrl_msg()
            rate.sleep()

    def _callback_ctrl_cmd(self,data):
        # we ignore the steering angle velocity and longitudinal acceleration for now
        self.steering_ang = data.control.steering_angle
        self.velocity= data.control.velocity
    
    def _callback_ultra_sensor(self,data):
        self.ultra_sonic_msg = data.range_array

    def _pub_ctrl_msg(self):
        if self.ultra_sonic_msg is None:
            return
        
        if self.use_ultra_logic():
            for dist in self.ultra_sonic_msg:
                if dist < self.ultra_stop_threshold:
                    self.ultra_logic_flag = 2
                elif dist < self.ultra_slow_threshold:
                    self.ultra_logic_flag = 1
                else:
                    self.ultra_logic_flag = 0 
            
            # if previous flag is stop, current flag is different from old flag and count < count_max (meaning that we are resuming from stop mode)
            if self.ultra_logic_flag_old == 2 and self.ultra_logic_flag_old != self.ultra_logic_flag:
                if self.ultra_logic_flag_count < self.ultra_logic_flag_count_max:
                    self.ultra_logic_flag = 2
                    self.ultra_logic_flag_count = self.ultra_logic_flag_count + 1
                
                else:
                    self.ultra_logic_flag_count = 0

            # change speed and steering based on logic flag
            if self.ultra_logic_flag == 0:
                velocity = self.velocity
                steering_ang = self.steering_ang
            elif self.ultra_logic_flag == 1:
                velocity = self.velocity * (min(self.ultra_sonic_msg)-self.ultra_stop_threshold)/(self.ultra_slow_threshold-self.ultra_stop_threshold)
                steering_ang = self.steering_ang
            elif self.ultra_logic_flag == 2:
                velocity = 0
                steering_ang = 0

            # publish control command
            ctrl_msg = Twist()
            ctrl_msg.linear.x = velocity
            ctrl_msg.angular.z = steering_ang
            self.pub_ctrl_msg.publish(ctrl_msg)

            # publish logic status
            status_msg = Int8()
            status_msg.data = self.ultra_logic_flag
            self.pub_status_msg.publish(status_msg)

            # update old flag
            self.ultra_logic_flag_old = self.ultra_logic_flag
        
        else:
            ctrl_msg = Twist()
            ctrl_msg.linear.x = self.velocity
            ctrl_msg.angular.z = self.steering_ang
            self.pub_ctrl_msg.publish(ctrl_msg)

    def main(self):
        try:
            self._listener()
        except rospy.ROSInterruptException:
            rospy.loginfo("Shutting down node %s", NODE_NAME)


if __name__ == '__main__':
    node = ultra_logic()
    node.main()