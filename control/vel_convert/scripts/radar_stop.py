#!/usr/bin/env python2
# -*- coding: utf-8 -*-

import re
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


def radar_stop(input_twist, radar_msg):
    if radar_msg is None:
        return
     # decompose twist msg into linear and angular velocity
    linear_velocity = input_twist.twist.linear.x
    angular_velocity = input_twist.twist.angular.z

    # get id of the closest obstacle
    closest_obstacle_id = 0
    d_x = 100.0
    for obj in range(len(radar_msg.objects)):
        if obj.distance < d_x:
            closest_obstacle_id = obj
            d_x = obj.distance
            d_y = obj.y
            if d_y > 5 or d_y < -5:
                continue
        



        

    return v_lin_x, v_ang_z