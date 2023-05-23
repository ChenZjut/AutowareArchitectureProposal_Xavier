#!/usr/bin/env python2
# -*- coding: utf-8 -*-

import rospy
from std_msgs.msg import Header, Bool
from nav_msgs.msg import Odometry
from can_msgs.msg import vehicle_status
from geometry_msgs.msg import Twist, TwistStamped, PoseWithCovariance, TwistWithCovariance, Pose, TwistWithCovarianceStamped
from autoware_control_msgs.msg import ControlCommand, ControlCommandStamped
from autoware_vehicle_msgs.msg import Steering, ControlMode


NODE_NAME = "vel_convert"
QUEUE_SIZE = 1

class Vel_Con:
    def __init__(self):
        rospy.init_node(NODE_NAME, anonymous=True)

        self.steering_ang = None
        self.velocity = None
        self.odom_msg = None

        self.yunle_msg_lin_velocity = None
        self.yunle_msg_steer_angle = None

        self.steering_pub_msg_from_odom = None
        self.engage_pub_msg_from_odom = None
        self.twist_pub_msg_from_odom = None


        # you can set topic by changing param in roslaunch file
        self.SUB_TOPIC_TWIST = rospy.get_param("~input_ctrl_cmd", '/control/control_cmd')
        self.SUB_TOPIC_ODOM = rospy.get_param("~input_odom", '/odom')
        self.SUB_TOPIC_yunle = '/vehicle_status'

        # control final cmd_vel
        self.PUB_TOPIC_TWIST = rospy.get_param("~output_twist_topic", '/cmd_vel')
        # vehicle steering generated from odom
        self.PUB_TOPIC_vehicle_steering = rospy.get_param("~steering_topic", '/vehicle/status/steering')
        # vehicle twist generated from odom
        self.PUB_TOPIC_vehicle_twist = rospy.get_param("~twist_from_odom_topic", '/vehicle/status/twist')
        # vehicle engage
        self.PUB_TOPIC_vehicle_engage = rospy.get_param("~vehicle_engage_topic", '/vehicle/status/control_mode')

        self.pub_cmd_twist = rospy.Publisher(self.PUB_TOPIC_TWIST, Twist, queue_size=QUEUE_SIZE)
        self.pub_vehicle_steering = rospy.Publisher(self.PUB_TOPIC_vehicle_steering, Steering, queue_size=QUEUE_SIZE)
        self.pub_vehicle_twist = rospy.Publisher(self.PUB_TOPIC_vehicle_twist, TwistStamped, queue_size=QUEUE_SIZE)
        self.pub_vehicle_engage = rospy.Publisher(self.PUB_TOPIC_vehicle_engage, ControlMode, queue_size=QUEUE_SIZE)

    def _listener(self):
        rospy.Subscriber(self.SUB_TOPIC_TWIST, ControlCommandStamped, self._callback_ctrl_cmd, queue_size=QUEUE_SIZE)
        rospy.Subscriber(self.SUB_TOPIC_ODOM, Odometry, self._callback_odom, queue_size=QUEUE_SIZE)
        rospy.Subscriber(self.SUB_TOPIC_yunle, vehicle_status, self._callback_yunle_mode, queue_size=QUEUE_SIZE)

        rate = rospy.Rate(30)
        while not rospy.is_shutdown():
            self._pub_ctrl_msg()
            rate.sleep()


    def _callback_ctrl_cmd(self, data):
        self.steering_ang = data.control.steering_angle
        self.velocity = data.control.velocity


    def _callback_odom(self, data):
        self.odom_msg = data

    def _callback_yunle_mode(self, data):
        self.yunle_msg_lin_velocity = data.cur_speed
        self.yunle_msg_steer_angle = data.cur_steer

    def _pub_ctrl_msg(self):
        engage_msg = ControlMode()
        engage_msg.header = Header()
        engage_msg.header.frame_id = "base_link"

        engage_msg.data = 0
        if not (self.steering_ang is None) or not(self.velocity is None):
            engage_msg.data = 1
            twist_msg = Twist()
            twist_msg.linear.x = self.velocity
            twist_msg.angular.z = self.steering_ang
            self.pub_cmd_twist.publish(twist_msg)
        self.pub_vehicle_engage.publish(engage_msg)

        if not (self.yunle_msg_steer_angle is None):
            odom_steer = Steering()
            odom_steer.data = float(self.yunle_msg_steer_angle)
            odom_steer.header.frame_id = "base_link"
            self.pub_vehicle_steering.publish(odom_steer)

        if not (self.odom_msg is None):
            twist_odom = TwistStamped()
            twist_odom.header.frame_id = "base_link"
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