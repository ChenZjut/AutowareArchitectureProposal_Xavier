#! /usr/bin/python
# -*- coding: utf-8 -*-
import rospy
from nmea_msgs.msg import Sentence
import re


def check_nmea_checksum(nmea_sentence):
    """Calculate and compare the checksum of a NMEA string.

    Args:
        nmea_sentence (str): The NMEA sentence to check.

    Return True if the calculated checksum of the sentence matches the one provided.
    """
    split_sentence = nmea_sentence.split('*')
    if len(split_sentence) != 2:
        # No checksum bytes were found... improperly formatted/incomplete NMEA data?
        return False
    transmitted_checksum = split_sentence[1].strip()

    # Remove the $ at the front
    data_to_checksum = split_sentence[0][1:]
    checksum = 0
    for c in data_to_checksum:
        checksum ^= ord(c)

    return ("%02X" % checksum)
    # return ("%02X" % checksum) == transmitted_checksum.upper()

def safe_float(field):
    """Convert  field to a float.
    Args:
        field: The field (usually a str) to convert to float.
    Returns:
        The float value represented by field or NaN if float conversion throws a ValueError.
    """
    try:
        return float(field)
    except ValueError:
        return float('NaN')

def nmeaCallBack(msg):
    if msg.sentence[1:6] == 'GPGGA':
        nmea_sentence = msg.sentence
        fields = nmea_sentence.split(",")

        # Change latitude
        str_lat = fields[2]
        while len(str_lat.split(".")[0]) < 4:
            str_lat = "0" + str_lat
        fields[2] = str_lat

        # Change lontitude
        str_lon = fields[4]
        while len(str_lon.split(".")[0]) < 5:
            str_lon = "0" + str_lon
        fields[4] = str_lon

        # Recal checksum
        nmea_sentence = ','.join(fields) 
        check_sum = check_nmea_checksum(nmea_sentence)
        nmea_sentence = nmea_sentence[:-2] + check_sum

        nmea_msg = msg
        nmea_msg.sentence = nmea_sentence
        nmea_repub.publish(nmea_msg)
        

if __name__ == '__main__':
    rospy.init_node('lgsvl_nmea_repub_node', anonymous=False)

    lgsvl_nmea_topic = rospy.get_param('~lgsvl_nmea_topic', '/lgsvl/nmea_sentence')
    out_nmea_topic = rospy.get_param('~out_nmea_topic', '/nmea_sentence')

    rospy.Subscriber(lgsvl_nmea_topic,Sentence, nmeaCallBack)
    nmea_repub = rospy.Publisher(out_nmea_topic, Sentence, queue_size=5)
    
    rospy.spin()
