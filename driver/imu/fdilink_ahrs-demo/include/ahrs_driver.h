#ifndef BASE_DRIVER_H_
#define BASE_DRIVER_H_

#include <boost/thread.hpp>
#include <crc_table.h>
#include <fdilink_data_struct.h>
#include <fstream>
#include <geometry_msgs/Pose2D.h>
#include <iostream>
#include <math.h>
#include <ros/package.h>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/MagneticField.h>
#include <serial/serial.h> //ROS的串口包 http://wjwwood.io/serial/doc/1.1.0/index.html
#include <string>
#include <tf/transform_broadcaster.h>

using namespace std;

namespace FDILink {
#define FRAME_HEAD 0xfc
#define FRAME_END 0xfd
#define TYPE_IMU 0x40
#define TYPE_AHRS 0x41
#define TYPE_INSGPS 0x42
#define TYPE_GROUND 0xf0
#define IMU_LEN 0x38 // 56
#define AHRS_LEN 0x30 // 48
#define INSGPS_LEN 0x54 // 84
#define PI 3.141592653589793
#define DEG_TO_RAD 0.017453292519943295

class ahrsBringup {
public:
    ahrsBringup();
    ~ahrsBringup();
    void processLoop();
    bool checkCS8(int len);
    bool checkCS16(int len);
    void checkSN(int type);
    ros::NodeHandle nh_;

private:
    bool if_debug_;
    // sum info
    int sn_lost_ = 0;
    int crc_error_ = 0;
    uint8_t read_sn_ = 0;
    bool frist_sn_;
    int device_type_ = 1;

    // serial
    serial::Serial serial_; //声明串口对象
    std::string serial_port_;
    int serial_baud_;
    int serial_timeout_;
    // data
    FDILink::imu_frame_read imu_frame_;
    FDILink::ahrs_frame_read ahrs_frame_;
    FDILink::insgps_frame_read insgps_frame_;
    sensor_msgs::Imu imu_data_;
    sensor_msgs::MagneticField mag_data_;

    // frame name
    string imu_frame_id_;

    // topic
    string imu_topic_, mag_topic_;

    // Publisher
    ros::Publisher imu_pub_;
    ros::Publisher mag_pub_;

}; // ahrsBringup
} // namespace FDILink

#endif