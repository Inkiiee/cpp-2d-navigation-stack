#ifndef __CPP_2D_SLAM__IMU_RECEIVE_NODE_HPP__
#define __CPP_2D_SLAM__IMU_RECEIVE_NODE_HPP__

#include "ros_subscriber_node.hpp"
#include "sensor_msgs/msg/imu.hpp"

class ImuLoader : public RosSubscriber<sensor_msgs::msg::Imu, ImuLoader> {
public:
    ImuLoader(Bridge* b, rclcpp::Node::SharedPtr node);
    void received(sensor_msgs::msg::Imu::UniquePtr msg);
};

#endif
