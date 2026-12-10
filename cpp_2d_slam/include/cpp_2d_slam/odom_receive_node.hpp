#ifndef __CPP_2D_SLAM__ODOM_RECEIVE_NODE_HPP__
#define __CPP_2D_SLAM__ODOM_RECEIVE_NODE_HPP__

#include "ros_subscriber_node.hpp"
#include "nav_msgs/msg/odometry.hpp"

class OdomLoader : public RosSubscriber<nav_msgs::msg::Odometry, OdomLoader> {
public:
    OdomLoader(Bridge* b, rclcpp::Node::SharedPtr node);
    void received(nav_msgs::msg::Odometry::UniquePtr msg);
};

#endif
