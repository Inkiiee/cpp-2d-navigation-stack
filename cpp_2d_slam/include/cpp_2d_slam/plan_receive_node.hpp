#ifndef __CPP_2D_SLAM__PLAN_RECEIVE_NODE_HPP__
#define __CPP_2D_SLAM__PLAN_RECEIVE_NODE_HPP__

#include "ros_subscriber_node.hpp"
#include "nav_msgs/msg/path.hpp"

class PlanPathSubscriber : public RosSubscriber<nav_msgs::msg::Path, PlanPathSubscriber> {
public:
    PlanPathSubscriber(Bridge* b, rclcpp::Node::SharedPtr node);
    void received(nav_msgs::msg::Path::UniquePtr msg);
};

#endif
