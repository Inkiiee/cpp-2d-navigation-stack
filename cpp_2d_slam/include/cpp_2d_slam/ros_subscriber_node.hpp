#ifndef __CPP_2D_SLAM__ROS_SUBSCRIBER_NODE_HPP__
#define __CPP_2D_SLAM__ROS_SUBSCRIBER_NODE_HPP__

#include <memory>
#include <string>
#include <functional>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "bridge.h"

// SLAM 프로세스의 구독 하나를 공용 노드에 붙이는 도우미. 예전에는 구독마다 노드를 따로 만들어
// 파라미터가 노드 다섯 개에 흩어졌고, launch에서 name=을 주면 다섯 노드가 모두 같은 이름이 됐다.
// 이제 모든 구독·발행·파라미터가 노드 하나(RosPublisherNode, 기본 이름 cpp_2d_slam)에 있다.
template<typename MsgType, typename Derived>
class RosSubscriber {
protected:
    rclcpp::Node::SharedPtr node_;
    typename rclcpp::Subscription<MsgType>::SharedPtr sub_;
    rclcpp::CallbackGroup::SharedPtr sub_cb_group_;
    Bridge* bridge_;

    RosSubscriber(Bridge* b, rclcpp::Node::SharedPtr node, const std::string& topic,
                  const rclcpp::QoS& qos = rclcpp::SensorDataQoS())
        : node_{std::move(node)}, bridge_{b}
    {
        // 구독마다 상호배제 콜백 그룹을 따로 둔다. MultiThreadedExecutor에서 스캔 deskew,
        // odom, IMU 콜백이 서로를 기다리지 않고 병렬로 돈다(같은 구독의 콜백끼리는 순서대로).
        sub_cb_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        auto sub_options = rclcpp::SubscriptionOptions();
        sub_options.callback_group = sub_cb_group_;
        sub_ = node_->template create_subscription<MsgType>(
            topic,
            qos,
            std::bind(&Derived::received, static_cast<Derived*>(this), std::placeholders::_1),
            sub_options
        );
    }

    rclcpp::Logger get_logger() const { return node_->get_logger(); }
    rclcpp::Clock::SharedPtr get_clock() const { return node_->get_clock(); }

public:
    virtual ~RosSubscriber() = default;
    RosSubscriber(const RosSubscriber&) = delete;
    RosSubscriber& operator=(const RosSubscriber&) = delete;
};

#endif
