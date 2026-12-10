#include "imu_receive_node.hpp"

#include <cmath>
#include <string>

ImuLoader::ImuLoader(Bridge* b, rclcpp::Node::SharedPtr node)
    : RosSubscriber(b, std::move(node), "/imu") {
    // 오도메트리 yaw를 무엇으로 적분할지: wheel(기본, 기존 동작) | gyro | gyro_on_slip
    const auto source = node_->declare_parameter<std::string>("odom_yaw_source", "wheel");
    Bridge::YawFusionConfig config;
    if(source == "gyro"){
        config.mode = Bridge::YawFusionConfig::Mode::Gyro;
    }else if(source == "gyro_on_slip"){
        config.mode = Bridge::YawFusionConfig::Mode::GyroOnSlip;
    }else if(source != "wheel"){
        RCLCPP_WARN(get_logger(), "Unknown odom_yaw_source '%s'; using wheel.", source.c_str());
    }
    constexpr double kDeg = M_PI / 180.0;
    config.gyro_max_age = node_->declare_parameter<double>("gyro_max_age", 0.2);
    config.slip_rate = node_->declare_parameter<double>("gyro_slip_rate_deg", 3.0) * kDeg;
    config.straight_rate = node_->declare_parameter<double>("gyro_straight_rate_deg", 2.0) * kDeg;
    config.gyro_bias = node_->declare_parameter<double>("gyro_bias_z", 0.0);
    config.estimate_bias = node_->declare_parameter<bool>("gyro_estimate_bias", true);
    bridge_->setYawFusion(config);
    RCLCPP_INFO(
        get_logger(), "odom yaw source=%s gyro_max_age=%.2f s slip=%.1f deg/s straight=%.1f deg/s",
        source.c_str(), config.gyro_max_age, config.slip_rate / kDeg, config.straight_rate / kDeg);
}

void ImuLoader::received(sensor_msgs::msg::Imu::UniquePtr msg){
    double stamp = static_cast<double>(msg->header.stamp.sec) + static_cast<double>(msg->header.stamp.nanosec) * 1e-9;
    bridge_->emitImuRateReceived(stamp, msg->angular_velocity.z);
    bridge_->emitImuHeadingReceived(
        stamp,
        msg->orientation.x,
        msg->orientation.y,
        msg->orientation.z,
        msg->orientation.w
    );
}
