#ifndef __CPP_2D_SLAM__SENSOR_RECEIVE_NODE_HPP__
#define __CPP_2D_SLAM__SENSOR_RECEIVE_NODE_HPP__

#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "ros_subscriber_node.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

class LaserScan : public RosSubscriber<sensor_msgs::msg::LaserScan, LaserScan> {
public:
    LaserScan(Bridge* b, rclcpp::Node::SharedPtr node);
    void received(sensor_msgs::msg::LaserScan::UniquePtr msg);

private:
    // deskew가 끝난 로봇 기준 점군을 Local Controller에 전달한다.
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr deskewed_scan_pub_;
    std::string robot_frame_;
    double body_filter_radius_ = 0.0;

    // scan frame → robot_frame 장착 위치. LiDAR는 고정돼 있다고 보고 처음 찾은 값을 계속 쓴다.
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::optional<ScanExtrinsic> cached_extrinsic_;
    std::string cached_extrinsic_frame_;
    std::optional<std::chrono::steady_clock::time_point> first_unresolved_scan_;
    bool used_identity_fallback_ = false;
    // 시작 직후 /tf_static이 늦게 오는 동안은 스캔을 버리고 기다린다.
    // 그 뒤에도 TF가 없으면 LiDAR가 robot_frame 원점에 있다고 보고(기존 동작) 계속 경고한다.
    static constexpr std::chrono::seconds kTfWaitTime{2};

    // 이 스캔을 robot_frame으로 옮길 변환. TF를 기다리는 중이라 스캔을 버려야 하면 nullopt.
    std::optional<ScanExtrinsic> scanExtrinsic(const std::string& scan_frame);

    void publishDeskewedScan(
        const sensor_msgs::msg::LaserScan& source,
        const std::vector<double>& xs,
        const std::vector<double>& ys);
};

#endif
