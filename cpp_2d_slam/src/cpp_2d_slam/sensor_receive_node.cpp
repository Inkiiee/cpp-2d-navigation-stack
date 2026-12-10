#include "sensor_receive_node.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "sensor_msgs/point_cloud2_iterator.hpp"

LaserScan::LaserScan(Bridge* b, rclcpp::Node::SharedPtr node)
    : RosSubscriber(b, std::move(node), "/scan") {
    const auto deskewed_topic = node_->declare_parameter<std::string>(
        "deskewed_scan_topic", "/scan_deskewed");
    robot_frame_ = node_->declare_parameter<std::string>("robot_frame", "base_link");
    // LiDAR가 로봇 자신(기둥, 범퍼, 케이블)을 찍은 점을 버리는 반경(m, robot_frame 원점 기준).
    // 이런 점은 로봇과 함께 움직여 맵에 궤적 모양 잡음을 남기고, 로컬 제어기에서는 영구 충돌이 된다.
    // 0이면 끈다. 로봇 몸체를 덮는 가장 작은 원의 반지름으로 둔다.
    body_filter_radius_ = std::max(0.0, node_->declare_parameter<double>("body_filter_radius", 0.0));
    deskewed_scan_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
        deskewed_topic, rclcpp::SensorDataQoS());

    // LiDAR 장착 위치(robot_frame ← scan frame)를 /tf_static에서 찾는다.
    // TransformListener가 자체 스레드로 TF를 받으므로 이 노드의 executor와 무관하다.
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    RCLCPP_INFO(
        get_logger(), "Deskewed scan output: topic=%s frame=%s body_filter_radius=%.3f m",
        deskewed_topic.c_str(), robot_frame_.c_str(), body_filter_radius_);
}

std::optional<ScanExtrinsic> LaserScan::scanExtrinsic(const std::string& scan_frame){
    const std::string& frame = scan_frame.empty() ? robot_frame_ : scan_frame;
    if(frame == robot_frame_){
        return ScanExtrinsic{};
    }
    if(cached_extrinsic_ && cached_extrinsic_frame_ == frame){
        return cached_extrinsic_;
    }

    if(tf_buffer_->canTransform(robot_frame_, frame, tf2::TimePointZero)){
        try{
            const auto transform = tf_buffer_->lookupTransform(
                robot_frame_, frame, tf2::TimePointZero);
            const auto& t = transform.transform.translation;
            const auto& q = transform.transform.rotation;
            cached_extrinsic_ = Bridge::extrinsicFromTransform(t.x, t.y, q.x, q.y, q.z, q.w);
            cached_extrinsic_frame_ = frame;
            RCLCPP_INFO(
                get_logger(), "Scan extrinsic %s <- %s: x=%.3f m y=%.3f m yaw=%.1f deg%s",
                robot_frame_.c_str(), frame.c_str(), cached_extrinsic_->tx, cached_extrinsic_->ty,
                std::atan2(cached_extrinsic_->r10, cached_extrinsic_->r00) * 180.0 / M_PI,
                used_identity_fallback_
                    ? " (found late; earlier scans were used without it and may be offset in the map)"
                    : "");
            return cached_extrinsic_;
        }catch(const tf2::TransformException& e){
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 5000, "Scan extrinsic lookup failed: %s", e.what());
        }
    }

    const auto now = std::chrono::steady_clock::now();
    if(!first_unresolved_scan_){
        first_unresolved_scan_ = now;
    }
    if(now - *first_unresolved_scan_ < kTfWaitTime){
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "Waiting for TF %s <- %s; dropping scans until it is available.",
            robot_frame_.c_str(), frame.c_str());
        return std::nullopt;
    }

    // 예전 동작(LiDAR가 robot_frame 원점에 있다고 가정)으로 계속 동작하되, 장애물이
    // 실제 장착 오프셋만큼 밀려 보일 수 있으므로 계속 알린다.
    RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "No TF %s <- %s. Assuming the LiDAR sits at the %s origin; obstacles and the SLAM pose "
        "will be off by the real mounting offset. Publish a static transform for the LiDAR.",
        robot_frame_.c_str(), frame.c_str(), robot_frame_.c_str());
    used_identity_fallback_ = true;
    return ScanExtrinsic{};
}

void LaserScan::received(sensor_msgs::msg::LaserScan::UniquePtr msg){
    const auto extrinsic = scanExtrinsic(msg->header.frame_id);
    if(!extrinsic){
        return;  // 장착 위치 TF를 기다리는 중
    }

    std::vector<double> xs, ys;
    const bool deskewed = bridge_->deskewScan(*msg, xs, ys, *extrinsic, body_filter_radius_);
    if(!deskewed){
        // 스캔 시각 근처의 odom 자세가 없으면(odom 미수신, 끊김, 스캔·odom 시계 불일치)
        // scan을 버리지 않고 deskew 없이 robot_frame 좌표로만 옮겨 발행한다.
        // Local Controller는 pose/scan timeout으로 초기 구간을 안전하게 처리한다.
        Bridge::projectScan(*msg, *extrinsic, xs, ys, body_filter_radius_);
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "No odom pose within %.2f s of the scan time (odom missing, stalled, or on a "
            "different clock than /scan); publishing the raw cloud without deskew.",
            Bridge::kMaxPoseExtrapolation);
    }

    publishDeskewedScan(*msg, xs, ys);
    // backend는 이 시각의 odom 자세로 예측 포즈를 맞춘 뒤 매칭한다.
    bridge_->emitScanDataReceived(xs, ys, Bridge::scanEndStamp(*msg));
}

void LaserScan::publishDeskewedScan(
    const sensor_msgs::msg::LaserScan& source,
    const std::vector<double>& xs,
    const std::vector<double>& ys) {
    if(xs.size() != ys.size()){
        RCLCPP_ERROR(get_logger(), "Deskewed scan x/y sizes do not match.");
        return;
    }

    sensor_msgs::msg::PointCloud2 cloud;

    // deskewScan()은 각 beam을 scan 종료 시점의 로봇 좌표로 맞추므로
    // PointCloud2 timestamp도 마지막 beam 시각으로 설정한다.
    rclcpp::Time end_stamp(source.header.stamp);
    if(!source.ranges.empty()){
        end_stamp = end_stamp + rclcpp::Duration::from_seconds(
            source.time_increment * static_cast<double>(source.ranges.size() - 1));
    }
    cloud.header.stamp = end_stamp;
    cloud.header.frame_id = robot_frame_;
    cloud.height = 1;
    cloud.width = static_cast<uint32_t>(xs.size());
    cloud.is_dense = true;

    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(xs.size());

    sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");
    for(size_t i = 0; i < xs.size(); ++i, ++iter_x, ++iter_y, ++iter_z){
        *iter_x = static_cast<float>(xs[i]);
        *iter_y = static_cast<float>(ys[i]);
        *iter_z = 0.0F;
    }

    deskewed_scan_pub_->publish(cloud);
}
