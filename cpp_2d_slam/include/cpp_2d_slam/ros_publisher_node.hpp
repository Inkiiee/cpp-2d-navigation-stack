#ifndef __RCL_ROS_PUBLISHER_NODE_H__
#define __RCL_ROS_PUBLISHER_NODE_H__

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include <tf2_ros/transform_broadcaster.h>

#include <cmath>
#include <chrono>
#include <memory>
#include <mutex>
#include <vector>
#include <atomic>
#include <limits>

class RosPublisherNode : public rclcpp::Node {
public:
    // SLAM 프로세스의 유일한 ROS 노드. 발행·map→odom 재발행·파라미터를 맡고, 입력 구독
    // (LaserScan, OdomLoader, ImuLoader, PlanPathSubscriber)도 이 노드에 붙는다.
    explicit RosPublisherNode(const std::string& node_name = "cpp_2d_slam")
        : Node(node_name)
    {
        map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
            "/map", rclcpp::QoS(1).transient_local().reliable());
        pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/slam_pose", 10);
        goal_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "/goal", 10);
        goal_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "/goal_pose", 10);
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        // 스캔 매칭 기준점(world_map)을 가져오는 로봇 주변 반경 m. LiDAR 최대 거리에 맞춘다.
        match_ref_radius_ = this->declare_parameter<double>("match_ref_radius", 5.0);
        // > 0 이면 정합 품질 rmse를 짝 거리가 이 값 안인 점으로만 계산한다 m. 0이면 모든 점(기존 동작).
        quality_max_correspondence_ = this->declare_parameter<double>("quality_max_correspondence", 0.0);
        // 매칭 전에 스캔을 이 크기(m)의 격자로 다운샘플한다(격자마다 점들의 평균 1개). 가까운 벽에
        // 몰린 점이 CSM 점수와 NDT 비용을 지배하지 않게 하고 점 수를 줄인다. 0이면 하지 않는다.
        scan_voxel_size_ = this->declare_parameter<double>("scan_voxel_size", 0.025);

        // map→odom은 스캔을 처리할 때만 바뀐다. 그때만 보내면 TF map→base_link 조회가 가장 늦은
        // 공통 시각(마지막 map→odom)에 묶여 스캔 주기로만 갱신된다. 마지막 값을 이 주기(Hz)로 현재
        // 시각에 다시 보내 odom→base_link 주기의 최신 포즈를 얻게 한다. 0이면 다시 보내지 않는다.
        map_odom_publish_rate_ = this->declare_parameter<double>("map_odom_publish_rate", 50.0);
        // SLAM이 이 시간(s) 넘게 map→odom을 새로 내지 않으면(스캔 끊김, backend 정지) 다시 보내기를
        // 멈춘다. TF가 멈춰야 이를 보는 제어기가 pose timeout으로 정지한다.
        map_odom_hold_time_ = this->declare_parameter<double>("map_odom_hold_time", 1.0);
        if(std::isfinite(map_odom_publish_rate_) && map_odom_publish_rate_ > 0.0){
            republish_timer_ = this->create_wall_timer(
                std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::duration<double>(1.0 / map_odom_publish_rate_)),
                [this](){ republishMapToOdom(); });
        }
    }

    double matchRefRadius() const { return match_ref_radius_; }
    double qualityMaxCorrespondence() const { return quality_max_correspondence_; }
    double scanVoxelSize() const { return scan_voxel_size_; }

    // map→odom TF + 보정된 포즈 퍼블리시 (스캔매칭 결과마다 호출)
    // pose_stamp: map 포즈가 가리키는 스캔 시각(초). NaN이면 /slam_pose를 현재 시각으로 찍는다.
    void publishPoseAndTF(double map_x, double map_y, double map_theta,
                          double odom_x, double odom_y, double odom_theta,
                          double pose_stamp = std::numeric_limits<double>::quiet_NaN())
    {
        // ── map → odom TF 계산 ──
        // T_map_odom = T_map_base * T_odom_base^(-1)
        double dtheta = map_theta - odom_theta;
        double tx = map_x - (std::cos(dtheta) * odom_x - std::sin(dtheta) * odom_y);
        double ty = map_y - (std::sin(dtheta) * odom_x + std::cos(dtheta) * odom_y);

        geometry_msgs::msg::TransformStamped t;
        t.header.frame_id = "map";
        t.child_frame_id = "odom";
        t.transform.translation.x = tx;
        t.transform.translation.y = ty;
        t.transform.translation.z = 0.0;
        t.transform.rotation.z = std::sin(dtheta / 2.0);
        t.transform.rotation.w = std::cos(dtheta / 2.0);
        {
            std::lock_guard<std::mutex> lock(map_odom_mutex_);
            map_to_odom_ = t;
            has_map_to_odom_ = true;
            last_map_to_odom_update_ = std::chrono::steady_clock::now();
            sendMapToOdomLocked();
        }

        // ── /slam_pose 퍼블리시 ──
        // map 포즈는 스캔 시각의 포즈이므로 그 시각으로 찍는다.
        geometry_msgs::msg::PoseWithCovarianceStamped pose_msg;
        if(std::isfinite(pose_stamp) && pose_stamp > 0.0){
            pose_msg.header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(pose_stamp * 1e9)));
        }else{
            pose_msg.header.stamp = this->now();
        }
        pose_msg.header.frame_id = "map";
        pose_msg.pose.pose.position.x = map_x;
        pose_msg.pose.pose.position.y = map_y;
        pose_msg.pose.pose.position.z = 0.0;
        pose_msg.pose.pose.orientation.z = std::sin(map_theta / 2.0);
        pose_msg.pose.pose.orientation.w = std::cos(map_theta / 2.0);
        pose_pub_->publish(pose_msg);
    }

    void publishGoal(double map_x, double map_y, double map_theta = 0.0)
    {
        geometry_msgs::msg::PoseStamped goal_msg;
        goal_msg.header.stamp = this->now();
        goal_msg.header.frame_id = "map";
        goal_msg.pose.position.x = map_x;
        goal_msg.pose.position.y = map_y;
        goal_msg.pose.position.z = 0.0;
        goal_msg.pose.orientation.z = std::sin(map_theta / 2.0);
        goal_msg.pose.orientation.w = std::cos(map_theta / 2.0);
        goal_pub_->publish(goal_msg);
        goal_pose_pub_->publish(goal_msg);
    }

    // 지금 publishMap을 부르면 throttle을 통과하는가. 맵 전체 격자(getOccupancyGridData)는
    // 크기가 맵에 비례하므로, 이것을 먼저 확인하고 통과할 때만 만든다.
    bool mapPublishDue()
    {
        std::lock_guard<std::mutex> lock(map_publish_mutex_);
        return mapPublishDueLocked(std::chrono::steady_clock::now());
    }

    // OccupancyGrid 맵 퍼블리시 (최소 2초 간격으로 throttle)
    void publishMap(const std::vector<int8_t>& data, int width, int height,
                    double origin_x, double origin_y, double resolution)
    {
        auto now = std::chrono::steady_clock::now();
        {
            std::lock_guard<std::mutex> lock(map_publish_mutex_);
            if (!mapPublishDueLocked(now)) return;
            last_map_time_ = now;
            map_published_once_ = true;
        }

        nav_msgs::msg::OccupancyGrid grid;
        grid.header.stamp = this->now();
        grid.header.frame_id = "map";
        grid.info.resolution = static_cast<float>(resolution);
        grid.info.width = static_cast<uint32_t>(width);
        grid.info.height = static_cast<uint32_t>(height);
        grid.info.origin.position.x = origin_x;
        grid.info.origin.position.y = origin_y;
        grid.info.origin.position.z = 0.0;
        grid.info.origin.orientation.w = 1.0;
        grid.data = data;
        map_pub_->publish(grid);
    }

private:
    static constexpr std::chrono::milliseconds kMapPublishInterval{2000};

    bool mapPublishDueLocked(std::chrono::steady_clock::time_point now) const
    {
        return !map_published_once_ || now - last_map_time_ >= kMapPublishInterval;
    }

    void republishMapToOdom()
    {
        std::lock_guard<std::mutex> lock(map_odom_mutex_);
        if(!has_map_to_odom_){
            return;
        }
        const double age = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - last_map_to_odom_update_).count();
        if(age > map_odom_hold_time_){
            return;
        }
        sendMapToOdomLocked();
    }

    // map_odom_mutex_를 잡은 채 부른다. 스탬프를 lock 안에서 찍어 두 스레드(backend, 타이머)가
    // 보내는 순서와 스탬프 순서가 같다. 스탬프가 앞으로 가지 않으면(sim time 정지 등) 보내지 않는다.
    // 같은 스탬프를 다시 보내면 tf2가 TF_REPEATED_DATA 경고를 낸다. 못 보낸 값은 다음 타이머에서 나간다.
    void sendMapToOdomLocked()
    {
        const rclcpp::Time stamp = this->now();
        if(has_sent_map_to_odom_ && stamp <= last_map_to_odom_stamp_){
            return;
        }
        map_to_odom_.header.stamp = stamp;
        tf_broadcaster_->sendTransform(map_to_odom_);
        last_map_to_odom_stamp_ = stamp;
        has_sent_map_to_odom_ = true;
    }

    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    std::chrono::steady_clock::time_point last_map_time_;
    bool map_published_once_ = false;
    std::mutex map_publish_mutex_;
    double match_ref_radius_ = 5.0;
    double quality_max_correspondence_ = 0.0;
    double scan_voxel_size_ = 0.025;

    // map→odom 주기 재발행 상태. backend 스레드(publishPoseAndTF)와 executor 타이머가 함께 쓴다.
    double map_odom_publish_rate_ = 50.0;
    double map_odom_hold_time_ = 1.0;
    std::mutex map_odom_mutex_;
    geometry_msgs::msg::TransformStamped map_to_odom_;
    bool has_map_to_odom_ = false;
    std::chrono::steady_clock::time_point last_map_to_odom_update_;
    rclcpp::Time last_map_to_odom_stamp_;
    bool has_sent_map_to_odom_ = false;
    // 위 상태보다 먼저 소멸되도록 마지막에 둔다.
    rclcpp::TimerBase::SharedPtr republish_timer_;
};

#endif // __RCL_ROS_PUBLISHER_NODE_H__
