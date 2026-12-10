#ifndef LOCAL_CONTROLLER__STANDALONE_LOCAL_CONTROLLER_H_
#define LOCAL_CONTROLLER__STANDALONE_LOCAL_CONTROLLER_H_

#include <chrono>
#include <cstddef>
#include <memory>
#include <string>
#include <utility>

#include "local_costmap.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

class StandaloneLocalController : public rclcpp::Node
{
public:
  StandaloneLocalController();

private:
  enum class ControllerState
  {
    TRACKING,
    GOAL_SEEKING,
    AVOIDING,
    BLOCKED
  };

  struct TrajectoryEvaluation
  {
    bool collision = false;
    double end_x = 0.0;
    double end_y = 0.0;
    double end_yaw = 0.0;
    double minimum_clearance = 0.0;
  };

  // 입출력 토픽과 Local Costmap이 따라갈 로봇 좌표계 이름.
  std::string plan_topic_;
  std::string pose_topic_;
  std::string goal_topic_;
  std::string scan_topic_;
  std::string cmd_vel_topic_;
  std::string costmap_topic_;
  std::string robot_frame_;
  // 로봇 포즈를 TF global_frame ← robot_frame에서 읽는다(아래 updateTfPose 참고).
  std::string global_frame_;
  bool use_tf_pose_ = true;

  // Pure Pursuit와 목표 도착 판정에 사용하는 제어 파라미터.
  double control_frequency_ = 20.0;
  double lookahead_distance_ = 0.4;
  double max_linear_velocity_ = 0.2;
  double max_angular_velocity_ = 0.8;
  double goal_position_tolerance_ = 0.1;
  double goal_yaw_tolerance_ = 0.15;
  double plan_goal_match_tolerance_ = 0.75;
  // 최근접점을 찾을 때 진행 지점부터 앞으로 이 경로 길이까지만 본다.
  double path_search_distance_ = 1.0;

  // 센서 안전 정지와 미래 궤적 시뮬레이션 파라미터.
  double pose_timeout_ = 0.5;
  double scan_timeout_ = 0.5;
  double prediction_horizon_ = 1.5;
  double prediction_step_ = 0.1;
  double avoidance_hold_time_ = 0.8;
  double blocked_rotate_speed_ = 0.3;
  double max_linear_acceleration_ = 0.3;
  double max_angular_acceleration_ = 1.5;
  double path_weight_ = 2.0;
  double target_weight_ = 1.0;
  double heading_weight_ = 1.0;
  double obstacle_weight_ = 0.4;
  double velocity_weight_ = 0.5;
  int linear_samples_ = 5;
  int angular_samples_ = 21;
  int safe_cycles_required_ = 5;

  // 필요한 입력을 한 번이라도 받았는지 나타내는 상태.
  bool has_plan_ = false;
  bool has_goal_ = false;
  bool has_pose_ = false;
  bool has_scan_ = false;
  // 전역 플래너가 지금 goal에 갈 길이 없다고 알렸다(goal 스탬프를 단 빈 경로). 새 goal이나
  // 유효한 경로가 올 때까지 정지한다.
  bool goal_unreachable_ = false;

  // 가장 최근에 받은 global path, map 기준 pose, robot 기준 costmap.
  nav_msgs::msg::Path current_plan_;
  // current_plan_에서 로봇이 지나온 진행 지점(최근접점). 새 plan마다 0으로 되돌리고
  // 그 뒤로는 앞으로만 움직인다. 회피 점수의 경로 거리는 [진행 지점, reference_end) 구간만 쓴다.
  size_t plan_progress_index_ = 0;
  size_t plan_reference_end_ = 0;
  geometry_msgs::msg::PoseStamped current_goal_;
  // 이번 제어 주기에 쓰는 로봇 포즈. 매 주기 TF 포즈나 /slam_pose 중 신선한 것으로 채운다.
  geometry_msgs::msg::PoseWithCovarianceStamped current_pose_;
  // /slam_pose 토픽으로 받은 포즈(스캔 처리 주기). TF를 못 쓸 때 대신 쓴다.
  geometry_msgs::msg::PoseWithCovarianceStamped slam_pose_;
  // TF global_frame ← robot_frame 포즈. map→odom(SLAM)과 odom→base_link(odom 주기)가 합성된다.
  geometry_msgs::msg::PoseWithCovarianceStamped tf_pose_;
  bool has_tf_pose_ = false;
  rclcpp::Time last_tf_stamp_;
  // TF 스탬프가 마지막으로 바뀐 steady 시각. TF가 멈추면(odom, SLAM 정지) 이 시각이 늙어 timeout된다.
  std::chrono::steady_clock::time_point last_tf_advance_{};
  enum class PoseSource
  {
    NONE,
    TF,
    TOPIC
  };
  PoseSource pose_source_ = PoseSource::NONE;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<LocalCostmap> local_costmap_;
  // 입력 timeout(안전 watchdog)은 steady clock으로 잰다. ROS 시간으로 재면 use_sim_time에서
  // /clock이 멈췄을 때 경과 시간이 0으로 고정되어 timeout이 영원히 걸리지 않는다.
  std::chrono::steady_clock::time_point last_pose_received_{};
  std::chrono::steady_clock::time_point last_scan_received_{};
  // 회피 유지 시간처럼 동작 자체의 타이머는 ROS 시간(시뮬레이션 배속을 따름)으로 둔다.
  rclcpp::Time state_since_;
  ControllerState state_ = ControllerState::TRACKING;
  int avoidance_direction_ = 0;
  int consecutive_safe_cycles_ = 0;
  geometry_msgs::msg::Twist last_command_;

  // ROS 입출력 객체와 주기적으로 실행되는 제어 타이머.
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_pub_;
  rclcpp::TimerBase::SharedPtr control_timer_;

  void planCallback(const nav_msgs::msg::Path::SharedPtr msg);
  void goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void poseCallback(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);
  void scanCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void controlLoop();
  // TF global_frame ← robot_frame를 조회해 새 값이면 tf_pose_와 신선도 시각을 갱신한다.
  void updateTfPose();
  // 신선한 포즈(TF 우선, 없으면 /slam_pose)를 current_pose_에 넣는다. 둘 다 없으면 false.
  bool selectPose(std::chrono::steady_clock::time_point now);

  // Pure Pursuit 기본 속도를 계산한 뒤 충돌 회피 결과를 반환한다.
  geometry_msgs::msg::Twist computeVelocityCommand();

  // 진행 지점을 앞으로만 갱신하고 lookahead 목표점의 index를 반환한다.
  // 전체 경로에서 최근접점을 찾으면, 경로가 되돌아오거나 교차할 때 뒤쪽 구간으로
  // 건너뛰어 lookahead가 엉뚱한 곳을 가리킨다.
  size_t updatePlanProgress(double robot_x, double robot_y);
  void resetPlanProgress();

  // 선속도와 각속도를 함께 샘플링하고 가장 점수가 낮은 궤적을 고른다.
  bool findBestAvoidanceCommand(
    double target_x, double target_y,
    geometry_msgs::msg::Twist & command) const;

  // 차동구동 운동 모델로 미래 궤적 전체를 평가한다.
  TrajectoryEvaluation evaluateTrajectory(
    double linear, double angular) const;
  bool trajectoryCollides(double linear, double angular) const;
  double distanceToReference(double robot_x, double robot_y) const;

  // map 좌표의 경로 점을 현재 로봇 중심 좌표로 변환한다.
  std::pair<double, double> transformMapPointToRobot(
    double map_x, double map_y) const;
  double yawFromQuaternion(const geometry_msgs::msg::Quaternion & q) const;
  double normalizeAngle(double angle) const;

  void changeState(ControllerState new_state);
  // plan 유무가 바뀌었을 때 TRACKING/GOAL_SEEKING 사이만 맞춘다.
  // AVOIDING/BLOCKED는 회피 유지 조건을 만족할 때 computeVelocityCommand가 직접 빠져나온다.
  void followNominalState();
  ControllerState nominalState() const;
  const char * stateName(ControllerState state) const;
  bool planMatchesCurrentGoal(const nav_msgs::msg::Path & plan) const;
  int chooseOpenDirection(double target_y) const;
  geometry_msgs::msg::Twist blockedCommand(double target_y) const;
  geometry_msgs::msg::Twist applyAccelerationLimits(
    const geometry_msgs::msg::Twist & target) const;

  // 모든 Twist 성분이 0인 안전 정지 명령을 발행한다.
  void publishCommand(const geometry_msgs::msg::Twist & command);
  void publishStop();
};

#endif  // LOCAL_CONTROLLER__STANDALONE_LOCAL_CONTROLLER_H_
