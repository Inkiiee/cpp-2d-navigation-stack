#ifndef __RCL_ROS_QT_BRIDGE_H__
#define __RCL_ROS_QT_BRIDGE_H__

#include <QObject>
#include <QMetaType>
#include <deque>
#include <mutex>
#include <vector>

#include "sensor_msgs/msg/laser_scan.hpp"

using ScanAxis = std::vector<double>;

Q_DECLARE_METATYPE(ScanAxis)

class Bridge: public QObject{
    Q_OBJECT
public:
    struct TimedPose{
        double stamp = 0.0;
        double x = 0.0;
        double y = 0.0;
        double yaw = 0.0;
    };

    // 오도메트리 yaw를 바퀴 대신(또는 바퀴가 미끄러질 때) 자이로로 적분하는 설정.
    struct YawFusionConfig{
        enum class Mode{
            Wheel,       // 바퀴 yaw만 (기존 동작)
            Gyro,        // 새 자이로 샘플이 있으면 항상 자이로 yaw
            GyroOnSlip   // 바퀴는 거의 직진인데 자이로가 다르게 돌 때만 자이로 yaw
        };
        Mode mode = Mode::Wheel;
        double gyro_max_age = 0.2;      // s. 이보다 오래된 자이로 샘플은 쓰지 않는다
        double slip_rate = 0.0524;      // rad/s (3 deg/s). 자이로 − 바퀴 회전율이 이보다 크면 미끄러짐
        double straight_rate = 0.0349;  // rad/s (2 deg/s). 바퀴 회전율이 이보다 작을 때만 미끄러짐으로 본다
        double gyro_bias = 0.0;         // rad/s. 바이어스 초기값
        bool estimate_bias = true;      // 바퀴가 직진일 때 자이로 − 바퀴 회전율로 바이어스를 천천히 추정
        double bias_time_constant = 30.0;  // s
    };

    // odom 기록 범위 밖으로 이 시간(s)보다 멀리 떨어진 시각의 자세는 외삽하지 않는다.
    // 스캔 한 장(약 0.1 s)과 odom 지연을 덮기에 충분하고, odom이 끊기거나 스캔·odom의
    // 시계가 서로 다를 때(use_sim_time 불일치 등) 수 초 이상을 외삽해 스캔을 망가뜨리는 것을 막는다.
    static constexpr double kMaxPoseExtrapolation = 0.2;

    Bridge(QObject* parent=nullptr);
    virtual ~Bridge() = default;

    void setYawFusion(const YawFusionConfig& config);
    void emitImuRateReceived(double stamp, double wz);
    std::size_t gyroSlipCount() const;
    double gyroBias() const;

    void emitScanDataReceived(const ScanAxis& xs, const ScanAxis& ys);
    void emitPlanDataReceived(const ScanAxis& xs, const ScanAxis& ys);
    void emitOdomDataReceived(double stamp, double x, double y, double z, double rx, double ry, double rz, double rw);
    void emitImuHeadingReceived(double stamp, double rx, double ry, double rz, double rw);
    bool deskewScan(const sensor_msgs::msg::LaserScan& scan, ScanAxis& xs, ScanAxis& ys);

private:
    mutable std::mutex pose_mutex_;
    std::deque<TimedPose> odom_history_;
    std::deque<std::pair<double, double>> imu_history_;

    struct GyroSample{
        double stamp = 0.0;
        double wz = 0.0;     // 바이어스를 뺀 값 rad/s
        bool slip = false;   // 받을 때 바퀴와 비교해 미끄러짐으로 판정했는가
    };
    YawFusionConfig yaw_fusion_;
    std::deque<GyroSample> gyro_history_;
    std::deque<TimedPose> wheel_history_;   // 받은 그대로의 바퀴 오도메트리
    bool fused_initialized_ = false;
    TimedPose last_wheel_;
    TimedPose fused_;
    double gyro_bias_ = 0.0;
    std::size_t gyro_slip_count_ = 0;
    bool wheelRateLocked(double stamp, double& rate) const;
    double integrateYawLocked(double t0, double t1, double wheel_dtheta) const;

    static double normalizeAngle(double angle);
    static double interpolateAngle(double from, double to, double ratio);
    static double stampToSeconds(const builtin_interfaces::msg::Time& stamp);
    void trimHistoryLocked();
    bool samplePoseLocked(double stamp, TimedPose& pose) const;
    bool sampleYawLocked(double stamp, double& yaw) const;

Q_SIGNALS:
    void scanDataReceived(const ScanAxis& xs, const ScanAxis& ys);
Q_SIGNALS:
    void planDataReceived(const ScanAxis& xs, const ScanAxis& ys);
Q_SIGNALS:
    void odomDataReceived(double x, double y, double z, double rx, double ry, double rz);
Q_SIGNALS:
    void imuHeadingReceived(double yaw);
};

#endif // __RCL_ROS_QT_BRIDGE_H__
