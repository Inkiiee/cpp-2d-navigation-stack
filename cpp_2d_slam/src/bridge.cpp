#include "bridge.h"

#include <QQuaternion>
#include <QVector3D>
#include <QDebug>
#include <QString>
#include <algorithm>
#include <cmath>

namespace {
double quaternionToYaw(double rx, double ry, double rz, double rw){
    // Standard ROS quaternion-to-yaw (Z-axis rotation)
    double siny_cosp = 2.0 * (rw * rz + rx * ry);
    double cosy_cosp = 1.0 - 2.0 * (ry * ry + rz * rz);
    return std::atan2(siny_cosp, cosy_cosp);
}
}

Bridge::Bridge(QObject* parent): QObject(parent){
    qRegisterMetaType<ScanAxis>("ScanAxis");
}

double Bridge::normalizeAngle(double angle){
    // 2π씩 빼는 while 루프는 O(|angle|)이고 ±inf에서는 끝나지 않는다.
    // remainder는 한 번에 [-π, π]로 보낸다. NaN/inf는 그대로 돌려 호출부의 isfinite 검사에 걸리게 한다.
    if(!std::isfinite(angle)){
        return angle;
    }
    return std::remainder(angle, 2.0 * M_PI);
}

double Bridge::interpolateAngle(double from, double to, double ratio){
    return normalizeAngle(from + normalizeAngle(to - from) * ratio);
}

double Bridge::stampToSeconds(const builtin_interfaces::msg::Time& stamp){
    return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

void Bridge::trimHistoryLocked(){
    constexpr std::size_t kMaxSamples = 400;
    while(odom_history_.size() > kMaxSamples){
        odom_history_.pop_front();
    }
    while(imu_history_.size() > kMaxSamples){
        imu_history_.pop_front();
    }
    while(wheel_history_.size() > kMaxSamples){
        wheel_history_.pop_front();
    }
    while(gyro_history_.size() > kMaxSamples){
        gyro_history_.pop_front();
    }
}

void Bridge::setYawFusion(const YawFusionConfig& config){
    std::lock_guard<std::mutex> lock(pose_mutex_);
    yaw_fusion_ = config;
    gyro_bias_ = config.gyro_bias;
    fused_initialized_ = false;
}

std::size_t Bridge::gyroSlipCount() const{
    std::lock_guard<std::mutex> lock(pose_mutex_);
    return gyro_slip_count_;
}

double Bridge::gyroBias() const{
    std::lock_guard<std::mutex> lock(pose_mutex_);
    return gyro_bias_;
}

bool Bridge::wheelRateLocked(double stamp, double& rate) const{
    // stamp 직전 0.2 s 동안의 바퀴 yaw 변화율. 받은 바퀴 오도메트리가 stamp보다 늦게 끝나면 거기까지만 쓴다.
    if(wheel_history_.size() < 2){
        return false;
    }
    const double t1 = std::min(stamp, wheel_history_.back().stamp);
    const double t0 = t1 - 0.2;
    if(t0 < wheel_history_.front().stamp){
        return false;
    }
    auto yaw_at = [this](double t){
        for(std::size_t i = 1; i < wheel_history_.size(); ++i){
            const auto& a = wheel_history_[i - 1];
            const auto& b = wheel_history_[i];
            if(t <= b.stamp){
                const double dt = b.stamp - a.stamp;
                const double r = dt > 1e-9 ? (t - a.stamp) / dt : 1.0;
                return a.yaw + normalizeAngle(b.yaw - a.yaw) * r;
            }
        }
        return wheel_history_.back().yaw;
    };
    rate = normalizeAngle(yaw_at(t1) - yaw_at(t0)) / (t1 - t0);
    return true;
}

double Bridge::integrateYawLocked(double t0, double t1, double wheel_dtheta) const{
    // [t0, t1]에서 쓸 수 있는 자이로 샘플(ZOH, gyro_max_age 안)이 덮는 부분은 자이로로, 나머지는 바퀴 회전율로 적분한다.
    const double dt = t1 - t0;
    if(dt <= 0.0){
        return wheel_dtheta;
    }
    const double wheel_rate = wheel_dtheta / dt;
    double dtheta = 0.0;
    double covered = 0.0;
    for(std::size_t i = 0; i < gyro_history_.size(); ++i){
        const auto& s = gyro_history_[i];
        if(s.stamp >= t1){
            break;
        }
        const double next = (i + 1 < gyro_history_.size()) ? gyro_history_[i + 1].stamp : t1;
        const double a = std::max(t0, s.stamp);
        const double b = std::min({t1, next, s.stamp + yaw_fusion_.gyro_max_age});
        if(b <= a){
            continue;
        }
        const bool usable = yaw_fusion_.mode == YawFusionConfig::Mode::Gyro
            || (yaw_fusion_.mode == YawFusionConfig::Mode::GyroOnSlip && s.slip);
        if(usable){
            dtheta += s.wz * (b - a);
            covered += b - a;
        }
    }
    return dtheta + wheel_rate * (dt - covered);
}

void Bridge::emitImuRateReceived(double stamp, double wz){
    if(!std::isfinite(stamp) || !std::isfinite(wz)){
        return;
    }
    std::lock_guard<std::mutex> lock(pose_mutex_);
    if(yaw_fusion_.mode == YawFusionConfig::Mode::Wheel){
        return;
    }
    GyroSample sample;
    sample.stamp = stamp;
    double wheel_rate = 0.0;
    const bool has_wheel = wheelRateLocked(stamp, wheel_rate);
    const bool wheel_straight = has_wheel && std::abs(wheel_rate) < yaw_fusion_.straight_rate;
    if(yaw_fusion_.estimate_bias && wheel_straight
        && std::abs(wz - gyro_bias_ - wheel_rate) < 0.5 * yaw_fusion_.slip_rate){
        const double dt = gyro_history_.empty() ? 0.0 : std::max(0.0, stamp - gyro_history_.back().stamp);
        const double alpha = std::clamp(dt / yaw_fusion_.bias_time_constant, 0.0, 0.05);
        gyro_bias_ += alpha * (wz - wheel_rate - gyro_bias_);
    }
    sample.wz = wz - gyro_bias_;
    sample.slip = wheel_straight && std::abs(sample.wz - wheel_rate) > yaw_fusion_.slip_rate;
    if(sample.slip){
        ++gyro_slip_count_;
        qDebug() << "[GYRO] slip at" << QString::number(stamp, 'f', 3)
                 << "gyro=" << sample.wz * 180.0 / M_PI << "deg/s wheel=" << wheel_rate * 180.0 / M_PI
                 << "deg/s bias=" << gyro_bias_ * 180.0 / M_PI << "deg/s";
    }
    if(!gyro_history_.empty() && stamp < gyro_history_.back().stamp){
        gyro_history_.clear();   // 시각이 거꾸로 가면 (bag을 다시 재생) 새로 시작
    }
    gyro_history_.push_back(sample);
    trimHistoryLocked();
}

bool Bridge::sampleYawLocked(double stamp, double& yaw) const{
    if(imu_history_.empty()){
        return false;
    }

    if(imu_history_.size() == 1 || stamp <= imu_history_.front().first){
        yaw = imu_history_.front().second;
        return true;
    }

    if(stamp >= imu_history_.back().first){
        const auto& last = imu_history_.back();
        if(imu_history_.size() < 2){
            yaw = last.second;
            return true;
        }

        const auto& prev = imu_history_[imu_history_.size() - 2];
        double dt = last.first - prev.first;
        if(dt <= 1e-6){
            yaw = last.second;
            return true;
        }

        double ratio = (stamp - prev.first) / dt;
        yaw = interpolateAngle(prev.second, last.second, ratio);
        return true;
    }

    for(std::size_t i = 1; i < imu_history_.size(); ++i){
        const auto& prev = imu_history_[i - 1];
        const auto& next = imu_history_[i];
        if(stamp > next.first){
            continue;
        }

        double dt = next.first - prev.first;
        if(dt <= 1e-6){
            yaw = next.second;
            return true;
        }

        double ratio = (stamp - prev.first) / dt;
        yaw = interpolateAngle(prev.second, next.second, ratio);
        return true;
    }

    yaw = imu_history_.back().second;
    return true;
}

bool Bridge::samplePoseLocked(double stamp, TimedPose& pose) const{
    if(odom_history_.empty()){
        return false;
    }

    // 기록 범위에서 멀리 벗어난 시각은 외삽하지 않고 실패로 돌린다. 마지막 두 샘플로
    // 무제한 외삽하면 odom이 끊긴 동안의 스캔이 엉뚱한 자세로 펴지고, 시계가 다르면
    // 각도가 수억 rad까지 커진다.
    if(!std::isfinite(stamp)
        || stamp < odom_history_.front().stamp - kMaxPoseExtrapolation
        || stamp > odom_history_.back().stamp + kMaxPoseExtrapolation){
        return false;
    }

    if(odom_history_.size() == 1 || stamp <= odom_history_.front().stamp){
        pose = odom_history_.front();
        return true;
    }

    if(stamp >= odom_history_.back().stamp){
        const auto& last = odom_history_.back();
        if(odom_history_.size() < 2){
            pose = last;
            return true;
        }

        const auto& prev = odom_history_[odom_history_.size() - 2];
        double dt = last.stamp - prev.stamp;
        if(dt <= 1e-6){
            pose = last;
            return true;
        }

        double ratio = (stamp - prev.stamp) / dt;
        pose.stamp = stamp;
        pose.x = prev.x + (last.x - prev.x) * ratio;
        pose.y = prev.y + (last.y - prev.y) * ratio;
        pose.yaw = interpolateAngle(prev.yaw, last.yaw, ratio);
        return true;
    }

    for(std::size_t i = 1; i < odom_history_.size(); ++i){
        const auto& prev = odom_history_[i - 1];
        const auto& next = odom_history_[i];
        if(stamp > next.stamp){
            continue;
        }

        double dt = next.stamp - prev.stamp;
        if(dt <= 1e-6){
            pose = next;
            return true;
        }

        double ratio = (stamp - prev.stamp) / dt;
        pose.stamp = stamp;
        pose.x = prev.x + (next.x - prev.x) * ratio;
        pose.y = prev.y + (next.y - prev.y) * ratio;
        pose.yaw = interpolateAngle(prev.yaw, next.yaw, ratio);
        return true;
    }

    pose = odom_history_.back();
    return true;
}

void Bridge::emitScanDataReceived(const ScanAxis& xs, const ScanAxis& ys, double stamp){
    emit scanDataReceived(xs, ys, stamp);
}

void Bridge::emitPlanDataReceived(const ScanAxis& xs, const ScanAxis& ys){
    emit planDataReceived(xs, ys);
}

void Bridge::emitOdomDataReceived(double stamp, double x, double y, double z, double rx, double ry, double rz, double rw){
    // Standard ROS quaternion-to-euler
    double rad_rz = quaternionToYaw(rx, ry, rz, rw);
    double siny = 2.0 * (rw * ry - rz * rx);
    double rad_ry = std::asin(std::clamp(siny, -1.0, 1.0));
    double sinr_cosp = 2.0 * (rw * rx + ry * rz);
    double cosr_cosp = 1.0 - 2.0 * (rx * rx + ry * ry);
    double rad_rx = std::atan2(sinr_cosp, cosr_cosp);

    double out_x = x;
    double out_y = y;
    double out_yaw = rad_rz;
    {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        TimedPose wheel;
        wheel.stamp = stamp;
        wheel.x = x;
        wheel.y = y;
        wheel.yaw = rad_rz;
        if(!wheel_history_.empty() && stamp < wheel_history_.back().stamp){
            wheel_history_.clear();
            fused_initialized_ = false;
        }
        wheel_history_.push_back(wheel);

        if(yaw_fusion_.mode != YawFusionConfig::Mode::Wheel){
            if(!fused_initialized_){
                fused_ = wheel;
                fused_initialized_ = true;
            }else{
                // 바퀴의 이동량(직전 바퀴 자세 기준)은 그대로 쓰고, yaw 증가만 자이로로 바꿀 수 있다.
                const double c = std::cos(last_wheel_.yaw);
                const double s = std::sin(last_wheel_.yaw);
                const double dxw = x - last_wheel_.x;
                const double dyw = y - last_wheel_.y;
                const double local_dx = c * dxw + s * dyw;
                const double local_dy = -s * dxw + c * dyw;
                const double wheel_dtheta = normalizeAngle(rad_rz - last_wheel_.yaw);
                const double dtheta = integrateYawLocked(last_wheel_.stamp, stamp, wheel_dtheta);
                const double cf = std::cos(fused_.yaw + 0.5 * dtheta);
                const double sf = std::sin(fused_.yaw + 0.5 * dtheta);
                fused_.x += cf * local_dx - sf * local_dy;
                fused_.y += sf * local_dx + cf * local_dy;
                fused_.yaw = normalizeAngle(fused_.yaw + dtheta);
                fused_.stamp = stamp;
            }
            last_wheel_ = wheel;
            out_x = fused_.x;
            out_y = fused_.y;
            out_yaw = fused_.yaw;
        }

        TimedPose pose;
        pose.stamp = stamp;
        pose.x = out_x;
        pose.y = out_y;
        pose.yaw = out_yaw;
        odom_history_.push_back(pose);
        trimHistoryLocked();
    }

    emit odomDataReceived(out_x, out_y, z, rad_rx, rad_ry, out_yaw);
}

void Bridge::emitImuHeadingReceived(double stamp, double rx, double ry, double rz, double rw){
    double yaw = quaternionToYaw(rx, ry, rz, rw);
    {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        imu_history_.push_back({stamp, yaw});
        trimHistoryLocked();
    }
    emit imuHeadingReceived(yaw);
}

ScanExtrinsic Bridge::extrinsicFromTransform(
    double tx, double ty, double qx, double qy, double qz, double qw)
{
    ScanExtrinsic extrinsic;
    const double norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
    if(!std::isfinite(norm) || norm < 1e-9 || !std::isfinite(tx) || !std::isfinite(ty)){
        return extrinsic;  // 잘못된 TF는 항등 변환으로 둔다
    }
    qx /= norm;
    qy /= norm;
    qz /= norm;
    qw /= norm;

    // 쿼터니언 회전 행렬의 왼쪽 위 2x2. laser의 z(높이)는 버리고 평면에 투영한다.
    extrinsic.r00 = 1.0 - 2.0 * (qy * qy + qz * qz);
    extrinsic.r01 = 2.0 * (qx * qy - qz * qw);
    extrinsic.r10 = 2.0 * (qx * qy + qz * qw);
    extrinsic.r11 = 1.0 - 2.0 * (qx * qx + qz * qz);
    extrinsic.tx = tx;
    extrinsic.ty = ty;
    return extrinsic;
}

void Bridge::projectScan(
    const sensor_msgs::msg::LaserScan& scan, const ScanExtrinsic& extrinsic,
    ScanAxis& xs, ScanAxis& ys)
{
    xs.clear();
    ys.clear();
    xs.reserve(scan.ranges.size());
    ys.reserve(scan.ranges.size());

    double angle = scan.angle_min;
    for(const float range : scan.ranges){
        if(std::isfinite(range) && range >= scan.range_min && range <= scan.range_max){
            double x = 0.0;
            double y = 0.0;
            extrinsic.apply(std::cos(angle) * range, std::sin(angle) * range, x, y);
            xs.push_back(x);
            ys.push_back(y);
        }
        angle += scan.angle_increment;
    }
}

double Bridge::scanEndStamp(const sensor_msgs::msg::LaserScan& scan){
    const double beams = scan.ranges.empty() ? 0.0 : static_cast<double>(scan.ranges.size() - 1);
    return stampToSeconds(scan.header.stamp) + static_cast<double>(scan.time_increment) * beams;
}

bool Bridge::sampleOdomPose(double stamp, TimedPose& pose) const{
    std::lock_guard<std::mutex> lock(pose_mutex_);
    return samplePoseLocked(stamp, pose);
}

bool Bridge::deskewScan(const sensor_msgs::msg::LaserScan& scan, ScanAxis& xs, ScanAxis& ys,
                        const ScanExtrinsic& extrinsic){
    xs.clear();
    ys.clear();

    const double start_stamp = stampToSeconds(scan.header.stamp);
    const double time_increment = scan.time_increment;
    const double end_stamp = scanEndStamp(scan);

    TimedPose ref_pose;
    {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        if(!samplePoseLocked(end_stamp, ref_pose)){
            return false;
        }
    }

    xs.reserve(scan.ranges.size());
    ys.reserve(scan.ranges.size());

    double angle = scan.angle_min;
    for(std::size_t i = 0; i < scan.ranges.size(); ++i){
        double range = scan.ranges[i];
        if(std::isfinite(range) && range >= scan.range_min && range <= scan.range_max){
            TimedPose beam_pose;
            bool has_pose = false;
            {
                std::lock_guard<std::mutex> lock(pose_mutex_);
                has_pose = samplePoseLocked(start_stamp + time_increment * static_cast<double>(i), beam_pose);
            }

            // laser 좌표 → robot_frame 좌표. odom 자세는 robot_frame의 자세이므로
            // 장착 위치를 먼저 반영해야 회전 중 deskew와 출력 좌표계가 맞는다.
            double local_x = 0.0;
            double local_y = 0.0;
            extrinsic.apply(std::cos(angle) * range, std::sin(angle) * range, local_x, local_y);

            if(has_pose){
                double world_x = beam_pose.x + std::cos(beam_pose.yaw) * local_x - std::sin(beam_pose.yaw) * local_y;
                double world_y = beam_pose.y + std::sin(beam_pose.yaw) * local_x + std::cos(beam_pose.yaw) * local_y;
                double dx = world_x - ref_pose.x;
                double dy = world_y - ref_pose.y;
                double ref_x = std::cos(ref_pose.yaw) * dx + std::sin(ref_pose.yaw) * dy;
                double ref_y = -std::sin(ref_pose.yaw) * dx + std::cos(ref_pose.yaw) * dy;
                xs.push_back(ref_x);
                ys.push_back(ref_y);
            } else {
                xs.push_back(local_x);
                ys.push_back(local_y);
            }
        }
        angle += scan.angle_increment;
    }

    return true;
}
