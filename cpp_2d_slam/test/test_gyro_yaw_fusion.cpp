#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "bridge.h"

namespace {

constexpr double kDeg = M_PI / 180.0;

struct Event{
    double t;
    bool imu;
    double value;   // imu: wz rad/s, odom: wheel yaw rate rad/s
};

// 바퀴 오도메트리(50 Hz)와 자이로 샘플을 시각 순서로 넣고, 마지막으로 내보낸 yaw를 돌려준다.
double run(Bridge::YawFusionConfig::Mode mode, const std::vector<std::pair<double, double>>& wheel_rate_segments,
           const std::vector<std::pair<double, double>>& gyro, double t_end, double max_age = 0.7)
{
    Bridge bridge;
    Bridge::YawFusionConfig config;
    config.mode = mode;
    config.gyro_max_age = max_age;
    config.estimate_bias = false;
    bridge.setYawFusion(config);

    double last_yaw = 0.0;
    QObject::connect(&bridge, &Bridge::odomDataReceived,
                     [&last_yaw](double, double, double, double, double, double yaw){ last_yaw = yaw; });

    auto wheel_rate_at = [&](double t){
        double rate = 0.0;
        for(const auto& seg : wheel_rate_segments){
            if(t >= seg.first){
                rate = seg.second;
            }
        }
        return rate;
    };

    std::size_t gi = 0;
    double x = 0.0, y = 0.0, yaw = 0.0;
    const double dt = 0.02;
    for(int k = 0; k * dt <= t_end + 1e-9; ++k){
        const double t = k * dt;
        while(gi < gyro.size() && gyro[gi].first <= t){
            bridge.emitImuRateReceived(gyro[gi].first, gyro[gi].second);
            ++gi;
        }
        if(k > 0){
            const double w = wheel_rate_at(t - dt);
            const double v = std::abs(w) > 0.0 ? 0.0 : 0.15;   // 회전 중에는 제자리
            x += v * dt * std::cos(yaw);
            y += v * dt * std::sin(yaw);
            yaw += w * dt;
        }
        bridge.emitOdomDataReceived(t, x, y, 0.0, 0.0, 0.0, std::sin(yaw / 2.0), std::cos(yaw / 2.0));
    }
    return last_yaw;
}

}  // namespace

TEST(GyroYawFusion, WheelModeIgnoresGyro)
{
    const double yaw = run(Bridge::YawFusionConfig::Mode::Wheel, {{0.0, 0.0}},
                           {{0.0, 0.0}, {0.66, 0.0}, {1.0, -8.0 * kDeg}, {1.66, 0.0}}, 2.0);
    EXPECT_NEAR(yaw, 0.0, 1e-6);
}

TEST(GyroYawFusion, SlipWhileDrivingStraightUsesGyro)
{
    // 바퀴는 직진인데 1.0 s 샘플에서 자이로가 −8 deg/s → 다음 샘플(1.66 s)까지 0.66 s 동안 자이로를 쓴다.
    const double yaw = run(Bridge::YawFusionConfig::Mode::GyroOnSlip, {{0.0, 0.0}},
                           {{0.0, 0.0}, {0.66, 0.0}, {1.0, -8.0 * kDeg}, {1.66, 0.0}}, 2.0);
    EXPECT_NEAR(yaw / kDeg, -8.0 * 0.66, 0.1);
}

TEST(GyroYawFusion, SpinIsNotTreatedAsSlip)
{
    // 바퀴와 자이로가 함께 20 deg/s로 돌다가 1.0 s에 멈춘다. 회전 중 샘플(0.9 s)이 멈춘 뒤에도 남아 있지만
    // 받을 때 바퀴가 돌고 있었으므로 미끄러짐이 아니다 → 바퀴 yaw 20°.
    const double yaw = run(Bridge::YawFusionConfig::Mode::GyroOnSlip, {{0.0, 20.0 * kDeg}, {1.0, 0.0}},
                           {{0.3, 20.0 * kDeg}, {0.6, 20.0 * kDeg}, {0.9, 20.0 * kDeg}}, 1.5);
    EXPECT_NEAR(yaw / kDeg, 20.0, 0.1);
}

TEST(GyroYawFusion, GyroModeFollowsGyroWhileFresh)
{
    // 바퀴는 10 deg/s, 자이로는 11 deg/s. 자이로 샘플이 0.1 s마다 있으면 yaw는 자이로를 따른다.
    std::vector<std::pair<double, double>> gyro;
    for(int i = 0; i <= 10; ++i){
        gyro.push_back({0.1 * i, 11.0 * kDeg});
    }
    const double yaw = run(Bridge::YawFusionConfig::Mode::Gyro, {{0.0, 10.0 * kDeg}}, gyro, 1.0, 0.2);
    EXPECT_NEAR(yaw / kDeg, 11.0, 0.15);
}

TEST(GyroYawFusion, StaleGyroFallsBackToWheel)
{
    // 자이로 샘플이 0 s 하나뿐이면 max_age(0.2 s) 뒤로는 바퀴 회전율(10 deg/s)을 쓴다.
    const double yaw = run(Bridge::YawFusionConfig::Mode::Gyro, {{0.0, 10.0 * kDeg}}, {{0.0, 11.0 * kDeg}}, 1.0, 0.2);
    EXPECT_NEAR(yaw / kDeg, 11.0 * 0.2 + 10.0 * 0.8, 0.15);
}
