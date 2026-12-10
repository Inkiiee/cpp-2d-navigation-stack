#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include "bridge.h"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace {

// laser 기준 0°, 90°, 180° 방향으로 2 m씩 찍힌 3빔 스캔. 빔 사이 시간 간격은 0이다.
sensor_msgs::msg::LaserScan threeBeamScan(double stamp)
{
    sensor_msgs::msg::LaserScan scan;
    const double sec = std::floor(stamp);
    scan.header.stamp.sec = static_cast<int32_t>(sec);
    scan.header.stamp.nanosec = static_cast<uint32_t>((stamp - sec) * 1e9);
    scan.angle_min = 0.0F;
    scan.angle_increment = static_cast<float>(M_PI / 2.0);
    scan.angle_max = static_cast<float>(M_PI);
    scan.time_increment = 0.0F;
    scan.range_min = 0.1F;
    scan.range_max = 10.0F;
    scan.ranges = {2.0F, 2.0F, 2.0F};
    return scan;
}

void expectPoint(const ScanAxis& xs, const ScanAxis& ys, std::size_t i, double x, double y)
{
    EXPECT_NEAR(xs[i], x, 1e-5) << "point " << i;
    EXPECT_NEAR(ys[i], y, 1e-5) << "point " << i;
}

}  // namespace

TEST(ScanExtrinsic, DefaultIsIdentity)
{
    const ScanExtrinsic extrinsic{};
    double x = 0.0;
    double y = 0.0;
    extrinsic.apply(1.0, 2.0, x, y);
    EXPECT_DOUBLE_EQ(x, 1.0);
    EXPECT_DOUBLE_EQ(y, 2.0);
}

TEST(ScanExtrinsic, FromTransformAppliesOffsetAndYaw)
{
    // base_link 기준 앞으로 0.15 m에 뒤쪽을 보도록(yaw 180°) 단 LiDAR.
    const auto extrinsic = Bridge::extrinsicFromTransform(0.15, 0.0, 0.0, 0.0, 1.0, 0.0);
    double x = 0.0;
    double y = 0.0;

    extrinsic.apply(1.0, 0.0, x, y);  // LiDAR 정면 1 m는 로봇 뒤쪽이다
    EXPECT_NEAR(x, -0.85, 1e-12);
    EXPECT_NEAR(y, 0.0, 1e-12);

    extrinsic.apply(0.0, 1.0, x, y);  // LiDAR 왼쪽은 로봇 오른쪽이다
    EXPECT_NEAR(x, 0.15, 1e-12);
    EXPECT_NEAR(y, -1.0, 1e-12);
}

TEST(ScanExtrinsic, FromTransformHandlesUpsideDownMount)
{
    // roll 180°로 뒤집어 단 LiDAR: 앞뒤는 같고 laser의 +y가 로봇의 −y다.
    const auto extrinsic = Bridge::extrinsicFromTransform(0.0, 0.0, 1.0, 0.0, 0.0, 0.0);
    double x = 0.0;
    double y = 0.0;
    extrinsic.apply(1.0, 0.5, x, y);
    EXPECT_NEAR(x, 1.0, 1e-12);
    EXPECT_NEAR(y, -0.5, 1e-12);
}

TEST(ScanExtrinsic, InvalidTransformFallsBackToIdentity)
{
    const auto extrinsic = Bridge::extrinsicFromTransform(0.1, 0.2, 0.0, 0.0, 0.0, 0.0);
    double x = 0.0;
    double y = 0.0;
    extrinsic.apply(1.0, 2.0, x, y);
    EXPECT_DOUBLE_EQ(x, 1.0);
    EXPECT_DOUBLE_EQ(y, 2.0);
}

TEST(ScanExtrinsic, DeskewAndFallbackOutputRobotFramePoints)
{
    Bridge bridge;
    // 원점에 정지한 로봇 (yaw 0).
    for(int k = 0; k <= 50; ++k){
        bridge.emitOdomDataReceived(k * 0.02, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0);
    }

    // base_link 기준 (0.2, 0.1)에 왼쪽(yaw 90°)을 보도록 단 LiDAR.
    const double half = std::sqrt(0.5);
    const auto extrinsic = Bridge::extrinsicFromTransform(0.2, 0.1, 0.0, 0.0, half, half);
    const auto scan = threeBeamScan(0.5);

    // laser (2,0), (0,2), (−2,0) → 90° 회전 (0,2), (−2,0), (0,−2) → +(0.2, 0.1)
    ScanAxis xs, ys;
    ASSERT_TRUE(bridge.deskewScan(scan, xs, ys, extrinsic));
    ASSERT_EQ(xs.size(), 3U);
    ASSERT_EQ(ys.size(), 3U);
    expectPoint(xs, ys, 0, 0.2, 2.1);
    expectPoint(xs, ys, 1, -1.8, 0.1);
    expectPoint(xs, ys, 2, 0.2, -1.9);

    // odom 자세가 없을 때의 fallback도 같은 robot_frame 좌표를 낸다.
    ScanAxis fallback_xs, fallback_ys;
    Bridge::projectScan(scan, extrinsic, fallback_xs, fallback_ys);
    ASSERT_EQ(fallback_xs.size(), 3U);
    for(std::size_t i = 0; i < 3; ++i){
        expectPoint(fallback_xs, fallback_ys, i, xs[i], ys[i]);
    }
}

TEST(ScanExtrinsic, BodyFilterDropsPointsOnTheRobot)
{
    Bridge bridge;
    for(int k = 0; k <= 50; ++k){
        bridge.emitOdomDataReceived(k * 0.02, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0);
    }

    // 가운데 빔(90°)이 0.15 m에서 로봇 자신을 찍었다. 반경 0.3 m 몸체 필터로 버리고,
    // 뒤의 빔은 각도가 밀리지 않고 그대로 (−2, 0)에 남아야 한다.
    auto scan = threeBeamScan(0.5);
    scan.ranges = {2.0F, 0.15F, 2.0F};
    const ScanExtrinsic identity{};
    const double body_radius = 0.3;

    ScanAxis xs, ys;
    ASSERT_TRUE(bridge.deskewScan(scan, xs, ys, identity, body_radius));
    ASSERT_EQ(xs.size(), 2U);
    expectPoint(xs, ys, 0, 2.0, 0.0);
    expectPoint(xs, ys, 1, -2.0, 0.0);

    ScanAxis fallback_xs, fallback_ys;
    Bridge::projectScan(scan, identity, fallback_xs, fallback_ys, body_radius);
    ASSERT_EQ(fallback_xs.size(), 2U);
    expectPoint(fallback_xs, fallback_ys, 0, 2.0, 0.0);
    expectPoint(fallback_xs, fallback_ys, 1, -2.0, 0.0);

    // 반경 0이면 끈다.
    ASSERT_TRUE(bridge.deskewScan(scan, xs, ys, identity, 0.0));
    EXPECT_EQ(xs.size(), 3U);
    EXPECT_FALSE(Bridge::insideBody(0.1, 0.0, 0.0));
    EXPECT_TRUE(Bridge::insideBody(0.1, 0.0, 0.3));
}
