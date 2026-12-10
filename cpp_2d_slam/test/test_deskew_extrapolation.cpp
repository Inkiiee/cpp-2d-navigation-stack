#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>

#include "bridge.h"
#include "slam_basic.h"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace {

constexpr std::size_t kBeams = 90;
constexpr double kScanDuration = 0.1;

sensor_msgs::msg::LaserScan makeScan(double start_stamp)
{
    sensor_msgs::msg::LaserScan scan;
    const double sec = std::floor(start_stamp);
    scan.header.stamp.sec = static_cast<int32_t>(sec);
    scan.header.stamp.nanosec = static_cast<uint32_t>((start_stamp - sec) * 1e9);
    scan.angle_min = static_cast<float>(-M_PI / 2.0);
    scan.angle_increment = static_cast<float>(M_PI / static_cast<double>(kBeams));
    scan.angle_max = scan.angle_min + scan.angle_increment * static_cast<float>(kBeams - 1);
    scan.time_increment = static_cast<float>(kScanDuration / static_cast<double>(kBeams));
    scan.range_min = 0.1F;
    scan.range_max = 10.0F;
    scan.ranges.assign(kBeams, 2.0F);
    return scan;
}

// [t_begin, t_end] 동안 0.2 m/s 직진 + 0.1 rad/s 회전하는 odom을 50 Hz로 넣는다.
void feedOdom(Bridge& bridge, double t_begin, double t_end)
{
    for(int k = 0; t_begin + k * 0.02 <= t_end + 1e-9; ++k){
        const double t = t_begin + k * 0.02;
        const double yaw = 0.1 * t;
        bridge.emitOdomDataReceived(
            t, 0.2 * t, 0.0, 0.0, 0.0, 0.0, std::sin(yaw / 2.0), std::cos(yaw / 2.0));
    }
}

}  // namespace

TEST(DeskewExtrapolation, DeskewsScanEndingShortlyAfterLatestOdom)
{
    Bridge bridge;
    feedOdom(bridge, 0.0, 1.0);

    // 스캔 종료 ≈ 1.05 s: 마지막 odom(1.0 s)보다 0.05 s 늦어 외삽 허용 범위 안이다.
    ScanAxis xs, ys;
    ASSERT_TRUE(bridge.deskewScan(makeScan(0.95), xs, ys));
    ASSERT_EQ(xs.size(), kBeams);
    ASSERT_EQ(ys.size(), kBeams);
    for(std::size_t i = 0; i < kBeams; ++i){
        EXPECT_TRUE(std::isfinite(xs[i]));
        EXPECT_TRUE(std::isfinite(ys[i]));
        // 스캔 한 장 동안의 이동은 수 cm이므로 펴진 점도 거리 2 m 근처에 있어야 한다.
        EXPECT_NEAR(std::hypot(xs[i], ys[i]), 2.0, 0.05);
    }
}

TEST(DeskewExtrapolation, RejectsScanFarAfterLatestOdom)
{
    Bridge bridge;
    feedOdom(bridge, 0.0, 1.0);

    // odom이 1.0 s에서 끊긴 뒤 0.6 s 지난 스캔: 마지막 두 샘플로 외삽하지 않는다.
    ScanAxis xs, ys;
    EXPECT_FALSE(bridge.deskewScan(makeScan(1.5), xs, ys));
}

TEST(DeskewExtrapolation, RejectsScanOnDifferentClock)
{
    Bridge bridge;
    feedOdom(bridge, 0.0, 1.0);

    // odom은 시뮬레이션 시각(약 1 s), 스캔은 벽시계 시각(약 1.7e9 s).
    // 예전 구현은 약 1.7e9 s를 외삽하고 각도 정규화 루프를 빔마다 수천만 번 돌았다.
    ScanAxis xs, ys;
    EXPECT_FALSE(bridge.deskewScan(makeScan(1.7e9), xs, ys));
}

TEST(DeskewExtrapolation, RejectsScanFarBeforeOdomHistory)
{
    Bridge bridge;
    feedOdom(bridge, 10.0, 11.0);

    ScanAxis xs, ys;
    EXPECT_FALSE(bridge.deskewScan(makeScan(5.0), xs, ys));
}

TEST(AngleNormalization, HandlesLargeAndNonFiniteInput)
{
    using rcl_slam_basic_transform::normalizeAngle;

    // 2π씩 빼는 while 루프 구현은 이 입력에서 약 1.6e11번 돈다.
    const double large = normalizeAngle(1e12);
    EXPECT_TRUE(std::isfinite(large));
    EXPECT_LE(std::abs(large), M_PI);

    EXPECT_DOUBLE_EQ(normalizeAngle(0.25), 0.25);
    EXPECT_NEAR(normalizeAngle(1.5 * M_PI), -0.5 * M_PI, 1e-12);
    EXPECT_NEAR(normalizeAngle(-1.5 * M_PI), 0.5 * M_PI, 1e-12);
    EXPECT_NEAR(std::abs(normalizeAngle(M_PI)), M_PI, 1e-12);

    // NaN/inf는 끝나지 않는 루프 대신 그대로 돌아와 호출부의 isfinite 검사에 걸린다.
    EXPECT_FALSE(std::isfinite(normalizeAngle(std::numeric_limits<double>::infinity())));
    EXPECT_FALSE(std::isfinite(normalizeAngle(-std::numeric_limits<double>::infinity())));
    EXPECT_TRUE(std::isnan(normalizeAngle(std::numeric_limits<double>::quiet_NaN())));
}
