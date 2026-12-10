#include <gtest/gtest.h>

#include <cmath>

#include "bridge.h"
#include "scan_match_backend.h"
#include "slam_basic.h"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace{
    using rcl_scan_match_backend::ScanMatchBackend;
    using rcl_slam_basic_type::RobotBasePose;

    RobotBasePose compose(const RobotBasePose& a, const RobotBasePose& b){
        const double c = std::cos(a.theta);
        const double s = std::sin(a.theta);
        return RobotBasePose(
            a.tx + c * b.tx - s * b.ty,
            a.ty + s * b.tx + c * b.ty,
            std::remainder(a.theta + b.theta, 2.0 * M_PI));
    }

    void expectPoseNear(const RobotBasePose& actual, const RobotBasePose& expected){
        EXPECT_NEAR(actual.tx, expected.tx, 1e-9);
        EXPECT_NEAR(actual.ty, expected.ty, 1e-9);
        EXPECT_NEAR(std::remainder(actual.theta - expected.theta, 2.0 * M_PI), 0.0, 1e-9);
    }

    TEST(ScanTimeAlignment, PoseAtOdomMovesAlongMapHeading){
        // odom에서 0.5 m 직진했으면 map 포즈도 map에서의 진행 방향(90°)으로 0.5 m 간다.
        const RobotBasePose aligned = ScanMatchBackend::poseAtOdom(
            RobotBasePose{1.0, 2.0, M_PI / 2.0},
            RobotBasePose{0.0, 0.0, 0.0},
            RobotBasePose{0.5, 0.0, 0.0});
        expectPoseNear(aligned, RobotBasePose{1.0, 2.5, M_PI / 2.0});
    }

    TEST(ScanTimeAlignment, PoseAtOdomKeepsMapToOdomTransform){
        const RobotBasePose map_pose{1.0, 2.0, 1.2};
        const RobotBasePose odom_pose{0.3, -0.2, 0.4};
        const RobotBasePose target_odom{0.5, 0.1, 0.9};

        const RobotBasePose aligned = ScanMatchBackend::poseAtOdom(map_pose, odom_pose, target_odom);

        // map→odom(T = map ∘ odom⁻¹)은 그대로여야 한다.
        const RobotBasePose before = compose(map_pose, rcl_slam_basic_transform::inversePose(odom_pose));
        const RobotBasePose after = compose(aligned, rcl_slam_basic_transform::inversePose(target_odom));
        expectPoseNear(after, before);
    }

    TEST(ScanTimeAlignment, LaterOdomUpdatesTelescopeAfterRewind){
        // 스캔 시각으로 되돌린 뒤 그보다 늦게 처리되는 옛 odom과 최신 odom이 차례로 와도
        // (odomUpdate는 차이만 더한다) 결국 최신 odom 기준 포즈로 돌아온다.
        const RobotBasePose map_pose{1.0, 2.0, 0.3};
        const RobotBasePose latest_odom{0.6, 0.2, 0.25};
        const RobotBasePose scan_odom{0.4, 0.1, 0.15};
        const RobotBasePose late_old_odom{0.5, 0.15, 0.2};
        const RobotBasePose newest_odom{0.8, 0.3, 0.35};

        const RobotBasePose rewound = ScanMatchBackend::poseAtOdom(map_pose, latest_odom, scan_odom);
        const RobotBasePose after_old = ScanMatchBackend::poseAtOdom(rewound, scan_odom, late_old_odom);
        const RobotBasePose after_new = ScanMatchBackend::poseAtOdom(after_old, late_old_odom, newest_odom);

        expectPoseNear(after_new, ScanMatchBackend::poseAtOdom(map_pose, latest_odom, newest_odom));
    }

    TEST(ScanTimeAlignment, BridgeGivesScanEndStampAndOdomAtThatTime){
        sensor_msgs::msg::LaserScan scan;
        scan.header.stamp.sec = 10;
        scan.header.stamp.nanosec = 0;
        scan.time_increment = 0.001F;
        scan.ranges.assign(101, 1.0F);
        EXPECT_NEAR(Bridge::scanEndStamp(scan), 10.1, 1e-6);

        Bridge bridge;
        bridge.emitOdomDataReceived(10.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0);
        bridge.emitOdomDataReceived(10.2, 0.2, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0);

        Bridge::TimedPose pose;
        ASSERT_TRUE(bridge.sampleOdomPose(10.1, pose));
        EXPECT_NEAR(pose.x, 0.1, 1e-9);
        EXPECT_NEAR(pose.y, 0.0, 1e-9);

        // 기록 범위에서 kMaxPoseExtrapolation보다 먼 시각은 외삽하지 않는다(정렬 없이 예전 방식으로 예측).
        EXPECT_FALSE(bridge.sampleOdomPose(10.2 + Bridge::kMaxPoseExtrapolation + 0.1, pose));
    }
}
