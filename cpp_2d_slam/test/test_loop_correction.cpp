#include <gtest/gtest.h>

#include <vector>

#include <Eigen/Dense>

#include "bridge.h"
#include "scan_match_backend.h"

TEST(LoopCorrection, ClearsLocalMapAndHoldsWorldMapUntilRebuilt)
{
    Bridge bridge;
    rcl_scan_match_backend::ScanMatchBackend backend(&bridge);

    // 보정 전 좌표계에서 쌓인 local_map 점.
    backend.getLocalMap()->addPos({1.0, 1.1, 1.2}, {0.0, 0.0, 0.0});
    std::vector<double> xs, ys;
    backend.getLocalMap()->getPos(xs, ys);
    ASSERT_FALSE(xs.empty());
    EXPECT_EQ(backend.requestedWorldMapRebuild(), backend.completedWorldMapRebuild());

    backend.poseOptimized(0, Eigen::Matrix3d::Identity());

    // 보정 전/후 좌표계가 다음 서브맵에 섞이지 않도록 local_map을 비운다.
    backend.getLocalMap()->getPos(xs, ys);
    EXPECT_TRUE(xs.empty());

    // 재구축이 끝날 때까지 world_map은 보정 전 좌표계로 남아 있다.
    EXPECT_EQ(backend.requestedWorldMapRebuild(), 1U);
    EXPECT_EQ(backend.completedWorldMapRebuild(), 0U);

    backend.completeWorldMapRebuild(1);
    EXPECT_EQ(backend.completedWorldMapRebuild(), 1U);
}

TEST(LoopCorrection, LateOlderRebuildDoesNotOverwriteNewerOne)
{
    Bridge bridge;
    rcl_scan_match_backend::ScanMatchBackend backend(&bridge);

    backend.poseOptimized(0, Eigen::Matrix3d::Identity());
    backend.poseOptimized(0, Eigen::Matrix3d::Identity());
    EXPECT_EQ(backend.requestedWorldMapRebuild(), 2U);

    backend.completeWorldMapRebuild(2);
    backend.completeWorldMapRebuild(1);
    EXPECT_EQ(backend.completedWorldMapRebuild(), 2U);
}
