#include <gtest/gtest.h>

#include "my_pose_graph.h"

#include <cmath>
#include <limits>

namespace{
    using rcl_pose_graph::PoseGraph;
    using rcl_pose_graph_type::Edge;
    using rcl_pose_graph_type::Node;
    using rcl_pose_graph_type::OptimizationAnchor;

    TEST(PoseGraphTest, RejectsNonFinitePoses){
        PoseGraph graph;
        graph.addPose(0.0, 0.0, 0.0);
        graph.addPose(std::numeric_limits<double>::quiet_NaN(), 1.0, 0.0);

        EXPECT_EQ(graph.getPoseCount(), 1U);

        graph.setPose(0, Node{std::numeric_limits<double>::infinity(), 0.0, 0.0});
        const auto pose = graph.getPose(0);
        EXPECT_DOUBLE_EQ(pose.tx, 0.0);
        EXPECT_DOUBLE_EQ(pose.ty, 0.0);
        EXPECT_DOUBLE_EQ(pose.theta, 0.0);
    }

    TEST(PoseGraphTest, RejectsInvalidEdgesBeforeOptimization){
        PoseGraph graph;
        graph.addPose(0.0, 0.0, 0.0);
        graph.addPose(1.0, 0.0, 0.0);

        Edge out_of_range(0, 4, 1.0, 1.0, 1.0, true);
        out_of_range.set_relative_pose(Node{1.0, 0.0, 0.0});
        graph.addEdge(out_of_range);

        EXPECT_FALSE(graph.loopOptimize());
        EXPECT_FALSE(graph.errorCompute(out_of_range).allFinite());

        const auto poses = graph.getPoseSnapshot();
        ASSERT_EQ(poses.size(), 2U);
        EXPECT_TRUE(std::isfinite(poses[0].tx));
        EXPECT_TRUE(std::isfinite(poses[1].tx));
    }

    TEST(PoseGraphTest, OptimizesFiniteConstraintAndKeepsAnchorFixed){
        PoseGraph graph;
        graph.addPose(0.0, 0.0, 0.0);
        graph.addPose(2.0, 0.0, 0.0);

        Edge edge(0, 1, 100.0, 100.0, 100.0, true);
        edge.set_relative_pose(Node{1.0, 0.0, 0.0});
        graph.addEdge(edge);

        ASSERT_TRUE(graph.loopOptimize(20, 1e-8));
        const auto poses = graph.getPoseSnapshot();
        ASSERT_EQ(poses.size(), 2U);
        EXPECT_NEAR(poses[0].tx, 0.0, 1e-4);
        EXPECT_NEAR(poses[0].ty, 0.0, 1e-4);
        EXPECT_NEAR(poses[1].tx, 1.0, 1e-3);
        EXPECT_TRUE(std::isfinite(poses[1].ty));
        EXPECT_TRUE(std::isfinite(poses[1].theta));
    }

    TEST(PoseGraphTest, PreservesPosesWhenParametersAreInvalid){
        PoseGraph graph;
        graph.addPose(0.0, 0.0, 0.0);
        graph.addPose(1.0, 0.0, 0.0);
        graph.addEdge(0, 1, 1.0, 1.0, 1.0);
        const auto before = graph.getPoseSnapshot();

        EXPECT_FALSE(graph.loopOptimize(0, 1e-6));
        EXPECT_FALSE(graph.loopOptimize(20, std::numeric_limits<double>::quiet_NaN()));

        const auto after = graph.getPoseSnapshot();
        ASSERT_EQ(after.size(), before.size());
        for(std::size_t i = 0; i < before.size(); ++i){
            EXPECT_DOUBLE_EQ(after[i].tx, before[i].tx);
            EXPECT_DOUBLE_EQ(after[i].ty, before[i].ty);
            EXPECT_DOUBLE_EQ(after[i].theta, before[i].theta);
        }
    }

    TEST(PoseGraphTest, RobustLoopDoesNotOverwhelmOdometryChain){
        PoseGraph graph;
        graph.addPose(0.0, 0.0, 0.0);
        graph.addPose(1.0, 0.0, 0.0);
        graph.addPose(2.0, 0.0, 0.0);

        Edge odom_01(0, 1, 25.0, 25.0, 50.0, false);
        odom_01.set_relative_pose(Node{1.0, 0.0, 0.0});
        graph.addEdge(odom_01);
        Edge odom_12(1, 2, 25.0, 25.0, 50.0, false);
        odom_12.set_relative_pose(Node{1.0, 0.0, 0.0});
        graph.addEdge(odom_12);

        Edge false_loop(0, 2, 30.0, 30.0, 60.0, true);
        false_loop.set_relative_pose(Node{20.0, 0.0, 0.0});
        graph.addEdge(false_loop);

        ASSERT_TRUE(graph.loopOptimize(20, 1e-8));
        const auto poses = graph.getPoseSnapshot();
        ASSERT_EQ(poses.size(), 3U);
        EXPECT_LT(poses[2].tx, 5.0);
        EXPECT_GT(poses[2].tx, 1.5);
    }

    TEST(PoseGraphTest, ReportsLastOptimizedNodeAsAnchor){
        PoseGraph graph;
        graph.addPose(0.0, 0.0, 0.0);
        graph.addPose(1.0, 0.0, 0.0);
        graph.addPose(2.0, 0.0, 0.0);

        Edge odom_01(0, 1, 25.0, 25.0, 50.0, false);
        odom_01.set_relative_pose(Node{1.0, 0.0, 0.0});
        graph.addEdge(odom_01);
        Edge odom_12(1, 2, 25.0, 25.0, 50.0, false);
        odom_12.set_relative_pose(Node{1.0, 0.0, 0.0});
        graph.addEdge(odom_12);
        Edge loop(0, 2, 100.0, 100.0, 100.0, true);
        loop.set_relative_pose(Node{1.8, 0.0, 0.0});
        graph.addEdge(loop);

        OptimizationAnchor anchor;
        ASSERT_TRUE(graph.loopOptimize(20, 1e-8, &anchor));

        // anchor는 이번 최적화에 들어간 마지막 노드와 그 노드의 최적화 전/후 포즈다.
        // backend는 이 before→after 변환을 anchor 뒤에 추가된 노드와 현재 포즈에만 적용한다.
        ASSERT_EQ(anchor.index, 2);
        EXPECT_DOUBLE_EQ(anchor.before.tx, 2.0);
        EXPECT_DOUBLE_EQ(anchor.before.ty, 0.0);
        const auto optimized = graph.getPose(2);
        EXPECT_DOUBLE_EQ(anchor.after.tx, optimized.tx);
        EXPECT_DOUBLE_EQ(anchor.after.ty, optimized.ty);
        EXPECT_DOUBLE_EQ(anchor.after.theta, optimized.theta);
        EXPECT_LT(anchor.after.tx, 2.0 - 1e-3);
    }

    TEST(PoseGraphTest, AnchorIsClearedWhenOptimizationFails){
        PoseGraph graph;
        graph.addPose(0.0, 0.0, 0.0);
        graph.addPose(1.0, 0.0, 0.0);
        graph.addEdge(0, 1, 1.0, 1.0, 1.0, false);

        OptimizationAnchor anchor;
        anchor.index = 7;
        EXPECT_FALSE(graph.loopOptimize(0, 1e-6, &anchor));
        EXPECT_EQ(anchor.index, -1);
    }
}
