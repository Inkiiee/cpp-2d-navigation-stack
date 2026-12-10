#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

#include "map_backend.h"
#include "scan_match_backend.h"

namespace{
    using rcl_map_backend::MapBackend;
    using rcl_scan_match_backend::ScanMatchBackend;
    using rcl_slam_basic_type::RobotBasePose;

    constexpr double kResolution = 0.05;

    // 타일(32셀 = 1.6 m) 경계와 음수 좌표를 넘나드는 점들.
    void makePoints(std::vector<double>& xs, std::vector<double>& ys){
        for(int i = -60; i <= 60; i += 3){
            for(int j = -60; j <= 60; j += 4){
                xs.push_back(i * 0.07 + 0.003);
                ys.push_back(j * 0.06 - 0.002);
            }
        }
    }

    std::vector<std::pair<double, double>> sortedPairs(const std::vector<double>& xs, const std::vector<double>& ys){
        std::vector<std::pair<double, double>> pairs;
        for(std::size_t i = 0; i < xs.size(); ++i){
            pairs.emplace_back(xs[i], ys[i]);
        }
        std::sort(pairs.begin(), pairs.end());
        return pairs;
    }

    TEST(MapTiles, AdjacentQueryMatchesFullScan){
        std::vector<double> xs, ys;
        makePoints(xs, ys);
        MapBackend map(kResolution);
        map.addPos(xs, ys);

        std::vector<double> all_x, all_y;
        map.getPos(all_x, all_y);
        const RobotBasePose pose{0.3, -0.7, 0.0};
        const double radius = 2.0;
        std::vector<double> expected_x, expected_y;
        for(std::size_t i = 0; i < all_x.size(); ++i){
            const double dx = all_x[i] - pose.tx;
            const double dy = all_y[i] - pose.ty;
            if(dx * dx + dy * dy <= radius * radius){
                expected_x.push_back(all_x[i]);
                expected_y.push_back(all_y[i]);
            }
        }

        // 반경에 걸친 타일만 보지만 결과는 맵 전체를 훑은 것과 같아야 한다.
        std::vector<double> near_x, near_y;
        map.getAdjacentPos(pose, near_x, near_y, radius);
        ASSERT_FALSE(expected_x.empty());
        EXPECT_LT(expected_x.size(), all_x.size());
        EXPECT_EQ(sortedPairs(near_x, near_y), sortedPairs(expected_x, expected_y));

        // 반경이 아주 크거나 무한이면 있는 타일만 돌아 전체를 돌려준다.
        map.getAdjacentPos(pose, near_x, near_y, 1e7);
        EXPECT_EQ(near_x.size(), all_x.size());
        map.getAdjacentPos(pose, near_x, near_y, std::numeric_limits<double>::infinity());
        EXPECT_EQ(near_x.size(), all_x.size());

        // 포즈가 유한하지 않으면 아무것도 돌려주지 않는다.
        map.getAdjacentPos(RobotBasePose{std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}, near_x, near_y, radius);
        EXPECT_TRUE(near_x.empty());
    }

    TEST(MapTiles, DownsampledQueryKeepsOnePointPerCoarseCell){
        std::vector<double> xs, ys;
        makePoints(xs, ys);
        MapBackend map(kResolution);
        map.addPos(xs, ys);

        const RobotBasePose pose{-0.4, 0.2, 0.0};
        const double radius = 2.5;
        const double coarse = 0.2;
        std::vector<double> near_x, near_y, sampled_x, sampled_y;
        map.getAdjacentPos(pose, near_x, near_y, radius);
        map.getAdjacentPosDownsampled(pose, sampled_x, sampled_y, radius, coarse);

        // 구현과 같은 식(x * (1 / coarse))으로 굵은 격자를 정한다. x / coarse는 경계에서 반올림이 다를 수 있다.
        const double inverse = 1.0 / coarse;
        const auto coarseCells = [inverse](const std::vector<double>& cx, const std::vector<double>& cy){
            std::vector<std::pair<int, int>> cells;
            for(std::size_t i = 0; i < cx.size(); ++i){
                cells.emplace_back(
                    static_cast<int>(std::floor(cx[i] * inverse)),
                    static_cast<int>(std::floor(cy[i] * inverse)));
            }
            std::sort(cells.begin(), cells.end());
            return cells;
        };
        auto near_cells = coarseCells(near_x, near_y);
        near_cells.erase(std::unique(near_cells.begin(), near_cells.end()), near_cells.end());
        const auto sampled_cells = coarseCells(sampled_x, sampled_y);

        // 굵은 격자마다 정확히 한 점, 그리고 반경 안의 굵은 격자는 모두 대표된다.
        EXPECT_EQ(sampled_cells, near_cells);
        const auto near_pairs = sortedPairs(near_x, near_y);
        for(std::size_t i = 0; i < sampled_x.size(); ++i){
            EXPECT_TRUE(std::binary_search(
                near_pairs.begin(), near_pairs.end(), std::make_pair(sampled_x[i], sampled_y[i])));
        }
    }

    TEST(MapTiles, OutputOrderDoesNotDependOnInsertionOrder){
        std::vector<double> xs, ys;
        makePoints(xs, ys);
        std::vector<double> reversed_x(xs.rbegin(), xs.rend());
        std::vector<double> reversed_y(ys.rbegin(), ys.rend());

        MapBackend forward(kResolution), backward(kResolution);
        forward.addPos(xs, ys);
        backward.addPos(reversed_x, reversed_y);

        std::vector<double> fx, fy, bx, by;
        forward.getPos(fx, fy);
        backward.getPos(bx, by);
        EXPECT_EQ(fx, bx);
        EXPECT_EQ(fy, by);
        EXPECT_EQ(forward.cellCount(), fx.size());
    }

    TEST(MapTiles, RevisionChangesOnlyWhenContentChanges){
        MapBackend map(kResolution), other(kResolution);
        const auto initial = map.revision();
        EXPECT_NE(initial, other.revision());

        std::vector<double> xs, ys;
        map.getPos(xs, ys);
        EXPECT_EQ(map.revision(), initial);

        map.addPos({1.0}, {1.0});
        const auto after_add = map.revision();
        EXPECT_NE(after_add, initial);

        // 맞바꾼 뒤에는 양쪽 모두 이전에 없던 값을 받는다(캐시가 옛 내용을 쓰지 않게).
        const auto other_before = other.revision();
        map.swapMapData(other);
        EXPECT_NE(map.revision(), after_add);
        EXPECT_NE(map.revision(), other_before);
        EXPECT_NE(other.revision(), after_add);
        EXPECT_NE(other.revision(), other_before);
        EXPECT_EQ(map.cellCount(), 0U);
        EXPECT_EQ(other.cellCount(), 1U);

        const auto before_clear = other.revision();
        other.clearMap();
        EXPECT_NE(other.revision(), before_clear);
        EXPECT_EQ(other.cellCount(), 0U);
    }

    TEST(ScanDownsample, AveragesPointsInSameVoxel){
        const ScanAxis xs{0.001, 0.009, 0.051, -0.004, std::numeric_limits<double>::quiet_NaN()};
        const ScanAxis ys{0.002, 0.004, 0.0, 0.0, 0.0};
        ScanAxis out_x, out_y;
        ScanMatchBackend::downsampleScan(xs, ys, 0.025, out_x, out_y);

        // 같은 2.5 cm 격자의 앞 두 점은 평균 하나로, 나머지는 첫 등장 순서대로, NaN은 뺀다.
        ASSERT_EQ(out_x.size(), 3U);
        ASSERT_EQ(out_y.size(), 3U);
        EXPECT_NEAR(out_x[0], 0.005, 1e-12);
        EXPECT_NEAR(out_y[0], 0.003, 1e-12);
        EXPECT_DOUBLE_EQ(out_x[1], 0.051);
        EXPECT_DOUBLE_EQ(out_x[2], -0.004);
    }

    TEST(ScanDownsample, NonPositiveVoxelKeepsScan){
        const ScanAxis xs{0.001, 0.009, 0.051};
        const ScanAxis ys{0.002, 0.004, 0.0};
        ScanAxis out_x, out_y;
        ScanMatchBackend::downsampleScan(xs, ys, 0.0, out_x, out_y);
        EXPECT_EQ(out_x, xs);
        EXPECT_EQ(out_y, ys);
    }
}
