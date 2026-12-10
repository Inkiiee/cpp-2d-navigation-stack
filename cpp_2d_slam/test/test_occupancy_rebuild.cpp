#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include "map_backend.h"

namespace{
    using rcl_map_backend::MapBackend;

    constexpr double kResolution = 0.05;

    struct Observation{
        double sensor_x;
        double sensor_y;
        std::vector<double> xs;
        std::vector<double> ys;
    };

    struct Grid{
        std::vector<int8_t> data;
        int width = 0;
        int height = 0;
        double origin_x = 0.0;
        double origin_y = 0.0;

        int8_t at(double x, double y) const{
            // MapBackend::get_map_index와 같은 ceil 셀 인덱스.
            const int gx = static_cast<int>(std::ceil(x / kResolution));
            const int gy = static_cast<int>(std::ceil(y / kResolution));
            const int lx = gx - static_cast<int>(std::lround(origin_x / kResolution));
            const int ly = gy - static_cast<int>(std::lround(origin_y / kResolution));
            if(lx < 0 || lx >= width || ly < 0 || ly >= height){
                return -1;
            }
            return data[static_cast<size_t>(ly) * width + lx];
        }
    };

    Grid gridOf(const MapBackend& map){
        Grid grid;
        map.getOccupancyGridData(grid.data, grid.width, grid.height, grid.origin_x, grid.origin_y);
        return grid;
    }

    // 증분 갱신(서브맵마다 updateOccupancyMap)과 루프 클로저 뒤 재구축(rebuildFromSubmaps)은
    // 같은 서브맵과 포즈를 넣으면 같은 맵을 만들어야 한다.
    TEST(OccupancyRebuild, MatchesIncrementalUpdateForSamePoses){
        // 벽 셀(1.01, 0)을 세 번 관측해 ray 중단 기준에 이르게 한 뒤, 같은 방향으로 벽 너머를
        // 관측한다. 두 경로의 ray 중단 기준이 다르면 벽 셀과 그 너머 셀의 miss가 달라진다.
        const std::vector<Observation> observations{
            {0.0, 0.0, {1.01}, {0.0}},
            {0.0, 0.0, {1.01}, {0.0}},
            {0.0, 0.0, {1.01}, {0.0}},
            {0.0, 0.0, {2.01}, {0.0}},
            {0.0, 0.0, {2.01}, {0.0}},
            {0.0, 0.0, {2.01}, {0.0}},
            {0.3, 0.5, {1.01, 1.51, 0.51}, {0.0, -0.49, 1.21}},
        };

        MapBackend incremental(kResolution);
        std::vector<double> sensor_xs, sensor_ys;
        std::vector<std::vector<double>> point_xs, point_ys;
        for(const auto& observation : observations){
            incremental.updateOccupancyMap(
                observation.sensor_x, observation.sensor_y, observation.xs, observation.ys);
            sensor_xs.push_back(observation.sensor_x);
            sensor_ys.push_back(observation.sensor_y);
            point_xs.push_back(observation.xs);
            point_ys.push_back(observation.ys);
        }

        MapBackend rebuilt(kResolution);
        rebuilt.rebuildFromSubmaps(sensor_xs, sensor_ys, point_xs, point_ys);

        const Grid expected = gridOf(incremental);
        const Grid actual = gridOf(rebuilt);
        ASSERT_GT(expected.width, 0);
        EXPECT_EQ(actual.width, expected.width);
        EXPECT_EQ(actual.height, expected.height);
        EXPECT_DOUBLE_EQ(actual.origin_x, expected.origin_x);
        EXPECT_DOUBLE_EQ(actual.origin_y, expected.origin_y);
        EXPECT_EQ(actual.data, expected.data);

        // 확인된 벽은 그 너머를 본 ray에 깎이지 않는다(ray가 벽에서 멈춘다).
        EXPECT_EQ(expected.at(1.01, 0.0), 100);
        EXPECT_EQ(actual.at(1.01, 0.0), 100);
        // 벽과 센서 사이는 free다.
        EXPECT_EQ(expected.at(0.51, 0.0), 0);
    }
}
