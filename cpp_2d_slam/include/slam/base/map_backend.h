#ifndef __RCL_MAP_BACKEND_EXECUTER_H__
#define __RCL_MAP_BACKEND_EXECUTER_H__

#include <array>
#include <cstdint>
#include <unordered_set>
#include <unordered_map>
#include <utility>
#include <vector>
#include <Eigen/Dense>

#include "slam_basic.h"

namespace rcl_map_backend_type{
    using PairHash = rcl_slam_basic_type::PairHash;

    struct sub_map{
        std::vector<double> x, y;
        double sensor_x = 0, sensor_y = 0; // 서브맵 생성 시 센서 위치
    };
    using weight_map_index_type = std::pair<int, int>;
}

namespace rcl_map_backend{
    using namespace rcl_map_backend_type;
    using rcl_slam_basic_type::RobotBasePose;

    class MapBackend{
    private:
        // 점유 셀 판정 기준. 스캔 매칭 레퍼런스(getPos/getAdjacentPos*의 static_only)와
        // ROS로 나가는 /map(getOccupancyGridData)이 반드시 같은 기준을 쓰도록
        // 여기서 한 번만 정의한다. 두 기준이 다르면 SLAM이 벽으로 쓰는 셀을
        // 전역 플래너는 자유 공간으로 보게 된다.
        static constexpr int kMinObservationCount = 3;
        static constexpr double kOccupiedRatioThreshold = 0.7;
        // 셀별 hit/miss 누적 상한. 상한이 있어야 최근 관측이 비중을 갖는다.
        static constexpr int kMaxHitCount = 20;
        static constexpr int kMaxMissCount = 20;
        // free ray는 hit가 이 수 이상인 셀에서 멈춘다(벽 뒤에 miss를 찍지 않고, 비스듬히
        // 스치는 ray가 벽을 깎지 않게). 증분 갱신(updateOccupancyMap)과 루프 클로저 뒤
        // 재구축(rebuildFromSubmaps)이 같은 값을 써야 한다. 다르면 같은 포즈로 다시 만들어도
        // 맵이 달라져, 루프 클로저 때마다 /map과 매칭 레퍼런스의 성격이 바뀐다.
        static constexpr int kRayStopHitCount = 3;

        // 셀 저장소: kTileSize x kTileSize 셀을 한 타일(연속 배열)로 묶고 타일만 해시맵에 둔다.
        // 셀마다 해시 노드와 좌표 double을 두던 방식(셀당 약 70 B)보다 수십 배 작고(셀당 2 B),
        // 반경 조회는 맵 전체가 아니라 반경에 걸친 타일만 본다.
        // 셀 위치는 키에서 계산한다(gx * pos_r). hit/miss가 모두 0인 셀은 관측되지 않은 셀이다.
        static constexpr int kTileBits = 5;
        static constexpr int kTileSize = 1 << kTileBits;  // 32 셀 (0.05 m면 1.6 m)
        static constexpr int kTileCells = kTileSize * kTileSize;
        static_assert(kMaxHitCount <= 255 && kMaxMissCount <= 255, "counts are stored in uint8_t");
        struct Cell{
            std::uint8_t hit = 0;
            std::uint8_t miss = 0;
        };
        struct Tile{
            std::array<Cell, kTileCells> cells{};
        };
        using TileKey = std::pair<int, int>;

        double pos_r;
        size_t frame_index = 0;
        std::unordered_map<TileKey, Tile, PairHash> tiles_;
        std::size_t cell_count_ = 0;   // 관측된(hit+miss > 0) 셀 수
        std::uint64_t revision_ = 0;   // 내용이 바뀔 때마다 새 값(모든 MapBackend에서 유일)

        // Occupancy grid map 관련 함수들
        weight_map_index_type get_map_index(double x, double y) const;
        static int tileCoord(int cell);
        static int cellIndex(int cell_x, int cell_y, const TileKey& tile);
        static bool isEmptyCell(const Cell& cell);
        static bool isStaticCell(const Cell& cell);
        Cell& touchCell(int gx, int gy);
        void addHit(int gx, int gy);
        void markModified();
        // 관측된 셀을 결정적인 순서(타일 (y, x) 오름차순, 타일 안은 행 우선)로 돈다.
        template<typename Fn> void forEachCell(Fn&& fn) const;
        // [gx0, gx1] x [gy0, gy1] 안의 관측된 셀만 돈다. 순서는 forEachCell과 같다.
        template<typename Fn> void forEachCellInBox(int gx0, int gy0, int gx1, int gy1, Fn&& fn) const;
        void markFreeRay(weight_map_index_type origin, weight_map_index_type target, const std::unordered_set<weight_map_index_type, PairHash>& hit_cells);
    public:
        MapBackend(double resolution=0.05);
        ~MapBackend();

        // Occupancy grid map 관련 함수들
        void addPos(const std::vector<double>& x, const std::vector<double>& y);
        void updateOccupancyMap(double sensor_x, double sensor_y, const std::vector<double>& x, const std::vector<double>& y);
        void getPos(std::vector<double>& x, std::vector<double>& y, bool static_only = false);
        void getAdjacentPos(const RobotBasePose& pose, std::vector<double>& x, std::vector<double>& y, double radius, bool static_only = false);
        void getAdjacentPosDownsampled(const RobotBasePose& pose, std::vector<double>& x, std::vector<double>& y, double radius, double downsample_res, bool static_only = false);
        void clearMap();
        void swapMapData(MapBackend& other);
        double getResolution() const { return pos_r; }
        void rebuildFromSubmaps(
            const std::vector<double>& sensor_xs, const std::vector<double>& sensor_ys,
            const std::vector<std::vector<double>>& point_xs, const std::vector<std::vector<double>>& point_ys);
        void getOccupancyGridData(std::vector<int8_t>& data, int& width, int& height,
                                  double& origin_x, double& origin_y) const;
        void incrementFrameIndex();

        // 맵 내용이 바뀔 때마다 바뀌는 값. 같으면 내용도 같다(그리기·LUT 캐시 키로 쓴다).
        // swapMapData 뒤에는 양쪽 모두 새 값을 받는다.
        std::uint64_t revision() const { return revision_; }
        std::size_t cellCount() const { return cell_count_; }
    };
}

#endif // __RCL_MAP_BACKEND_EXECUTER_H__