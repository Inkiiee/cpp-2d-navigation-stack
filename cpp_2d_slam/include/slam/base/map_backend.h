#ifndef __RCL_MAP_BACKEND_EXECUTER_H__
#define __RCL_MAP_BACKEND_EXECUTER_H__

#include <unordered_set>
#include <unordered_map>
#include <vector>
#include <Eigen/Dense>

#include "slam_basic.h"

namespace rcl_map_backend_type{
    using PairHash = rcl_slam_basic_type::PairHash;

    struct Weight{
        int hit_count;
        int miss_count;
        size_t last_seen_frame;
        double x, y;
        Weight();
    };
    struct sub_map{
        std::vector<double> x, y;
        double sensor_x = 0, sensor_y = 0; // 서브맵 생성 시 센서 위치
    };
    using weight_map_index_type = std::pair<int, int>;
    using WeightMap = std::unordered_map<weight_map_index_type, Weight, PairHash>;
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

        double pos_r;
        size_t frame_index = 0;
        WeightMap wm;

        // Occupancy grid map 관련 함수들
        weight_map_index_type get_map_index(double x, double y) const;
        bool isStaticCell(const Weight& weight) const;
        void touchWeightCell(weight_map_index_type index);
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
    };
}

#endif // __RCL_MAP_BACKEND_EXECUTER_H__