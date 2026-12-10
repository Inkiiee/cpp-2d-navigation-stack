#ifndef CPP_2D_SLAM__SCAN_RELOCALIZER_H_
#define CPP_2D_SLAM__SCAN_RELOCALIZER_H_

#include "scan_match.h"
#include "slam_basic.h"

#include <optional>
#include <vector>

namespace rcl_scan_relocalizer
{
struct Result
{
    rcl_scan_match_type::Param pose;
    rcl_scan_match_type::AlignmentQuality quality;
    double average_score = 0.0;
    double score_margin = 0.0;
};

class ScanRelocalizer
{
public:
    // 맵 점군을 넣고 LUT를 한 번 만들어 둔다. LUT는 맵 전체 bounding box 크기라 크다.
    // LOST 동안 맵은 거의 바뀌지 않으므로 재측위 시도마다 다시 만들지 않도록 맵이 바뀔 때만 부른다.
    void setMap(
        rcl_scan_match::ScanMatcher& matcher,
        const std::vector<double>& map_x,
        const std::vector<double>& map_y);
    // setMap에 넣은 점이 재측위에 쓸 만큼 있고 LUT가 만들어졌는가.
    bool hasMap() const { return has_map_; }

    // setMap으로 넣어 둔 맵에서 찾는다.
    std::optional<Result> find(
        rcl_scan_match::ScanMatcher& matcher,
        const std::vector<double>& scan_x,
        const std::vector<double>& scan_y,
        const std::vector<rcl_slam_basic_type::RobotBasePose>& anchors) const;

    // 맵을 함께 넘긴다. 부를 때마다 LUT를 새로 만든다.
    std::optional<Result> find(
        rcl_scan_match::ScanMatcher& matcher,
        const std::vector<double>& map_x,
        const std::vector<double>& map_y,
        const std::vector<double>& scan_x,
        const std::vector<double>& scan_y,
        const std::vector<rcl_slam_basic_type::RobotBasePose>& anchors) const;

    static rcl_slam_basic_type::RobotBasePose mapToOdomTransform(
        const rcl_slam_basic_type::RobotBasePose& map_pose,
        const rcl_slam_basic_type::RobotBasePose& odom_pose);

    static bool transformsAreConsistent(
        const rcl_slam_basic_type::RobotBasePose& first,
        const rcl_slam_basic_type::RobotBasePose& second,
        double max_translation = 0.25,
        double max_rotation = 0.15);

private:
    std::optional<Result> findInMap(
        rcl_scan_match::ScanMatcher& matcher,
        const std::vector<double>& map_x,
        const std::vector<double>& map_y,
        const rcl_scan_match_type::LookupTable& lookup_table,
        const std::vector<double>& scan_x,
        const std::vector<double>& scan_y,
        const std::vector<rcl_slam_basic_type::RobotBasePose>& anchors) const;

    std::vector<double> map_x_;
    std::vector<double> map_y_;
    rcl_scan_match_type::LookupTable lookup_table_{};
    bool has_map_ = false;
};
}

#endif  // CPP_2D_SLAM__SCAN_RELOCALIZER_H_
