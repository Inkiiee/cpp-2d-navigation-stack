#ifndef __RCL_SCAN_MATCH_BACKEND_EXECUTER_H__
#define __RCL_SCAN_MATCH_BACKEND_EXECUTER_H__

#include "scan_match.h"
#include "map_backend.h"
#include "my_pose_graph.h"
#include "latest_scan_mailbox.h"
#include "scan_match_fusion.h"
#include "scan_relocalizer.h"
#include "bridge.h"

#include <QObject>
#include <vector>
#include <atomic>
#include <limits>
#include <mutex>
#include <memory>
#include <Eigen/Dense>

class RosPublisherNode;

namespace rcl_scan_match_backend{
    class ScanMatchBackend: public QObject{
        Q_OBJECT
    private:
        Bridge* bridge;
        rcl_scan_match::ScanMatcher scan_matcher;
        rcl_map_backend::MapBackend world_map;
        rcl_map_backend::MapBackend local_map;
        rcl_map_backend::MapBackend match_ref_map_;  // 스캔 매칭 레퍼런스용 (매 프레임 재활용)
        std::vector<rcl_map_backend::sub_map> sub_maps;
        rcl_pose_graph::PoseGraph pose_graph;
        std::mutex shared_data_mutex_;

        std::atomic<double> map_x, map_y, map_theta, odom_x, odom_y, odom_theta, imu_theta;
        size_t sub_map_index = 0, frame_index = 0;
        bool odom_initialized_ = false;
        // 현재 map_x가 가리키는 스캔 시각(초). 스캔 시각으로 맞추지 못했으면 NaN(/slam_pose는 현재 시각).
        double pose_stamp_ = std::numeric_limits<double>::quiet_NaN();
        bool last_graph_pose_has_odom_ = false;
        rcl_slam_basic_type::RobotBasePose last_graph_odom_pose_;

        static constexpr double kOdomTranslationInformation = 25.0;
        static constexpr double kOdomRotationInformation = 50.0;
        rcl_scan_match_fusion::Config fusion_config_;
        rcl_scan_relocalizer::ScanRelocalizer relocalizer_;
        // relocalizer_에 넣어 둔 맵의 world_map revision (backend 스레드 전용).
        std::uint64_t relocalization_map_revision_ = 0;
        bool has_relocalization_map_ = false;

        enum class LocalizationState{
            TRACKING,
            LOST,
            RELOCALIZING
        };
        LocalizationState localization_state_ = LocalizationState::TRACKING;
        int consecutive_lost_evidence_ = 0;
        int relocalization_scan_count_ = 0;
        int relocalization_confirmations_ = 0;
        bool has_relocalization_transform_ = false;
        rcl_slam_basic_type::RobotBasePose last_relocalization_map_to_odom_;
        static constexpr int kLostEvidenceBeforeLost = 3;
        static constexpr int kRelocalizationStride = 3;
        static constexpr int kRelocalizationConfirmations = 2;

        // Producer 쪽에서 오래된 스캔을 덮어쓰고 backend 작업은 하나만 예약한다.
        LatestScanMailbox scan_mailbox_;

        // 거리 게이팅: 충분히 이동했을 때만 스캔 매칭
        double last_match_x_ = 0, last_match_y_ = 0, last_match_theta_ = 0;
        static constexpr double kMinTravelDistance = 0.01;  // 1cm
        static constexpr double kMinTravelAngle = 0.005;     // ~0.3도

        // CSM 호출 빈도 제어. reference map이 바뀌면 다음 매칭에서 강제 실행한다.
        bool force_csm_ = true;
        double last_csm_x_ = 0, last_csm_y_ = 0, last_csm_theta_ = 0;

        // ROS2 퍼블리셔
        std::shared_ptr<RosPublisherNode> ros_pub_;

        // world_map reference 캐시 (매 프레임 getAdjacentPosDownsampled 회피)
        std::vector<double> cached_world_x_, cached_world_y_;
        double ref_cache_cx_ = 0, ref_cache_cy_ = 0;
        bool ref_cache_valid_ = false;

        // 루프 클로저 보정 후 world_map 재구축 세대.
        // poseOptimized는 포즈를 즉시 보정하지만 world_map은 재구축 스레드가 나중에 교체한다.
        // requested > completed인 동안 world_map은 아직 보정 전 좌표계이므로 매칭 기준으로 쓰지 않는다.
        // requested는 backend 스레드가 올리고, completed는 재구축 스레드가 기록한다.
        std::atomic<quint64> requested_rebuild_generation_{0};
        std::atomic<quint64> completed_rebuild_generation_{0};
        quint64 seen_rebuild_generation_ = 0;  // backend 스레드 전용
        // 매칭 기준점 반경 m (ros param match_ref_radius). 품질 평가도 이 반경 안의 스캔 점으로만 한다.
        double match_ref_radius_ = 5.0;
        // > 0 이면 품질 rmse를 짝 거리가 이 값 안인 점으로만 계산한다 (ros param quality_max_correspondence).
        double quality_max_correspondence_ = 0.0;
        // 매칭 전 스캔 다운샘플 격자 크기 m (ros param scan_voxel_size). 0이면 하지 않는다.
        double scan_voxel_size_ = 0.025;
    public:
        ScanMatchBackend(Bridge* b, double pos_r=0.05, QObject* parent=nullptr);
        virtual ~ScanMatchBackend();

        void setRosPublisher(std::shared_ptr<RosPublisherNode> pub);

        std::vector<rcl_map_backend::sub_map>* getSubMaps();
        rcl_pose_graph::PoseGraph* getPoseGraph();
        rcl_map_backend::MapBackend* getWorldMap();
        rcl_map_backend::MapBackend* getLocalMap();
        std::mutex* getSharedDataMutex();

        // 재구축 스레드용. 스냅샷을 뜨기 전에 requested를 읽고, world_map 교체를 마친 뒤
        // 그 값으로 complete를 호출한다. 어느 스레드에서 불러도 안전하다.
        quint64 requestedWorldMapRebuild() const;
        quint64 completedWorldMapRebuild() const;
        void completeWorldMapRebuild(quint64 generation);

        // map→odom(T = map_pose ∘ odom_pose⁻¹)을 유지한 채 odom 자세만 target_odom으로 옮긴 map 포즈.
        // odomUpdate의 증분 갱신과 스캔 시각 정렬이 같은 식을 쓴다.
        // voxel 크기 격자마다 점들의 평균 1개로 줄인다. 출력 순서는 각 격자의 첫 점 순서다.
        // voxel이 0 이하이거나 유한하지 않으면 그대로 복사한다.
        static void downsampleScan(const ScanAxis& xs, const ScanAxis& ys, double voxel,
                                   ScanAxis& out_x, ScanAxis& out_y);

        static rcl_slam_basic_type::RobotBasePose poseAtOdom(
            const rcl_slam_basic_type::RobotBasePose& map_pose,
            const rcl_slam_basic_type::RobotBasePose& odom_pose,
            const rcl_slam_basic_type::RobotBasePose& target_odom);

    public Q_SLOTS:
        // stamp: 스캔 종료 시각(초). NaN이면 스캔 시각 정렬 없이 마지막으로 처리한 odom 기준으로 예측한다.
        void lidarUpdate(const ScanAxis& xs, const ScanAxis& ys,
                         double stamp = std::numeric_limits<double>::quiet_NaN());
    private:
        void processLatestScan();
        void processScan(const ScanAxis& xs, const ScanAxis& ys);
        // 재구축 완료를 반영하고(레퍼런스 캐시 무효화), world_map이 현재 포즈 좌표계와 맞는지 돌려준다.
        bool syncWorldMapRebuildState();
        // 예측 포즈를 스캔 종료 시각의 odom 자세에 맞춘다(아래 poseAtOdom 참고).
        void alignPoseToScanTime(double stamp);
        void enterLostState();
        void processRelocalizationScan(const ScanAxis& xs, const ScanAxis& ys);
        void publishScanAtCurrentPose(const ScanAxis& xs, const ScanAxis& ys);
    public Q_SLOTS:
        void odomUpdate(double x, double y, double z, double rx, double ry, double rz);
    public Q_SLOTS:
        void imuUpdate(double yaw);
    public Q_SLOTS:
        void poseOptimized(int index, const Eigen::Matrix3d& delta);
    
    Q_SIGNALS:
        void predictedPose(double x, double y, double theta);
    Q_SIGNALS:
        void subMapUpdated(size_t index);
    Q_SIGNALS:
        void scanUpdated(const ScanAxis& xs, const ScanAxis& ys);
    Q_SIGNALS:
        void rebuildMapRequested();
    Q_SIGNALS:
        // poseOptimized가 보정을 반영했다. LoopDetecter는 이 신호를 받을 때까지 다음 최적화를 미룬다.
        void poseCorrectionApplied();
    };
}

#endif
