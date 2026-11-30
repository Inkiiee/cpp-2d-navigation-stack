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
        bool last_graph_pose_has_odom_ = false;
        rcl_slam_basic_type::RobotBasePose last_graph_odom_pose_;

        static constexpr double kOdomTranslationInformation = 25.0;
        static constexpr double kOdomRotationInformation = 50.0;
        rcl_scan_match_fusion::Config fusion_config_;
        rcl_scan_relocalizer::ScanRelocalizer relocalizer_;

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
        // 매칭 기준점 반경 m (ros param match_ref_radius). 품질 평가도 이 반경 안의 스캔 점으로만 한다.
        double match_ref_radius_ = 5.0;
        // > 0 이면 품질 rmse를 짝 거리가 이 값 안인 점으로만 계산한다 (ros param quality_max_correspondence).
        double quality_max_correspondence_ = 0.0;
    public:
        ScanMatchBackend(Bridge* b, double pos_r=0.05, QObject* parent=nullptr);
        virtual ~ScanMatchBackend();

        void setRosPublisher(std::shared_ptr<RosPublisherNode> pub);

        std::vector<rcl_map_backend::sub_map>* getSubMaps();
        rcl_pose_graph::PoseGraph* getPoseGraph();
        rcl_map_backend::MapBackend* getWorldMap();
        rcl_map_backend::MapBackend* getLocalMap();
        std::mutex* getSharedDataMutex();
    
    public Q_SLOTS:
        void lidarUpdate(const ScanAxis& xs, const ScanAxis& ys);
    private:
        void processLatestScan();
        void processScan(const ScanAxis& xs, const ScanAxis& ys);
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
    };
}

#endif
