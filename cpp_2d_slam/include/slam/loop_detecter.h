#ifndef __RCL_LOOP_DETECTER_H__
#define __RCL_LOOP_DETECTER_H__

#include "scan_match.h"
#include "map_backend.h"
#include "my_pose_graph.h"

#include <QObject>
#include <QMetaType>
#include <atomic>
#include <mutex>
#include <vector>
#include <Eigen/Dense>

Q_DECLARE_METATYPE(Eigen::Matrix3d)

namespace rcl_loop_detecter{
    class LoopDetecter: public QObject{
        Q_OBJECT
    private:
        struct Candidate{
            int index;
            double distance;
            rcl_map_backend::sub_map submap;
        };

        rcl_pose_graph::PoseGraph* pose_graph;
        rcl_scan_match::ScanMatcher scan_matcher;
        std::vector<rcl_map_backend::sub_map>* sub_maps;
        std::mutex* shared_data_mutex;
        int pending_loop_edges_ = 0;
        // 보낸 보정(optimizedPoseUpdated)을 backend가 아직 반영하지 않았다. 이 동안 다시
        // 최적화하면, backend가 앞선 delta를 이미 새로 최적화된 노드와 포즈에 한 번 더
        // 적용한다. loop thread에서만 읽고 쓴다.
        bool correction_in_flight_ = false;
        std::atomic<size_t> latest_requested_index_{0};  // 최신 요청 인덱스 추적

        Eigen::Matrix3d convertPoseToMatrix(const rcl_pose_graph_type::Node& node) const;
        Eigen::Matrix3d calDeltaTransform(const rcl_pose_graph_type::Node& from, const rcl_pose_graph_type::Node& to) const;
        // 쌓인 loop edge로 pose graph를 최적화하고 보정을 보낸다. 앞선 보정이 반영 전이면 미룬다.
        // 최적화를 실행했으면 true.
        bool optimizePendingLoops();
    public:
        LoopDetecter(rcl_pose_graph::PoseGraph* pg, std::vector<rcl_map_backend::sub_map>* sm, std::mutex* mutex, QObject* parent=nullptr);
        virtual ~LoopDetecter();

    public Q_SLOTS:
        void detectLoop(size_t current_index);
        // backend가 poseOptimized로 보정을 반영했다. 미뤄 둔 최적화가 있으면 이어서 실행한다.
        void poseCorrectionApplied();
    Q_SIGNALS:
        void optimizedPoseUpdated(int index, const Eigen::Matrix3d& delta);
    };
}

#endif // __RCL_LOOP_DETECTER_H__
