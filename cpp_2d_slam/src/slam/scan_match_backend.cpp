#include "scan_match_backend.h"
#include "slam_basic.h"
#include "my_pose_graph.h"
#include "ros_publisher_node.hpp"

#include <algorithm>
#include <cmath>
#include <chrono>
#include <limits>
#include <unordered_map>
#include <utility>
#include <QDebug>

namespace rcl_scan_match_backend{
    using namespace rcl_scan_match;
    using namespace rcl_slam_basic_type;
    using namespace rcl_slam_basic_transform;
    using namespace rcl_pose_graph;
    using namespace rcl_map_backend;
    using namespace rcl_scan_relocalizer;

    ScanMatchBackend::ScanMatchBackend(Bridge* b, double pos_r, QObject* parent): QObject(parent), bridge{b}, world_map(pos_r), local_map(pos_r){
        map_x = 0, map_y = 0, map_theta = 0;
        odom_x = 0, odom_y = 0, odom_theta = 0;
        imu_theta = 0;

        // lidarUpdate only copies into the mailbox. Running it in the producer
        // thread prevents a payload-bearing event from accumulating per scan.
        QObject::connect(bridge, &Bridge::scanDataReceived, this, &ScanMatchBackend::lidarUpdate, Qt::ConnectionType::DirectConnection);
        QObject::connect(bridge, &Bridge::odomDataReceived, this, &ScanMatchBackend::odomUpdate, Qt::ConnectionType::QueuedConnection);
        // QObject::connect(bridge, &Bridge::imuHeadingReceived, this, &ScanMatchBackend::imuUpdate, Qt::ConnectionType::QueuedConnection);
    }
    ScanMatchBackend::~ScanMatchBackend(){}

    void ScanMatchBackend::setRosPublisher(std::shared_ptr<RosPublisherNode> pub){
        ros_pub_ = pub;
        if(ros_pub_ && std::isfinite(ros_pub_->matchRefRadius()) && ros_pub_->matchRefRadius() > 0.0){
            match_ref_radius_ = ros_pub_->matchRefRadius();
        }
        if(ros_pub_ && std::isfinite(ros_pub_->qualityMaxCorrespondence())){
            quality_max_correspondence_ = std::max(0.0, ros_pub_->qualityMaxCorrespondence());
        }
        if(ros_pub_ && std::isfinite(ros_pub_->scanVoxelSize())){
            scan_voxel_size_ = std::max(0.0, ros_pub_->scanVoxelSize());
        }
        qDebug() << "[CONFIG] match_ref_radius=" << match_ref_radius_ << "m"
                 << "quality_max_correspondence=" << quality_max_correspondence_ << "m"
                 << "scan_voxel_size=" << scan_voxel_size_ << "m";
    }

    std::vector<sub_map>* ScanMatchBackend::getSubMaps(){
        return &sub_maps;
    }
    PoseGraph* ScanMatchBackend::getPoseGraph(){
        return &pose_graph;
    }
    MapBackend* ScanMatchBackend::getWorldMap(){
        return &world_map;
    }
    MapBackend* ScanMatchBackend::getLocalMap(){
        return &local_map;
    }
    std::mutex* ScanMatchBackend::getSharedDataMutex(){
        return &shared_data_mutex_;
    }

    quint64 ScanMatchBackend::requestedWorldMapRebuild() const{
        return requested_rebuild_generation_.load();
    }
    quint64 ScanMatchBackend::completedWorldMapRebuild() const{
        return completed_rebuild_generation_.load();
    }
    void ScanMatchBackend::completeWorldMapRebuild(quint64 generation){
        // 재구축은 한 스레드에서 차례로 돌지만, 늦게 끝난 옛 세대가 새 세대를 덮어쓰지 않도록 최댓값만 남긴다.
        quint64 current = completed_rebuild_generation_.load();
        while(generation > current
            && !completed_rebuild_generation_.compare_exchange_weak(current, generation)){
        }
    }

    bool ScanMatchBackend::syncWorldMapRebuildState(){
        const quint64 completed = completed_rebuild_generation_.load();
        if(completed != seen_rebuild_generation_){
            // 재구축된 맵으로 교체됐다. 교체 전 맵에서 채운 레퍼런스를 버리고 넓게 다시 찾는다.
            seen_rebuild_generation_ = completed;
            ref_cache_valid_ = false;
            force_csm_ = true;
        }
        return completed >= requested_rebuild_generation_.load();
    }

    void ScanMatchBackend::odomUpdate(double x, double y, double /*z*/, double /*rx*/, double /*ry*/, double rz){
        double heading = normalizeAngle(rz);
        if(!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(heading)){
            return;
        }
        if(!odom_initialized_){
            odom_x = x;
            odom_y = y;
            odom_theta = heading;
            odom_initialized_ = true;
            return;
        }

        // 차이만 더하므로 map 포즈는 항상 T ∘ (마지막으로 받은 odom)이다. 스캔 시각으로 되돌린
        // 뒤 늦게 도착한 옛 odom이 와도 합성이 그대로 이어져 결국 최신 odom 기준으로 돌아온다.
        const RobotBasePose updated = poseAtOdom(
            RobotBasePose{map_x, map_y, map_theta},
            RobotBasePose{odom_x, odom_y, odom_theta},
            RobotBasePose{x, y, heading});
        map_x = updated.tx;
        map_y = updated.ty;
        map_theta = updated.theta;

        odom_x = x;
        odom_y = y;
        odom_theta = heading;
    }

    RobotBasePose ScanMatchBackend::poseAtOdom(
        const RobotBasePose& map_pose, const RobotBasePose& odom_pose, const RobotBasePose& target_odom)
    {
        // T ∘ target = map ∘ (odom⁻¹ ∘ target): odom에서 target까지의 상대 이동을 map 포즈에 붙인다.
        const RobotBasePose delta = relativePose(odom_pose, target_odom);
        const double c = std::cos(map_pose.theta);
        const double s = std::sin(map_pose.theta);
        return RobotBasePose(
            map_pose.tx + c * delta.tx - s * delta.ty,
            map_pose.ty + s * delta.tx + c * delta.ty,
            normalizeAngle(map_pose.theta + delta.theta));
    }

    void ScanMatchBackend::downsampleScan(const ScanAxis& xs, const ScanAxis& ys, double voxel,
                                          ScanAxis& out_x, ScanAxis& out_y)
    {
        const std::size_t count = std::min(xs.size(), ys.size());
        if(!std::isfinite(voxel) || voxel <= 0.0){
            out_x.assign(xs.begin(), xs.begin() + count);
            out_y.assign(ys.begin(), ys.begin() + count);
            return;
        }

        struct Accumulator{
            double sum_x = 0.0;
            double sum_y = 0.0;
            std::size_t count = 0;
        };
        const double inverse = 1.0 / voxel;
        // Qt가 slots를 키워드 매크로로 정의하므로(빈 문자열로 바뀐다) 변수 이름으로 쓰지 않는다.
        std::unordered_map<std::pair<int, int>, std::size_t, rcl_slam_basic_type::PairHash> bucket_of;
        std::vector<Accumulator> buckets;
        bucket_of.reserve(count);
        buckets.reserve(count);
        for(std::size_t i = 0; i < count; ++i){
            if(!std::isfinite(xs[i]) || !std::isfinite(ys[i])){
                continue;
            }
            const std::pair<int, int> key{
                static_cast<int>(std::floor(xs[i] * inverse)),
                static_cast<int>(std::floor(ys[i] * inverse))};
            const auto [it, inserted] = bucket_of.emplace(key, buckets.size());
            if(inserted){
                buckets.emplace_back();
            }
            Accumulator& bucket = buckets[it->second];
            bucket.sum_x += xs[i];
            bucket.sum_y += ys[i];
            ++bucket.count;
        }

        ScanAxis result_x;
        ScanAxis result_y;
        result_x.reserve(buckets.size());
        result_y.reserve(buckets.size());
        for(const auto& bucket : buckets){
            result_x.push_back(bucket.sum_x / static_cast<double>(bucket.count));
            result_y.push_back(bucket.sum_y / static_cast<double>(bucket.count));
        }
        out_x.swap(result_x);
        out_y.swap(result_y);
    }

    void ScanMatchBackend::alignPoseToScanTime(double stamp){
        // map_x/odom_x는 "backend가 마지막으로 처리한 odom 이벤트" 시각의 값이다. mailbox는
        // 일찍 예약된 처리 이벤트에 가장 최근 스캔을 담으므로, 그대로 쓰면 스캔 시각과 예측 포즈가
        // backend 지연만큼(속도에 비례해) 어긋나고 매칭 결과도 엉뚱한 odom 자세와 짝지어진다.
        // map→odom은 그대로 두고 odom 자세만 스캔 시각 것으로 바꾸면 예측, 매칭 결과, 그래프 노드와
        // 오도메트리 엣지, 재위치 추정이 모두 스캔 시각 기준으로 맞는다.
        pose_stamp_ = std::numeric_limits<double>::quiet_NaN();
        Bridge::TimedPose scan_odom;
        if(!odom_initialized_ || !bridge || !std::isfinite(stamp)
            || !bridge->sampleOdomPose(stamp, scan_odom)){
            return;  // 스캔 시각의 odom이 없으면 예전처럼 마지막으로 처리한 odom 기준으로 예측한다
        }
        const RobotBasePose aligned = poseAtOdom(
            RobotBasePose{map_x, map_y, map_theta},
            RobotBasePose{odom_x, odom_y, odom_theta},
            RobotBasePose{scan_odom.x, scan_odom.y, scan_odom.yaw});
        map_x = aligned.tx;
        map_y = aligned.ty;
        map_theta = aligned.theta;
        odom_x = scan_odom.x;
        odom_y = scan_odom.y;
        odom_theta = normalizeAngle(scan_odom.yaw);
        pose_stamp_ = stamp;
    }

    void ScanMatchBackend::imuUpdate(double yaw){
        imu_theta = normalizeAngle(yaw);
    }

    void ScanMatchBackend::poseOptimized(int index, const Eigen::Matrix3d& delta){
        double delta_theta = std::atan2(delta(1, 0), delta(0, 0));

        // index는 loopOptimize가 최적화한 마지막 노드다. 그 뒤 노드는 최적화가 끝난 뒤
        // 보정 전 좌표계로 추가된 것이므로 delta로 옮긴다. 노드 추가도 이 backend thread에서만
        // 하므로 스냅샷과 setPoses 사이에 노드가 끼어들지 않는다.
        // 1) 스냅샷 읽기 (짧은 lock)
        auto snapshot = pose_graph.getPoseSnapshot(index + 1, static_cast<int>(pose_graph.getPoseCount()));

        // 2) delta 적용 (lock 없이)
        std::vector<RobotBasePose> updated;
        updated.reserve(snapshot.size());
        for(const auto& p : snapshot){
            Eigen::Vector3d vec(p.tx, p.ty, 1);
            vec = delta * vec;
            updated.push_back(RobotBasePose(vec.x(), vec.y(), normalizeAngle(p.theta + delta_theta)));
        }

        // 3) 일괄 쓰기 + map 보정 (짧은 lock)
        {
            std::lock_guard<std::mutex> lock(shared_data_mutex_);
            pose_graph.setPoses(index + 1, updated);

            Eigen::Vector3d vec(map_x, map_y, 1);
            vec = delta * vec;
            map_x = vec.x();
            map_y = vec.y();
            map_theta = normalizeAngle(map_theta + delta_theta);
        }

        // local_map은 보정 전 좌표계에서 쌓인 점이다. 그대로 두면 보정 후 포즈로 쌓일 점과
        // 섞여 다음 서브맵에 벽이 이중으로 남는다. 버리고 새로 쌓는다.
        local_map.clearMap();
        frame_index = 1;  // 다음 서브맵은 충분한 프레임을 다시 모은 뒤 만든다

        ref_cache_valid_ = false;  // rebuildMap이 world_map을 교체하므로
        force_csm_ = true;
        // 포즈 갱신(위 lock) 뒤에 세대를 올린다. 재구축 스레드가 이 세대를 읽었다면
        // 그 뒤에 뜨는 스냅샷에는 보정된 포즈가 반드시 들어 있다.
        requested_rebuild_generation_.fetch_add(1);
        emit rebuildMapRequested();
        emit poseCorrectionApplied();
    }

    double preciouse(double val, int num){
        double temp = (std::pow(10, num));
        return std::round(temp * val) / temp;
    }

    void ScanMatchBackend::lidarUpdate(const ScanAxis& xs, const ScanAxis& ys, double stamp){
        if(scan_mailbox_.submit(xs, ys, stamp)){
            QMetaObject::invokeMethod(this, [this](){ processLatestScan(); }, Qt::QueuedConnection);
        }
    }

    void ScanMatchBackend::processLatestScan(){
        ScanAxis latest_xs;
        ScanAxis latest_ys;
        double latest_stamp = std::numeric_limits<double>::quiet_NaN();
        if(!scan_mailbox_.takeLatest(latest_xs, latest_ys, latest_stamp)){
            if(scan_mailbox_.completeProcessing()){
                QMetaObject::invokeMethod(this, [this](){ processLatestScan(); }, Qt::QueuedConnection);
            }
            return;
        }

        alignPoseToScanTime(latest_stamp);
        if(scan_voxel_size_ > 0.0){
            ScanAxis sampled_x;
            ScanAxis sampled_y;
            downsampleScan(latest_xs, latest_ys, scan_voxel_size_, sampled_x, sampled_y);
            latest_xs.swap(sampled_x);
            latest_ys.swap(sampled_y);
        }
        processScan(latest_xs, latest_ys);

        // Process one scan per Qt event so other backend events are not starved.
        // If producers overwrote the mailbox meanwhile, reserve one follow-up.
        if(scan_mailbox_.completeProcessing()){
            QMetaObject::invokeMethod(this, [this](){ processLatestScan(); }, Qt::QueuedConnection);
        }
    }

    void ScanMatchBackend::processScan(const ScanAxis& latest_xs, const ScanAxis& latest_ys){
        // ── 거리 게이팅 ──
        auto t_start = std::chrono::steady_clock::now();

        if(localization_state_ != LocalizationState::TRACKING){
            processRelocalizationScan(latest_xs, latest_ys);
            return;
        }

        double travel_xy = std::sqrt((map_x - last_match_x_) * (map_x - last_match_x_) + (map_y - last_match_y_) * (map_y - last_match_y_));
        double travel_theta = std::abs(normalizeAngle(map_theta - last_match_theta_));
        bool moved_enough = (
            travel_xy >= kMinTravelDistance
            || travel_theta >= kMinTravelAngle
            || consecutive_lost_evidence_ > 0);

        if(!moved_enough){
            std::vector<double> pixel_x(latest_xs.begin(), latest_xs.end()), pixel_y(latest_ys.begin(), latest_ys.end());
            rotationAndTranslation(map_x, map_y, map_theta, pixel_x, pixel_y);
            local_map.updateOccupancyMap(map_x, map_y, pixel_x, pixel_y);
            emit scanUpdated(pixel_x, pixel_y);
            emit predictedPose(map_x, map_y, map_theta);
            if(ros_pub_) ros_pub_->publishPoseAndTF(map_x, map_y, map_theta, odom_x, odom_y, odom_theta, pose_stamp_);
            return;
        }

        if(consecutive_lost_evidence_ == 0 && frame_index++ % 5 == 0){
            rcl_map_backend_type::sub_map sm;
            local_map.getPos(sm.x, sm.y, true);  // static_only: hit 비율 높은 셀만

            RobotBasePose currentPose{map_x, map_y, map_theta};
            RobotBasePose currentOdomPose{odom_x, odom_y, odom_theta};
            const bool current_pose_has_odom = odom_initialized_;
            // 로컬 좌표계에서의 센서 원점 (로컬 기준이므로 0,0)
            sm.sensor_x = 0;
            sm.sensor_y = 0;
            int current_index = 0;
            {
                std::lock_guard<std::mutex> lock(shared_data_mutex_);

                // 서브맵 포인트는 이미 월드 좌표 → addWorldMap에 센서 위치도 전달
                world_map.updateOccupancyMap(map_x, map_y, sm.x, sm.y);

                // Local 좌표계로 서브맵으로 저장시.
                RobotBasePose inv = inversePose(currentPose);
                rotationAndTranslation(inv.tx, inv.ty, inv.theta, sm.x, sm.y);
                sub_maps.push_back(sm);

                current_index = pose_graph.getPoseCount();
                pose_graph.addPose(currentPose);

                // 연속 노드 간 오도메트리 엣지 추가 (루프 최적화 시 궤적 유지에 필수)
                if(current_index > 0){
                    if(last_graph_pose_has_odom_ && current_pose_has_odom){
                        rcl_pose_graph_type::Edge odom_edge(
                            current_index - 1, current_index,
                            kOdomTranslationInformation,
                            kOdomTranslationInformation,
                            kOdomRotationInformation,
                            false);
                        odom_edge.set_relative_pose(relativePose(last_graph_odom_pose_, currentOdomPose));
                        pose_graph.addEdge(odom_edge);
                    }else{
                        // Odom이 늦게 시작된 경우 graph 연결만 유지하는 저신뢰 fallback.
                        pose_graph.addEdge(current_index - 1, current_index, 1.0, 1.0, 1.0, false);
                    }
                }
                last_graph_odom_pose_.tx = currentOdomPose.tx;
                last_graph_odom_pose_.ty = currentOdomPose.ty;
                last_graph_odom_pose_.theta = currentOdomPose.theta;
                last_graph_pose_has_odom_ = current_pose_has_odom;

                local_map.clearMap();
            }

            frame_index = 1;
            force_csm_ = true;  // reference map이 바뀌었으니 다음 매칭에서 coarse search
            ref_cache_valid_ = false;  // world_map이 바뀌었으니 ref 캐시도 무효화
            qDebug()<<"Sub "<<preciouse(map_x, 3)<<" "<<preciouse(map_y, 3)<<" "<<preciouse(map_theta, 3);
            qDebug()<<"Odom "<<preciouse(odom_x, 3)<<" "<<preciouse(odom_y, 3)<<" "<<preciouse(odom_theta, 3);

            emit subMapUpdated(current_index);

            // 서브맵 생성 시 ROS2 맵 퍼블리시. throttle(2초)을 먼저 확인해, 발행하지 않을 격자를
            // 공유 락 안에서 맵 전체 크기로 만들지 않는다.
            if(ros_pub_ && ros_pub_->mapPublishDue()){
                std::vector<int8_t> grid_data;
                int gw = 0, gh = 0;
                double ox = 0, oy = 0;
                {
                    std::lock_guard<std::mutex> lock(shared_data_mutex_);
                    world_map.getOccupancyGridData(grid_data, gw, gh, ox, oy);
                }
                if(gw > 0 && gh > 0){
                    ros_pub_->publishMap(grid_data, gw, gh, ox, oy, world_map.getResolution());
                }
            }
        }

        // 매칭 대상: local_map + world_map에서 로봇 근처 다운샘플된 포인트
        auto t_submap = std::chrono::steady_clock::now();
        match_ref_map_.clearMap();
        std::vector<double> pixel_x, pixel_y, world_x, world_y;
        local_map.getPos(world_x, world_y, true);
        match_ref_map_.addPos(world_x, world_y);

        // 루프 클로저 보정이 world_map에 반영될 때까지는 local_map만 기준으로 쓴다.
        // 보정 전 world_map에 보정 후 포즈로 맞추면 벽이 어긋나 잘못 보정되거나 LOST 증거가 쌓인다.
        // 그 사이 local_map이 비어 있으면 매칭 없이 odom 예측만 쓴다 (LOST 증거로 세지 않는다).
        if(syncWorldMapRebuildState()){
            // world_map ref 캐시: 맵 변경 또는 0.5m 이상 이동 시에만 재계산
            double cache_dist = std::sqrt((map_x - ref_cache_cx_) * (map_x - ref_cache_cx_) + (map_y - ref_cache_cy_) * (map_y - ref_cache_cy_));
            if(!ref_cache_valid_ || cache_dist > 0.5){
                std::lock_guard<std::mutex> lock(shared_data_mutex_);
                world_map.getAdjacentPosDownsampled(RobotBasePose(map_x, map_y, map_theta), cached_world_x_, cached_world_y_, match_ref_radius_, 0.1, true);
                ref_cache_cx_ = map_x;
                ref_cache_cy_ = map_y;
                ref_cache_valid_ = true;
            }
            match_ref_map_.addPos(cached_world_x_, cached_world_y_);
        }
        match_ref_map_.getPos(world_x, world_y);

        auto t_ref = std::chrono::steady_clock::now();
        int ref_pts = static_cast<int>(world_x.size());
        bool match_attempted = false;
        bool accept_scan_for_mapping = true;

        if(!world_x.empty()){
            match_attempted = true;
            std::vector<double> scan_x(latest_xs.begin(), latest_xs.end()), scan_y(latest_ys.begin(), latest_ys.end());
            int scan_pts = static_cast<int>(scan_x.size());
            const RobotBasePose odom_prediction{map_x, map_y, map_theta};
            double csm_avg_score = std::numeric_limits<double>::quiet_NaN();

            // odom 변위가 충분할 때만 CSM, 그 외엔 NDT만
            double disp_xy = std::sqrt((map_x - last_csm_x_) * (map_x - last_csm_x_) + (map_y - last_csm_y_) * (map_y - last_csm_y_));
            double disp_theta = std::abs(normalizeAngle(map_theta - last_csm_theta_));
            bool need_csm = (disp_xy > 0.15 || disp_theta > 0.1 || force_csm_);

            Param p;
            if(need_csm){
                // LUT는 현재 reference에 종속되므로 CSM을 실행하는 이 프레임에서만 사용한다.
                auto t_lut0 = std::chrono::steady_clock::now();
                LookupTable lut = scan_matcher.buildLookupTable(world_x, world_y, 0.02, 0.05);
                auto t_lut1 = std::chrono::steady_clock::now();

                p = scan_matcher.runCSM(scan_x, scan_y, lut, map_x, map_y, map_theta,
                        0.3, 0.2, 0.05, 0.02, 0.005, 0.002,
                        0.12, 0.08);
                auto t_csm1 = std::chrono::steady_clock::now();

                p = scan_matcher.runNDT(scan_x, scan_y, world_x, world_y, p.tx, p.ty, p.theta, 0.1, 0.05, 30, 1e-6);
                auto t_ndt1 = std::chrono::steady_clock::now();

                const double csm_score = scan_matcher.scoreCandidate(
                    lut, scan_x, scan_y, p.tx, p.ty, p.theta);
                csm_avg_score = scan_x.empty() ? 0.0 : csm_score / scan_x.size();

                auto ms_lut = std::chrono::duration_cast<std::chrono::microseconds>(t_lut1 - t_lut0).count();
                auto ms_csm = std::chrono::duration_cast<std::chrono::microseconds>(t_csm1 - t_lut1).count();
                auto ms_ndt = std::chrono::duration_cast<std::chrono::microseconds>(t_ndt1 - t_csm1).count();
                qDebug() << "[TIMING lidarUpdate CSM] ref=" << ref_pts << " scan=" << scan_pts
                         << " LUT=" << ms_lut << "us CSM=" << ms_csm << "us NDT=" << ms_ndt << "us";
            } else {
                // NDT만 (odom이 좋은 초기값)
                auto t_ndt0 = std::chrono::steady_clock::now();
                p = scan_matcher.runNDT(scan_x, scan_y, world_x, world_y, map_x, map_y, map_theta, 0.1, 0.05, 30, 1e-6);
                auto t_ndt1 = std::chrono::steady_clock::now();
                auto ms_ndt = std::chrono::duration_cast<std::chrono::microseconds>(t_ndt1 - t_ndt0).count();
                qDebug() << "[TIMING lidarUpdate NDT-only] ref=" << ref_pts << " scan=" << scan_pts
                         << " NDT=" << ms_ndt << "us";
            }
            p.theta = normalizeAngle(p.theta);

            // 기준점은 로봇 주변 match_ref_radius_ 안에서만 가져오므로, 그보다 먼 스캔 점은 짝이 있을 수 없다.
            // 이런 점까지 rmse에 넣으면 먼 점이 많은 LiDAR일수록 정합이 버려진다. 평가는 반경 안의 점으로만 한다.
            std::vector<double> eval_x, eval_y;
            eval_x.reserve(scan_x.size());
            eval_y.reserve(scan_y.size());
            const double eval_r2 = match_ref_radius_ * match_ref_radius_;
            for(std::size_t i = 0; i < scan_x.size(); ++i){
                if(scan_x[i] * scan_x[i] + scan_y[i] * scan_y[i] <= eval_r2){
                    eval_x.push_back(scan_x[i]);
                    eval_y.push_back(scan_y[i]);
                }
            }
            const auto quality = scan_matcher.evaluateAlignment(
                world_x, world_y, eval_x, eval_y, p, 0.20, quality_max_correspondence_);
            const double scan_weight = rcl_scan_match_fusion::correctionWeight(
                quality, csm_avg_score, odom_prediction, p, fusion_config_);
            const double innovation_xy = std::hypot(
                p.tx - odom_prediction.tx, p.ty - odom_prediction.ty);
            const double innovation_theta = std::abs(normalizeAngle(
                p.theta - odom_prediction.theta));
            const auto tracking_mode = rcl_scan_match_fusion::classifyTrackingMode(
                quality, csm_avg_score, odom_prediction, p, fusion_config_);
            const bool use_scan_correction =
                tracking_mode == rcl_scan_match_fusion::TrackingMode::FUSED;
            const bool lost_evidence =
                tracking_mode == rcl_scan_match_fusion::TrackingMode::LOST_EVIDENCE;
            const RobotBasePose fused_pose = use_scan_correction
                ? rcl_scan_match_fusion::fuse(odom_prediction, p, scan_weight)
                : odom_prediction;
            accept_scan_for_mapping = !lost_evidence;

            if(lost_evidence){
                qWarning() << "Scan/odom contradiction: rmse=" << quality.rmse
                           << "inlier=" << quality.inlier_ratio
                           << "csm_score=" << csm_avg_score
                           << "innovation_xy=" << innovation_xy
                           << "innovation_theta=" << innovation_theta;
            }else if(!use_scan_correction){
                qDebug() << "[MATCH DEGRADED] using odometry only: rmse=" << quality.rmse
                         << "inlier=" << quality.inlier_ratio
                         << "csm_score=" << csm_avg_score;
            }
            qDebug() << "[MATCH QUALITY] rmse=" << quality.rmse
                     << "inlier=" << quality.inlier_ratio
                     << "csm_score=" << csm_avg_score
                     << "scan_weight=" << scan_weight;

            if(need_csm){
                force_csm_ = false;
                last_csm_x_ = fused_pose.tx;
                last_csm_y_ = fused_pose.ty;
                last_csm_theta_ = fused_pose.theta;
            }else if(!use_scan_correction){
                force_csm_ = true;
            }

            map_x = fused_pose.tx;
            map_y = fused_pose.ty;
            map_theta = fused_pose.theta;
        }

        if(match_attempted){
            if(accept_scan_for_mapping){
                consecutive_lost_evidence_ = 0;
            }else{
                ++consecutive_lost_evidence_;
                if(consecutive_lost_evidence_ >= kLostEvidenceBeforeLost){
                    enterLostState();
                }
            }
        }

        pixel_x.assign(latest_xs.begin(), latest_xs.end());
        pixel_y.assign(latest_ys.begin(), latest_ys.end());
        rotationAndTranslation(map_x, map_y, map_theta, pixel_x, pixel_y);

        if(accept_scan_for_mapping && localization_state_ == LocalizationState::TRACKING){
            local_map.updateOccupancyMap(map_x, map_y, pixel_x, pixel_y);
        }

        last_match_x_ = map_x;
        last_match_y_ = map_y;
        last_match_theta_ = map_theta;

        auto t_end = std::chrono::steady_clock::now();
        auto ms_submap = std::chrono::duration_cast<std::chrono::microseconds>(t_submap - t_start).count();
        auto ms_ref = std::chrono::duration_cast<std::chrono::microseconds>(t_ref - t_submap).count();
        auto ms_total = std::chrono::duration_cast<std::chrono::microseconds>(t_end - t_start).count();
        qDebug() << "[TIMING lidarUpdate TOTAL] submap=" << ms_submap << "us refBuild=" << ms_ref
                 << "us total=" << ms_total << "us";

        emit scanUpdated(pixel_x, pixel_y);
        emit predictedPose(map_x, map_y, map_theta);
        if(ros_pub_) ros_pub_->publishPoseAndTF(map_x, map_y, map_theta, odom_x, odom_y, odom_theta, pose_stamp_);

    }

    void ScanMatchBackend::enterLostState(){
        localization_state_ = LocalizationState::LOST;
        relocalization_scan_count_ = kRelocalizationStride - 1;
        relocalization_confirmations_ = 0;
        has_relocalization_transform_ = false;
        force_csm_ = true;
        ref_cache_valid_ = false;
        local_map.clearMap();
        match_ref_map_.clearMap();
        qWarning() << "Localization LOST after" << consecutive_lost_evidence_
                   << "consecutive observable scan/odom contradictions; map updates are frozen";
    }

    void ScanMatchBackend::processRelocalizationScan(
        const ScanAxis& latest_xs, const ScanAxis& latest_ys)
    {
        if(localization_state_ == LocalizationState::LOST){
            ++relocalization_scan_count_;
            if(relocalization_scan_count_ % kRelocalizationStride != 0){
                publishScanAtCurrentPose(latest_xs, latest_ys);
                return;
            }
        }

        if(!syncWorldMapRebuildState()){
            // 루프 클로저 보정이 world_map에 아직 반영되지 않았다. 보정된 앵커(pose graph)와
            // 보정 전 맵을 섞어 찾지 않도록 재구축이 끝날 때까지 기다린다.
            publishScanAtCurrentPose(latest_xs, latest_ys);
            return;
        }

        localization_state_ = LocalizationState::RELOCALIZING;
        std::vector<double> global_map_x;
        std::vector<double> global_map_y;
        std::vector<RobotBasePose> anchors;
        bool relocalization_map_changed = false;
        {
            std::lock_guard<std::mutex> lock(shared_data_mutex_);
            // 맵 전체 복사와 맵 크기의 LUT는 world_map이 바뀌었을 때만 다시 만든다.
            // LOST 동안 world_map은 재구축 말고는 바뀌지 않는다.
            const std::uint64_t revision = world_map.revision();
            if(!has_relocalization_map_ || revision != relocalization_map_revision_){
                world_map.getPos(global_map_x, global_map_y, true);
                relocalization_map_revision_ = revision;
                has_relocalization_map_ = true;
                relocalization_map_changed = true;
            }
            const auto pose_snapshot = pose_graph.getPoseSnapshot();
            anchors.reserve(pose_snapshot.size() + 1);
            for(const auto& pose : pose_snapshot){
                anchors.emplace_back(pose.tx, pose.ty, pose.theta);
            }
        }
        anchors.emplace_back(map_x, map_y, map_theta);

        if(relocalization_map_changed){
            // LUT 생성은 무거우므로 공유 락 밖에서 한다.
            relocalizer_.setMap(scan_matcher, global_map_x, global_map_y);
        }

        std::vector<double> scan_x(latest_xs.begin(), latest_xs.end());
        std::vector<double> scan_y(latest_ys.begin(), latest_ys.end());
        const auto result = relocalizer_.find(
            scan_matcher,
            scan_x, scan_y,
            anchors);

        if(!result){
            localization_state_ = LocalizationState::LOST;
            relocalization_confirmations_ = 0;
            has_relocalization_transform_ = false;
            qWarning() << "Global relocalization did not find an unambiguous candidate";
            publishScanAtCurrentPose(latest_xs, latest_ys);
            return;
        }

        const RobotBasePose odom_pose{odom_x, odom_y, odom_theta};
        const RobotBasePose map_to_odom = ScanRelocalizer::mapToOdomTransform(
            result->pose, odom_pose);
        if(has_relocalization_transform_
            && ScanRelocalizer::transformsAreConsistent(
                last_relocalization_map_to_odom_, map_to_odom)){
            ++relocalization_confirmations_;
        }else{
            relocalization_confirmations_ = 1;
        }
        last_relocalization_map_to_odom_.tx = map_to_odom.tx;
        last_relocalization_map_to_odom_.ty = map_to_odom.ty;
        last_relocalization_map_to_odom_.theta = map_to_odom.theta;
        has_relocalization_transform_ = true;

        qWarning() << "Relocalization candidate: score=" << result->average_score
                   << "margin=" << result->score_margin
                   << "rmse=" << result->quality.rmse
                   << "inlier=" << result->quality.inlier_ratio
                   << "confirmation=" << relocalization_confirmations_
                   << "/" << kRelocalizationConfirmations;

        if(relocalization_confirmations_ >= kRelocalizationConfirmations){
            map_x = result->pose.tx;
            map_y = result->pose.ty;
            map_theta = result->pose.theta;
            last_match_x_ = map_x;
            last_match_y_ = map_y;
            last_match_theta_ = map_theta;
            last_csm_x_ = map_x;
            last_csm_y_ = map_y;
            last_csm_theta_ = map_theta;

            local_map.clearMap();
            match_ref_map_.clearMap();
            ref_cache_valid_ = false;
            force_csm_ = true;
            frame_index = 1;
            last_graph_pose_has_odom_ = false;
            consecutive_lost_evidence_ = 0;
            relocalization_confirmations_ = 0;
            has_relocalization_transform_ = false;
            localization_state_ = LocalizationState::TRACKING;
            qWarning() << "Relocalization confirmed; TRACKING resumed at"
                       << map_x << map_y << map_theta;
        }

        publishScanAtCurrentPose(latest_xs, latest_ys);
    }

    void ScanMatchBackend::publishScanAtCurrentPose(
        const ScanAxis& latest_xs, const ScanAxis& latest_ys)
    {
        std::vector<double> pixel_x(latest_xs.begin(), latest_xs.end());
        std::vector<double> pixel_y(latest_ys.begin(), latest_ys.end());
        rotationAndTranslation(map_x, map_y, map_theta, pixel_x, pixel_y);
        emit scanUpdated(pixel_x, pixel_y);
        emit predictedPose(map_x, map_y, map_theta);
        if(ros_pub_){
            ros_pub_->publishPoseAndTF(
                map_x, map_y, map_theta,
                odom_x, odom_y, odom_theta, pose_stamp_);
        }
    }
}
