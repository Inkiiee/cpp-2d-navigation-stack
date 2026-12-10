#ifndef CPP_2D_SLAM_LATEST_SCAN_MAILBOX_H
#define CPP_2D_SLAM_LATEST_SCAN_MAILBOX_H

#include "bridge.h"

#include <limits>
#include <mutex>
#include <utility>

namespace rcl_scan_match_backend{
    // Keeps at most one pending scan. Producers overwrite stale data while a
    // backend task is scheduled or running, so the Qt event queue cannot grow
    // with one heavy scan-matching task per sensor message.
    class LatestScanMailbox{
    private:
        std::mutex mutex_;
        ScanAxis pending_x_;
        ScanAxis pending_y_;
        double pending_stamp_ = std::numeric_limits<double>::quiet_NaN();
        bool has_pending_ = false;
        bool task_scheduled_ = false;

    public:
        // stamp는 스캔 종료 시각(초). 스캔과 함께 덮어써서 꺼낼 때 항상 그 스캔의 시각이 나온다.
        bool submit(const ScanAxis& xs, const ScanAxis& ys,
                    double stamp = std::numeric_limits<double>::quiet_NaN()){
            std::lock_guard<std::mutex> lock(mutex_);
            pending_x_ = xs;
            pending_y_ = ys;
            pending_stamp_ = stamp;
            has_pending_ = true;

            if(task_scheduled_){
                return false;
            }

            task_scheduled_ = true;
            return true;
        }

        bool takeLatest(ScanAxis& xs, ScanAxis& ys, double& stamp){
            std::lock_guard<std::mutex> lock(mutex_);
            if(!has_pending_){
                return false;
            }

            xs = std::move(pending_x_);
            ys = std::move(pending_y_);
            stamp = pending_stamp_;
            has_pending_ = false;
            return true;
        }

        bool takeLatest(ScanAxis& xs, ScanAxis& ys){
            double stamp = 0.0;
            return takeLatest(xs, ys, stamp);
        }

        // Called after one backend task finishes. Keeping task_scheduled_ set
        // while pending data exists closes the producer/consumer race: either
        // this caller schedules the follow-up task, or a later producer does.
        bool completeProcessing(){
            std::lock_guard<std::mutex> lock(mutex_);
            if(has_pending_){
                return true;
            }

            task_scheduled_ = false;
            return false;
        }
    };
}

#endif
