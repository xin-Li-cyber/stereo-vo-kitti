// ============================================================================
// mappoint.h —— 地图点（3D 路标点）
//
// MapPoint 就是“世界坐标系里的一个三维点”，它被若干 Feature 观测到
// （observations_ 里记录着这些观测）。它由 Map 持有（shared_ptr），
// 特征通过 weak_ptr 引用它。
//
// 关键成员：
//   id_             全局唯一编号（工厂方法分配）
//   pos_            世界坐标
//   observations_   “谁看到过我”的列表（weak_ptr<Feature>）
//   observed_times_ 被观测次数（Map 清理时会看它是否为 0）
//   data_mutex_     互斥锁：后端优化线程、Viewer 线程可能同时读写 pos_
//
// 线程安全：Pos()/SetPos()/AddObservation()/GetObs() 都在锁内访问，
// 因为这是多线程程序（主线程前端 + 后端优化线程 + 可视化线程）。
// ============================================================================
#pragma once
#ifndef MYSLAM_MAPPOINT_H
#define MYSLAM_MAPPOINT_H

#include "myslam/common_include.h"

namespace myslam {

// 前向声明
struct Frame;

struct Feature;

/**
 * 路标点类
 * 特征点在三角化之后形成路标点
 */
struct MapPoint {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    typedef std::shared_ptr<MapPoint> Ptr;
    unsigned long id_ = 0;  // ID（由 CreateNewMappoint 工厂分配，自增）
    bool is_outlier_ = false;
    Vec3 pos_ = Vec3::Zero();  // Position in world（世界坐标）
    std::mutex data_mutex_;    // 保护 pos_ / observations_ / observed_times_
    int observed_times_ = 0;  // being observed by feature matching algo.
                              // 被观测的次数（AddObservation +1，RemoveObservation -1）
    std::list<std::weak_ptr<Feature>> observations_;
                              // 观测列表：所有看到这个点的 Feature（弱引用）
                              // 不用 vector 是为了删除任意元素方便

    MapPoint() {}

    MapPoint(long id, Vec3 position);

    // 读坐标（加锁）
    Vec3 Pos() {
        std::unique_lock<std::mutex> lck(data_mutex_);
        return pos_;
    }

    // 写坐标（加锁）——后端优化后会更新它
    void SetPos(const Vec3 &pos) {
        std::unique_lock<std::mutex> lck(data_mutex_);
        pos_ = pos;
    };

    // 添加一次观测：把这个 Feature 放进 observations_，计数 +1
    void AddObservation(std::shared_ptr<Feature> feature) {
        std::unique_lock<std::mutex> lck(data_mutex_);
        observations_.push_back(feature);
        observed_times_++;
    }

    // 移除某个观测（比如删关键帧时）；实现见 mappoint.cpp
    void RemoveObservation(std::shared_ptr<Feature> feat);

    // 取观测列表（返回拷贝，避免外部直接改内部容器）
    std::list<std::weak_ptr<Feature>> GetObs() {
        std::unique_lock<std::mutex> lck(data_mutex_);
        return observations_;
    }

    // factory function（工厂方法）：创建新地图点并自动分配 id
    static MapPoint::Ptr CreateNewMappoint();
};
}  // namespace myslam

#endif  // MYSLAM_MAPPOINT_H
