// ============================================================================
// map.h —— 地图（全局容器）
//
// Map 里维护两份“全集”和两份“活跃集”：
//   keyframes_         所有关键帧（keyframe_id -> Frame::Ptr）
//   active_keyframes_  当前滑窗内的关键帧（默认最多 7 个）
//   landmarks_         所有地图点（id -> MapPoint::Ptr）
//   active_landmarks_  当前滑窗内的地图点
//
// 为什么要“活跃/全部”两套：
//   前端不断插入关键帧；后端只优化最近一小段（滑窗），所以只需要 active 的；
//   但地图本身要保留全部历史，所以有了全集。
//
// 并发：所有读写都用 data_mutex_ 保护（GetXxx 返回的是拷贝）。
//
// 谁在调用：
//   前端 Frontend::InsertKeyframe() → InsertKeyFrame
//   前端/初始化 → InsertMapPoint
//   后端 Backend::UpdateMap() → 读 GetAllKeyFrames()/GetAllMapPoints() 并优化其中的 active 部分
// ============================================================================
#pragma once
#ifndef MAP_H
#define MAP_H

#include "myslam/common_include.h"
#include "myslam/frame.h"
#include "myslam/mappoint.h"

namespace myslam {

/**
 * @brief 地图
 * 和地图的交互：前端调用InsertKeyframe和InsertMapPoint插入新帧和地图点，后端维护地图的结构，判定outlier/剔除等等
 */
class Map {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    typedef std::shared_ptr<Map> Ptr;
    // 用 unordered_map 存：key 是 id，value 是智能指针
    typedef std::unordered_map<unsigned long, MapPoint::Ptr> LandmarksType;
    typedef std::unordered_map<unsigned long, Frame::Ptr> KeyframesType;

    Map() {}

    /// 增加一个关键帧
    void InsertKeyFrame(Frame::Ptr frame);
    /// 增加一个地图顶点
    void InsertMapPoint(MapPoint::Ptr map_point);

    /// 获取所有地图点
    LandmarksType GetAllMapPoints() {
        std::unique_lock<std::mutex> lck(data_mutex_);
        return landmarks_;
    }
    /// 获取所有关键帧
    KeyframesType GetAllKeyFrames() {
        std::unique_lock<std::mutex> lck(data_mutex_);
        return keyframes_;
    }

    /// 获取激活地图点
    LandmarksType GetActiveMapPoints() {
        std::unique_lock<std::mutex> lck(data_mutex_);
        return active_landmarks_;
    }

    /// 获取激活关键帧
    KeyframesType GetActiveKeyFrames() {
        std::unique_lock<std::mutex> lck(data_mutex_);
        return active_keyframes_;
    }

    /// 清理map中观测数量为零的点
    void CleanMap();

   private:
    // 将旧的关键帧置为不活跃状态
    void RemoveOldKeyframe();

    std::mutex data_mutex_;
    LandmarksType landmarks_;         // all landmarks
    LandmarksType active_landmarks_;  // active landmarks
    KeyframesType keyframes_;         // all key-frames
    KeyframesType active_keyframes_;  // all key-frames

    Frame::Ptr current_frame_ = nullptr;   // 当前正在插入的那一帧（用于判断距离）

    // settings
    int num_active_keyframes_ = 7;  // 激活的关键帧数量（滑窗大小）
};
}  // namespace myslam

#endif  // MAP_H
