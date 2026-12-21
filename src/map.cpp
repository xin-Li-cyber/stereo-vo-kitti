/*
 * <one line to give the program's name and a brief idea of what it does.>
 * Copyright (C) 2016  <copyright holder> <email>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 *
 */

// ============================================================================
// map.cpp —— 地图的增删清理
//
// 两个插入函数结构一样：
//   - 如果 key 不在 map 里 → insert
//   - 如果 key 已存在     → 用下标赋值覆盖
// 这样写是为了“幂等”：同一个 id 重复插入不会出错。
//
// 关键点：InsertKeyFrame 之后如果活跃关键帧超过 7 个，就调用
// RemoveOldKeyframe() 把最“没用”的那个移出活跃集（并删掉它对地图点的观测）。
// ============================================================================
#include "myslam/map.h"
#include "myslam/feature.h"

namespace myslam {

void Map::InsertKeyFrame(Frame::Ptr frame) {
    current_frame_ = frame;
    if (keyframes_.find(frame->keyframe_id_) == keyframes_.end()) {
        keyframes_.insert(make_pair(frame->keyframe_id_, frame));
        active_keyframes_.insert(make_pair(frame->keyframe_id_, frame));
    } else {
        keyframes_[frame->keyframe_id_] = frame;
        active_keyframes_[frame->keyframe_id_] = frame;
    }

    // 活跃关键帧超过上限（默认 7）→ 踢掉最旧/最近的（见 RemoveOldKeyframe）
    if (active_keyframes_.size() > num_active_keyframes_) {
        RemoveOldKeyframe();
    }
}

void Map::InsertMapPoint(MapPoint::Ptr map_point) {
    if (landmarks_.find(map_point->id_) == landmarks_.end()) {
        landmarks_.insert(make_pair(map_point->id_, map_point));
        active_landmarks_.insert(make_pair(map_point->id_, map_point));
    } else {
        landmarks_[map_point->id_] = map_point;
        active_landmarks_[map_point->id_] = map_point;
    }
}

// 从活跃关键帧里挑一个删掉：
//   计算每个活跃关键帧与当前帧的“距离”（SE3 的 log 的模长），
//   如果存在非常近的帧（< 0.2），优先删最近的（说明它和当前帧信息重复）；
//   否则删最远的（它提供的新信息最少）。
// 删除时不只是从 map 里 erase，还要把这些特征对地图点的观测也去掉，
// 最后调用 CleanMap() 清理没被观测的地图点。
void Map::RemoveOldKeyframe() {
    if (current_frame_ == nullptr) return;
    // 寻找与当前帧最近与最远的两个关键帧
    double max_dis = 0, min_dis = 9999;
    double max_kf_id = 0, min_kf_id = 0;
    auto Twc = current_frame_->Pose().inverse();   // 世界→相机 的逆 = 相机→世界
    for (auto& kf : active_keyframes_) {
        if (kf.second == current_frame_) continue;
        // (kf.Pose() * Twc) = 当前帧→该关键帧 的相对变换；
        // .log() 得到 6 维李代数（旋转+平移），.norm() 作为“距离”
        auto dis = (kf.second->Pose() * Twc).log().norm();
        if (dis > max_dis) {
            max_dis = dis;
            max_kf_id = kf.first;
        }
        if (dis < min_dis) {
            min_dis = dis;
            min_kf_id = kf.first;
        }
    }

    const double min_dis_th = 0.2;  // 最近阈值
    Frame::Ptr frame_to_remove = nullptr;
    if (min_dis < min_dis_th) {
        // 如果存在很近的帧，优先删掉最近的
        frame_to_remove = keyframes_.at(min_kf_id);
    } else {
        // 删掉最远的
        frame_to_remove = keyframes_.at(max_kf_id);
    }

    LOG(INFO) << "remove keyframe " << frame_to_remove->keyframe_id_;
    // remove keyframe and landmark observation
    active_keyframes_.erase(frame_to_remove->keyframe_id_);
    // 左目特征：若有对应的地图点，就让地图点删掉这次观测
    for (auto feat : frame_to_remove->features_left_) {
        auto mp = feat->map_point_.lock();
        if (mp) {
            mp->RemoveObservation(feat);
        }
    }
    // 右目特征同理（features_right_ 里可能有 nullptr，要跳过）
    for (auto feat : frame_to_remove->features_right_) {
        if (feat == nullptr) continue;
        auto mp = feat->map_point_.lock();
        if (mp) {
            mp->RemoveObservation(feat);
        }
    }

    CleanMap();
}

// 清理：遍历 active_landmarks_，把观测次数为 0 的点删掉。
// 用迭代器写法：erase 返回下一个有效迭代器，所以不 ++。
void Map::CleanMap() {
    int cnt_landmark_removed = 0;
    for (auto iter = active_landmarks_.begin();
         iter != active_landmarks_.end();) {
        if (iter->second->observed_times_ == 0) {
            iter = active_landmarks_.erase(iter);
            cnt_landmark_removed++;
        } else {
            ++iter;
        }
    }
    LOG(INFO) << "Removed " << cnt_landmark_removed << " active landmarks";
}

}  // namespace myslam
