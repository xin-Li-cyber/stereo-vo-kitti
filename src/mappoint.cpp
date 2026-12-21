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
// mappoint.cpp —— 三个比较简单的实现
//   MapPoint(id, pos)        带 id 与坐标构造
//   CreateNewMappoint()      工厂方法：分配自增 id
//   RemoveObservation(feat)  删除某次观测
// ============================================================================
#include "myslam/mappoint.h"
#include "myslam/feature.h"   // RemoveObservation 里要访问 feat->map_point_

namespace myslam {

// 带参数构造：直接设置 id 和世界坐标
MapPoint::MapPoint(long id, Vec3 position) : id_(id), pos_(position) {}

// 工厂方法：
//   static 局部变量 factory_id 只初始化一次，之后每次调用 +1，
//   于是每个地图点的 id 唯一。new 出来的对象交给 shared_ptr 管理。
MapPoint::Ptr MapPoint::CreateNewMappoint() {
    static long factory_id = 0;
    MapPoint::Ptr new_mappoint(new MapPoint);
    new_mappoint->id_ = factory_id++;
    return new_mappoint;
}

// 移除一次观测：遍历 observations_ 找到和 feat 指向同一个对象的那条，
// 删掉它；同时把该特征里的 map_point_ 清空（reset），计数 -1。
//
// 注意：
//   - iter->lock() 把 weak_ptr 临时变成 shared_ptr 才能比较
//   - 删除后立刻 break，因为只删这一条
//   - feat->map_point_.reset() 就是“这一帧的这个特征以后不再关联这个 3D 点”
void MapPoint::RemoveObservation(std::shared_ptr<Feature> feat) {
    std::unique_lock<std::mutex> lck(data_mutex_);
    for (auto iter = observations_.begin(); iter != observations_.end();
         iter++) {
        if (iter->lock() == feat) {
            observations_.erase(iter);
            feat->map_point_.reset();
            observed_times_--;
            break;
        }
    }
}

}  // namespace myslam
