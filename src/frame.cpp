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
// frame.cpp
//   - 带参数构造函数：直接存 id / 时间戳 / 位姿 / 左右图
//   - CreateFrame()：工厂方法，自增 id
//   - SetKeyFrame()：标记为关键帧，并给关键帧单独的自增 id
//
// 注意这里有两个独立的计数器：
//   factory_id       每个 Frame 都递增（包括非关键帧）
//   keyframe_factory_id  只在关键帧时递增
// 所以关键帧 id 是从 0,1,2… 连续编号的，和普通帧 id 不是同一套。
// ============================================================================
#include "myslam/frame.h"

namespace myslam {

Frame::Frame(long id, double time_stamp, const SE3 &pose, const Mat &left, const Mat &right)
        : id_(id), time_stamp_(time_stamp), pose_(pose), left_img_(left), right_img_(right) {}

Frame::Ptr Frame::CreateFrame() {
    static long factory_id = 0;
    Frame::Ptr new_frame(new Frame);
    new_frame->id_ = factory_id++;
    return new_frame;
}

// 把这一帧标记为关键帧：is_keyframe_ = true，并分配关键帧 id。
// 之后 Frontend 会把它插入 Map（InsertKeyFrame），后端优化也会用到。
void Frame::SetKeyFrame() {
    static long keyframe_factory_id = 0;
    is_keyframe_ = true;
    keyframe_id_ = keyframe_factory_id++;
}

}
