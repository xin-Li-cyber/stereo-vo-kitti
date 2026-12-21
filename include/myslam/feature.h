// ============================================================================
// feature.h —— 2D 特征点（图像上的一个观测）
//
// 一个 Feature 表示“某张图上的一个像素位置”。它可能被关联到一个 MapPoint
// （3D 路标点）——如果还没有关联，map_point_ 就是空的（weak_ptr 过期）。
//
// 关系：
//   Frame     ──shared_ptr──> Feature   （Frame 的 features_left_/right_ 持有）
//   Feature   ──weak_ptr────> Frame     （反向引用，避免循环引用）
//   Feature   ──weak_ptr────> MapPoint  （可能为空：还没三角化）
//   MapPoint  ──弱引用列表──> Feature   （observations_ 记录谁看到了它）
//
// 为什么用 weak_ptr：Frame 拥有 Feature，如果 Feature 又用 shared_ptr 拥有
// Frame，就形成环，两者永远不释放。weak_ptr 只“观察”不“拥有”。
// ============================================================================
//
// Created by gaoxiang on 19-5-2.
//
#pragma once

#ifndef MYSLAM_FEATURE_H
#define MYSLAM_FEATURE_H

#include <memory>
#include <opencv2/features2d.hpp>   // cv::KeyPoint 定义在这里
#include "myslam/common_include.h"

namespace myslam {

// 前向声明：这里只需要知道有 Frame / MapPoint 这两个类型，不必包含它们的头
struct Frame;
struct MapPoint;

/**
 * 2D 特征点
 * 在三角化之后会被关联一个地图点
 */
struct Feature {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    typedef std::shared_ptr<Feature> Ptr;

    std::weak_ptr<Frame> frame_;         // 持有该feature的frame
                                         // 弱引用，防止 Frame<->Feature 循环引用
    cv::KeyPoint position_;              // 2D提取位置
                                         // 注意：这是 OpenCV 的 KeyPoint 类型，
                                         // 最常用的成员是 position_.pt（cv::Point2f，像素坐标）；
                                         // 还有 size/angle/response/octave 等，本工程基本只用 pt
    std::weak_ptr<MapPoint> map_point_;  // 关联地图点
                                         // 没有三角化时为过期（expired）的 weak_ptr

    bool is_outlier_ = false;       // 是否为异常点
                                    // 后端优化时会标记，认为不可靠的点会被剔除
    bool is_on_left_image_ = true;  // 标识是否提在左图，false为右图

   public:
    Feature() {}

    // 构造时只给 frame 和 2D 位置，地图点后面再关联
    Feature(std::shared_ptr<Frame> frame, const cv::KeyPoint &kp)
        : frame_(frame), position_(kp) {}
};
}  // namespace myslam

#endif  // MYSLAM_FEATURE_H
