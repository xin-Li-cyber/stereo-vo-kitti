// ============================================================================
// frame.h —— 帧（一时刻的左右两张图 + 特征 + 位姿）
//
// 每处理一帧就创建一个 Frame 对象：
//   left_img_/right_img_     左右目灰度图
//   pose_                    当前帧在“世界系”下的位姿（Tcw，世界→相机）
//   features_left_           左图检测到的特征（vector<shared_ptr<Feature>>）
//   features_right_          右图对应特征；没有对应点时该位置为 nullptr
//                            （两个 vector 是“平行的”，下标 i 相互对应）
//
// 说明：
//   - 关键帧：Frame 可以“升级”成关键帧，调用 SetKeyFrame() 会分配
//     一个独立的关键帧 id（keyframe_id_），并在 Map 里被长期保存。
//   - 位姿读写用 pose_mutex_ 保护，因为后端的优化线程可能同时读它。
// ============================================================================
#pragma once

#ifndef MYSLAM_FRAME_H
#define MYSLAM_FRAME_H

#include "myslam/camera.h"
#include "myslam/common_include.h"

namespace myslam {

// forward declare
struct MapPoint;
struct Feature;

/**
 * 帧
 * 每一帧分配独立id，关键帧分配关键帧ID
 */
struct Frame {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    typedef std::shared_ptr<Frame> Ptr;

    unsigned long id_ = 0;           // id of this frame（每帧唯一，自增）
    unsigned long keyframe_id_ = 0;  // id of key frame（只有关键帧才有意义）
    bool is_keyframe_ = false;       // 是否为关键帧
    double time_stamp_;              // 时间戳，暂不使用
    SE3 pose_;                       // Tcw 形式Pose
                                     // 注意方向：p_c = pose_ * p_w（世界→相机）
    std::mutex pose_mutex_;          // Pose数据锁（多线程读写保护）
    cv::Mat left_img_, right_img_;   // stereo images（灰度图）

    // extracted features in left image
    std::vector<std::shared_ptr<Feature>> features_left_;
    // corresponding features in right image, set to nullptr if no corresponding
    // 与 features_left_ 下标对应；左图第 i 个特征在右图的对应点存在这里，
    // 匹配不上时填 nullptr
    std::vector<std::shared_ptr<Feature>> features_right_;

   public:  // data members
    Frame() {}

    Frame(long id, double time_stamp, const SE3 &pose, const Mat &left,
          const Mat &right);

    // set and get pose, thread safe
    // 外面读位姿不要直接访问 pose_，用 Pose()（会加锁并返回拷贝）
    SE3 Pose() {
        std::unique_lock<std::mutex> lck(pose_mutex_);
        return pose_;
    }

    void SetPose(const SE3 &pose) {
        std::unique_lock<std::mutex> lck(pose_mutex_);
        pose_ = pose;
    }

    /// 设置关键帧并分配并键帧id
    void SetKeyFrame();

    /// 工厂构建模式，分配id
    static std::shared_ptr<Frame> CreateFrame();
};

}  // namespace myslam

#endif  // MYSLAM_FRAME_H
