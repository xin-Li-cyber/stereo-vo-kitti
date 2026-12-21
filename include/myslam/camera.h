// ============================================================================
// camera.h —— 针孔相机模型（这里用于“双目相机”）
//
// 这个类只做两件事：
//   1) 保存一台相机的内参（fx, fy, cx, cy）和它相对左目相机的位姿 pose_
//   2) 提供 世界系 <-> 相机系 <-> 像素 之间的坐标变换
//
// 需要记住的符号约定（整个 ch13 都这样用）：
//   T_c_w : 把点从“世界系”变换到“相机系”的 SE3，
//           即 p_c = T_c_w * p_w
//   pose_ : 这台相机相对于“左目相机”的外参
//           左目相机的 pose_ = 单位阵（I）
//           右目相机的 pose_ = 平移了一个 -baseline 的 SE3
//           所以 world2camera = pose_ * T_c_w * p_w
//
// 注意：这里“相机系”用的是普通的右手系，深度是 z 轴；
//       像素系原点在图像左上角，u 向右、v 向下。
// ============================================================================
#pragma once

#ifndef MYSLAM_CAMERA_H
#define MYSLAM_CAMERA_H

#include "myslam/common_include.h"

namespace myslam {

// Pinhole stereo camera model  （针孔双目相机模型）
class Camera {
   public:
    // Eigen 要求：如果类里有固定尺寸、需要 16 字节对齐的 Eigen 成员，
    // 并且在堆上用 new / shared_ptr 分配，就要加这个宏，否则可能在
    // 某些 CPU 指令（SSE/AVX）下发生对齐崩溃。这里 pose_ 的类型 SE3
    // 内部含 Eigen 固定尺寸向量，所以需要它。
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    // 用 shared_ptr 管理相机对象（Dataset 里 cameras_ 存的就是 Camera::Ptr）
    typedef std::shared_ptr<Camera> Ptr;

    // 内参（从 KITTI 的 calib.txt 读出来后，图像若缩小一半，这里也相应缩放）
    double fx_ = 0, fy_ = 0, cx_ = 0, cy_ = 0,
           baseline_ = 0;  // Camera intrinsics（baseline_ 是这台相机到左目的距离）

    SE3 pose_;      // extrinsic, from stereo camera to single camera
                    // 这台相机相对于“左目相机”的位姿（左目为单位阵）
    SE3 pose_inv_;  // inverse of extrinsics（pose_ 的逆，方便反向变换）

    Camera();

    // 构造函数：直接给内参、基线和相对位姿，同时把逆存好。
    Camera(double fx, double fy, double cx, double cy, double baseline,
           const SE3 &pose)
        : fx_(fx), fy_(fy), cx_(cx), cy_(cy), baseline_(baseline), pose_(pose) {
        pose_inv_ = pose_.inverse();
    }

    // 取相对位姿（返回拷贝，开销很小）
    SE3 pose() const { return pose_; }

    // 组装内参矩阵 K = [ fx 0 cx
    //                    0 fy cy
    //                    0  0  1 ]  （3×3）
    // 后面三角化、g2o 投影都会用到它。
    Mat33 K() const {
        Mat33 k;
        k << fx_, 0, cx_, 0, fy_, cy_, 0, 0, 1;
        return k;
    }

    // coordinate transform: world, camera, pixel
    // 下面这六个函数就是三类坐标系之间的互相变换：
    //   world2camera : 世界 → 这台相机
    //   camera2world : 这台相机 → 世界
    //   camera2pixel : 相机系 → 像素（除以深度再乘内参）
    //   pixel2camera : 像素 → 相机系（需要给一个深度 depth，默认 1 表示归一化平面）
    //   pixel2world  : 像素 → 世界（需要位姿 T_c_w 和深度 depth）
    //   world2pixel  : 世界 → 像素（上面两两组合）
    Vec3 world2camera(const Vec3 &p_w, const SE3 &T_c_w);

    Vec3 camera2world(const Vec3 &p_c, const SE3 &T_c_w);

    Vec2 camera2pixel(const Vec3 &p_c);

    Vec3 pixel2camera(const Vec2 &p_p, double depth = 1);

    Vec3 pixel2world(const Vec2 &p_p, const SE3 &T_c_w, double depth = 1);

    Vec2 world2pixel(const Vec3 &p_w, const SE3 &T_c_w);
};

}  // namespace myslam
#endif  // MYSLAM_CAMERA_H
