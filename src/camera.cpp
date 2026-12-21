// ============================================================================
// camera.cpp —— Camera 类里各个坐标变换的实现
//
// 坐标系的约定（再强调一次）：
//   世界系 p_w  : 3×1，整个地图统一的坐标系
//   相机系 p_c  : 3×1，z 轴是深度方向（针孔相机看向 z 正方向）
//   像素    p_p : 2×1，(u, v)，原点在图像左上角，u 向右 v 向下
//
// 变换链条：
//   p_w --(T_c_w)--> 左目相机系 --(pose_)--> 这台相机系 --(K)--> 像素
//   反向同理。
//
// 注意 pose_ 的含义：对左目相机 pose_ = I（单位阵）；
// 对右目相机 pose_ 是“左目→右目”的刚体变换（差一个基线）。
// 所以右目做 world2camera 时多乘一次 pose_，就自动把点变到右目坐标里。
// ============================================================================
#include "myslam/camera.h"

namespace myslam {

Camera::Camera() {
    // 默认构造函数：什么都不做，成员已经有默认值（内参 0、pose 单位阵）
}

// 世界 → 相机：
//   T_c_w 把 p_w 变到“左目相机系”：T_c_w * p_w
//   再乘 pose_ 变到“当前这台相机系”：pose_ * (T_c_w * p_w)
// 因为 Eigen/Sophus 都是运算符重载，所以写法就是 pose_ * T_c_w * p_w。
Vec3 Camera::world2camera(const Vec3 &p_w, const SE3 &T_c_w) {
    return pose_ * T_c_w * p_w;
}

// 相机 → 世界：world2camera 的逆过程。
//   p_w = (pose_ * T_c_w)^(-1) * p_c
//       = T_c_w^(-1) * pose_^(-1) * p_c
// 所以写成 T_c_w.inverse() * pose_inv_ * p_c。
Vec3 Camera::camera2world(const Vec3 &p_c, const SE3 &T_c_w) {
    return T_c_w.inverse() * pose_inv_ * p_c;
}

// 相机 → 像素（针孔投影）：
//   u = fx * X / Z + cx
//   v = fy * Y / Z + cy
// p_c(0,0) 是 X，p_c(1,0) 是 Y，p_c(2,0) 是 Z（Eigen 用 (行,列) 下标）。
Vec2 Camera::camera2pixel(const Vec3 &p_c) {
    return Vec2(
            fx_ * p_c(0, 0) / p_c(2, 0) + cx_,
            fy_ * p_c(1, 0) / p_c(2, 0) + cy_
    );
}

// 像素 → 相机（反投影）：
//   给定像素 (u,v) 和深度 depth，求相机系下的三维点：
//     X = (u - cx) * Z / fx
//     Y = (v - cy) * Z / fy
//     Z = depth
// depth 默认 1，即“归一化平面”上 z=1 的点（方向向量）。
// 注意：这里的 depth 是相机系的 z 坐标，不是斜距。
Vec3 Camera::pixel2camera(const Vec2 &p_p, double depth) {
    return Vec3(
            (p_p(0, 0) - cx_) * depth / fx_,
            (p_p(1, 0) - cy_) * depth / fy_,
            depth
    );
}

// 世界 → 像素：先世界→相机，再相机→像素。两步拼起来。
// 前端里投影地图点预测它在图像上的位置，就是用这个函数。
Vec2 Camera::world2pixel(const Vec3 &p_w, const SE3 &T_c_w) {
    return camera2pixel(world2camera(p_w, T_c_w));
}

// 像素 → 世界：先像素→相机（用给定深度），再相机→世界。
Vec3 Camera::pixel2world(const Vec2 &p_p, const SE3 &T_c_w, double depth) {
    return camera2world(pixel2camera(p_p, depth), T_c_w);
}

}
