// ============================================================================
// common_include.h —— 整个 myslam 工程的“公共头文件”
//
// 几乎每个 .h/.cpp 都会 #include 它，所以它集中做三件事：
//   1) 引入要用到的标准库（线程、智能指针、容器、字符串……）
//   2) 引入几个外部库：Eigen（矩阵）、Sophus（李群 SE3/SO3）、
//      OpenCV（图像）、glog（日志）
//   3) 用 typedef 给 Eigen 的固定尺寸矩阵/向量起“短名字”
//      （这是本书系列的习惯：后面写 Vec3 而不是 Eigen::Matrix<double,3,1>）
// ============================================================================
#pragma once
#ifndef MYSLAM_COMMON_INCLUDE_H
#define MYSLAM_COMMON_INCLUDE_H

// ------------------------------ 标准库 ------------------------------
// 注意：这里一次性全包含了，省得每个文件再写一遍。
// 例如：
//   std::shared_ptr / std::weak_ptr  -> <memory>   （管理 Frame/MapPoint 的生命周期）
//   std::thread / std::mutex / std::condition_variable -> <thread>/<mutex>/<condition_variable>
//   std::unordered_map / std::map    -> <unordered_map>/<map>（地图里存 关键帧/地图点）
//   std::atomic / std::mutex         -> 线程安全（Viewer 和主线程共享数据）
#include <atomic>
#include <condition_variable>
#include <iostream>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <typeinfo>
#include <unordered_map>
#include <vector>

// ------------------------------ Eigen ------------------------------
// 只包含 Core 与 Geometry 两大部分：
//   Core     : 矩阵/向量基本运算
//   Geometry : 旋转（四元数、旋转矩阵）、变换等
#include <Eigen/Core>
#include <Eigen/Geometry>

// ------------------------------ Eigen 别名（double 矩阵） ------------------------------
// 约定：名字形如 Mat<行>x<列>，如 Mat33 就是 3×3 double 矩阵。
// 固定尺寸（编译期已知）的矩阵在栈上分配、速度快；
// 动态尺寸用 MatXX；向量同理（Vec3 = 3×1 列向量）。
// ch13 实际用得最多的是：Vec2 / Vec3 / Mat33 / SE3 / MatXX / VecX。
typedef Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> MatXX;
typedef Eigen::Matrix<double, 10, 10> Mat1010;
typedef Eigen::Matrix<double, 13, 13> Mat1313;
typedef Eigen::Matrix<double, 8, 10> Mat810;
typedef Eigen::Matrix<double, 8, 3> Mat83;
typedef Eigen::Matrix<double, 6, 6> Mat66;
typedef Eigen::Matrix<double, 5, 3> Mat53;
typedef Eigen::Matrix<double, 4, 3> Mat43;
typedef Eigen::Matrix<double, 4, 2> Mat42;
typedef Eigen::Matrix<double, 3, 3> Mat33;
typedef Eigen::Matrix<double, 2, 2> Mat22;
typedef Eigen::Matrix<double, 8, 8> Mat88;
typedef Eigen::Matrix<double, 7, 7> Mat77;
typedef Eigen::Matrix<double, 4, 9> Mat49;
typedef Eigen::Matrix<double, 8, 9> Mat89;
typedef Eigen::Matrix<double, 9, 4> Mat94;
typedef Eigen::Matrix<double, 9, 8> Mat98;
typedef Eigen::Matrix<double, 8, 1> Mat81;
typedef Eigen::Matrix<double, 1, 8> Mat18;
typedef Eigen::Matrix<double, 9, 1> Mat91;
typedef Eigen::Matrix<double, 1, 9> Mat19;
typedef Eigen::Matrix<double, 8, 4> Mat84;
typedef Eigen::Matrix<double, 4, 8> Mat48;
typedef Eigen::Matrix<double, 4, 4> Mat44;
typedef Eigen::Matrix<double, 3, 4> Mat34;
typedef Eigen::Matrix<double, 14, 14> Mat1414;

// ------------------------------ Eigen 别名（float 矩阵） ------------------------------
typedef Eigen::Matrix<float, 3, 3> Mat33f;
typedef Eigen::Matrix<float, 10, 3> Mat103f;
typedef Eigen::Matrix<float, 2, 2> Mat22f;
typedef Eigen::Matrix<float, 3, 1> Vec3f;
typedef Eigen::Matrix<float, 2, 1> Vec2f;
typedef Eigen::Matrix<float, 6, 1> Vec6f;
typedef Eigen::Matrix<float, 1, 8> Mat18f;
typedef Eigen::Matrix<float, 6, 6> Mat66f;
typedef Eigen::Matrix<float, 8, 8> Mat88f;
typedef Eigen::Matrix<float, 8, 4> Mat84f;
typedef Eigen::Matrix<float, 6, 6> Mat66f;
typedef Eigen::Matrix<float, 4, 4> Mat44f;
typedef Eigen::Matrix<float, 12, 12> Mat1212f;
typedef Eigen::Matrix<float, 13, 13> Mat1313f;
typedef Eigen::Matrix<float, 10, 10> Mat1010f;
typedef Eigen::Matrix<float, 9, 9> Mat99f;
typedef Eigen::Matrix<float, 4, 2> Mat42f;
typedef Eigen::Matrix<float, 6, 2> Mat62f;
typedef Eigen::Matrix<float, 1, 2> Mat12f;
typedef Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic> MatXXf;
typedef Eigen::Matrix<float, 14, 14> Mat1414f;

// ------------------------------ Eigen 别名（double 向量，列向量） ------------------------------
// 例：Vec3 v; v << 1,2,3; 取第 0 个分量用 v(0,0)。
typedef Eigen::Matrix<double, 14, 1> Vec14;
typedef Eigen::Matrix<double, 13, 1> Vec13;
typedef Eigen::Matrix<double, 10, 1> Vec10;
typedef Eigen::Matrix<double, 9, 1> Vec9;
typedef Eigen::Matrix<double, 8, 1> Vec8;
typedef Eigen::Matrix<double, 7, 1> Vec7;
typedef Eigen::Matrix<double, 6, 1> Vec6;
typedef Eigen::Matrix<double, 5, 1> Vec5;
typedef Eigen::Matrix<double, 4, 1> Vec4;
typedef Eigen::Matrix<double, 3, 1> Vec3;
typedef Eigen::Matrix<double, 2, 1> Vec2;
typedef Eigen::Matrix<double, Eigen::Dynamic, 1> VecX;
typedef Eigen::Matrix<float, 12, 1> Vec12f;
typedef Eigen::Matrix<float, 8, 1> Vec8f;
typedef Eigen::Matrix<float, 10, 1> Vec10f;
typedef Eigen::Matrix<float, 4, 1> Vec4f;
typedef Eigen::Matrix<float, 12, 1> Vec12f;
typedef Eigen::Matrix<float, 13, 1> Vec13f;
typedef Eigen::Matrix<float, 9, 1> Vec9f;
typedef Eigen::Matrix<float, Eigen::Dynamic, 1> VecXf;
typedef Eigen::Matrix<float, 14, 1> Vec14f;

// ------------------------------ Sophus 李群 ------------------------------
// SE3：旋转+平移（刚体变换，4×4 矩阵的紧凑表示）
// SO3：只有旋转（3×3 旋转矩阵的紧凑表示）
// 用 double 版本，起名 SE3 / SO3。
// 用法：SE3 T;  T * p;  T.inverse();  T.rotationMatrix();  T.translation();
#include <sophus/se3.hpp>
#include <sophus/so3.hpp>

typedef Sophus::SE3d SE3;
typedef Sophus::SO3d SO3;

// ------------------------------ OpenCV ------------------------------
// ch13 只用到 OpenCV 的“核心”部分（图像 Mat 及其操作），
// 用到了 cv::Mat / cv::imread / cv::resize / cv::cvtColor 等，
// 这些在 <opencv2/core/core.hpp> 以及后面各自 .cpp 中再单独包含的模块里。
#include <opencv2/core/core.hpp>

using cv::Mat;

// ------------------------------ glog 日志 ------------------------------
// 提供 LOG(INFO) / LOG(WARNING) / LOG(ERROR) 等，写日志用。
// 例：LOG(INFO) << "Camera " << i << " extrinsics: " << t.transpose();
#include <glog/logging.h>

#endif  // MYSLAM_COMMON_INCLUDE_H
