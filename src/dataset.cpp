// ============================================================================
// dataset.cpp —— 读 calib.txt 与左右图像
//
// 两个函数：
//   Init()      读取 calib.txt 的 4 行投影矩阵 P0..P3，生成 4 个 Camera
//   NextFrame() 读取当前索引的左右图 → 缩小一半 → 生成一个 Frame
//
// calib.txt 的一行长这样（KITTI odometry 格式）：
//   P0: 718.856 0 607.1928 0 0 718.856 185.2157 0 0 0 1 0
//   P1: 718.856 0 607.1928 -386.1448 0 718.856 185.2157 0 0 0 1 0
// 即 P = [ fx 0 cx tx
//           0 fy cy ty
//           0  0  1  0 ]
// 其中 (tx,ty) 与基线有关：tx = -fx * baseline。
//
// 这里的处理：
//   K 取 P 的前 3 列（3x3），t 取 P 的第 4 列（3x1），
//   t = K⁻¹ * [tx, ty, 0]ᵀ（对 P1 得到 (-baseline, 0, 0) 左右）
//   然后 K、t 都建成 Camera：pose = SE3(SO3(), t) —— 这就是上一部分
//   讲的“左目→右目”的相对位姿。
//   最后 K 乘 0.5，因为 NextFrame() 会把图像缩小一半，内参也要跟着缩小。
// ============================================================================
#include "myslam/dataset.h"
#include "myslam/frame.h"

#include <boost/format.hpp>
#include <fstream>
#include <opencv2/opencv.hpp>
using namespace std;

namespace myslam {

Dataset::Dataset(const std::string& dataset_path)
    : dataset_path_(dataset_path) {}

bool Dataset::Init() {
    // read camera intrinsics and extrinsics
    ifstream fin(dataset_path_ + "/calib.txt");
    if (!fin) {
        LOG(ERROR) << "cannot find " << dataset_path_ << "/calib.txt!";
        return false;
    }

    for (int i = 0; i < 4; ++i) {
        // 读 3 字符的相机名，例如 "P0:"
        char camera_name[3];
        for (int k = 0; k < 3; ++k) {
            fin >> camera_name[k];
        }
        // 之后是 12 个数
        double projection_data[12];
        for (int k = 0; k < 12; ++k) {
            fin >> projection_data[k];
        }
        // 前 3 列组成 K（跳过第 4 列的平移）
        Mat33 K;
        K << projection_data[0], projection_data[1], projection_data[2],
            projection_data[4], projection_data[5], projection_data[6],
            projection_data[8], projection_data[9], projection_data[10];
        // 第 4 列是平移项（投影矩阵里的 t）
        Vec3 t;
        t << projection_data[3], projection_data[7], projection_data[11];
        // 把“像素尺度”的平移换算成“米”：t = K⁻¹ * t
        // （因为 P = K [R | t]，第 4 列实际是 K * t）
        t = K.inverse() * t;
        // 图像会缩小一半（NextFrame 里做 resize 0.5），内参也要乘 0.5
        K = K * 0.5;
        Camera::Ptr new_camera(new Camera(K(0, 0), K(1, 1), K(0, 2), K(1, 2),
                                          t.norm(), SE3(SO3(), t)));
        cameras_.push_back(new_camera);
        LOG(INFO) << "Camera " << i << " extrinsics: " << t.transpose();
    }
    fin.close();
    current_image_index_ = 0;
    return true;
}

Frame::Ptr Dataset::NextFrame() {
    // 格式：image_0/000000.png（左）、image_1/000000.png（右）
    boost::format fmt("%s/image_%d/%06d.png");
    cv::Mat image_left, image_right;
    // read images（以灰度方式读取）
    image_left =
        cv::imread((fmt % dataset_path_ % 0 % current_image_index_).str(),
                   cv::IMREAD_GRAYSCALE);
    image_right =
        cv::imread((fmt % dataset_path_ % 1 % current_image_index_).str(),
                   cv::IMREAD_GRAYSCALE);

    if (image_left.data == nullptr || image_right.data == nullptr) {
        LOG(WARNING) << "cannot find images at index " << current_image_index_;
        return nullptr;   // 读不到图 → 返回空，主循环据此结束
    }

    // 缩小一半（为了速度；内参在 Init 里也相应乘了 0.5）
    cv::Mat image_left_resized, image_right_resized;
    cv::resize(image_left, image_left_resized, cv::Size(), 0.5, 0.5,
               cv::INTER_NEAREST);
    cv::resize(image_right, image_right_resized, cv::Size(), 0.5, 0.5,
               cv::INTER_NEAREST);

    // 新建一帧并填入左右图；索引 +1
    auto new_frame = Frame::CreateFrame();
    new_frame->left_img_ = image_left_resized;
    new_frame->right_img_ = image_right_resized;
    current_image_index_++;
    return new_frame;
}

}  // namespace myslam
