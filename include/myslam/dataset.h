// ============================================================================
// dataset.h —— 数据集读取器（KITTI odometry 格式）
//
// 它负责两件事：
//   1) Init()：从 <dataset_dir>/calib.txt 读 4 个投影矩阵 P0..P3，
//      解析出每个相机的内参 K 和相对位姿，构造出 cameras_（4 个 Camera）
//   2) NextFrame()：按索引依次读取 image_0/xxxxxx.png、image_1/xxxxxx.png，
//      缩小一半后打包成一个 Frame 返回
//
// 期望的数据集目录结构（KITTI odometry 序列，如 00 或 05）：
//
//   dataset_dir/                      ← default.yaml 里的 dataset_dir
//     calib.txt                       ← 4 行：P0: ... P1: ... P2: ... P3: ...
//     image_0/
//       000000.png   ← 左图灰度
//       000001.png
//       ...
//     image_1/
//       000000.png   ← 右图灰度
//       ...
//
// 注意：本工程只用 P0/P1（左右两个灰度相机），P2/P3 也读进来但不使用。
// ============================================================================
#ifndef MYSLAM_DATASET_H
#define MYSLAM_DATASET_H
#include "myslam/camera.h"
#include "myslam/common_include.h"
#include "myslam/frame.h"

namespace myslam {

/**
 * 数据集读取
 * 构造时传入配置文件路径，配置文件的dataset_dir为数据集路径
 * Init之后可获得相机和下一帧图像
 */
class Dataset {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    typedef std::shared_ptr<Dataset> Ptr;
    Dataset(const std::string& dataset_path);

    /// 初始化，返回是否成功
    bool Init();

    /// create and return the next frame containing the stereo images
    Frame::Ptr NextFrame();

    /// get camera by id（0/1/2/3 对应 calib.txt 的 P0..P3）
    Camera::Ptr GetCamera(int camera_id) const {
        return cameras_.at(camera_id);
    }

   private:
    std::string dataset_path_;       // 序列目录的路径
    int current_image_index_ = 0;    // 下一帧的编号（0,1,2,...）

    std::vector<Camera::Ptr> cameras_;   // P0~P3 四个相机
};
}  // namespace myslam

#endif
