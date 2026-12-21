# 双目视觉里程计（基于《视觉 SLAM 十四讲》第 13 章）

> 基于 [gaoxiang12/slambook2](https://github.com/gaoxiang12/slambook2) 第 13 章示例的个人复现、编译适配与评测。
> 仅用于学习与展示，非官方代码。

## 简介

输入左右目灰度图像序列 + 标定文件，输出每帧相机位姿与稀疏 3D 地图点。

处理流程：

1. 左右目 LK 光流匹配 + 三角化建立初始地图；
2. 帧间 LK 光流 + PnP（g2o）估计当前帧位姿；
3. PnP 内点数不足（< 80）时升级为关键帧：补特征、右图匹配、三角化新点；
4. 后端在独立线程对最近 7 个关键帧做滑窗局部 BA（g2o + Huber 核）；
5. Pangolin / OpenCV 可视化。

![front-end flow](docs/stereo_vo_flow.png)

## 结果（KITTI odometry 05）

数据：KITTI odometry sequence 05（2761 帧，灰度双目，输入图像缩小到 1/2）；使用该工程默认参数（num_features=150，初始化≥50，滑窗 7 帧）。系统**无回环检测、无全局位姿图**。

| 指标 | 数值 |
|---|---|
| 处理帧数 | 2761 |
| 估计轨迹长度 | 2235.1 m |
| 真值轨迹长度 | 2205.6 m（估计长度 +1.34%） |
| SE(3) 对齐后 ATE RMSE | 46.0 m |
| ATE 均值 / 最大值 | 40.1 m / 86.5 m |
| 终点位置误差（对齐后） | 84.7 m |

评估方法：真值取 KITTI odometry poses（`poses/05.txt`）；与估计轨迹做 Umeyama SE(3) 对齐（不缩放）后计算逐帧位置误差 RMSE。由于只有滑窗局部 BA、没有回环，长距离会累积漂移。

![ATE](results/ate_plot.png)
![trajectory](results/trajectory_plot.png)

## 与原书示例的差异

仅做了少量适配与可观测性增强，**前端 / 后端算法核心逻辑未改动**：

- 编译 / 兼容：CMake 改为 C++17，OpenCV 使用 4.x（`find_package(OpenCV REQUIRED)`）；`CV_FILLED` → `cv::FILLED`，`CV_GRAY2BGR` → `cv::COLOR_GRAY2BGR`；补充 g2o 相关链接依赖（`fmt` 等）。
- 增加每帧 15 ms 的 sleep（`src/visual_odometry.cpp`，仅用于让可视化过程更易观察，可自行删除或调整）。
- 增加轨迹保存：每帧写入 `trajectory.txt`，格式为 `id tx ty tz qx qy qz qw`（`T_wc`，相机在世界系中的位姿）。
- 增加 `tools/eval_ate.py`：与 KITTI 真值对比、计算 ATE（依赖 numpy）。

## 目录结构

```
.
├── app/                  # run_kitti_stereo 主程序
├── config/default.yaml   # 数据路径与特征数等参数
├── docs/                 # 流程图
├── include/myslam/       # 头文件
├── results/              # 本次运行结果（轨迹、图、指标）
├── src/                  # 实现
├── test/                 # test_triangulation
├── tools/eval_ate.py     # ATE 评估脚本
├── cmake_modules/
├── CMakeLists.txt
└── LICENSE
```

## 如何运行

环境（本次运行）：Ubuntu 22.04（WSL2）、OpenCV 4.5.4、C++17、Eigen3、Sophus、Pangolin、g2o、glog、gflags、CSparse、GTest。

1. 下载 KITTI odometry 灰度数据（这里用序列 05）：[KITTI odometry](https://www.cvlibs.net/datasets/kitti/eval_odometry.php)
   - 需要的文件：`image_0/`、`image_1/`、`calib.txt`（帧编号为 6 位，如 `image_0/000000.png`）
   - 若要评估：还需要官方 `data_odometry_poses.zip` 中的 `poses/05.txt`
2. 修改 `config/default.yaml` 的 `dataset_dir` 为你的序列目录。
3. 编译并运行：

```bash
mkdir build && cd build
cmake ..
make -j2
cd ..
./bin/test_triangulation
./bin/run_kitti_stereo --config_file=./config/default.yaml
```

运行结束后，当前目录会生成 `trajectory.txt`；终端日志可用 `2>&1 | tee run.log` 保存。

4. 与真值对比（可选）：

```bash
python3 tools/eval_ate.py trajectory.txt /path/to/poses/05.txt
```

（需要 numpy）

## 备注 / 已知限制

- 这是《视觉 SLAM 十四讲》第 13 章的教学型简化系统：**没有回环检测、没有全局位姿图、没有重定位**。
- 原书该版本的 `Frontend::Reset()` 为空实现：一旦触发 LOST，不会自动恢复。
- 关键帧条件：PnP 内点数 < 80；后端只优化最近 7 个关键帧及其地图点。
- 输入图像做了 0.5 倍缩放（`Dataset` 中同时把 K 乘了 0.5）。
- 本仓库**不包含 KITTI 数据**（图像、标定、真值位姿）；请自行从 KITTI 官网下载，并遵守其数据许可（仅学术 / 非商业用途）。

## 致谢

- 原始代码：[slambook2](https://github.com/gaoxiang12/slambook2) 第 13 章（Author: 高翔 / Xiang Gao，MIT License）。
- 本项目在其基础上做了编译适配、轨迹记录与评估；修改部分同样以 MIT License 发布。
