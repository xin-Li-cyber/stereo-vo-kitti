//
// Created by gaoxiang on 19-5-4.
//
#include "myslam/visual_odometry.h"
#include <chrono>
#include <fstream>
#include <iomanip>
#include <thread>
#include "myslam/config.h"

namespace myslam {

VisualOdometry::VisualOdometry(std::string &config_path)
    : config_file_path_(config_path) {}

bool VisualOdometry::Init() {
    // read from config file
    if (Config::SetParameterFile(config_file_path_) == false) {
        return false;
    }

    dataset_ =
        Dataset::Ptr(new Dataset(Config::Get<std::string>("dataset_dir")));
    CHECK_EQ(dataset_->Init(), true);

    // create components and links
    frontend_ = Frontend::Ptr(new Frontend);
    backend_ = Backend::Ptr(new Backend);
    map_ = Map::Ptr(new Map);
    viewer_ = Viewer::Ptr(new Viewer);

    frontend_->SetBackend(backend_);
    frontend_->SetMap(map_);
    frontend_->SetViewer(viewer_);
    frontend_->SetCameras(dataset_->GetCamera(0), dataset_->GetCamera(1));

    backend_->SetMap(map_);
    backend_->SetCameras(dataset_->GetCamera(0), dataset_->GetCamera(1));

    viewer_->SetMap(map_);

    // 清空上一次的轨迹文件（每次运行重新记录）
    std::ofstream("trajectory.txt", std::ios::trunc).close();

    return true;
}

void VisualOdometry::Run() {
    while (1) {
        LOG(INFO) << "VO is running";
        if (Step() == false) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }

    backend_->Stop();
    viewer_->Close();

    LOG(INFO) << "VO exit";
}

bool VisualOdometry::Step() {
    Frame::Ptr new_frame = dataset_->NextFrame();
    if (new_frame == nullptr) return false;

    auto t1 = std::chrono::steady_clock::now();
    bool success = frontend_->AddFrame(new_frame);
    auto t2 = std::chrono::steady_clock::now();
    auto time_used =
        std::chrono::duration_cast<std::chrono::duration<double>>(t2 - t1);
    LOG(INFO) << "VO cost time: " << time_used.count() << " seconds.";

    // 保存轨迹（TUM 格式）：id tx ty tz qx qy qz qw
    if (success) {
        SE3 Twc = new_frame->Pose().inverse();
        Eigen::Quaterniond q(Twc.rotationMatrix());
        std::ofstream fout("trajectory.txt", std::ios::app);
        fout << std::setprecision(9)
             << new_frame->id_ << " "
             << Twc.translation().x() << " " << Twc.translation().y() << " "
             << Twc.translation().z() << " "
             << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << "\n";
    }

    return success;
}

}  // namespace myslam
