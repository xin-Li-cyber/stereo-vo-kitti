// ============================================================================
// config.h —— 读取 YAML 配置的“单例类”
//
// 用法（在 main / VisualOdometry 里先调用一次）：
//   myslam::Config::SetParameterFile("./config/default.yaml");
// 之后任何地方都可以：
//   std::string path = Config::Get<std::string>("dataset_dir");
//   int n = Config::Get<int>("num_features");
//
// 为什么用单例（singleton）：
//   整个程序只有一份配置，没必要到处传 Config 对象。
//   config_ 是一个静态的 shared_ptr，全程序共享。
// ============================================================================
#pragma once
#ifndef MYSLAM_CONFIG_H
#define MYSLAM_CONFIG_H

#include "myslam/common_include.h"

namespace myslam {

/**
 * 配置类，使用SetParameterFile确定配置文件
 * 然后用Get得到对应值
 * 单例模式
 */
class Config {
   private:
    static std::shared_ptr<Config> config_;   // 单例实例（定义在 config.cpp）
    cv::FileStorage file_;                    // OpenCV 的 YAML 读取器

    Config() {}  // private constructor makes a singleton
                 // 构造函数私有：外部不能 new Config，只能通过 SetParameterFile

   public:
    ~Config();  // close the file when deconstructing

    // set a new config file（调用一次即可）
    static bool SetParameterFile(const std::string &filename);

    // access the parameter values
    // 模板函数：T 决定返回类型。
    // cv::FileStorage 的 operator[] 返回 cv::FileNode，
    // cv::FileNode 自带到 double/int/string 等类型的隐式转换，
    // 所以这里直接 T(...) 就能拿到对应类型的值。
    template <typename T>
    static T Get(const std::string &key) {
        return T(Config::config_->file_[key]);
    }
};
}  // namespace myslam

#endif  // MYSLAM_CONFIG_H
