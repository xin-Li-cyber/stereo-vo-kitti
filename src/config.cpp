// ============================================================================
// config.cpp —— 单例的实现（代码很短，只有 3 个东西）
//
//   SetParameterFile()  打开一个 yaml 文件，存到 file_ 里
//   ~Config()           析构时关闭文件
//   config_ 的静态定义   （不写这一行链接时会报 undefined reference）
//
// 用 OpenCV 的 cv::FileStorage 读 YAML：它支持 %YAML 1.0 语法
// （default.yaml 第一行就是 %YAML:1.0），也支持 "key.subkey" 之类带点的名字，
// 这里 'camera.fx' 就是当普通字符串 key 用的。
// ============================================================================
#include "myslam/config.h"

namespace myslam {
bool Config::SetParameterFile(const std::string &filename) {
    // 第一次调用时创建单例；之后复用
    if (config_ == nullptr)
        config_ = std::shared_ptr<Config>(new Config);
    // 打开 YAML（只读模式）
    config_->file_ = cv::FileStorage(filename.c_str(), cv::FileStorage::READ);
    if (config_->file_.isOpened() == false) {
        LOG(ERROR) << "parameter file " << filename << " does not exist.";
        config_->file_.release();
        return false;
    }
    return true;
}

Config::~Config() {
    if (file_.isOpened())
        file_.release();
}

// 静态成员的“定义”（声明在头文件里）
std::shared_ptr<Config> Config::config_ = nullptr;

}
