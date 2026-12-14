#pragma once

#include <opencv2/core.hpp>

#include <memory>
#include <string>

namespace avm {
class VideoOutput {
  public:
    VideoOutput(const std::string &device, const std::string &standard, cv::Size size);
    ~VideoOutput();
    void send(const cv::Mat &image);

  private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};
} // namespace avm
