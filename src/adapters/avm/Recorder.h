#pragma once
#include "avm/Types.h"
#include <opencv2/videoio.hpp>

namespace avm {
bool isFinishedRecording(const std::string &name);

class Recorder {
  public:
    Recorder(const std::string &directory, double fps, double segmentSeconds, uint64_t capacity);
    ~Recorder();
    void append(const Frames &raw, const Vehicle &vehicle, double time);
    void finish();

  private:
    void makeRoom(uint64_t activeBytes, uint64_t reserve);
    void closeSegment();
    void writeFrame(const cv::Mat &image);
    std::string m_dir, m_partial, m_final;
    cv::VideoWriter m_writer;
    cv::Mat m_lastImage;
    int64_t m_written = 0, m_segmentFirst = 0;
    double m_previousTime = -1;
    double m_fps, m_duration, m_since = 0;
    uint64_t m_capacity, m_retainedBytes;
    int m_lock = -1;
    size_t m_count = 0;
};
} // namespace avm
