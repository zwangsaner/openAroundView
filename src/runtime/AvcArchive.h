#pragma once
#include "adapters/transport/BoardClient.h"

namespace osv {
class AvcWriter
{
    struct Segment;
    std::string directory;
    std::unique_ptr<Segment> active;

public:
    explicit AvcWriter(std::string dir);
    ~AvcWriter();
    bool append(const avm::BoardClient::AccessUnits&, double seconds, cv::Size size);
    bool finish();
    static bool recognizes(const std::string& name);
};

class AvcPlayer
{
    struct Reader;
    std::unique_ptr<Reader> video;

public:
    explicit AvcPlayer(const std::string& path);
    ~AvcPlayer();
    float duration() const;
    bool read(float position, avm::Frames&);
};
} // namespace osv
