#pragma once
#include <string>
#include <vector>

#include "avm/Rig.h"

namespace avm {
namespace calibration {

// Only image gradients above the horizon. No camera rotation, vehicle
// position, timestamps, lane markings or proposed corrections in the bank.
struct SceneMatch
{
    int index = -1;
    double delta = 0, correlation = 0;
};

class SceneReference
{
public:
    explicit SceneReference(const Rig& rig);

    bool ready() const
    {
        return !bank.empty();
    }

    void sample(const Frames& gray);
    bool commit();

    void discard()
    {
        samples.clear();
    }

    void reset();
    void load(const std::string& bytes);
    std::string encode() const;
    SceneMatch match(const Frames& gray, int missing) const;

private:
    cv::Mat profile(const cv::Mat& gray, int camera) const;
    Frames maps, valid;
    std::vector<Frames> samples, bank;
    bool external = false;
};
} // namespace calibration
} // namespace avm
