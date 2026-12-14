#pragma once
#include <SDL_audio.h>
#include <cstdint>
#include <vector>

namespace avm {
class AlertTone {
public:
    AlertTone() = default;
    AlertTone(const AlertTone &) = delete;
    AlertTone &operator=(const AlertTone &) = delete;
    ~AlertTone();
    bool open();
    bool play(bool warning, double time);
private:
    SDL_AudioDeviceID device = 0;
    std::vector<int16_t> samples;
    bool attempted = false, initialized = false;
    double last = -10;
};
}
