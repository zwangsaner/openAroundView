#include "AlertTone.h"
#include <SDL.h>
#include <cmath>

namespace avm {
AlertTone::~AlertTone() {
  if (device)
    SDL_CloseAudioDevice(device);
  if (initialized)
    SDL_QuitSubSystem(SDL_INIT_AUDIO);
}
bool AlertTone::open() {
  if (attempted)
    return device != 0;
  attempted = true;
  initialized = SDL_InitSubSystem(SDL_INIT_AUDIO) == 0;
  SDL_AudioSpec spec{};
  spec.freq = 22050;
  spec.format = AUDIO_S16SYS;
  spec.channels = 1;
  spec.samples = 512;
  if (initialized)
    device = SDL_OpenAudioDevice(nullptr, 0, &spec, nullptr, 0);
  if (!device)
    return false;
  samples.resize(spec.freq / 5);
  const double pi = std::acos(-1.);
  for (size_t i = 0; i < samples.size(); ++i)
    samples[i] = int16_t(6500 * std::sin(2 * pi * 820 * i / spec.freq) *
                         std::sin(pi * i / samples.size()));
  SDL_PauseAudioDevice(device, 0);
  return true;
}
bool AlertTone::play(bool warning, double time) {
  if (!warning) {
    last = -10;
    return false;
  }
  if ((time >= last && time - last < .8) || !open() ||
      SDL_GetQueuedAudioSize(device) != 0)
    return false;
  if (SDL_QueueAudio(device, samples.data(),
                     Uint32(samples.size() * sizeof(int16_t))) != 0)
    return false;
  last = time;
  return true;
}
} // namespace avm
