#include <chrono>

#include "protocol/Archive.h"

namespace avm {
namespace wire {
using detail::Archive;
using detail::require;

std::int64_t monotonicUs()
{
    return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

Bytes encodeClock(std::int64_t us)
{
    Archive a;
    a(us);
    return std::move(a.output);
}

std::int64_t decodeClock(const Bytes& bytes)
{
    Archive a(bytes);
    std::int64_t us;
    a(us);
    a.finish();
    require(us > 0 && us < INT64_MAX / 4, "Invalid board clock");
    return us;
}

Bytes subscribe(RenderLayers layers, bool separateCameras, bool sessionUpdates)
{
    Bytes bytes{std::uint8_t(layers.wheels), std::uint8_t(layers.underbody)};
    if (separateCameras || sessionUpdates || layers.scene)
        bytes.push_back((separateCameras ? 1 : 0) | (sessionUpdates ? 2 : 0) | (layers.scene ? 4 : 0));
    return bytes;
}

RenderLayers subscription(const Bytes& bytes, bool* separateCameras, bool* sessionUpdates)
{
    const unsigned flags = bytes.size() == 3 ? bytes[2] : 0;
    const unsigned allowed = (separateCameras ? 1u : 0u) | (sessionUpdates ? 2u : 0u) | 4u;
    require(
        (bytes.size() == 2 || (flags && !(flags & ~allowed))) && bytes[0] <= 1 && bytes[1] <= 1,
        "Invalid AVM subscription"
    );
    if (separateCameras)
        *separateCameras = flags & 1;
    if (sessionUpdates)
        *sessionUpdates = flags & 2;
    return {bool(bytes[0]), bool(bytes[1]), bool(flags & 4)};
}
} // namespace wire
} // namespace avm
