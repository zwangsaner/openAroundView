#pragma once
#include <cstddef>

namespace avm {
// Borrowed until the synchronous packet consumer returns.
struct PacketView
{
    const unsigned char* data;
    std::size_t size;
};
} // namespace avm
