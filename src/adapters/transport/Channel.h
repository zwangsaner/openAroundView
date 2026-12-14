#pragma once

#include <memory>

#include "Protocol.h"
#include "adapters/PacketView.h"

namespace avm {
namespace wire {
class Channel
{
public:
    static void validateAddress(const std::string& address);
    static std::unique_ptr<Channel> connectTo(const std::string& address);
    static std::unique_ptr<Channel> listenOn(const std::string& address);
    std::unique_ptr<Channel> acceptClient(int timeoutMs = -1) const;
    unsigned port() const;
    Channel(const Channel&) = delete;
    Channel& operator=(const Channel&) = delete;
    ~Channel();

    void send(Kind kind, const Bytes& bytes, const Bytes& payload = {});
    // Scatter/gather one camera access unit without flattening the encoder buffers.
    size_t sendCamera(std::uint64_t id, unsigned side, const PacketView* packets, size_t count);
    void sendJpegs(const Bytes& header, const Frames& packets);
    void sendNv12(const Bytes& header, const Nv12Frames& frames);
    // Read the fixed camera tag separately so the compressed/raw payload
    // starts exactly at the destination device allocation, with no realignment.
    void receiveCamera(std::uint64_t id, unsigned side, const std::function<unsigned char*(size_t)>& allocate);
    void stopReading();
    bool readable() const;
    // Allocator is called only after verifying the message type and size.
    bool receiveInto(
        Kind expected,
        const std::function<unsigned char*(size_t)>& allocate,
        int timeoutMs,
        bool allowEnd = false,
        const Bytes& prefix = {}
    );
    // Only a clean EOF between messages is permitted when allowEnd is set.
    bool receive(Kind expected, Bytes& bytes, int timeoutMs, bool allowEnd = false);

private:
    explicit Channel(int fd);
    int m_fd;
};
} // namespace wire
} // namespace avm
