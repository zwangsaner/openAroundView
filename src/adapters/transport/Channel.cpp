#include "Channel.h"

#include <arpa/inet.h>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <netinet/tcp.h>
#include <poll.h>
#include <stdexcept>
#include <sys/socket.h>
#include <sys/uio.h>
#include <system_error>
#include <unistd.h>

namespace avm {
namespace wire {
namespace {
using Clock = std::chrono::steady_clock;
constexpr std::uint32_t Magic = 0x4f535641; // OSVA
constexpr std::uint32_t Version = 1;
constexpr int TimeoutMs = 2000;

void check(int rc, const char* what)
{
    if (rc < 0)
        throw std::system_error(errno, std::generic_category(), what);
}

sockaddr_in endpoint(const std::string& address, bool listener)
{
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    const auto colon = address.rfind(':');
    const auto port = address.substr(colon + 1);
    if (colon == std::string::npos || port.empty() || port.size() > 5
        || port.find_first_not_of("0123456789") != std::string::npos
        || inet_pton(AF_INET, address.substr(0, colon).c_str(), &addr.sin_addr) != 1)
        throw std::invalid_argument("Expected IPv4:port for AVM service");
    const int number = std::stoi(port);
    if (number > 65535 || (!listener && number == 0))
        throw std::invalid_argument("Invalid AVM service port");
    addr.sin_port = htons(number);
    return addr;
}

void waitFor(int fd, short events, Clock::time_point deadline)
{
    pollfd item{fd, events, 0};
    for (;;) {
        const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()).count();
        if (left <= 0)
            throw std::runtime_error("AVM service timeout");
        const int rc = poll(&item, 1, int(left));
        if (rc < 0 && errno == EINTR)
            continue;
        check(rc, "AVM socket poll");
        if (rc)
            return;
    }
}

bool readAll(int fd, void* data, size_t size, Clock::time_point deadline, bool allowEnd)
{
    auto* p = static_cast<unsigned char*>(data);
    while (size) {
        const auto n = recv(fd, p, size, MSG_DONTWAIT);
        if (n < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) {
            waitFor(fd, POLLIN, deadline);
            continue;
        }
        check(n, "AVM receive");
        if (!n) {
            if (allowEnd)
                return false;
            throw std::runtime_error("AVM connection interrupted");
        }
        allowEnd = false;
        size -= n;
        p += n;
    }
    return true;
}

void writeAll(int fd, iovec* parts, size_t count)
{
    const auto deadline = Clock::now() + std::chrono::milliseconds(TimeoutMs);
    while (count) {
        msghdr message{};
        message.msg_iov = parts;
        message.msg_iovlen = count;
        const auto n = sendmsg(fd, &message, MSG_DONTWAIT | MSG_NOSIGNAL);
        if (n < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) {
            waitFor(fd, POLLOUT, deadline);
            continue;
        }
        check(n, "AVM send");
        if (!n)
            throw std::runtime_error("AVM connection closed");
        size_t sent = n;
        while (count && sent >= parts->iov_len) {
            sent -= parts->iov_len;
            ++parts;
            --count;
        }
        if (sent && count) {
            parts->iov_base = static_cast<uchar*>(parts->iov_base) + sent;
            parts->iov_len -= sent;
        }
    }
}

size_t limit(Kind kind)
{
    switch (kind) {
        case Kind::Sensor:
            return 4096;
        case Kind::Configure:
            return 16384;
        case Kind::Subscribe:
            return 3;
        case Kind::Camera:
            return 8 * 1024 * 1024 + CameraTagSize;
        case Kind::Clock:
            return 8;
        case Kind::Video:
            return MaxBytes;
        case Kind::Ready:
            return 1; // Optional decoder priming handshake.
        case Kind::Input:
            return MaxBytes;
        case Kind::Result:
            return 4 * 1024 * 1024;
        case Kind::Error:
            return 1024;
    }
    throw std::runtime_error("Unknown AVM message");
}
} // namespace

Channel::Channel(int fd)
    : m_fd(fd)
{
    check(fd, "AVM socket");
    const int yes = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof yes);
}

Channel::~Channel()
{
    close(m_fd);
}

void Channel::validateAddress(const std::string& address)
{
    endpoint(address, false);
}

std::unique_ptr<Channel> Channel::connectTo(const std::string& address)
{
    const auto addr = endpoint(address, false);
    std::unique_ptr<Channel> channel(new Channel(socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK, 0)));
    const int fd = channel->m_fd;
    const int rc = connect(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof addr);
    if (rc < 0 && errno == EINPROGRESS) {
        waitFor(fd, POLLOUT, Clock::now() + std::chrono::milliseconds(TimeoutMs));
        int error = 0;
        socklen_t size = sizeof error;
        check(getsockopt(fd, SOL_SOCKET, SO_ERROR, &error, &size), "AVM connect");
        if (error)
            throw std::system_error(error, std::generic_category(), "AVM connect");
    } else
        check(rc, "AVM connect");
    return channel;
}

std::unique_ptr<Channel> Channel::listenOn(const std::string& address)
{
    const auto addr = endpoint(address, true);
    std::unique_ptr<Channel> channel(new Channel(socket(AF_INET, SOCK_STREAM, 0)));
    const int yes = 1;
    check(setsockopt(channel->m_fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof yes), "AVM reuse");
    check(bind(channel->m_fd, reinterpret_cast<const sockaddr*>(&addr), sizeof addr), "AVM bind");
    check(listen(channel->m_fd, 1), "AVM listen");
    return channel;
}

unsigned Channel::port() const
{
    sockaddr_in addr{};
    socklen_t size = sizeof addr;
    check(getsockname(m_fd, reinterpret_cast<sockaddr*>(&addr), &size), "AVM service address");
    return ntohs(addr.sin_port);
}

std::unique_ptr<Channel> Channel::acceptClient(int timeoutMs) const
{
    if (timeoutMs >= 0)
        waitFor(m_fd, POLLIN, Clock::now() + std::chrono::milliseconds(timeoutMs));
    int fd;
    do {
        fd = accept(m_fd, nullptr, nullptr);
    } while (fd < 0 && errno == EINTR);
    return std::unique_ptr<Channel>(new Channel(fd));
}

void Channel::send(Kind kind, const Bytes& bytes, const Bytes& payload)
{
    if (bytes.size() > limit(kind) || payload.size() > limit(kind) - bytes.size())
        throw std::runtime_error("AVM payload exceeds message limit");
    std::uint32_t header[] =
        {htonl(Magic), htonl(Version), htonl(std::uint32_t(kind)), htonl(std::uint32_t(bytes.size() + payload.size()))};
    iovec parts[] = {
        {header, sizeof header},
        {const_cast<uchar*>(bytes.data()), bytes.size()},
        {const_cast<uchar*>(payload.data()), payload.size()}
    };
    writeAll(m_fd, parts, payload.empty() ? 2 : 3);
}

size_t Channel::sendCamera(std::uint64_t id, unsigned side, const PacketView* packets, size_t count)
{
    constexpr size_t maxParts = 16; // Same bound as a DVPP VENC stream.
    if (!packets || !count || count > maxParts)
        throw std::invalid_argument("Invalid camera packet count");
    auto tag = cameraTag(id, side);
    std::uint32_t header[] = {htonl(Magic), htonl(Version), htonl(std::uint32_t(Kind::Camera)), 0};
    iovec parts[2 + maxParts] = {{header, sizeof header}, {tag.data(), tag.size()}};
    size_t total = 0;
    for (size_t i = 0; i < count; ++i) {
        const auto& packet = packets[i];
        if (!packet.data || !packet.size || packet.size > MaxCameraBytes - total)
            throw std::invalid_argument("Invalid camera packet");
        parts[i + 2] = {const_cast<unsigned char*>(packet.data), packet.size};
        total += packet.size;
    }
    header[3] = htonl(std::uint32_t(tag.size() + total));
    writeAll(m_fd, parts, 2 + count);
    return tag.size() + total;
}

void Channel::sendJpegs(const Bytes& header, const Frames& packets)
{
    // Keep all four MJPEG payloads in their original capture buffers. The
    // kernel gathers metadata, lengths and payloads in one ordered write.
    const size_t lengths = packets.size() * sizeof(std::uint32_t);
    if (header.size() < lengths || header.size() > MaxBytes)
        throw std::invalid_argument("Invalid AVM JPEG header");
    const size_t prefix = header.size() - lengths;
    auto* data = const_cast<uchar*>(header.data());
    std::uint32_t envelope[] = {htonl(Magic), htonl(Version), htonl(std::uint32_t(Kind::Input)), 0};
    iovec parts[10] = {{envelope, sizeof envelope}, {data, prefix}};
    size_t total = header.size();
    for (size_t i = 0; i < packets.size(); ++i) {
        const auto& jpeg = packets[i];
        if (jpeg.empty() || jpeg.type() != CV_8U || !jpeg.isContinuous() || jpeg.total() > MaxBytes - total)
            throw std::invalid_argument("Invalid AVM JPEG payload");
        parts[2 + 2 * i] = {data + prefix + 4 * i, 4};
        parts[3 + 2 * i] = {jpeg.data, jpeg.total()};
        total += jpeg.total();
    }
    envelope[3] = htonl(total);
    writeAll(m_fd, parts, 10);
}

void Channel::sendNv12(const Bytes& header, const Nv12Frames& frames)
{
    if (header.empty() || header.size() > MaxBytes)
        throw std::invalid_argument("Invalid AVM NV12 header");
    std::uint32_t envelope[] = {htonl(Magic), htonl(Version), htonl(std::uint32_t(Kind::Input)), 0};
    iovec parts[10] = {{envelope, sizeof envelope}, {const_cast<uchar*>(header.data()), header.size()}};
    size_t total = header.size(), count = 2;
    for (const auto& image : frames) {
        image.validate();
        for (const auto* plane : {&image.y, &image.uv}) {
            const size_t bytes = plane->total() * plane->elemSize();
            if (!plane->isContinuous() || bytes > MaxBytes - total)
                throw std::invalid_argument("Invalid AVM NV12 payload");
            parts[count++] = {plane->data, bytes};
            total += bytes;
        }
    }
    envelope[3] = htonl(total);
    writeAll(m_fd, parts, count);
}

void Channel::stopReading()
{
    shutdown(m_fd, SHUT_RD);
}

bool Channel::readable() const
{
    pollfd item{m_fd, POLLIN, 0};
    return poll(&item, 1, 0) != 0;
}

bool Channel::receive(Kind expected, Bytes& bytes, int timeoutMs, bool allowEnd)
{
    return receiveInto(
        expected,
        [&](size_t size) {
            bytes.resize(size);
            return bytes.data();
        },
        timeoutMs,
        allowEnd
    );
}

void Channel::receiveCamera(std::uint64_t id, unsigned side, const std::function<unsigned char*(size_t)>& allocate)
{
    receiveInto(Kind::Camera, allocate, 3000, false, cameraTag(id, side));
}

bool Channel::receiveInto(
    Kind expected,
    const std::function<unsigned char*(size_t)>& allocate,
    int timeoutMs,
    bool allowEnd,
    const Bytes& prefix
)
{
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeoutMs);
    std::uint32_t header[4];
    if (!readAll(m_fd, header, sizeof header, deadline, allowEnd))
        return false;
    const auto kind = Kind(ntohl(header[2]));
    const auto size = ntohl(header[3]);
    if (ntohl(header[0]) != Magic || ntohl(header[1]) != Version || (kind != expected && kind != Kind::Error)
        || size > limit(kind))
        throw std::runtime_error("Invalid AVM message header");
    if (kind == Kind::Error) {
        Bytes bytes(size);
        readAll(m_fd, bytes.data(), size, deadline, false);
        throw std::runtime_error("AVM service: " + std::string(bytes.begin(), bytes.end()));
    }
    if (!prefix.empty()) {
        Bytes tag(prefix.size());
        if (size <= tag.size())
            throw std::runtime_error("Short sensor packet");
        readAll(m_fd, tag.data(), tag.size(), deadline, false);
        if (tag != prefix)
            throw std::runtime_error("Wrong sensor frame or camera");
    }
    const auto payload = size - prefix.size();
    readAll(m_fd, allocate(payload), payload, deadline, false);
    return true;
}
} // namespace wire
} // namespace avm
