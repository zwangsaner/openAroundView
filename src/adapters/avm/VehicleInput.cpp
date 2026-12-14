#include "VehicleInput.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <set>
#include <cerrno>
#ifdef __linux__
#include <ctime>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace avm {
namespace {
std::vector<std::string> fields(const std::string &line) {
    std::vector<std::string> row;
    std::istringstream stream(line);
    std::string cell;
    while (std::getline(stream, cell, ',')) {
        if (!cell.empty() && cell.back() == '\r')
            cell.pop_back();
        row.push_back(cell);
    }
    return row;
}
double number(const std::string &s) {
    size_t end = 0;
    const double x = std::stod(s, &end);
    if (end != s.size() || !std::isfinite(x))
        throw std::runtime_error("Invalid telemetry number: " + s);
    return x;
}
std::vector<std::string> names(size_t sonarCount) {
    std::vector<std::string> list{"time", "gear", "speed", "steering", "turn", "avm"};
    for (size_t i = 0; i < sonarCount; ++i)
        list.push_back("sonar" + std::to_string(i));
    list.push_back("blindLeft");
    list.push_back("blindRight");
    return list;
}
} // namespace
// Replay repeats on a continuous clock. Preserve every sample's age and
// validity relative to its exposure, including expired auxiliary signals.
template <class T> void shift(SignalSample<T> &s, double offset) {
    if (s.valid)
        s.seconds += offset;
}
void shiftSignals(VehicleSignals &s, double offset) {
    shift(s.gear, offset);
    shift(s.speedKmh, offset);
    shift(s.frontWheelDeg, offset);
    shift(s.indicator, offset);
    shift(s.avmButton, offset);
    for (auto &value : s.sonarM)
        shift(value, offset);
    for (auto &value : s.blindM)
        shift(value, offset);
}

VehicleInput::VehicleInput(const std::string &csv, const std::string &mapping, const std::string &bus,
                           const std::string &replay) {
    m_configured = !csv.empty() || !bus.empty() || !replay.empty();
    if ((!csv.empty() && (!bus.empty() || !replay.empty())) || (!bus.empty() && !replay.empty()))
        throw std::invalid_argument("Choose one vehicle signal source");
    if (!csv.empty()) {
        std::ifstream file(csv);
        std::string line;
        std::getline(file, line);
        const auto header = fields(line);
        if (header.size() < 8 || header != names(header.size() - 8))
            throw std::runtime_error("Invalid vehicle CSV header: " + csv);
        while (std::getline(file, line)) {
            if (line.empty())
                continue;
            auto r = fields(line);
            if (r.size() != header.size() || r[1].size() != 1)
                throw std::runtime_error("Incomplete vehicle CSV row");
            Vehicle v;
            v.gear = r[1][0];
            v.speed = number(r[2]);
            v.steering = number(r[3]);
            const double turn = number(r[4]), button = number(r[5]);
            if (turn != std::floor(turn) || turn < 0 || turn > 3 || (button != 0 && button != 1))
                throw std::runtime_error("Invalid indicator or AVM button");
            v.turn = int(turn);
            v.button = button != 0;
            v.sonar.resize(header.size() - 8);
            for (size_t i = 0; i < v.sonar.size(); ++i)
                v.sonar[i] = number(r[6 + i]);
            v.blind = {{float(number(r[r.size() - 2])), float(number(r.back()))}};
            v.valid = validVehicleSignals(v);
            const double time = number(r[0]);
            if (!v.valid || time < 0 || (!m_rows.empty() && time <= m_rows.back().first))
                throw std::runtime_error("Invalid or unordered vehicle sample");
            m_rows.emplace_back(time, v);
        }
        if (m_rows.empty())
            throw std::runtime_error("No vehicle samples");
    }
    if (bus.empty() && replay.empty())
        return;
    cv::FileStorage config(mapping, cv::FileStorage::READ);
    auto signals = config["signals"];
    if (!config.isOpened() || !signals.isSeq() || signals.size() == 0)
        throw std::runtime_error("CAN source requires a signal map");
    const auto gears = config["gearValues"];
    if (!gears.empty()) {
        if (!gears.isMap())
            throw std::runtime_error("Expected gearValues with P, R, N and D codes");
        m_gears.clear();
        for (const char *key : {"P", "R", "N", "D"}) {
            const auto code = gears[key];
            if (!code.isInt() || !m_gears.emplace(int(code), Gear(key[0])).second)
                throw std::runtime_error("Expected distinct integer gearValues for P, R, N and D");
        }
    }
    const auto fixed = names(0);
    std::set<std::string> seen;
    for (auto n : signals) {
        const std::string label = n["name"];
        int id = int(n["id"]), start = int(n["start"]), bits = int(n["bits"]);
        const std::string order = n["order"].empty() ? "little" : std::string(n["order"]);
        bool big = order == "motorola", extended = !n["extended"].empty() && int(n["extended"]) != 0;
        if (std::find(fixed.begin() + 1, fixed.end(), label) == fixed.end()) {
            if (label.compare(0, 5, "sonar") || label.size() < 6 || label.size() > 9 ||
                label.find_first_not_of("0123456789", 5) != std::string::npos ||
                (label.size() > 6 && label[5] == '0'))
                throw std::runtime_error("Invalid CAN signal: " + label);
            m_sonarCount = std::max(m_sonarCount, size_t(std::stoul(label.substr(5)) + 1));
        }
        if (!seen.insert(label).second || id < 0 || id > (extended ? 0x1fffffff : 0x7ff) || start < 0 ||
            start > 63 || bits < 1 || bits > 32 || (order != "little" && !big))
            throw std::runtime_error("Invalid CAN signal: " + label);
        int bit = start;
        for (int i = 0; i < bits; ++i) {
            if (bit < 0 || bit > 63)
                throw std::runtime_error("CAN signal outside payload");
            bit = big ? (bit % 8 == 0 ? bit + 15 : bit - 1) : bit + 1;
        }
        double scale = n["scale"].empty() ? 1 : double(n["scale"]),
               offset = n["offset"].empty() ? 0 : double(n["offset"]);
        if (!std::isfinite(scale) || !std::isfinite(offset))
            throw std::runtime_error("Invalid CAN scaling");
        m_signals.push_back({label, unsigned(id), unsigned(start), unsigned(bits), big,
                             int(n["signed"]) != 0, extended, scale, offset});
    }
    if (!replay.empty()) {
        std::ifstream f(replay);
        if (!f)
            throw std::runtime_error("Cannot open CAN replay");
        std::string line;
        while (std::getline(f, line)) {
            if (line.empty() || line[0] == '#')
                continue;
            std::istringstream in(line);
            std::string stamp, id, payload, extra;
            if (!(in >> stamp >> id >> payload) || in >> extra || payload.size() > 16 ||
                payload.size() % 2 || payload.empty())
                throw std::runtime_error("Malformed CAN replay");
            Packet p{};
            p.time = number(stamp);
            p.extended = id.size() > 3;
            if (id.size() > 8 || id.find_first_not_of("0123456789abcdefABCDEF") != std::string::npos ||
                payload.find_first_not_of("0123456789abcdefABCDEF") != std::string::npos)
                throw std::runtime_error("Invalid CAN hex");
            p.id = unsigned(std::stoul(id, nullptr, 16));
            if (p.id > (p.extended ? 0x1fffffffU : 0x7ffU) || p.time < 0 ||
                (!m_packets.empty() && p.time < m_packets.back().time))
                throw std::runtime_error("Invalid CAN record");
            for (size_t i = 0; i < payload.size(); i += 2)
                p.data.push_back(static_cast<unsigned char>(std::stoul(payload.substr(i, 2), nullptr, 16)));
            m_packets.push_back(p);
        }
        return;
    }
#ifdef __linux__
    const unsigned idx = if_nametoindex(bus.c_str());
    if (!idx)
        throw std::runtime_error("Unknown CAN interface: " + bus);
    m_fd = socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
    if (m_fd < 0)
        throw std::runtime_error("Cannot open CAN socket: " + bus);
    const int timestamp = 1;
    if (setsockopt(m_fd, SOL_SOCKET, SO_TIMESTAMPNS, &timestamp, sizeof(timestamp)) < 0) {
        close(m_fd);
        throw std::runtime_error("Cannot enable CAN receive timestamps: " + bus);
    }
    sockaddr_can address{};
    address.can_family = AF_CAN;
    address.can_ifindex = int(idx);
    if (bind(m_fd, reinterpret_cast<sockaddr *>(&address), sizeof(address)) < 0) {
        close(m_fd);
        throw std::runtime_error("Cannot bind CAN interface: " + bus);
    }
#else
    throw std::runtime_error("SocketCAN requires Linux");
#endif
}
VehicleInput::~VehicleInput() {
#ifdef __linux__
    if (m_fd >= 0)
        close(m_fd);
#endif
}
void VehicleInput::decode(const Packet &p) {
    for (const auto &s : m_signals) {
        if (s.id != p.id || s.extended != p.extended)
            continue;
        uint64_t raw = 0;
        int bit = int(s.start);
        bool complete = true;
        for (unsigned j = 0; j < s.bits; ++j) {
            if (size_t(bit / 8) >= p.data.size()) {
                complete = false;
                break;
            }
            uint64_t value = (p.data[bit / 8] >> (bit % 8)) & 1;
            if (s.bigEndian) {
                raw = (raw << 1) | value;
                bit = bit % 8 == 0 ? bit + 15 : bit - 1;
            } else {
                raw |= value << j;
                ++bit;
            }
        }
        if (!complete)
            continue;
        int64_t value = static_cast<int64_t>(raw);
        if (s.isSigned && (raw & (uint64_t(1) << (s.bits - 1))))
            value -= int64_t(1) << s.bits;
        m_samples[s.name] = {p.time, value * s.scale + s.offset};
    }
}
VehicleSignals VehicleInput::sampleAt(double time, double epoch) {
    if (!m_rows.empty()) {
        while (m_next < m_rows.size() && m_rows[m_next].first <= time + 1e-7)
            ++m_next;
        if (!m_next)
            return {};
        const auto &row = m_rows[m_next - 1];
        return VehicleSignals::synchronized(row.second, row.first);
    }
    while (m_next < m_packets.size() && m_packets[m_next].time <= time + 1e-7)
        decode(m_packets[m_next++]);
    double offset = 0;
#ifdef __linux__
    if (m_fd >= 0) {
        if (epoch <= 0)
            epoch = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
        offset = epoch - time;
        if (m_havePending && m_pending.time <= epoch) {
            decode(m_pending);
            m_havePending = false;
        }
        for (int i = 0; !m_havePending && i < 1024; ++i) {
            can_frame f{};
            iovec data{&f, sizeof(f)};
            alignas(cmsghdr) char control[CMSG_SPACE(sizeof(timespec))];
            msghdr message{};
            message.msg_iov = &data;
            message.msg_iovlen = 1;
            message.msg_control = control;
            message.msg_controllen = sizeof(control);
            const auto n = recvmsg(m_fd, &message, 0);
            if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
                break;
            if (n < 0 && errno == EINTR)
                continue;
            if (n != sizeof(f) || (message.msg_flags & MSG_TRUNC))
                throw std::runtime_error("CAN read failed");
            if ((f.can_id & (CAN_RTR_FLAG | CAN_ERR_FLAG)) || (message.msg_flags & MSG_CTRUNC))
                continue;
            for (auto *header = CMSG_FIRSTHDR(&message); header; header = CMSG_NXTHDR(&message, header)) {
                if (header->cmsg_level != SOL_SOCKET || header->cmsg_type != SCM_TIMESTAMPNS ||
                    header->cmsg_len < CMSG_LEN(sizeof(timespec)))
                    continue;
                timespec received;
                std::memcpy(&received, CMSG_DATA(header), sizeof(received));
                Packet p{received.tv_sec + received.tv_nsec * 1e-9, f.can_id & CAN_EFF_MASK,
                         (f.can_id & CAN_EFF_FLAG) != 0, {}};
                p.data.assign(f.data, f.data + std::min<int>(8, f.can_dlc));
                // Leave later packets on the socket until the next image.
                if (p.time <= epoch)
                    decode(p);
                else {
                    m_pending = std::move(p);
                    m_havePending = true;
                }
                break;
            }
        }
    }
#endif
    VehicleSignals result;
    const auto sample = [&](const std::string &name) {
        const auto found = m_samples.find(name);
        if (found == m_samples.end() || !std::isfinite(found->second.second))
            return SignalSample<double>{};
        return SignalSample<double>{found->second.second, found->second.first - offset};
    };
    const auto scalar = [&](const std::string &name) {
        const auto raw = sample(name);
        return raw.valid ? SignalSample<float>{float(raw.value), raw.seconds} : SignalSample<float>{};
    };
    const auto gear = sample("gear");
    const auto code = m_gears.find(gear.value);
    if (gear.valid && code != m_gears.end())
        result.gear = {code->second, gear.seconds};
    result.speedKmh = scalar("speed");
    result.frontWheelDeg = scalar("steering");
    const auto turn = sample("turn");
    if (turn.valid && turn.value >= 0 && turn.value <= 3 && turn.value == std::floor(turn.value))
        result.indicator = {Indicator(int(turn.value)), turn.seconds};
    const auto button = sample("avm");
    if (button.valid)
        result.avmButton = {button.value > 0, button.seconds};
    result.sonarM.reserve(m_sonarCount);
    for (size_t i = 0; i < m_sonarCount; ++i)
        result.sonarM.push_back(scalar("sonar" + std::to_string(i)));
    result.blindM = {{scalar("blindLeft"), scalar("blindRight")}};
    return result;
}
} // namespace avm
