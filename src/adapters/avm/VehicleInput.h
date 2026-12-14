#pragma once
#include "avm/Types.h"
#include <cstdint>
#include <map>

namespace avm {
void shiftSignals(VehicleSignals &samples, double offset);

class VehicleInput {
  public:
    VehicleInput(const std::string &csv, const std::string &mapping, const std::string &bus,
                 const std::string &canReplay);
    ~VehicleInput();
    VehicleInput(const VehicleInput &) = delete;
    VehicleInput &operator=(const VehicleInput &) = delete;
    // For live SocketCAN, captureEpochSeconds anchors the session clock to CLOCK_REALTIME.
    VehicleSignals sampleAt(double exposureSeconds, double captureEpochSeconds = 0);
    void rewind() {
        m_next = 0;
        m_samples.clear();
        m_havePending = false;
    }
    bool configured() const { return m_configured; }

  private:
    struct Signal {
        std::string name;
        unsigned id, start, bits;
        bool bigEndian, isSigned, extended;
        double scale, offset;
    };
    struct Packet {
        double time;
        unsigned id;
        bool extended;
        std::vector<unsigned char> data;
    };
    std::vector<Signal> m_signals;
    std::vector<Packet> m_packets;
    std::vector<std::pair<double, Vehicle>> m_rows;
    std::map<std::string, std::pair<double, double>> m_samples;
    std::map<double, Gear> m_gears{{0, Gear::Park}, {1, Gear::Reverse}, {2, Gear::Neutral}, {3, Gear::Drive}};
    size_t m_next = 0, m_sonarCount = 0;
    Packet m_pending{};
    bool m_havePending = false;
    int m_fd = -1;
    bool m_configured = false;
    void decode(const Packet &packet);
};
} // namespace avm
