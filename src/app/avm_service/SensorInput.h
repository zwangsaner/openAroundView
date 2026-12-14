#pragma once
#include "Session.h"

namespace avm {
struct InputSlot
{
#ifdef OSV_HAS_ASCEND
    AscendImages storage;
#endif
    Frames color;
    // Owned scratch must never alias borrowed BGR inputs on a format change.
    Frames converted, analysis;
    Nv12Frames planes;
};

using InputSlots = std::array<std::shared_ptr<InputSlot>, 3>;

struct Exposure
{
    ImageSet images;
    VehicleSignals signals;
    std::uint32_t epoch = 0;
    std::int64_t captureUs = 0, sourceUs = 0, vpcUs = 0;
    unsigned direct = 0;
    std::shared_ptr<InputSlot> slot; // Keeps an in-flight HIL group out of the producer's free list.
};

// Network camera input. Owns neither the display connection nor the processor.
// Exactly one reader, one replaceable pending group and one active consumer.
class SensorInput
{
public:
    SensorInput(wire::Channel& listener, const CoreConfig& config, unsigned fps, bool hardware,
                InputSlots& slots, const Rig* relayAnalysis);
    void start();
    using Relay = std::function<void(const wire::SensorGroup&, std::int64_t, const std::array<PacketView, 4>&)>;
    bool read(Exposure& frame, const Relay& relay = {});
    void finish();

    void interrupt()
    {
        m_channel->stopReading();
    }

    void report() const;

    bool compressed() const
    {
        return m_h264;
    }

private:
    std::unique_ptr<wire::Channel> m_channel;
    const Rig& m_rig;
    InputSlots& m_slots;
    const Rig* m_relayAnalysis;
    bool m_h264 = false;
    wire::Bytes m_header;
#ifdef OSV_HAS_ASCEND
    std::unique_ptr<AscendVideoDecoder> m_decoder;
    std::unique_ptr<AscendDecoder> m_converter;
#endif
    std::uint64_t m_last = 0, m_received = 0, m_skipped = 0, m_bytes = 0;
    std::int64_t m_firstUs = 0, m_lastUs = 0, m_origin = 0, m_decodeUs = 0;
    std::uint32_t m_epoch = 0;
    double m_time = -1;
};
} // namespace avm
