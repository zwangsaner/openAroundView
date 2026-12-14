#include "SensorInput.h"

#include <algorithm>
#include <iostream>
#include <stdexcept>

namespace avm {
using wire::Kind;

SensorInput::SensorInput(
    wire::Channel& listener,
    const CoreConfig& config,
    unsigned fps,
    bool hardware,
    InputSlots& slots,
    const Rig* relayAnalysis
)
    : m_channel(listener.acceptClient(10000)),
      m_rig(config.cameras),
      m_slots(slots),
      m_relayAnalysis(relayAnalysis)
{
    m_channel->receive(Kind::Configure, m_header, 3000);
    auto expected = wire::decodeConfig(m_header);
    expected.cameras = config.cameras;
    expected.vehicle = config.vehicle;
    if (wire::encodeConfig(expected) != m_header)
        throw std::runtime_error("Simulator calibration or vehicle geometry differs from board");
    m_channel->receive(Kind::Subscribe, m_header, 3000);
    if (m_header.size() != 2 || m_header[0] > 1 || m_header[1] != fps)
        throw std::runtime_error("Invalid sensor codec or mismatched frame rate");
    m_h264 = m_header[0];
    if (m_h264 && !hardware)
        throw std::invalid_argument("Compressed sensors require Ascend VDEC");
    for (const auto& sensor : m_rig) {
        const auto size = sensor.size;
        if (size.width % 2 || size.height % 2
            || (!m_h264 && (size.area() * 3u / 2 > wire::MaxCameraBytes || (hardware && size.width % 64))))
            throw std::invalid_argument("Invalid NV12 dimensions or unaligned raw sensor width");
    }
    for (auto& slot : m_slots) {
#ifdef OSV_HAS_ASCEND
        if (hardware) {
            slot->planes = slot->storage.prepareNv12(m_rig, m_h264);
            continue;
        }
#endif
        for (int i = 0; i < 4; ++i) {
            auto size = m_rig[i].size;
            slot->planes[i] = Nv12Image::fromPacked(cv::Mat(size.height * 3 / 2, size.width, CV_8U));
        }
    }
}

void SensorInput::start()
{
#ifdef OSV_HAS_ASCEND
    if (m_h264)
        m_decoder.reset(new AscendVideoDecoder(m_rig));
    if (m_relayAnalysis)
        m_converter.reset(new AscendDecoder(m_rig, *m_relayAnalysis));
#endif
    m_channel->send(Kind::Ready, {});
}

bool SensorInput::read(Exposure& frame, const Relay& relay)
{
    m_channel->receive(Kind::Sensor, m_header, m_received ? 3000 : 10000);
    if (m_header.empty())
        return false;
    auto group = wire::decodeSensor(m_header);
    if (group.h264 != m_h264 || group.frameId <= m_last || group.sourceUs <= m_origin
        || group.exposureSeconds <= m_time || group.epoch < m_epoch)
        throw std::runtime_error("Non-monotonic or inconsistent sensor group");
    auto free = std::find_if(m_slots.begin(), m_slots.end(), [](const std::shared_ptr<InputSlot>& slot) {
        return slot.use_count() == 1;
    });
    if (free == m_slots.end())
        throw std::logic_error("No free sensor capture slot");
    frame.slot = *free;
    auto& planes = frame.slot->planes;
    std::array<PacketView, 4> packets{};
    for (int i = 0; i < 4; ++i) {
        m_channel->receiveCamera(group.frameId, i, [&](size_t bytes) -> unsigned char* {
            m_bytes += bytes;
#ifdef OSV_HAS_ASCEND
            if (m_decoder) {
                auto* buffer = m_decoder->reserve(i, bytes);
                packets[i] = {buffer, bytes};
                return buffer;
            }
#endif
            if (bytes != planes[i].y.total() * 3 / 2)
                throw std::runtime_error("Wrong raw camera byte count");
            return planes[i].y.data;
        });
        if (i == 3)
            frame.captureUs = wire::monotonicUs();
#ifdef OSV_HAS_ASCEND
        if (m_decoder)
            m_decoder->submit(i, group.frameId, planes[i]);
#endif
    }
#ifdef OSV_HAS_ASCEND
    // All four access units have passed the frame/side and Annex B checks.
    // The input allocations belong to m_decoder, independent of the decoded
    // output slot. Capture gates the next read and teardown on the relay.
    if (relay)
        relay(group, frame.captureUs, packets);
    if (m_decoder)
        m_decoder->finish(group.frameId, planes);
#else
    (void)relay;
    (void)packets;
#endif
    const auto decoded = wire::monotonicUs();
    m_decodeUs += decoded - frame.captureUs;
    // The sender only samples the newest available exposure after this credit.
    // Reference pictures are never discarded upstream of VDEC.
    m_channel->send(Kind::Ready, {});
#ifdef OSV_HAS_ASCEND
    if (m_converter) {
        const auto begin = wire::monotonicUs();
        frame.direct = m_converter->convertNv12(frame.slot->storage, planes, frame.slot->color);
        frame.vpcUs = wire::monotonicUs() - begin;
    }
#endif
    frame.images.nv12 = planes;
    frame.images.frameId = group.frameId;
    frame.images.exposureSeconds = m_time = group.exposureSeconds;
    frame.signals = std::move(group.telemetry);
    frame.sourceUs = m_origin = group.sourceUs;
    frame.epoch = m_epoch = group.epoch;
    if (m_received++)
        m_skipped += group.frameId - m_last - 1;
    else
        m_firstUs = frame.captureUs;
    m_last = group.frameId;
    m_lastUs = frame.captureUs;
    return true;
}

void SensorInput::finish()
{
#ifdef OSV_HAS_ASCEND
    m_converter.reset();
    m_decoder.reset(); // Release on the same ACL thread that opened the channels.
#endif
}

void SensorInput::report() const
{
    std::cout << "Sensor groups=" << m_received << " source_gaps=" << m_skipped << " input_bytes=" << m_bytes
              << " VDEC=" << (m_h264 ? 4 * m_received : 0);
    if (m_received > 1 && m_lastUs > m_firstUs)
        std::cout << " ingress_fps=" << (m_received - 1) * 1e6 / (m_lastUs - m_firstUs)
                  << " last_packet_to_nv12_ms=" << m_decodeUs / (m_received * 1000.);
    std::cout << std::endl;
}
} // namespace avm
