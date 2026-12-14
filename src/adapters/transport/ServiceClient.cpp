#include "ServiceClient.h"

#include <stdexcept>

namespace avm {
ServiceClient::ServiceClient(
    const std::string& address,
    const CoreConfig& native,
    unsigned maxWidth,
    bool jpeg,
    bool jpegLayers
)
    : m_address(address),
      m_native(native.cameras),
      m_analysis(wire::analysisConfig(native, maxWidth)),
      m_jpeg(jpeg),
      m_jpegLayers(jpegLayers)
{
    wire::Channel::validateAddress(m_address);
}

RenderFrame ServiceClient::process(const ImageSet& images, const VehicleSignals& telemetry, RenderLayers layers)
{
    if (pending())
        throw std::logic_error("Receive pending AVM results first");
    submit(images, telemetry, layers);
    return receive();
}

void ServiceClient::submit(
    const ImageSet& images,
    const VehicleSignals& telemetry,
    RenderLayers layers,
    const Frames* encoded
)
{
    using wire::Kind;
    if (pending() >= MaxPending)
        throw std::logic_error("AVM pipeline is full");
    try {
        if (!m_stream) {
            m_stream = wire::Channel::connectTo(m_address);
            m_stream->send(Kind::Configure, wire::encodeConfig(m_analysis));
            m_stream->receive(Kind::Ready, m_response, 5000);
            m_sceneSupported = m_response == wire::Bytes{1};
        }
        layers.scene &= m_sceneSupported;
        if (encoded) {
            if (!m_jpeg)
                throw std::invalid_argument("Passthrough needs JPEG mode");
            auto header = wire::jpegHeader(images, telemetry, m_analysis.cameras, layers, m_jpegLayers, *encoded);
            m_stream->sendJpegs(header, *encoded);
        } else if (!m_jpeg && images.isNv12()) {
            auto planes = wire::prepareNv12(images, m_native, m_analysis.cameras);
            m_stream->sendNv12(wire::nv12Header(images, telemetry, layers, m_jpegLayers), planes);
        } else {
            m_stream->send(
                Kind::Input,
                wire::encodeInput(images, telemetry, m_native, m_analysis.cameras, layers, m_jpeg, m_jpegLayers)
            );
        }
        m_pending.push_back({ImageSet({}, images.exposureSeconds, images.frameId), layers});
    } catch (...) {
        reset();
        throw;
    }
}

RenderFrame ServiceClient::receive()
{
    if (!pending())
        throw std::logic_error("No AVM request to receive");
    try {
        m_stream->receive(wire::Kind::Result, m_response, 2000);
        const auto& request = m_pending.front();
        auto result = wire::decodeResult(m_response, m_analysis.vehicle, request.expected, request.layers);
        m_pending.pop_front();
        return result;
    } catch (...) {
        reset();
        throw;
    }
}
} // namespace avm
