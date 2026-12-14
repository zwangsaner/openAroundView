#pragma once

#include <deque>

#include "Channel.h"

namespace avm {
// The caller owns the camera frames. Replies are verified in submission order.
// Reconnect (or reset before a replay loop) starts an independent vehicle history.
class ServiceClient
{
public:
    ServiceClient(
        const std::string& address,
        const CoreConfig& native,
        unsigned maxWidth = 640,
        bool jpeg = false,
        bool jpegLayers = false
    );
    RenderFrame process(const ImageSet& images, const VehicleSignals& telemetry, RenderLayers layers = {});
    // Submit up to MaxPending exposures before receiving. Compressed inputs
    // must be complete baseline JPEGs at the negotiated analysis resolution.
    static constexpr unsigned MaxPending = 8;
    void submit(
        const ImageSet& images,
        const VehicleSignals& telemetry,
        RenderLayers layers,
        const Frames* encoded = nullptr
    );

    // A display may decode the same packets concurrently with board processing.
    void decodePreview(const Frames& jpeg, Frames& images) const
    {
        wire::decodeJpegs(jpeg, m_native, images);
    }

    RenderFrame receive();

    bool readable() const
    {
        return pending() && m_stream->readable();
    }

    size_t pending() const
    {
        return m_pending.size();
    }

    void reset()
    {
        m_stream.reset();
        m_pending.clear();
    }

private:
    std::string m_address;
    Rig m_native;
    CoreConfig m_analysis;

    struct Request
    {
        ImageSet expected;
        RenderLayers layers;
    };

    std::deque<Request> m_pending;
    bool m_jpeg, m_jpegLayers;
    bool m_sceneSupported = false;
    std::unique_ptr<wire::Channel> m_stream;
    wire::Bytes m_response;
};
} // namespace avm
