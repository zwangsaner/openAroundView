#include "Session.h"

#include "app/AvmBackend.h"
#ifdef OSV_HAS_ASCEND
#  include "backends/ascend/AscendCodec.h"
#endif
#include <chrono>
#include <cstdlib>
#include <condition_variable>
#include <iostream>
#include <mutex>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <thread>

namespace avm {
namespace {
using Clock = std::chrono::steady_clock;
using wire::Kind;

double ms(Clock::time_point start)
{
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

struct Slot
{
    wire::Bytes storage;
    wire::Input frame;
    double decodeMs = 0;
#ifdef OSV_HAS_ASCEND
    std::unique_ptr<AscendImages> hardware;
#endif
};

// One producer owns the socket read half and codec. The consumer owns the
// stateful algorithm and socket write half. Leave the current slot occupied
// until the last read of the corresponding native buffer has completed.
class Inputs
{
public:
    Inputs(wire::Channel& channel, const Rig& input, const Rig& analysis, bool hardware)
        : channel(channel),
          input(input),
          analysis(analysis),
          hardware(hardware),
          reader(&Inputs::run, this)
    {}

    ~Inputs()
    {
        {
            std::lock_guard<std::mutex> lock(mutex);
            stopping = true;
            if (!finished)
                channel.stopReading();
        }
        changed.notify_all();
        reader.join();
    }

    Slot* front()
    {
        std::unique_lock<std::mutex> lock(mutex);
        changed.wait(lock, [this] { return used || finished; });
        if (used)
            return &slots[head];
        if (error)
            std::rethrow_exception(error);
        return nullptr;
    }

    void pop()
    {
        std::lock_guard<std::mutex> lock(mutex);
        head = (head + 1) % slots.size();
        --used;
        changed.notify_all();
    }

    std::uint64_t decoded = 0, nv12 = 0, directNv12 = 0;

private:
    void run()
    {
        try {
#ifdef OSV_HAS_ASCEND
            std::unique_ptr<AscendDecoder> decoder;
            if (hardware)
                decoder.reset(new AscendDecoder(input, analysis));
#endif
            size_t tail = 0;
            for (;;) {
                {
                    std::unique_lock<std::mutex> lock(mutex);
                    changed.wait(lock, [this] { return stopping || used < slots.size(); });
                    if (stopping)
                        break;
                }
                auto& slot = slots[tail];
                unsigned char* ptr = nullptr;
                size_t length = 0;
                auto allocate = [&](size_t n) {
                    length = n;
#ifdef OSV_HAS_ASCEND
                    if (hardware) {
                        if (!slot.hardware)
                            slot.hardware.reset(new AscendImages);
                        return ptr = slot.hardware->reserve(n);
                    }
#endif
                    slot.storage.resize(n);
                    return ptr = slot.storage.data();
                };
                if (!channel.receiveInto(Kind::Input, allocate, 10000, true))
                    break;
                const auto start = Clock::now();
                Frames compressed;
                slot.frame = wire::parseInput(ptr, length, input, compressed);
                auto& group = slot.frame.images;
                auto& images = group.bgr;
                const bool raw = group.isNv12();
                if (raw)
                    nv12 += 4;
#ifdef OSV_HAS_ASCEND
                if (decoder && raw) {
                    directNv12 += decoder->convertNv12(*slot.hardware, group.nv12, images);
                    group.nv12 = {};
                } else if (decoder && !compressed[0].empty()) {
                    decoder->decode(*slot.hardware, compressed, images);
                    decoded += 4;
                } else
#endif
                {
                    if (raw)
                        group = group.asBgr();
                    if (!compressed[0].empty())
                        wire::decodeJpegs(compressed, input, images);
                    for (int i = 0; i < 4; ++i)
                        if (images[i].size() != analysis[i].size)
                            cv::resize(images[i], images[i], analysis[i].size, 0, 0, cv::INTER_AREA);
                }
                slot.decodeMs = ms(start);
                std::lock_guard<std::mutex> lock(mutex);
                tail = (tail + 1) % slots.size();
                ++used;
                changed.notify_all();
            }
        } catch (...) {
            error = std::current_exception();
        }
        std::lock_guard<std::mutex> lock(mutex);
        finished = true;
        changed.notify_all();
    }

    wire::Channel& channel;
    const Rig &input, &analysis;
    bool hardware;
    std::array<Slot, 3> slots;
    std::mutex mutex;
    std::condition_variable changed;
    size_t head = 0, used = 0;
    bool stopping = false, finished = false;
    std::exception_ptr error;
    std::thread reader;
};
} // namespace

// JPEG operates on blocks. A zero at a masked pixel otherwise produces dark
// ringing on adjacent paint. Extend colour into the encoder padding only.
// The source image, history, on-wire validity bits and alerts are unchanged.
static cv::Mat paddedPatch(const cv::Mat& image, const cv::Mat& mask)
{
    const size_t knownCount = mask.empty() ? 0 : size_t(cv::countNonZero(mask));
    if (!knownCount || knownCount == mask.total())
        return image;
    cv::Mat padded = image.clone();
    for (int y = 0; y < mask.rows; ++y) {
        const auto* valid = mask.ptr<uchar>(y);
        auto* dst = padded.ptr<cv::Vec3b>(y);
        for (int x = 0; x < mask.cols; ++x) {
            if (valid[x])
                continue;
            cv::Vec3i sum(0, 0, 0);
            int n = 0;
            for (int v = std::max(0, y - 1); v <= std::min(mask.rows - 1, y + 1); ++v) {
                const auto* row = image.ptr<cv::Vec3b>(v);
                const auto* known = mask.ptr<uchar>(v);
                for (int u = std::max(0, x - 1); u <= std::min(mask.cols - 1, x + 1); ++u)
                    if (known[u]) {
                        sum += cv::Vec3i(row[u]);
                        ++n;
                    }
            }
            if (n)
                dst[x] = cv::Vec3b(sum / n);
        }
    }
    return padded;
}

void ResultEncoder::compressColor(const cv::Mat& image, wire::Bytes& out, bool parkedPatch, const cv::Mat& mask)
{
    if (!mask.empty() && (mask.size() != image.size() || mask.type() != CV_8U || image.type() != CV_8UC3))
        throw std::invalid_argument("Invalid historical colour mask");
    if (parkedPatch && previousMask.size() == mask.size() &&
        (mask.empty() || cv::norm(previousMask, mask, cv::NORM_INF) == 0) && previousPatch.size() == image.size() &&
        cv::norm(previousPatch, image, cv::NORM_INF) == 0) {
        out = previousJpeg;
        ++reused;
        return;
    }
    const auto input = paddedPatch(image, mask);
#ifdef OSV_HAS_ASCEND
    if (hardware && !(image.cols % 2 || image.rows % 2) && image.cols >= 32 && image.rows >= 32) {
        auto& codec = encoders[mask.empty() ? 0 : 1];
        if (!codec)
            codec.reset(new AscendEncoder);
        codec->encode(input, out);
        ++encoded;
    } else
#endif
    if (!cv::imencode(".jpg", input, out, {cv::IMWRITE_JPEG_QUALITY, 90}))
        throw std::runtime_error("Layer JPEG encode failed");
    if (parkedPatch) {
        mask.copyTo(previousMask);
        image.copyTo(previousPatch);
        previousJpeg = out;
    }
}

wire::Bytes ResultEncoder::encode(RenderFrame result, bool compressed, wire::Bytes preparedPatch)
{
    // Only cache the historical color plane. The mask, camera video and
    // assistance metadata always come from this group, even when parked.
    const auto* patch = result.underbody.data;
    const cv::Mat mask = result.underbodyKnown;
    const bool parked = compressed && patch && result.vehicle.valid && result.vehicle.speed == 0;
    if (!parked)
        previousPatch.release();
    wire::EncodeColor encoder;
    if (compressed)
        encoder = [&](const cv::Mat& image, wire::Bytes& out) {
            if (image.data == patch && !preparedPatch.empty())
                out.swap(preparedPatch);
            else
                compressColor(image, out, parked && image.data == patch, image.data == patch ? mask : cv::Mat());
        };
    return wire::encodeResult(std::move(result), encoder);
}

void serve(wire::Channel& channel, unsigned width, bool softwareCodec)
{
    wire::Bytes data;
    channel.receive(Kind::Configure, data, 5000);
    const auto source = wire::decodeConfig(data);
    auto config = wire::analysisConfig(source, width);
    if (const char* directory = std::getenv("OSV_PROJECTION_CACHE_DIR"))
        config.projectionCacheDirectory = directory;
    auto backend = applicationRemapBackend();
    Processor processor(config, backend);
#ifdef OSV_HAS_ASCEND
    auto ascend = std::dynamic_pointer_cast<AscendRemap>(backend);
#endif
    ResultEncoder layers(backend && !softwareCodec);
    Inputs inputs(channel, source.cameras, config.cameras, backend && !softwareCodec);
    channel.send(Kind::Ready, {1}); // Supports the optional ground scene in Input/Result.
    std::cout << "Session " << (backend ? "ascend" : "cpu") << " cameras";
    for (int i = 0; i < 4; ++i)
        std::cout << " " << source.cameras[i].size.width << "x" << source.cameras[i].size.height;
    std::cout << " processing_width=" << config.cameras[0].size.width << std::endl;
    std::uint64_t count = 0, last = 0;
    double decode = 0, core = 0, send = 0;
    Clock::time_point first, lastSent;
    while (auto* slot = inputs.front()) {
        const auto& frame = slot->frame;
        if (count && frame.images.frameId <= last)
            throw std::invalid_argument("Non-increasing frame ID");
#ifdef OSV_HAS_ASCEND
        if (ascend)
            ascend->bind(slot->hardware.get());
#endif
        const auto start = Clock::now();
        auto result = processor.processForDisplay(frame.images, frame.telemetry, frame.layers);
        const auto processMs = ms(start);
#ifdef OSV_HAS_ASCEND
        if (ascend)
            ascend->bind(nullptr);
#endif
        const auto outputStart = Clock::now();
        last = result.frameId;
        channel.send(Kind::Result, layers.encode(std::move(result), frame.jpegLayers));
        lastSent = Clock::now();
        if (count) {
            decode += slot->decodeMs;
            core += processMs;
            send += ms(outputStart);
        } else
            first = lastSent;
        ++count;
        inputs.pop();
    }
    std::cout << "Processed " << count << " frames";
    if (count > 1) {
        const double n = count - 1;
        std::cout << " fps=" << n / std::chrono::duration<double>(lastSent - first).count()
                  << " decode_ms=" << decode / n << " core_ms=" << core / n << " reply_ms=" << send / n;
    }
    std::cout << " NV12=" << inputs.nv12 << " direct_nv12=" << inputs.directNv12 << " JPEGD=" << inputs.decoded
              << " JPEGE=" << layers.encoded;
#ifdef OSV_HAS_ASCEND
    if (ascend) {
        const auto stats = ascend->stats();
        std::cout << " DVPP completed=" << stats.completed << " direct_inputs=" << stats.directInputs
                  << " rejected=" << stats.rejected << " failed=" << stats.failed;
    }
#endif
    std::cout << std::endl;
}
} // namespace avm
