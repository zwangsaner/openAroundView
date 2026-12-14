#include "backends/ascend/AscendRemap.h"
#include "backends/ascend/AscendCodec.h"
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <iostream>
#include <stdexcept>

namespace {
void check(bool ok, const char *message) {
    if (!ok)
        throw std::runtime_error(message);
}

void codecs() {
    using namespace avm;
    Rig native, small;
    Frames compressed, decoded;
    for (int i = 0; i < 4; ++i) {
        native[i].size = {1920, 1080};
        small[i].size = {640, 360};
    }
    auto backend = createAscendRemap();
    AscendImages slot;
    AscendDecoder decoder(native, small);
    AscendEncoder encoder;
    cv::Mat xy(64, 64, CV_16SC2, cv::Scalar(48, 71)), frac(64, 64, CV_16UC1, cv::Scalar(0));
    auto plan = backend->prepare(small[0].size, xy, frac);
    check(bool(plan), "direct projection map");
    const int bytes = 1920 * 1080 * 3 / 2;
    auto *storage = slot.reserve(4 * bytes);
    Nv12Frames nv12;
    for (int i = 0; i < 4; ++i) {
        nv12[i] = Nv12Image::fromPacked(cv::Mat(1620, 1920, CV_8U, storage + i * bytes));
        nv12[i].y.setTo(16 + 73 * i);
        nv12[i].uv.setTo(i == 1 || i == 2 ? cv::Scalar(91, 182) : cv::Scalar(128, 128));
    }
    const auto verify = [&](const AscendImages &owner) {
        for (int i = 0; i < 4; ++i) {
            cv::Mat expected;
            cv::cvtColorTwoPlane(nv12[i].y, nv12[i].uv, expected, cv::COLOR_YUV2BGR_NV12);
            check(owner.contains(decoded[i]), "projection must use this slot");
            check(cv::norm(decoded[i].at<cv::Vec3b>(120, 120), expected.at<cv::Vec3b>(120, 120), cv::NORM_INF) <= 3,
                  "NV12 BT.601 range, UV order or camera order");
        }
    };
    check(decoder.convertNv12(slot, nv12, decoded) == 4, "NV12 input copied");
    verify(slot);
    {
        AscendDecoder full(native, native);
        check(full.convertNv12(slot, nv12, decoded) == 4, "native NV12 input copied");
        check(decoded[0].size() == native[0].size, "native NV12 output dimensions");
        verify(slot);
    }
    {
        AscendImages slots[3];
        AscendVideoEncoder video(native, 30, 4000);
        std::array<std::vector<uchar>, 4> packets;
        for (unsigned n = 0; n < 4; ++n) {
            auto &shared = slots[n % 3];
            const auto &staged = shared.stage(nv12);
            if (n & 1) {
                unsigned delivered = 0;
                video.encode(shared, 90 + n, packets, [&](int i, const PacketView *parts, size_t count) {
                    check(i == int(delivered++) && packets[i].empty(), "VENC should borrow ordered packets");
                    for (size_t j = 0; j < count; ++j)
                        packets[i].insert(packets[i].end(), parts[j].data, parts[j].data + parts[j].size);
                });
                check(delivered == 4, "expected four VENC callbacks");
            } else
                video.encode(shared, 90 + n, packets);
            for (const auto &packet : packets)
                check(packet.size() > 4 && !packet[0] && !packet[1] && (packet[2] == 1 || packet[3] == 1),
                      "expected Annex B H.264");
            check(decoder.convertNv12(shared, staged, decoded) == 4, "VPC must reuse VENC inputs");
        }
    }
    {
        // Exact V4L2 layout: no 1088-row padding between Y and UV.
        AscendCapturePool pool;
        Nv12Frames input;
        for (int i = 0; i < 4; ++i) {
            auto allocation = pool.allocate(bytes, 1920);
            input[i] = Nv12Image::fromPacked(cv::Mat(1620, 1920, CV_8U, allocation.get()));
            input[i].owner = allocation;
            nv12[i].y.copyTo(input[i].y);
            nv12[i].uv.copyTo(input[i].uv);
        }
        check(!pool.owns(nv12[0]), "reject foreign camera memory");
        AscendImages lease;
        auto &shared = lease.borrow(input, pool);
        std::weak_ptr<void> first = input[0].owner;
        check(shared[0].y.data == input[0].y.data, "USERPTR must not copy the camera image");
        input = {};
        check(!first.expired(), "held camera lease");
        AscendVideoEncoder video(native, 30, 4000);
        std::array<std::vector<uchar>, 4> packets;
        video.encode(lease, 0, packets);
        check(decoder.convertNv12(lease, shared, decoded) == 4, "VPC did not reuse packed USERPTR images");
        verify(lease);
        lease.releaseCapture();
        check(first.expired(), "requeue after both device consumers");
    }
    nv12[2].uv = nv12[2].uv.clone();
    check(decoder.convertNv12(slot, nv12, decoded) == 3, "separate UV plane must use staging");
    verify(slot);
    for (int n = 0; n < 3; ++n) {
        for (int i = 0; i < 4; ++i) {
            cv::Mat image(native[i].size, CV_8UC3, cv::Scalar(30 + i * 35, 90, 204 - n * 25));
            std::vector<uchar> bytes;
            check(cv::imencode(".jpg", image, bytes), "reference JPEG encode");
            check(bytes.size() < 1024 * 1024 - 128, "test JPEG size");
            auto ptr = storage + i * 1024 * 1024 + 37 + n;
            std::copy(bytes.begin(), bytes.end(), ptr);
            compressed[i] = cv::Mat(1, int(bytes.size()), CV_8U, ptr);
        }
        decoder.decode(slot, compressed, decoded);
        backend->bind(&slot);
        for (int i = 0; i < 4; ++i) {
            check(slot.contains(decoded[i]) && decoded[i].size() == small[i].size, "unexpected VPC buffer");
            cv::Mat projected(64, 64, CV_8UC3);
            check(plan->apply(decoded[i], projected), "direct projection failed");
            const cv::Vec3b target(30 + i * 35, 90, 204 - n * 25);
            check(cv::norm(projected.at<cv::Vec3b>(0, 0), target, cv::NORM_INF) <= 8,
                  "JPEGD camera order or color range");
            std::vector<uchar> encoded;
            encoder.encode(decoded[i], encoded);
            const cv::Mat back = cv::imdecode(encoded, cv::IMREAD_COLOR);
            check(back.size() == decoded[i].size() &&
                  cv::norm(back.at<cv::Vec3b>(120, 120), target, cv::NORM_INF) <= 12,
                  "JPEGE round-trip color");
        }
        backend->bind(nullptr);
    }
    const auto stats = backend->stats();
    check(stats.directInputs == 12 && stats.completed == 12 && !stats.failed, "direct buffer counters");
}

void exercise() {
    auto backend = avm::createAscendRemap();
    cv::RNG random(42);
    const cv::Size src(177, 117), dst(127, 87);
    cv::Mat padded(src.height + 2, src.width + 6, CV_8UC3);
    const auto source = padded(cv::Rect(1, 1, src.width, src.height));
    cv::Mat map(dst, CV_32FC2), xy, fractions;
    random.fill(map, cv::RNG::UNIFORM, cv::Scalar(-1, -1), cv::Scalar(src.width, src.height));
    map.row(0).setTo(cv::Scalar(-1, -1));
    cv::convertMaps(map, cv::noArray(), xy, fractions, CV_16SC2);
    check(!backend->prepare({1, 1}, xy, fractions), "unsupported shape was accepted");
    check(!backend->prepare(src, fractions, xy), "invalid map types were accepted");
    auto plan = backend->prepare(src, xy, fractions);
    check(bool(plan), "could not prepare a DVPP LUT");
    cv::Mat result(dst.height + 2, dst.width + 4, CV_8UC3), reference;
    const cv::Rect roi(2, 1, dst.width, dst.height);
    for (int i = 0; i < 2; ++i) {
        random.fill(padded, cv::RNG::UNIFORM, 0, 256);
        result.setTo(cv::Scalar::all(87));
        result.copyTo(reference);
        cv::remap(source, reference(roi), xy, fractions, cv::INTER_LINEAR);
        check(plan->apply(source, result(roi)), "DVPP failed");
        check(cv::norm(reference, result, cv::NORM_INF) == 0, "wrong pixels or a write outside the destination");
        if (!i) {
            // Releasing another camera session must not invalidate this channel.
            auto other = avm::createAscendRemap();
            check(bool(other->prepare(src, xy, fractions)), "second session failed");
            // Enlarging the session's shared buffers must not invalidate the first plan.
            cv::Mat largerXY, largerFractions;
            cv::repeat(xy, 2, 2, largerXY);
            cv::repeat(fractions, 2, 2, largerFractions);
            check(bool(backend->prepare(src * 2, largerXY, largerFractions)), "buffer growth failed");
        }
    }
    const auto stats = backend->stats();
    check(stats.prepared == 2 && stats.completed == 2 && stats.rejected == 2 && !stats.failed,
          "unexpected DVPP counters");
}
} // namespace

int main() {
    try {
        codecs();
        exercise();
        exercise(); // Release all resources, then start a new capture session.
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
