#include <opencv2/imgcodecs.hpp>

#include "Archive.h"

namespace avm {
namespace wire {
namespace detail {
cv::Mat decodeJpeg(const cv::Mat& data, cv::Size expected)
{
    const auto image = cv::imdecode(data, cv::IMREAD_COLOR | cv::IMREAD_IGNORE_ORIENTATION);
    require(image.size() == expected && image.type() == CV_8UC3, "JPEG decode failed");
    return image;
}

// Accept only the baseline JPEG layout emitted by our encoder. Check SOF
// dimensions before handing a packet to the decoder, which allocates pixels.
void checkJpeg(const cv::Mat& bytes, cv::Size expected)
{
    require(bytes.type() == CV_8U && bytes.isContinuous(), "Invalid JPEG buffer");
    const auto* data = bytes.data;
    const auto word = [&](size_t i) { return 256 * int(data[i]) + data[i + 1]; };
    require(bytes.total() >= 4 && word(0) == 0xffd8, "Invalid JPEG signature");
    for (size_t pos = 2; pos + 4 <= bytes.total();) {
        const auto marker = word(pos);
        const size_t length = word(pos + 2);
        require(length >= 2 && pos + 2 + length <= bytes.total(), "Invalid JPEG segment");
        if (marker == 0xffc0) {
            require(
                length >= 8 && word(pos + 5) == expected.height && word(pos + 7) == expected.width,
                "Unexpected JPEG size"
            );
            return;
        }
        require(
            marker == 0xffdb || marker == 0xffc4 || marker == 0xffdd || marker == 0xfffe
                || (marker >= 0xffe0 && marker <= 0xffef),
            "Unsupported JPEG layout"
        );
        pos += length + 2;
    }
    throw std::runtime_error("Missing JPEG frame header");
}
} // namespace detail
} // namespace wire
} // namespace avm
