#pragma once
#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>

#include "../Protocol.h"

namespace avm {
namespace wire {
namespace detail {
inline void require(bool ok, const char* message)
{
    if (!ok)
        throw std::runtime_error(message);
}

// Version 1 payloads use fixed-width, little-endian scalars and packed BGR/gray/NV12
// rows. A single schema serves both directions across the two C++ ABIs.
class Archive
{
public:
    Archive() = default;

    Archive(const std::uint8_t* data, size_t length)
        : input(data),
          size(length)
    {
        require(data && length && length <= MaxBytes, "Invalid AVM payload length");
    }

    explicit Archive(const Bytes& bytes)
        : Archive(bytes.data(), bytes.size())
    {}

    Bytes output;

    void finish() const
    {
        require(offset == size, "Trailing AVM data");
    }

    template <typename T>
    void number(T& value)
    {
        static_assert(sizeof(T) <= 8, "Unsupported wire scalar");
        std::uint8_t data[sizeof(T)];
        if (!input)
            std::memcpy(data, &value, sizeof value);
#if __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
        if (!input)
            std::reverse(data, data + sizeof(T));
#endif
        transfer(data, sizeof(T));
        if (input) {
#if __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
            std::reverse(data, data + sizeof(T));
#endif
            std::memcpy(&value, data, sizeof value);
        }
        require(std::isfinite(value), "Non-finite AVM value");
    }

    void number(bool& value)
    {
        std::uint8_t b = input ? 0 : value;
        number(b);
        require(b <= 1, "Invalid AVM flag");
        value = b != 0;
    }

    void operator()() {}

    template <typename T, typename... Args>
    void operator()(T& value, Args&... args)
    {
        number(value);
        (*this)(args...);
    }

    template <typename E>
    void choice(E& value, E last)
    {
        std::uint32_t index = input ? 0 : std::uint32_t(value);
        number(index);
        require(index <= std::uint32_t(last), "Invalid AVM enumeration");
        value = E(index);
    }

    template <typename T>
    void count(std::vector<T>& items, std::uint32_t limit)
    {
        require(items.size() <= limit, "Too many AVM entries");
        std::uint32_t n = items.size();
        number(n);
        require(n <= limit && (!input || n <= size - offset), "Invalid AVM entry count");
        if (input)
            items.resize(n);
    }

    cv::Mat jpegView()
    {
        std::uint32_t length = 0;
        number(length);
        require(length && length <= size - offset, "Invalid JPEG length");
        cv::Mat view(1, int(length), CV_8U, const_cast<uchar*>(input + offset));
        offset += length;
        return view;
    }

    void alignNv12()
    {
        // Keep the first VPC source aligned even when the sonar count varies.
        const size_t n = (128 - (input ? offset : output.size()) % 128) % 128;
        if (input) {
            require(n <= size - offset, "Truncated NV12 header");
            require(
                std::all_of(input + offset, input + offset + n, [](uchar b) { return !b; }),
                "Invalid NV12 padding"
            );
            offset += n;
        } else {
            require(n <= MaxBytes - output.size(), "Oversize NV12 header");
            output.resize(output.size() + n, 0);
        }
    }

    Nv12Image nv12View(cv::Size shape)
    {
        require(
            shape.width > 0 && shape.height > 0 && !(shape.width % 2 || shape.height % 2),
            "NV12 needs even dimensions"
        );
        const int rows = shape.height + shape.height / 2;
        const size_t bytes = size_t(rows) * shape.width;
        require(bytes <= size - offset, "Truncated NV12 camera");
        cv::Mat view(rows, shape.width, CV_8U, const_cast<uchar*>(input + offset));
        offset += bytes;
        return Nv12Image::fromPacked(view);
    }

    bool hasMore() const
    {
        return offset < size;
    }

    bool reading() const
    {
        return input != nullptr;
    }

    void compressed(Bytes& data, std::size_t limit = MaxBytes)
    {
        count(data, limit);
        require(!data.empty(), "Empty compressed payload");
        transfer(data.data(), data.size());
    }

    void image(cv::Mat& mat, cv::Size size, int type)
    {
        if (input)
            mat.create(size, type);
        require(mat.size() == size && mat.type() == type, "Wrong AVM image shape");
        const auto rowBytes = mat.elemSize() * mat.cols;
        if (mat.isContinuous())
            transfer(mat.data, rowBytes * mat.rows);
        else
            for (int y = 0; y < mat.rows; ++y)
                transfer(mat.ptr(y), rowBytes);
    }

private:
    const std::uint8_t* input = nullptr;
    size_t size = 0;
    size_t offset = 0;

    void transfer(std::uint8_t* data, size_t n)
    {
        if (input) {
            require(n <= size - offset, "Truncated AVM payload");
            std::memcpy(data, input + offset, n);
            offset += n;
        } else {
            require(n <= MaxBytes - output.size(), "Oversize AVM payload");
            output.insert(output.end(), data, data + n);
        }
    }
};

static_assert(
    sizeof(float) == 4 && sizeof(double) == 8 && sizeof(int) == 4 && sizeof(unsigned) == 4,
    "AVM wire format requires 32-bit int/float and 64-bit double"
);

size_t cameraBytes(const Rig& rig);
void transferSignals(Archive& archive, VehicleSignals& signals);
void checkJpeg(const cv::Mat& bytes, cv::Size expected);
cv::Mat decodeJpeg(const cv::Mat& data, cv::Size expected);
} // namespace detail
} // namespace wire
} // namespace avm
