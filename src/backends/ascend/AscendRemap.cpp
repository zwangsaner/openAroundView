#include "AscendRemap.h"

#include "Media.h"
#include "AscendCodec.h"
#include <opencv2/imgproc.hpp>
#include <iostream>
#include <stdexcept>

namespace avm {
namespace {
using namespace dvpp;
bool supported(cv::Size size) {
    return size.width >= 10 && size.height >= 6 && size.width <= 4096 && size.height <= 8192;
}

hi_vpc_pic_info picture(cv::Size size) {
    const hi_u32 width = size.width, height = size.height;
    const hi_u32 stride = (width * 3 + 15) & ~15u, rows = (height + 1) & ~1u;
    return {nullptr, stride * rows, width, height, stride, rows, HI_PIXEL_FORMAT_BGR_888};
}

cv::Mat view(const hi_vpc_pic_info &pic) {
    return cv::Mat(pic.picture_height, pic.picture_width, CV_8UC3, pic.picture_address, pic.picture_width_stride);
}

// One session channel, four independent output buffers and one staging
// buffer for the single-image compatibility path.
struct Channel {
    Device device; // Bind the session thread to device 0.
    Buffer input;
    std::array<Buffer, 4> outputs;
    const AscendImages *decoded = nullptr;
    hi_vpc_chn id = -1;
    AscendRemapStats stats;

    Channel() {
        hi_vpc_chn_attr attr{};
        check(hi_mpi_vpc_sys_create_chn(&id, &attr), "hi_mpi_vpc_sys_create_chn");
    }
    void close() {
        if (id >= 0) {
            hi_mpi_vpc_destroy_chn(id);
            id = -1;
        }
    }
    ~Channel() { close(); }
};

class Plan final : public RemapPlan {
  public:
    Plan(std::shared_ptr<Channel> channel, cv::Size source, const cv::Mat &xy, const cv::Mat &fractions)
        : m_channel(channel) {
        auto &src = m_transform.src;
        auto &dst = m_transform.dst;
        src = picture(source);
        dst = picture(xy.size());
        // Start with the very same 1/32-pixel samples as the OpenCV fallback.
        cv::Mat x, y;
        cv::convertMaps(xy, fractions, x, y, CV_32FC1);
        hi_map_param map{x.data, y.data, hi_u32(x.total() * x.elemSize()), src.picture_width,
                         src.picture_height, dst.picture_width, dst.picture_height, 0};
        m_lut = {map.src_pic_width, map.src_pic_height, map.dest_pic_width, map.dest_pic_height,
                 nullptr, 0, 0};
        check(hi_mpi_vpc_get_lut_mem_size(dst.picture_width, dst.picture_height, &m_lut.lut_size),
              "hi_mpi_vpc_get_lut_mem_size");
        m_lut.lut = m_storage.reserve(m_lut.lut_size);
        check(hi_mpi_vpc_get_remap_lut(&map, &m_lut), "hi_mpi_vpc_get_remap_lut");
        channel->outputs[0].reserve(dst.picture_buffer_size);
    }

    bool apply(const cv::Mat &source, cv::Mat destination) override {
        auto &channel = *m_channel;
        auto &src = m_transform.src;
        auto &dst = m_transform.dst;
        if (channel.id < 0 || source.type() != CV_8UC3 || destination.type() != CV_8UC3 ||
            source.size() != cv::Size(src.picture_width, src.picture_height) ||
            destination.size() != cv::Size(dst.picture_width, dst.picture_height)) {
            ++channel.stats.failed;
            return false;
        }
        // Another plan may have grown the shared buffers since preparation.
        const bool direct = channel.decoded && channel.decoded->contains(source) &&
                            source.step == src.picture_width_stride;
        if (direct) {
            src.picture_address = source.data;
            ++channel.stats.directInputs;
        } else {
            src.picture_address = channel.input.reserve(src.picture_buffer_size);
            source.copyTo(view(src));
        }
        dst.picture_address = channel.outputs[0].data();
        hi_u32 task = 0;
        int status = hi_mpi_vpc_lut_remap(channel.id, &m_transform, &m_lut, &task, 1000);
        if (!status)
            status = hi_mpi_vpc_get_process_result(channel.id, task, 1000);
        if (status) {
            // Stop the queue before releasing a LUT or reusing a pending buffer.
            channel.close();
            ++channel.stats.failed;
            std::cerr << "DVPP remap failed (" << status << "), switching to OpenCV\n";
            return false;
        }
        view(dst).copyTo(destination);
        ++channel.stats.completed;
        return true;
    }

  private:
    friend class Backend;
    std::shared_ptr<Channel> m_channel;
    Buffer m_storage;
    hi_remap_lut m_lut{};
    hi_warp_transform_param m_transform{}; // Bilinear sampling, zero constant border.
};

class Backend final : public AscendRemap {
  public:
    std::unique_ptr<RemapPlan> prepare(cv::Size source, const cv::Mat &xy, const cv::Mat &fractions) override {
        if (m_channel->id >= 0 && supported(source) && supported(xy.size()) &&
            xy.type() == CV_16SC2 && fractions.type() == CV_16UC1 && xy.size() == fractions.size()) {
            try {
                std::unique_ptr<RemapPlan> plan(new Plan(m_channel, source, xy, fractions));
                ++m_channel->stats.prepared;
                return plan;
            } catch (const std::runtime_error &e) {
                std::cerr << e.what() << ", using OpenCV for this map\n";
            }
        }
        ++m_channel->stats.rejected;
        return {};
    }
    bool applyGroup(const std::array<std::unique_ptr<RemapPlan>, 4> &plans,
                    const Frames &images, Frames &destinations) override {
        auto &channel = *m_channel;
        if (channel.id < 0 || !channel.decoded)
            return false;
        std::array<Plan *, 4> group{};
        // Check every plane and reserve all storage before issuing the first task.
        for (int i = 0; i < 4; ++i) {
            auto *plan = group[i] = dynamic_cast<Plan *>(plans[i].get());
            if (!plan || plan->m_channel.get() != &channel || !channel.decoded->contains(images[i]))
                return false;
            auto &src = plan->m_transform.src;
            auto &dst = plan->m_transform.dst;
            if (images[i].type() != CV_8UC3 || images[i].step != src.picture_width_stride ||
                images[i].size() != cv::Size(src.picture_width, src.picture_height) ||
                destinations[i].type() != CV_8UC3 ||
                destinations[i].size() != cv::Size(dst.picture_width, dst.picture_height))
                return false;
            src.picture_address = images[i].data;
            dst.picture_address = channel.outputs[i].reserve(dst.picture_buffer_size);
        }
        std::array<hi_u32, 4> tasks{};
        for (int i = 0; i < 4; ++i) {
            if (hi_mpi_vpc_lut_remap(channel.id, &group[i]->m_transform, &group[i]->m_lut, &tasks[i], 1000)) {
                channel.close();
                return false;
            }
        }
        for (int i = 0; i < 4; ++i) {
            if (hi_mpi_vpc_get_process_result(channel.id, tasks[i], 1000)) {
                channel.close();
                return false;
            }
        }
        // Publish only after all four tasks succeed. The caller consumes these
        // strided device views before the next group reuses the output buffers.
        for (int i = 0; i < 4; ++i)
            destinations[i] = view(group[i]->m_transform.dst);
        channel.stats.directInputs += 4;
        channel.stats.completed += 4;
        return true;
    }

    void bind(const AscendImages *decoded) override { m_channel->decoded = decoded; }
    AscendRemapStats stats() const override { return m_channel->stats; }

  private:
    std::shared_ptr<Channel> m_channel = std::make_shared<Channel>();
};
} // namespace

std::shared_ptr<AscendRemap> createAscendRemap() {
    dvpp::initialize();
    return std::make_shared<Backend>();
}
} // namespace avm
