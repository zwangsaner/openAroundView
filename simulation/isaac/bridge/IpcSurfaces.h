#pragma once
#include "IsaacLiveFeed.h"
#include <cuda.h>
#include <cstring>
#include <stdexcept>
extern "C" {
#include <libavutil/hwcontext_cuda.h>
}

// All four NVENC sessions share a single CUDA context. The non-transferable
// slot guard in IsaacLiveFeed pins the group until all four packets are ready.
class IpcSurfaces {
  public:
    void open() {
        if (av_hwdevice_ctx_create(&m_device, AV_HWDEVICE_TYPE_CUDA, "0", nullptr, 0) < 0)
            throw std::runtime_error("Cannot create HIL encoder CUDA device");
        auto *hw = reinterpret_cast<AVHWDeviceContext *>(m_device->data);
        m_context = static_cast<AVCUDADeviceContext *>(hw->hwctx)->cuda_ctx;
    }
    ~IpcSurfaces() {
        if (m_context && cuCtxPushCurrent(m_context) == CUDA_SUCCESS) {
            for (auto address : m_addresses)
                if (address)
                    cuIpcCloseMemHandle(address);
            CUcontext old;
            cuCtxPopCurrent(&old);
        }
        av_buffer_unref(&m_device);
    }

    AVBufferRef *frames(cv::Size size) const {
        auto *ref = av_hwframe_ctx_alloc(m_device);
        if (!ref)
            throw std::bad_alloc();
        auto *pool = reinterpret_cast<AVHWFramesContext *>(ref->data);
        pool->format = AV_PIX_FMT_CUDA;
        pool->sw_format = AV_PIX_FMT_NV12;
        pool->width = size.width;
        pool->height = size.height;
        if (av_hwframe_ctx_init(ref) < 0) {
            av_buffer_unref(&ref);
            throw std::runtime_error("Cannot initialize NVENC surface pool");
        }
        return ref;
    }
    std::uintptr_t map(const IsaacLiveFeed::Surface &surface) {
        if (!surface.guard)
            throw std::runtime_error("Use --cuda-frames for both Isaac Sim and HIL sender");
        auto &addr = m_addresses.at(surface.slot);
        auto &key = m_handles.at(surface.slot);
        if (addr) {
            if (key != surface.handle)
                throw std::runtime_error("HIL producer replaced a shared allocation");
            return addr;
        }
        CUipcMemHandle handle{};
        std::memcpy(&handle, surface.handle.constData(), sizeof handle);
        if (cuCtxPushCurrent(m_context) != CUDA_SUCCESS)
            throw std::runtime_error("Cannot activate HIL CUDA context");
        CUdeviceptr base = 0;
        size_t bytes = 0;
        auto rc = cuIpcOpenMemHandle(&addr, handle, CU_IPC_MEM_LAZY_ENABLE_PEER_ACCESS);
        if (rc == CUDA_SUCCESS)
            rc = cuMemGetAddressRange(&base, &bytes, addr);
        CUcontext old;
        cuCtxPopCurrent(&old);
        if (rc != CUDA_SUCCESS || addr != base || bytes < 6ull * surface.pitch * surface.height)
            throw std::runtime_error("Invalid CUDA IPC camera allocation, status " + std::to_string(rc));
        key = surface.handle;
        return addr;
    }

  private:
    AVBufferRef *m_device = nullptr;
    CUcontext m_context = nullptr;
    std::array<CUdeviceptr, 3> m_addresses{};
    std::array<QByteArray, 3> m_handles;
};
