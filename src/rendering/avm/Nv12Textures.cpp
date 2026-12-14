#include "Nv12Textures.h"
#define GL_GLEXT_PROTOTYPES
#include <GL/gl.h>

#ifdef OSV_VIDEO_NVDEC

#  include <cuda.h>
#  include <cudaGL.h>
#endif
namespace osv {
#ifdef OSV_VIDEO_NVDEC

namespace {
void check(CUresult rc, const char* operation)
{
    if (rc == CUDA_SUCCESS)
        return;
    const char* detail = nullptr;
    cuGetErrorString(rc, &detail);
    throw avm::HardwareVideoError(std::string(operation) + ": " + (detail ? detail : std::to_string(rc)));
}

struct CurrentCuda
{
    explicit CurrentCuda(void* context)
    {
        check(cuCtxPushCurrent(static_cast<CUcontext>(context)), "Activate decoder context");
    }

    ~CurrentCuda()
    {
        CUcontext old;
        cuCtxPopCurrent(&old);
    }
};
} // namespace

struct Nv12Textures::Storage
{
    std::shared_ptr<void> context;
    GLuint names[2]{};
    CUgraphicsResource resources[2]{};
    CUevent complete = nullptr;
    avm::GpuVideo pending;
    cv::Size size;

    void create(cv::Size dimensions)
    {
        size = dimensions;
        check(cuEventCreate(&complete, CU_EVENT_DISABLE_TIMING), "Create NV12 completion event");
        glGenTextures(2, names);
        for (int p = 0; p < 2; ++p) {
            glBindTexture(GL_TEXTURE_2D_ARRAY, names[p]);
            glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
            glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
            glTexImage3D(
                GL_TEXTURE_2D_ARRAY,
                0,
                p ? GL_RG8 : GL_R8,
                size.width >> p,
                size.height >> p,
                4,
                0,
                p ? GL_RG : GL_RED,
                GL_UNSIGNED_BYTE,
                nullptr
            );
            check(
                cuGraphicsGLRegisterImage(
                    &resources[p],
                    names[p],
                    GL_TEXTURE_2D_ARRAY,
                    CU_GRAPHICS_REGISTER_FLAGS_WRITE_DISCARD
                ),
                "Register NV12 texture"
            );
        }
        glBindTexture(GL_TEXTURE_2D_ARRAY, 0);
    }

    ~Storage()
    {
        CUcontext old;
        if (context && cuCtxPushCurrent(static_cast<CUcontext>(context.get())) == CUDA_SUCCESS) {
            if (complete) {
                cuEventSynchronize(complete);
                cuEventDestroy(complete);
            }
            for (auto resource : resources)
                if (resource)
                    cuGraphicsUnregisterResource(resource);
            cuCtxPopCurrent(&old);
        }
        if (glGetString(GL_VERSION))
            glDeleteTextures(2, names);
    }

    void copy(const avm::GpuVideo& video)
    {
        // FFmpeg can enqueue writes even after returning a frame. Use its stream
        // for mapping and copying so each layer observes this group's pixels.
        auto stream = static_cast<CUstream>(video.stream);
        // Do not recycle the AVFrame while a transfer still references its planes.
        if (pending) {
            const auto status = cuEventQuery(complete);
            check(
                status == CUDA_ERROR_NOT_READY ? cuEventSynchronize(complete) : status,
                "Finish previous NV12 transfer"
            );
        }
        pending = video;
        check(cuGraphicsMapResources(2, resources, stream), "Acquire NV12 textures");
        try {
            for (int plane = 0; plane < 2; ++plane) {
                for (unsigned i = 0; i < 4; ++i) {
                    CUarray array;
                    check(cuGraphicsSubResourceGetMappedArray(&array, resources[plane], i, 0), "Map texture layer");
                    const auto& camera = video.cameras[i];
                    CUDA_MEMCPY2D op{};
                    op.srcMemoryType = CU_MEMORYTYPE_DEVICE;
                    op.srcDevice = camera.address[plane];
                    op.srcPitch = camera.pitch[plane];
                    op.Height = size.height >> plane;
                    op.dstMemoryType = CU_MEMORYTYPE_ARRAY;
                    op.dstArray = array;
                    op.WidthInBytes = size.width;
                    check(cuMemcpy2DAsync(&op, stream), "Copy NVDEC plane to GL layer");
                }
            }
        } catch (...) {
            cuGraphicsUnmapResources(2, resources, stream);
            cuStreamSynchronize(stream);
            throw;
        }
        try {
            check(cuGraphicsUnmapResources(2, resources, stream), "Release NV12 textures");
            check(cuEventRecord(complete, stream), "Record NV12 completion");
        } catch (...) {
            cuStreamSynchronize(stream);
            throw;
        }
    }
};

int Nv12Textures::cudaDevice()
{
    CUdevice id;
    unsigned count = 0;
    if (!glGetString(GL_VERSION) || cuInit(0) != CUDA_SUCCESS
        || cuGLGetDevices(&count, &id, 1, CU_GL_DEVICE_LIST_CURRENT_FRAME) != CUDA_SUCCESS || count != 1)
        return -1;
    return id;
}

Nv12View Nv12Textures::upload(const avm::GpuVideo& video)
{
    const auto size = video.cameras[0].size;
    if (!glGetString(GL_VERSION) || !video.context)
        throw avm::HardwareVideoError("Missing OpenGL or CUDA context");
    for (const auto& camera : video.cameras) {
        if (camera.size != size || size.empty() || (size.width & 1) || (size.height & 1))
            throw avm::HardwareVideoError("NVDEC rendering requires four equal, even camera sizes");
        for (int p = 0; p < 2; ++p)
            if (!camera.address[p] || camera.pitch[p] < std::size_t(size.width))
                throw avm::HardwareVideoError("Missing or undersized NV12 plane");
    }
    CurrentCuda active(video.context.get());
    // CUDA can fill the next pair while GL is still sampling the last group.
    auto& slot = m_storage[m_serial % m_storage.size()];
    if (!slot || slot->context != video.context || slot->size != size) {
        std::unique_ptr<Storage> fresh(new Storage);
        fresh->context = video.context;
        fresh->create(size);
        slot = std::move(fresh);
    }
    slot->copy(video);
    Nv12View view;
    view.y = slot->names[0];
    view.uv = slot->names[1];
    view.size = cv::Size(size.width, size.height);
    view.serial = ++m_serial;
    return view;
}
#else
struct Nv12Textures::Storage
{};

int Nv12Textures::cudaDevice()
{
    return -1;
}

Nv12View Nv12Textures::upload(const avm::GpuVideo&)
{
    throw avm::HardwareVideoError("CUDA/OpenGL interoperability was not built");
}
#endif

Nv12Textures::Nv12Textures() = default;
Nv12Textures::~Nv12Textures() = default;

void Nv12Textures::reset()
{
    for (auto& slot : m_storage)
        slot.reset();
}
} // namespace osv
