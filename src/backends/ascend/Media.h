#pragma once
#include <acl/acl.h>
#include <acl/dvpp/hi_dvpp.h>
#include <stdexcept>

namespace avm {
namespace dvpp {
inline void check(int code, const char *operation) {
    if (code)
        throw std::runtime_error(std::string(operation) + " failed (" + std::to_string(code) + ")");
}

// ACL is process-wide. Never finalize a runtime initialized by the host.
struct Runtime {
    bool owned;
    Runtime() {
        const auto status = aclInit(nullptr);
        owned = status == ACL_SUCCESS;
        if (status != ACL_ERROR_REPEAT_INITIALIZE)
            check(status, "aclInit");
    }
    ~Runtime() {
        if (owned)
            aclFinalize();
    }
};

struct Device {
    Device() {
        static Runtime runtime;
        check(aclrtSetDevice(0), "aclrtSetDevice");
    }
    ~Device() { aclrtResetDevice(0); }
};

// The MPI system cannot be shut down and reinitialized reliably between
// camera sessions. Keep one device reference until after the process-wide exit.
struct Media {
    Device primary;
    Media() {
        aclrtRunMode mode;
        check(aclrtGetRunMode(&mode), "aclrtGetRunMode");
        if (mode != ACL_DEVICE)
            throw std::runtime_error("Ascend remap needs CPU-addressable on-device DVPP memory");
        check(hi_mpi_sys_init(), "hi_mpi_sys_init");
    }
    ~Media() { hi_mpi_sys_exit(); }
};

class Buffer {
  public:
    Buffer() = default;
    Buffer(const Buffer &) = delete;
    Buffer &operator=(const Buffer &) = delete;
    ~Buffer() {
        if (m_data)
            hi_mpi_dvpp_free(m_data);
    }

    void *data() const { return m_data; }

    void *reserve(hi_u32 size) {
        if (size > m_capacity) {
            void *data = nullptr;
            check(hi_mpi_dvpp_malloc(0, &data, size), "hi_mpi_dvpp_malloc");
            if (m_data)
                hi_mpi_dvpp_free(m_data);
            m_data = data;
            m_capacity = size;
        }
        return m_data;
    }

  private:
    void *m_data = nullptr;
    hi_u32 m_capacity = 0;
};

inline void initialize() {
    static Media media;
}
} // namespace dvpp
} // namespace avm
