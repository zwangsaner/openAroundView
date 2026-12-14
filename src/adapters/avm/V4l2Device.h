#pragma once

#ifdef __linux__
#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <string>
#include <linux/videodev2.h>
#include <sys/ioctl.h>

namespace avm {
namespace v4l2 {

inline void checkedIoctl(int fd, unsigned long request, void *data, const char *operation) {
    int rc;
    do {
        rc = ioctl(fd, request, data);
    } while (rc < 0 && errno == EINTR);
    if (rc < 0)
        throw std::runtime_error(std::string(operation) + ": " + std::strerror(errno));
}
inline void setStandard(int fd, const std::string &standard) {
    if (standard == "auto")
        return;
    v4l2_std_id id = standard == "pal" ? V4L2_STD_PAL : V4L2_STD_NTSC;
    checkedIoctl(fd, VIDIOC_S_STD, &id, "Cannot select video standard");
}

} // namespace v4l2
} // namespace avm
#endif
