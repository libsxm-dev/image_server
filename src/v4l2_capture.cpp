#include "v4l2_capture.h"

#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstring>

#include "common.h"

namespace nxis {

namespace {

// 被信号打断时自动重试的 ioctl
int xioctl(int fd, unsigned long request, void* arg) {
    int r;
    do {
        r = ioctl(fd, request, arg);
    } while (r == -1 && errno == EINTR);
    return r;
}

std::string fourccToString(uint32_t f) {
    char s[5] = {static_cast<char>(f & 0xff), static_cast<char>((f >> 8) & 0xff), static_cast<char>((f >> 16) & 0xff),
                 static_cast<char>((f >> 24) & 0xff), 0};
    for (int i = 0; i < 4; ++i) {
        if (s[i] < 32 || s[i] > 126) s[i] = '?';
    }
    return s;
}

}  // namespace

bool V4l2Capture::open(const Config& cfg, std::string& err) {
    close();

    // 注意：必须在做任何其它事情之前先取走 errno
    auto fail = [&](const char* what) {
        const int e = errno;
        err = std::string(what) + ": " + errnoString(e);
        close();
        return false;
    };
    auto failMsg = [&](const std::string& what) {
        err = what;
        close();
        return false;
    };

    // 非阻塞打开：配合 poll() 实现带超时的取帧，设备卡死时线程不会被永久阻塞
    fd_ = ::open(cfg.device.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) {
        const int e = errno;
        err = "open " + cfg.device + ": " + errnoString(e);
        return false;
    }

    struct stat st;
    if (fstat(fd_, &st) != 0) return fail("fstat");
    if (!S_ISCHR(st.st_mode)) return failMsg(cfg.device + " is not a character device");

    v4l2_capability cap;
    std::memset(&cap, 0, sizeof(cap));
    if (xioctl(fd_, VIDIOC_QUERYCAP, &cap) < 0) return fail("VIDIOC_QUERYCAP");
    const uint32_t caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS) ? cap.device_caps : cap.capabilities;
    if (!(caps & V4L2_CAP_VIDEO_CAPTURE)) return failMsg(cfg.device + " is not a video capture device");
    if (!(caps & V4L2_CAP_STREAMING)) return failMsg(cfg.device + " does not support streaming I/O (mmap)");

    // 像素格式：MJPEG + 指定分辨率
    v4l2_format fmt;
    std::memset(&fmt, 0, sizeof(fmt));
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width = static_cast<uint32_t>(cfg.width);
    fmt.fmt.pix.height = static_cast<uint32_t>(cfg.height);
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
    fmt.fmt.pix.field = V4L2_FIELD_ANY;
    if (xioctl(fd_, VIDIOC_S_FMT, &fmt) < 0) return fail("VIDIOC_S_FMT");
    if (fmt.fmt.pix.pixelformat != V4L2_PIX_FMT_MJPEG && fmt.fmt.pix.pixelformat != V4L2_PIX_FMT_JPEG) {
        return failMsg("device does not provide MJPEG (driver selected '" + fourccToString(fmt.fmt.pix.pixelformat) +
                       "')");
    }
    width_ = static_cast<int>(fmt.fmt.pix.width);
    height_ = static_cast<int>(fmt.fmt.pix.height);

    // 帧率。个别驱动不支持 S_PARM，失败不算致命错误。
    fps_ = 0.0;
    v4l2_streamparm parm;
    std::memset(&parm, 0, sizeof(parm));
    parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    parm.parm.capture.timeperframe.numerator = 1;
    parm.parm.capture.timeperframe.denominator = static_cast<uint32_t>(cfg.fps > 0 ? cfg.fps : 30);
    if (xioctl(fd_, VIDIOC_S_PARM, &parm) == 0) {
        const v4l2_fract& tpf = parm.parm.capture.timeperframe;
        if (tpf.numerator > 0 && tpf.denominator > 0) {
            fps_ = static_cast<double>(tpf.denominator) / static_cast<double>(tpf.numerator);
        }
    }

    // 申请并映射缓冲区
    v4l2_requestbuffers req;
    std::memset(&req, 0, sizeof(req));
    req.count = cfg.bufferCount < 2 ? 2 : cfg.bufferCount;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    if (xioctl(fd_, VIDIOC_REQBUFS, &req) < 0) return fail("VIDIOC_REQBUFS");
    if (req.count < 2) return failMsg("VIDIOC_REQBUFS: insufficient buffer memory");

    buffers_.reserve(req.count);
    for (uint32_t i = 0; i < req.count; ++i) {
        v4l2_buffer buf;
        std::memset(&buf, 0, sizeof(buf));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = i;
        if (xioctl(fd_, VIDIOC_QUERYBUF, &buf) < 0) return fail("VIDIOC_QUERYBUF");

        void* p = mmap(nullptr, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, buf.m.offset);
        if (p == MAP_FAILED) return fail("mmap");
        Buffer b;
        b.start = p;
        b.length = buf.length;
        buffers_.push_back(b);
    }

    for (uint32_t i = 0; i < buffers_.size(); ++i) {
        v4l2_buffer buf;
        std::memset(&buf, 0, sizeof(buf));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = i;
        if (xioctl(fd_, VIDIOC_QBUF, &buf) < 0) return fail("VIDIOC_QBUF");
    }

    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (xioctl(fd_, VIDIOC_STREAMON, &type) < 0) return fail("VIDIOC_STREAMON");
    streaming_ = true;
    return true;
}

void V4l2Capture::close() {
    if (fd_ >= 0 && streaming_) {
        int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        xioctl(fd_, VIDIOC_STREAMOFF, &type);  // 设备已掉线时会失败，忽略
    }
    streaming_ = false;

    for (Buffer& b : buffers_) {
        if (b.start && b.start != MAP_FAILED) munmap(b.start, b.length);
    }
    buffers_.clear();

    if (fd_ >= 0) {
        // 必须真正关闭 fd：否则 USB 重新枚举后旧的 videoN 节点号不会被释放
        ::close(fd_);
        fd_ = -1;
    }
}

V4l2Capture::GrabResult V4l2Capture::grab(std::vector<uint8_t>& out, int timeoutMs, std::string& err) {
    if (fd_ < 0 || !streaming_) {
        err = "device not open";
        return GrabResult::Error;
    }

    pollfd pfd;
    pfd.fd = fd_;
    pfd.events = POLLIN;
    pfd.revents = 0;
    int pr = poll(&pfd, 1, timeoutMs);
    if (pr < 0) {
        if (errno == EINTR) return GrabResult::Timeout;
        err = "poll: " + errnoString(errno);
        return GrabResult::Error;
    }
    if (pr == 0) return GrabResult::Timeout;
    if (!(pfd.revents & POLLIN)) {
        // POLLERR / POLLHUP / POLLNVAL：设备被拔出或驱动报错
        char tmp[64];
        snprintf(tmp, sizeof(tmp), "poll: device error (revents=0x%x)", static_cast<unsigned>(pfd.revents));
        err = tmp;
        return GrabResult::Error;
    }

    auto requeue = [&](v4l2_buffer& b) { return xioctl(fd_, VIDIOC_QBUF, &b) == 0; };

    // 把已就绪的缓冲区全部取出，只保留最新的一帧
    bool have = false;
    v4l2_buffer best;
    std::memset(&best, 0, sizeof(best));
    const size_t maxIter = buffers_.size() * 2 + 2;
    for (size_t iter = 0; iter < maxIter; ++iter) {
        v4l2_buffer buf;
        std::memset(&buf, 0, sizeof(buf));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        if (xioctl(fd_, VIDIOC_DQBUF, &buf) < 0) {
            if (errno == EAGAIN) break;  // 没有更多就绪的缓冲区
            err = "VIDIOC_DQBUF: " + errnoString(errno);
            return GrabResult::Error;
        }
        if (buf.index >= buffers_.size()) {
            err = "VIDIOC_DQBUF returned invalid buffer index";
            return GrabResult::Error;
        }

        const bool bad =
            (buf.flags & V4L2_BUF_FLAG_ERROR) || buf.bytesused == 0 || buf.bytesused > buffers_[buf.index].length;
        if (bad) {
            ++corruptBuffers_;
            if (!requeue(buf)) {
                err = "VIDIOC_QBUF: " + errnoString(errno);
                return GrabResult::Error;
            }
            continue;
        }

        if (have) {
            ++skippedFrames_;
            if (!requeue(best)) {
                err = "VIDIOC_QBUF: " + errnoString(errno);
                return GrabResult::Error;
            }
        }
        best = buf;
        have = true;
    }

    if (!have) return GrabResult::Skipped;

    // 拷贝出 MJPEG 数据后立刻把缓冲区还给驱动，解码在另一个线程进行
    const uint8_t* src = static_cast<const uint8_t*>(buffers_[best.index].start);
    out.assign(src, src + best.bytesused);

    if (!requeue(best)) {
        err = "VIDIOC_QBUF: " + errnoString(errno);
        return GrabResult::Error;
    }
    return GrabResult::Frame;
}

}  // namespace nxis
