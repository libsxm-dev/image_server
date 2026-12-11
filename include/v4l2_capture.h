// V4L2 + MMAP 方式的 MJPEG 采集（不依赖 OpenCV）
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace nxis {

class V4l2Capture {
public:
    struct Config {
        std::string device;       // 设备节点，例如 /dev/cam_head
        int width = 640;          // 期望宽
        int height = 480;         // 期望高
        int fps = 30;             // 期望帧率
        unsigned bufferCount = 4; // 申请的 MMAP 缓冲区数量
    };

    enum class GrabResult {
        Frame,    // 取到一帧，数据已拷贝到 out
        Timeout,  // 超时时间内没有新帧
        Skipped,  // 取到的缓冲区被驱动标记为损坏/为空，已丢弃
        Error     // 设备出错（掉线、被拔出等），需要关闭后重新打开
    };

    V4l2Capture() = default;
    ~V4l2Capture() { close(); }
    V4l2Capture(const V4l2Capture&) = delete;
    V4l2Capture& operator=(const V4l2Capture&) = delete;

    // 打开设备、设置 MJPEG 格式/分辨率/帧率、申请并映射缓冲区、开始采集。
    // 失败时返回 false（内部已清理干净），err 中为失败原因。
    bool open(const Config& cfg, std::string& err);

    // 停止采集、解除映射并关闭设备。可重复调用。
    void close();

    bool isOpen() const { return fd_ >= 0; }

    // 最多等待 timeoutMs 毫秒取一帧 MJPEG 数据。
    // 如果驱动里已经积压了多帧，只返回最新的一帧（其余丢弃，降低延迟）。
    GrabResult grab(std::vector<uint8_t>& out, int timeoutMs, std::string& err);

    // 驱动实际生效的参数
    int width() const { return width_; }
    int height() const { return height_; }
    double fps() const { return fps_; }

    // 累计统计
    uint64_t corruptBuffers() const { return corruptBuffers_; }  // 被驱动标记为损坏的缓冲区数
    uint64_t skippedFrames() const { return skippedFrames_; }    // 因积压而被跳过的旧帧数

private:
    struct Buffer {
        void* start = nullptr;
        size_t length = 0;
    };

    int fd_ = -1;
    bool streaming_ = false;
    std::vector<Buffer> buffers_;
    int width_ = 0;
    int height_ = 0;
    double fps_ = 0.0;
    uint64_t corruptBuffers_ = 0;
    uint64_t skippedFrames_ = 0;
};

}  // namespace nxis
