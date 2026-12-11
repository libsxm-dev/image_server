// 推流服务：每一路画面各自编码并通过 UDP 推流，包头里的 image_id 区分每一路。
//
//   head_camera（双目）      -> 0x01  JPEG
//   left_camera  RGB         -> 0x02  JPEG          （usb 或 realsense）
//   left_camera  深度        -> 0x03  Z16，可用 Zstd 压缩（仅 realsense）
//   right_camera RGB         -> 0x04  JPEG          （usb 或 realsense）
//   right_camera 深度        -> 0x05  Z16，可用 Zstd 压缩（仅 realsense）
//
// 每一路输出流有自己的线程：等采集流水线出新画面 -> 编码 -> 发送，互不阻塞。
#pragma once

#include <atomic>
#include <csignal>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "camera_pipeline.h"
#include "config.h"
#include "image_id.h"
#include "mjpeg_codec.h"
#include "realsense_pipeline.h"
#include "turbojpeg.h"
#include "udp_sender.h"
#include "yuv_frame.h"

namespace nxis {

class StreamServer {
public:
    // 需要重编码的 JPEG 使用 4:2:0。
    static constexpr int kJpegSubsamp = TJSAMP_420;

    explicit StreamServer(const AppConfig& cfg);
    ~StreamServer();
    StreamServer(const StreamServer&) = delete;
    StreamServer& operator=(const StreamServer&) = delete;

    // 校验配置、打开 UDP、启动所有相机线程和输出线程
    bool start(std::string& err);

    // 在调用线程中运行，直到 *stopFlag 变为非 0（期间按配置的间隔打印统计）
    void run(const volatile std::sig_atomic_t* stopFlag);

    // 停止所有输出线程和相机线程
    void stop();

private:
    enum class StreamKind { Jpeg, DepthZ16 };
    enum class SourceKind { Usb, RealsenseColor, RealsenseDepth };

    struct Stream {
        // ---- 固定属性 ----
        uint8_t imageId = 0;
        std::string name;                 // 日志和线程名用："head" / "left_rgb" / "left_depth" / ...
        StreamKind kind = StreamKind::Jpeg;
        SourceKind source = SourceKind::Usb;
        CameraPipeline* usb = nullptr;    // source == Usb 时指向所属的相机（不拥有）
        RealsensePipeline* rs = nullptr;  // source 为 Realsense* 时指向所属的相机（不拥有）
        int width = 0;
        int height = 0;
        int fps = 0;                      // 相机帧率
        unsigned decimation = 1;          // 相机每出 N 帧输出 1 帧（由配置的 fps 上限决定）
        double outFps = 0.0;              // 实际输出帧率 = fps / decimation

        // ---- 运行时 ----
        std::unique_ptr<UdpSender> sender;
        JpegEncoder encoder;              // kind == Jpeg
        YuvFrame yuv;                     // source == Usb
        std::vector<uint8_t> mjpeg;       // 头部相机原始 JPEG，可直接发送
        std::vector<uint8_t> rgb;         // source == RealsenseColor：RGB8
        std::vector<uint8_t> depth;       // source == RealsenseDepth：Z16
        std::thread thread;

        // ---- 统计（输出线程写，统计打印读）----
        std::atomic<uint64_t> frames{0};
        std::atomic<uint64_t> bytes{0};
        std::atomic<uint64_t> sendFailures{0};
        std::atomic<uint64_t> encodes{0};
        std::atomic<uint64_t> encodeNs{0};
        std::atomic<bool> live{false};    // 最近一次取到的画面是否有效

        // 统计打印用的快照（只在 printStats 的调用线程里读写）
        uint64_t statFrames = 0;
        uint64_t statBytes = 0;
        uint64_t statFailures = 0;
        uint64_t statEncodes = 0;
        uint64_t statEncodeNs = 0;
        struct {
            uint64_t captured = 0;
            uint64_t decoded = 0;
            uint64_t decodeFailed = 0;
            uint64_t decodeNs = 0;
            uint64_t reconnects = 0;
        } camSnap;
    };

    // 根据配置建立相机和输出流（只建对象，不启动线程）
    void addUsbStream(const CameraSettings& cam, const char* name, ImageId id);
    void addRealsenseStreams(const CameraSettings& cam, const char* name, ImageId rgbId, ImageId depthId);
    void initStreamRate(Stream& s);

    // 输出线程主循环
    void runStream(Stream& s);
    // 等到“相对 base 又发布了 decimation 帧”或超时；返回当前已发布的帧数
    uint64_t waitForFrames(const Stream& s, uint64_t base, int64_t deadlineNs) const;
    // 取最新画面到 s 自己的缓冲区
    FetchResult fetchFrame(Stream& s, uint64_t& seenSeq, int64_t nowNsValue, int64_t staleNs);
    // 返回原始 MJPEG，或将 s 缓冲区里的画面编码为 JPEG。
    bool encodeFrame(Stream& s, const uint8_t*& jpeg, size_t& jpegSize, std::string& err);

    void printStats(double seconds);

    const AppConfig cfg_;
    std::vector<std::unique_ptr<CameraPipeline>> usbCameras_;
    std::vector<std::unique_ptr<RealsensePipeline>> rsCameras_;
    std::vector<std::unique_ptr<Stream>> streams_;
    std::atomic<bool> stop_{false};
    bool started_ = false;
};

}  // namespace nxis
