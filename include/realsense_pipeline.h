// 单台 RealSense（D405）相机的采集流水线：采集线程用 librealsense2 同时取彩色图和深度图，
// 各自只保留最新的一帧，供输出线程取走。
//
//   librealsense2 采集线程 --(最新一帧 RGB8)--> 彩色输出线程（编码成 JPEG 推流）
//                        --(最新一帧 Z16)----> 深度输出线程（原始数据推流）
//
// 相机打不开或掉线时，两路画面都立刻失效（输出线程改发黑帧/全 0 深度帧），采集线程在后台不断重试。
//
// 这个头文件不依赖 librealsense2 的头文件：没有编译进 RealSense 支持的版本（见 CMakeLists.txt）
// 也能包含它，只是 start() 会直接返回失败。
#pragma once

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "camera_types.h"
#include "common.h"

namespace nxis {

struct RealsenseConfig {
    std::string name;    // 日志中显示的名字，例如 "wrist_left"
    std::string serial;  // 相机序列号，例如 "260322276303"
    int colorWidth = 640;
    int colorHeight = 480;
    int colorFps = 30;
    int depthWidth = 640;
    int depthHeight = 480;
    int depthFps = 30;
};

class RealsensePipeline {
public:
    using FetchResult = ::nxis::FetchResult;

    RealsensePipeline(const RealsenseConfig& cfg, const CameraTuning& tuning);
    ~RealsensePipeline();
    RealsensePipeline(const RealsensePipeline&) = delete;
    RealsensePipeline& operator=(const RealsensePipeline&) = delete;

    // 启动采集线程。启动前会校验分辨率/帧率/序列号是否合法。
    // 相机当前不在线不算失败：采集线程会一直重试，start() 立即返回 true。
    bool start(std::string& err);
    // 通知采集线程退出（立即返回，不等待）。会唤醒正在 waitForColor()/waitForDepth() 的输出线程。
    void requestStop();
    // 通知退出并等待采集线程结束。
    void stop();

    const RealsenseConfig& config() const { return cfg_; }
    const CameraStats& stats() const { return stats_; }

    // 取最新一帧彩色图。dst 为 RGB8、行优先、colorWidth*colorHeight*3 字节。
    //  seenSeq  调用者上次取走的帧序号（调用者自行保存，初值 0），有新画面时被更新；
    //  staleNs  画面的采集时间距今超过该值视为过期（返回 Black）。
    FetchResult fetchColor(uint64_t& seenSeq, int64_t nowNsValue, int64_t staleNs, std::vector<uint8_t>& dst);
    // 取最新一帧深度图。dst 为 Z16（uint16 小端，行优先），depthWidth*depthHeight*2 字节。
    FetchResult fetchDepth(uint64_t& seenSeq, int64_t nowNsValue, int64_t staleNs, std::vector<uint8_t>& dst);

    // 等到“相对 base 又发布了 need 帧”彩色图/深度图，或到达绝对时间 deadlineNs（nowNs() 时间轴）。
    // 返回当前已发布的帧数（超时也返回当前值）。
    uint64_t waitForColor(uint64_t base, uint64_t need, int64_t deadlineNs) const;
    uint64_t waitForDepth(uint64_t base, uint64_t need, int64_t deadlineNs) const;

private:
    // 最新一帧画面
    struct Slot {
        std::mutex mutex;
        std::vector<uint8_t> data;
        uint64_t seq = 0;
        int64_t captureNs = 0;
        bool have = false;
    };

    void captureLoop();
    void sleepInterruptible(int ms);
    uint64_t beginSession();  // 新的采集会话开始，返回会话号
    void endSession();        // 采集会话结束：两路画面立刻失效
    // 发布一帧到 slot：先在锁内拷贝并更新序号，再通知等待者。session 与当前会话不一致时丢弃。
    void publish(Slot& slot, FrameEvent& event, const uint8_t* src, size_t bytes, int64_t captureNs, uint64_t session);
    static FetchResult fetch(Slot& slot, uint64_t& seenSeq, int64_t nowNsValue, int64_t staleNs,
                             std::vector<uint8_t>& dst);

    const RealsenseConfig cfg_;
    const CameraTuning tuning_;

    std::atomic<bool> stop_{false};
    bool started_ = false;
    std::thread thread_;
    MonoCondMutex stopCm_;  // 用于可被 stop() 打断的休眠

    Slot color_;
    Slot depth_;
    FrameEvent colorEvent_;
    FrameEvent depthEvent_;
    uint64_t session_ = 0;  // 当前采集会话号（受 color_.mutex 和 depth_.mutex 保护）

    CameraStats stats_;
};

}  // namespace nxis
