// 单个 USB 相机的处理流水线：采集线程（V4L2+MMAP）+ 解码线程（libjpeg-turbo），两者相互独立。
//
//   采集线程 --(只保留最新一帧的 MJPEG 信箱)--> 解码线程 --(最新一帧 YUV 画面)--> 输出线程
//
// 相机掉线（USB 电压不稳、接触不良、被拔出、码流卡死等）时，采集线程会立刻把画面标记为无效
// （输出线程据此发送黑帧），然后不断重试打开相机；恢复后自动继续输出相机画面。
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "camera_types.h"
#include "common.h"
#include "yuv_frame.h"

namespace nxis {

class CameraPipeline {
public:
    using FetchResult = ::nxis::FetchResult;

    // outSubsamp：输出画面的色度采样（TJSAMP_*）。
    CameraPipeline(const CameraConfig& cfg, const CameraTuning& tuning, int outSubsamp, bool allowPassthrough);
    ~CameraPipeline();
    CameraPipeline(const CameraPipeline&) = delete;
    CameraPipeline& operator=(const CameraPipeline&) = delete;

    bool start(std::string& err);
    // 通知两个线程退出（立即返回，不等待）。多路相机可以先全部 requestStop() 再逐个 stop()，并行收尾。
    // 会唤醒正在 waitForFrame() 的输出线程。
    void requestStop();
    // 通知退出并等待线程结束。相机固件挂死时，驱动里的控制请求最长可能阻塞约 5 秒才返回。
    void stop();

    const CameraConfig& config() const { return cfg_; }
    const CameraStats& stats() const { return stats_; }

    // 供输出线程调用：取最新画面。
    //  seenSeq   调用者上次取走的帧序号（调用者自行保存，初值 0），有新画面时被更新；
    //  staleNs   画面的采集时间距今超过该值视为过期（返回 Black）；
    //  copy      有新画面时在锁内被调用一次，收到 YUV 和可选的原始 MJPEG。
    template <typename CopyFn>
    FetchResult fetch(uint64_t& seenSeq, int64_t nowNsValue, int64_t staleNs, CopyFn&& copy) {
        std::lock_guard<std::mutex> lk(slotMutex_);
        if (!haveFrame_ || nowNsValue - frontCaptureNs_ > staleNs) return FetchResult::Black;
        if (frontSeq_ == seenSeq) return FetchResult::Unchanged;
        copy(static_cast<const YuvFrame&>(front_), static_cast<const std::vector<uint8_t>&>(frontJpeg_));
        seenSeq = frontSeq_;
        return FetchResult::Updated;
    }

    // 等到“相对 base 又发布了 need 帧”，或到达绝对时间 deadlineNs（nowNs() 时间轴）。
    // 返回当前已发布的帧数（超时也返回当前值）。
    uint64_t waitForFrame(uint64_t base, uint64_t need, int64_t deadlineNs) const {
        return event_.waitFor(base, need, deadlineNs);
    }

private:
    struct Packet {
        std::vector<uint8_t> data;  // 一帧 MJPEG
        int64_t captureNs = 0;      // 采集时间
        uint64_t session = 0;       // 所属的采集会话
    };

    void captureLoop();
    void decodeLoop();

    uint64_t beginSession();  // 新的采集会话开始，返回会话号
    void endSession();        // 采集会话结束：画面立刻失效
    void sleepInterruptible(int ms);

    const CameraConfig cfg_;
    const CameraTuning tuning_;
    const int outSubsamp_;
    const bool allowPassthrough_;

    std::atomic<bool> stop_{false};
    bool started_ = false;
    std::thread captureThread_;
    std::thread decodeThread_;
    MonoCondMutex stopCm_;  // 用于可被 stop() 打断的休眠
    FrameEvent event_;      // 解码线程每发布一帧就通知一次

    // 采集线程 -> 解码线程：只保留最新一帧的信箱
    std::mutex mailMutex_;
    std::condition_variable mailCv_;
    Packet pending_;
    bool hasPending_ = false;

    // 解码线程 -> 输出线程：最新的解码画面
    std::mutex slotMutex_;
    YuvFrame front_;
    std::vector<uint8_t> frontJpeg_;  // 原始尺寸正确、解码验证通过时才保留
    uint64_t frontSeq_ = 0;
    int64_t frontCaptureNs_ = 0;
    bool haveFrame_ = false;
    uint64_t session_ = 0;  // 当前采集会话号（受 slotMutex_ 保护）

    std::atomic<int64_t> lastDecodeOkNs_{0};
    CameraStats stats_;
};

}  // namespace nxis
