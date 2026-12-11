#include "camera_pipeline.h"

#include <algorithm>
#include <cstdio>
#include <utility>

#include "mjpeg_codec.h"
#include "v4l2_capture.h"

namespace nxis {

namespace {

// 非“良性”警告的帧连续出现这么多次后，认为这是该相机码流的固有特性，转为接受这类帧
constexpr int kWarnDropLimit = 30;
// 同类日志的最小间隔
constexpr int64_t kLogIntervalNs = 5LL * 1000000000LL;
constexpr int64_t kOpenLogIntervalNs = 30LL * 1000000000LL;

constexpr int64_t msToNs(int ms) { return static_cast<int64_t>(ms) * 1000000LL; }

// libjpeg 报 "Corrupt JPEG data: N extraneous bytes before marker 0xd9" 时，判断这是不是相机在 EOI 之前
// 加的填充字节（很多 UVC 相机的常态，画面完全正常），而不是码流损坏：EOI 之前必须紧挨着至少 N 个相同的字节。
bool isHarmlessPadding(const std::string& warning, const std::vector<uint8_t>& jpeg) {
    const size_t pos = warning.find("extraneous bytes before marker 0xd9");
    if (pos == std::string::npos) return false;
    unsigned n = 0;
    if (std::sscanf(warning.c_str(), "Corrupt JPEG data: %u extraneous bytes", &n) != 1 || n == 0) return false;

    // 从末尾向前找最后一个 EOI (FF D9)
    size_t eoi = std::string::npos;
    for (size_t i = jpeg.size(); i >= 2; --i) {
        if (jpeg[i - 2] == 0xFF && jpeg[i - 1] == 0xD9) {
            eoi = i - 2;
            break;
        }
    }
    if (eoi == std::string::npos || eoi < n) return false;
    const uint8_t pad = jpeg[eoi - 1];
    for (size_t i = 1; i <= n; ++i) {
        if (jpeg[eoi - i] != pad) return false;
    }
    return true;
}

}  // namespace

CameraPipeline::CameraPipeline(const CameraConfig& cfg, const CameraTuning& tuning, int outSubsamp, bool allowPassthrough)
    : cfg_(cfg), tuning_(tuning), outSubsamp_(outSubsamp), allowPassthrough_(allowPassthrough) {}

CameraPipeline::~CameraPipeline() { stop(); }

bool CameraPipeline::start(std::string& err) {
    if (started_) return true;
    if (!front_.allocate(cfg_.width, cfg_.height, outSubsamp_)) {
        err = "camera '" + cfg_.name + "': unsupported frame geometry " + std::to_string(cfg_.width) + "x" +
              std::to_string(cfg_.height) + " for chroma subsampling " + subsampName(outSubsamp_);
        return false;
    }
    stop_.store(false);
    try {
        decodeThread_ = std::thread(&CameraPipeline::decodeLoop, this);
        captureThread_ = std::thread(&CameraPipeline::captureLoop, this);
    } catch (const std::exception& e) {
        err = std::string("failed to start threads: ") + e.what();
        started_ = true;  // 让 stop() 回收已经启动的线程
        stop();
        return false;
    }
    started_ = true;
    return true;
}

void CameraPipeline::requestStop() {
    {
        std::lock_guard<MonoCondMutex> lk(stopCm_);
        stop_.store(true);
        stopCm_.notifyAll();
    }
    {
        // 持锁后再通知，避免解码线程刚检查完条件、尚未进入等待时丢失唤醒
        std::lock_guard<std::mutex> lk(mailMutex_);
    }
    mailCv_.notify_all();
    // 让正在 waitForFrame() 的输出线程立刻醒来（它们在循环里检查 stop_）
    event_.publish();
}

void CameraPipeline::stop() {
    if (!started_) return;
    requestStop();
    if (captureThread_.joinable()) captureThread_.join();
    if (decodeThread_.joinable()) decodeThread_.join();
    started_ = false;
}

uint64_t CameraPipeline::beginSession() {
    std::lock_guard<std::mutex> lk(slotMutex_);
    haveFrame_ = false;
    return ++session_;
}

void CameraPipeline::endSession() {
    // 会话号加一：解码线程里还没处理完的旧帧不会再被发布；haveFrame_ 置假：拼接线程立刻改用黑色画面
    std::lock_guard<std::mutex> lk(slotMutex_);
    haveFrame_ = false;
    ++session_;
}

void CameraPipeline::sleepInterruptible(int ms) {
    const int64_t deadline = nowNs() + msToNs(ms);
    std::lock_guard<MonoCondMutex> lk(stopCm_);
    while (!stop_.load() && nowNs() < deadline) stopCm_.waitUntil(deadline);
}

// ----------------------------------------------------------------------------
// 采集线程
// ----------------------------------------------------------------------------
void CameraPipeline::captureLoop() {
    setCurrentThreadName("cap_" + cfg_.name);
    const char* name = cfg_.name.c_str();

    V4l2Capture::Config vc;
    vc.device = cfg_.device;
    vc.width = cfg_.width;
    vc.height = cfg_.height;
    vc.fps = cfg_.fps;

    V4l2Capture cap;
    Packet pkt;
    std::string lastOpenErr;
    int64_t lastOpenLogNs = 0;

    // 重试间隔：设备节点不存在/被占用这类“立刻失败”的情况始终按基准间隔重试（重新插上后能很快恢复）；
    // 驱动调用长时间阻塞（相机固件无响应）或者打开后很快又断流时，间隔逐次加倍，避免频繁重开折腾相机。
    const int baseRetryMs = std::max(1, tuning_.retryIntervalMs);
    const int maxRetryMs = std::max(baseRetryMs, tuning_.maxRetryIntervalMs);
    int backoffMs = baseRetryMs;
    auto growBackoff = [&]() { backoffMs = std::min(backoffMs * 2, maxRetryMs); };

    while (!stop_.load()) {
        std::string err;
        const int64_t openStartNs = nowNs();
        if (!cap.open(vc, err)) {
            // 相机不存在/被占用/供电异常等：保持黑色画面并不断重试。相同的错误不重复刷屏。
            const int64_t now = nowNs();
            int waitMs = baseRetryMs;
            if (now - openStartNs > msToNs(1000)) {
                growBackoff();
                waitMs = backoffMs;
            }
            if (err != lastOpenErr || now - lastOpenLogNs > kOpenLogIntervalNs) {
                NXIS_LOGW("[%s] camera unavailable (%s); showing black and retrying", name, err.c_str());
                lastOpenErr = err;
                lastOpenLogNs = now;
            }
            sleepInterruptible(waitMs);
            continue;
        }
        lastOpenErr.clear();

        const uint64_t session = beginSession();
        stats_.streaming.store(true);
        NXIS_LOGI("[%s] %s opened: MJPEG %dx%d @ %.3g fps (requested %dx%d @ %d fps)", name, cfg_.device.c_str(),
                  cap.width(), cap.height(), cap.fps(), cfg_.width, cfg_.height, cfg_.fps);
        if (cap.width() != cfg_.width || cap.height() != cfg_.height) {
            NXIS_LOGW("[%s] driver selected %dx%d instead of %dx%d; frames will be center-cropped/padded", name,
                      cap.width(), cap.height(), cfg_.width, cfg_.height);
        }

        const int64_t startNs = nowNs();
        int64_t lastFrameNs = startNs;
        int64_t firstFrameNs = 0;
        std::string reason;

        while (!stop_.load()) {
            const V4l2Capture::GrabResult r = cap.grab(pkt.data, 100, err);
            const int64_t now = nowNs();

            if (r == V4l2Capture::GrabResult::Frame) {
                if (firstFrameNs == 0) {
                    firstFrameNs = now;
                    NXIS_LOGI("[%s] video stream is live (first frame after %.0f ms)", name, (now - startNs) / 1e6);
                }
                lastFrameNs = now;
                pkt.captureNs = now;
                pkt.session = session;
                stats_.captured.fetch_add(1, std::memory_order_relaxed);
                {
                    // 信箱里只保留最新一帧：解码线程来不及处理时旧帧被直接覆盖
                    std::lock_guard<std::mutex> lk(mailMutex_);
                    std::swap(pending_, pkt);
                    if (hasPending_) stats_.overwritten.fetch_add(1, std::memory_order_relaxed);
                    hasPending_ = true;
                }
                mailCv_.notify_one();
            } else if (r == V4l2Capture::GrabResult::Error) {
                reason = err;
                break;
            } else {
                // 超时或坏帧：检查码流是否已经卡死
                const int limitMs = firstFrameNs ? tuning_.frameTimeoutMs : tuning_.firstFrameTimeoutMs;
                if (now - lastFrameNs > msToNs(limitMs)) {
                    reason = "no frame received for " + std::to_string((now - lastFrameNs) / 1000000) + " ms";
                    break;
                }
            }
            stats_.corruptBuffers.store(cap.corruptBuffers(), std::memory_order_relaxed);

            // 一直有帧到达但始终解不出画面（例如供电不足导致码流持续损坏）：重新打开相机
            if (firstFrameNs) {
                const int64_t lastOk = std::max(lastDecodeOkNs_.load(std::memory_order_relaxed), firstFrameNs);
                if (now - lastOk > msToNs(tuning_.decodeFailTimeoutMs)) {
                    reason = "frames could not be decoded for " + std::to_string((now - lastOk) / 1000000) + " ms";
                    break;
                }
            }
        }

        endSession();
        stats_.streaming.store(false);
        cap.close();

        if (!stop_.load()) {
            stats_.reconnects.fetch_add(1, std::memory_order_relaxed);
            // 这次采集稳定出图足够久：下次按基准间隔重连；否则（刚打开就断流/一直不出图）逐次拉长间隔
            const bool healthy = firstFrameNs != 0 && lastDecodeOkNs_.load(std::memory_order_relaxed) - firstFrameNs >=
                                                          msToNs(tuning_.healthySessionMs);
            if (healthy) {
                backoffMs = baseRetryMs;
            } else {
                growBackoff();
            }
            NXIS_LOGW("[%s] video stream lost (%s); showing black, reconnecting in %d ms", name, reason.c_str(),
                      backoffMs);
            sleepInterruptible(backoffMs);
        }
    }
}

// ----------------------------------------------------------------------------
// 解码线程
// ----------------------------------------------------------------------------
void CameraPipeline::decodeLoop() {
    setCurrentThreadName("dec_" + cfg_.name);
    const char* name = cfg_.name.c_str();

    MjpegDecoder decoder;
    YuvFrame back;
    back.allocate(cfg_.width, cfg_.height, outSubsamp_);
    Packet pkt;

    int warnDropStreak = 0;       // 连续被丢弃的“带警告帧”数量
    uint64_t streakSession = 0;   // 这一串警告帧开始时所在的采集会话
    int cleanStreak = 0;          // acceptWarnings 生效期间连续的正常帧数量
    bool acceptWarnings = false;
    int64_t lastFailLogNs = 0;
    uint64_t failsSinceLog = 0;
    int fmtW = 0, fmtH = 0, fmtSub = -2;
    bool fmtFast = false;

    for (;;) {
        {
            std::unique_lock<std::mutex> lk(mailMutex_);
            mailCv_.wait(lk, [&] { return stop_.load() || hasPending_; });
            if (stop_.load()) break;
            std::swap(pkt, pending_);
            hasPending_ = false;
        }

        const int64_t t0 = nowNs();
        const MjpegDecoder::Result res = decoder.decode(pkt.data.data(), pkt.data.size(), back);
        const int64_t t1 = nowNs();

        // libjpeg 的警告通常意味着这一帧数据有损坏（USB 传输丢数据等），显示出来会花屏，所以默认丢弃这类帧。
        // 例外 1：EOI 之前的填充字节是很多 UVC 相机的常态，画面不受影响，视为正常帧。
        // 例外 2：如果连续 kWarnDropLimit 帧都带警告，而且重新打开相机之后依然如此，说明这是该相机码流的
        //         固有特性（例如每帧都不带 EOI），继续丢弃只会一直黑屏，于是改为接受；
        //         之后只要连续出现 kWarnDropLimit 帧正常帧，就恢复为丢弃带警告的帧。
        bool publish = false;
        const bool clean = res == MjpegDecoder::Result::Ok ||
                           (res == MjpegDecoder::Result::OkWithWarning &&
                            isHarmlessPadding(decoder.lastMessage(), pkt.data));
        // 直传独立且完整的 JPEG。有解码警告或尺寸不符时仍使用原有的 YUV 编码路径。
        const bool passthrough = allowPassthrough_ && res == MjpegDecoder::Result::Ok &&
                                 decoder.srcWidth() == cfg_.width && decoder.srcHeight() == cfg_.height;
        if (clean) {
            publish = true;
            warnDropStreak = 0;
            if (acceptWarnings && ++cleanStreak >= kWarnDropLimit) {
                acceptWarnings = false;
                cleanStreak = 0;
            }
        } else if (res == MjpegDecoder::Result::OkWithWarning) {
            cleanStreak = 0;
            if (acceptWarnings) {
                publish = true;
            } else {
                // 被丢弃的帧不会刷新 lastDecodeOkNs_，所以采集线程会在 decodeFailTimeoutMs 之后先重新打开一次相机
                if (warnDropStreak == 0) streakSession = pkt.session;
                if (++warnDropStreak >= kWarnDropLimit && pkt.session != streakSession) {
                    acceptWarnings = true;
                    publish = true;
                    NXIS_LOGW("[%s] every frame still decodes with a warning after re-opening the camera (\"%s\"); "
                              "accepting such frames",
                              name, decoder.lastMessage().c_str());
                }
            }
        }

        if (!publish) {
            stats_.decodeFailed.fetch_add(1, std::memory_order_relaxed);
            ++failsSinceLog;
            if (t1 - lastFailLogNs > kLogIntervalNs) {
                NXIS_LOGW("[%s] dropped %llu undecodable frame(s), last error: %s (frame size %zu bytes)", name,
                          static_cast<unsigned long long>(failsSinceLog), decoder.lastMessage().c_str(),
                          pkt.data.size());
                lastFailLogNs = t1;
                failsSinceLog = 0;
            }
            continue;
        }

        // 码流格式第一次出现或发生变化时记录一次
        if (decoder.srcWidth() != fmtW || decoder.srcHeight() != fmtH || decoder.srcSubsamp() != fmtSub ||
            decoder.usedFastPath() != fmtFast) {
            fmtW = decoder.srcWidth();
            fmtH = decoder.srcHeight();
            fmtSub = decoder.srcSubsamp();
            fmtFast = decoder.usedFastPath();
            if (fmtFast) {
                NXIS_LOGI("[%s] stream format: %dx%d JPEG %s, direct YUV decode", name, fmtW, fmtH,
                          subsampName(fmtSub));
            } else {
                NXIS_LOGW("[%s] stream format: %dx%d JPEG %s differs from the expected %dx%d; using the slower RGB "
                          "conversion path (center crop/pad)",
                          name, fmtW, fmtH, subsampName(fmtSub), cfg_.width, cfg_.height);
            }
        }

        lastDecodeOkNs_.store(t1, std::memory_order_relaxed);
        stats_.decodeNs.fetch_add(static_cast<uint64_t>(t1 - t0), std::memory_order_relaxed);

        {
            std::lock_guard<std::mutex> lk(slotMutex_);
            if (pkt.session != session_) continue;  // 该帧所属的采集会话已结束（相机已掉线），不再发布
            std::swap(front_, back);
            if (passthrough) frontJpeg_.swap(pkt.data);
            else frontJpeg_.clear();
            ++frontSeq_;
            frontCaptureNs_ = pkt.captureNs;
            haveFrame_ = true;
        }
        stats_.decoded.fetch_add(1, std::memory_order_relaxed);
        event_.publish();
    }
}

}  // namespace nxis
