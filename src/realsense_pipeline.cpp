// RealSense（D405）采集：librealsense2 的 pipeline 一次打开彩色和深度两路流，
// 采集线程把每一路最新的一帧放进自己的 Slot，输出线程随时取走。
#include "realsense_pipeline.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <exception>
#include <memory>

#include "common.h"

#ifdef NXIS_HAVE_REALSENSE
// librealsense2 的头文件本身在 -Wall -Wextra 下会触发好几类警告，这里只压掉它自己的，不影响本工程的代码
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wignored-qualifiers"
#pragma GCC diagnostic ignored "-Wsign-compare"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#pragma GCC diagnostic ignored "-Wdeprecated-copy"
#pragma GCC diagnostic ignored "-Wreorder"
#include <librealsense2/rs.hpp>
#pragma GCC diagnostic pop
#endif

namespace nxis {

namespace {

// （没有编译进 RealSense 支持的版本用不到下面几个常量/函数）
[[maybe_unused]] constexpr int64_t msToNs(int ms) { return static_cast<int64_t>(ms) * 1000000LL; }
// 相同的“相机打不开”错误至少隔这么久才再打印一次
[[maybe_unused]] constexpr int64_t kOpenLogIntervalNs = 30LL * 1000000000LL;
// 取帧的等待上限：决定采集线程多久能响应一次停止请求
[[maybe_unused]] constexpr unsigned kWaitTimeoutMs = 100;

bool validGeometry(int width, int height, int fps) {
    return width >= 2 && height >= 2 && (width & 1) == 0 && (height & 1) == 0 && fps > 0;
}

}  // namespace

RealsensePipeline::RealsensePipeline(const RealsenseConfig& cfg, const CameraTuning& tuning)
    : cfg_(cfg), tuning_(tuning) {}

RealsensePipeline::~RealsensePipeline() { stop(); }

bool RealsensePipeline::start(std::string& err) {
    if (started_) return true;

    if (cfg_.serial.empty()) {
        err = "camera '" + cfg_.name + "': the RealSense serial number is empty";
        return false;
    }
    if (!validGeometry(cfg_.colorWidth, cfg_.colorHeight, cfg_.colorFps) ||
        !validGeometry(cfg_.depthWidth, cfg_.depthHeight, cfg_.depthFps)) {
        err = "camera '" + cfg_.name + "': unsupported stream geometry (width/height must be positive and even, fps positive)";
        return false;
    }

#ifndef NXIS_HAVE_REALSENSE
    err = "camera '" + cfg_.name +
          "': this build has no RealSense support (libs/<arch>/librealsense2.so* was not found when the project was built)";
    return false;
#else
    stop_.store(false);
    try {
        thread_ = std::thread(&RealsensePipeline::captureLoop, this);
    } catch (const std::exception& e) {
        err = std::string("failed to start the capture thread: ") + e.what();
        return false;
    }
    started_ = true;
    return true;
#endif
}

void RealsensePipeline::requestStop() {
    {
        std::lock_guard<MonoCondMutex> lk(stopCm_);
        stop_.store(true);
        stopCm_.notifyAll();
    }
    // 让正在 waitForColor() / waitForDepth() 的输出线程立刻醒来（它们在循环里检查 stop_）
    colorEvent_.publish();
    depthEvent_.publish();
}

void RealsensePipeline::stop() {
    if (!started_) return;
    requestStop();
    if (thread_.joinable()) thread_.join();
    started_ = false;
}

void RealsensePipeline::sleepInterruptible(int ms) {
    const int64_t deadline = nowNs() + msToNs(ms);
    std::lock_guard<MonoCondMutex> lk(stopCm_);
    while (!stop_.load() && nowNs() < deadline) stopCm_.waitUntil(deadline);
}

uint64_t RealsensePipeline::beginSession() {
    std::lock_guard<std::mutex> lc(color_.mutex);
    std::lock_guard<std::mutex> ld(depth_.mutex);
    color_.have = false;
    depth_.have = false;
    return ++session_;
}

void RealsensePipeline::endSession() {
    // 会话号加一：采集线程里还没发布的旧帧不会再被发布；have 置假：输出线程立刻改用黑帧
    std::lock_guard<std::mutex> lc(color_.mutex);
    std::lock_guard<std::mutex> ld(depth_.mutex);
    color_.have = false;
    depth_.have = false;
    ++session_;
}

void RealsensePipeline::publish(Slot& slot, FrameEvent& event, const uint8_t* src, size_t bytes, int64_t captureNs,
                                uint64_t session) {
    {
        std::lock_guard<std::mutex> lk(slot.mutex);
        if (session != session_) return;  // 该帧所属的采集会话已结束（相机已掉线），不再发布
        slot.data.assign(src, src + bytes);
        ++slot.seq;
        slot.captureNs = captureNs;
        slot.have = true;
    }
    // 解锁之后再通知：等待者被唤醒时一定能看到已经写好的画面
    event.publish();
}

RealsensePipeline::FetchResult RealsensePipeline::fetch(Slot& slot, uint64_t& seenSeq, int64_t nowNsValue,
                                                        int64_t staleNs, std::vector<uint8_t>& dst) {
    std::lock_guard<std::mutex> lk(slot.mutex);
    if (!slot.have || nowNsValue - slot.captureNs > staleNs) return FetchResult::Black;
    if (slot.seq == seenSeq) return FetchResult::Unchanged;
    dst = slot.data;
    seenSeq = slot.seq;
    return FetchResult::Updated;
}

RealsensePipeline::FetchResult RealsensePipeline::fetchColor(uint64_t& seenSeq, int64_t nowNsValue, int64_t staleNs,
                                                             std::vector<uint8_t>& dst) {
    return fetch(color_, seenSeq, nowNsValue, staleNs, dst);
}

RealsensePipeline::FetchResult RealsensePipeline::fetchDepth(uint64_t& seenSeq, int64_t nowNsValue, int64_t staleNs,
                                                             std::vector<uint8_t>& dst) {
    return fetch(depth_, seenSeq, nowNsValue, staleNs, dst);
}

uint64_t RealsensePipeline::waitForColor(uint64_t base, uint64_t need, int64_t deadlineNs) const {
    return colorEvent_.waitFor(base, need, deadlineNs);
}

uint64_t RealsensePipeline::waitForDepth(uint64_t base, uint64_t need, int64_t deadlineNs) const {
    return depthEvent_.waitFor(base, need, deadlineNs);
}

#ifdef NXIS_HAVE_REALSENSE

namespace {

const char* streamLabel(rs2_stream type) { return type == RS2_STREAM_COLOR ? "color" : "depth"; }

// 整个进程共用一个 context，并且串行地构造/启动 pipeline。
// librealsense 的设备枚举是进程级的后端状态：两台相机的采集线程各自建 context 并同时 start() 时，
// ThreadSanitizer 在 pipeline::start() 里报告过数据竞争。串行打开只影响打开/重连的那一小段时间。
rs2::context& sharedContext() {
    // 故意不析构：进程退出时不必等待 librealsense 的后台线程收尾
    static rs2::context* const ctx = new rs2::context();
    return *ctx;
}

std::mutex& openMutex() {
    static std::mutex m;
    return m;
}

// 序列号对应的相机现在是否连着。取设备列表是快照操作，很快；
// 而 pipeline::start() 在找不到相机时会在库内部等约 15 秒才报错（实测），这期间采集线程既不能响应
// 停止请求，也无法重试。所以先在这里查一下，相机不在就跳过 start()。
bool devicePresent(const std::string& serial) {
    for (rs2::device dev : sharedContext().query_devices()) {
        if (dev.supports(RS2_CAMERA_INFO_SERIAL_NUMBER) && serial == dev.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER)) {
            return true;
        }
    }
    return false;
}

// 打印实际生效的流参数；与配置不一致时额外警告
void logStreamProfiles(const rs2::pipeline_profile& prof, const RealsenseConfig& cfg) {
    for (const rs2::stream_profile& sp : prof.get_streams()) {
        if (sp.stream_type() != RS2_STREAM_COLOR && sp.stream_type() != RS2_STREAM_DEPTH) continue;
        const rs2::video_stream_profile vsp = sp.as<rs2::video_stream_profile>();
        const bool isColor = sp.stream_type() == RS2_STREAM_COLOR;
        const int wantW = isColor ? cfg.colorWidth : cfg.depthWidth;
        const int wantH = isColor ? cfg.colorHeight : cfg.depthHeight;
        const int wantFps = isColor ? cfg.colorFps : cfg.depthFps;
        const rs2_format wantFmt = isColor ? RS2_FORMAT_RGB8 : RS2_FORMAT_Z16;

        const bool match = vsp.width() == wantW && vsp.height() == wantH && vsp.fps() == wantFps && vsp.format() == wantFmt;
        if (match) {
            NXIS_LOGI("[%s] %s stream: %dx%d %s @ %d fps", cfg.name.c_str(), streamLabel(sp.stream_type()), vsp.width(),
                      vsp.height(), rs2_format_to_string(vsp.format()), vsp.fps());
        } else {
            NXIS_LOGW("[%s] %s stream: the camera selected %dx%d %s @ %d fps instead of %dx%d %s @ %d fps",
                      cfg.name.c_str(), streamLabel(sp.stream_type()), vsp.width(), vsp.height(),
                      rs2_format_to_string(vsp.format()), vsp.fps(), wantW, wantH, rs2_format_to_string(wantFmt), wantFps);
        }
    }

    // 深度值的单位（米/单位）。D405 出厂一般是 0.0001（0.1 毫米），接收端把 Z16 乘以它得到米。
    // UDP 包头里没有这个字段，接收端按 0.1 毫米换算；某台相机的单位不是这个值时需要另行约定。
    try {
        const float scale = prof.get_device().first<rs2::depth_sensor>().get_depth_scale();
        NXIS_LOGI("[%s] depth unit: %.6f m (1 unit = %.4f mm)", cfg.name.c_str(), scale, scale * 1000.0f);
    } catch (const std::exception& e) {
        NXIS_LOGW("[%s] cannot read the depth unit: %s", cfg.name.c_str(), e.what());
    }
}

// 把一帧视频数据拷进紧凑的行优先缓冲区。帧的行间距（stride）通常正好等于行字节数，不是时逐行拷贝。
void copyFrame(const rs2::video_frame& frame, int rowBytes, int rows, uint8_t* dst) {
    const uint8_t* src = static_cast<const uint8_t*>(frame.get_data());
    const int stride = frame.get_stride_in_bytes();
    if (stride == rowBytes) {
        std::memcpy(dst, src, static_cast<size_t>(rowBytes) * rows);
    } else {
        for (int y = 0; y < rows; ++y) {
            std::memcpy(dst + static_cast<size_t>(y) * rowBytes, src + static_cast<size_t>(y) * stride, rowBytes);
        }
    }
}

}  // namespace

void RealsensePipeline::captureLoop() {
    setCurrentThreadName("rs_" + cfg_.name);
    const char* name = cfg_.name.c_str();

    // 重试间隔：设备不存在/被占用这类“立刻失败”的情况始终按基准间隔重试（重新插上后能很快恢复）；
    // 打开耗时很长（固件无响应）或者打开后很快又断流时，间隔逐次加倍，避免频繁重开折腾相机。
    const int baseRetryMs = std::max(1, tuning_.retryIntervalMs);
    const int maxRetryMs = std::max(baseRetryMs, tuning_.maxRetryIntervalMs);
    int backoffMs = baseRetryMs;
    auto growBackoff = [&]() { backoffMs = std::min(backoffMs * 2, maxRetryMs); };

    std::string lastOpenErr;
    int64_t lastOpenLogNs = 0;

    // 每轮用全新的 pipeline：上一次会话里的设备句柄在掉线后已经失效
    std::unique_ptr<rs2::pipeline> pipe;
    // 临时缓冲区：彩色和深度各一个，拷贝完再放进 Slot
    std::vector<uint8_t> colorBuf(static_cast<size_t>(cfg_.colorWidth) * cfg_.colorHeight * 3);
    std::vector<uint8_t> depthBuf(static_cast<size_t>(cfg_.depthWidth) * cfg_.depthHeight * 2);

    while (!stop_.load()) {
        std::string reason;
        const int64_t openStartNs = nowNs();

        // ---- 打开相机并启动两路流 ----
        bool opened = false;
        try {
            std::lock_guard<std::mutex> lk(openMutex());
            if (stop_.load()) break;  // 等锁期间已经请求停止：不要再打开一台相机
            if (!devicePresent(cfg_.serial)) {
                reason = "no camera with this serial number is connected";
            } else {
                pipe.reset(new rs2::pipeline(sharedContext()));
                rs2::config rc;
                rc.enable_device(cfg_.serial);
                rc.enable_stream(RS2_STREAM_COLOR, cfg_.colorWidth, cfg_.colorHeight, RS2_FORMAT_RGB8, cfg_.colorFps);
                rc.enable_stream(RS2_STREAM_DEPTH, cfg_.depthWidth, cfg_.depthHeight, RS2_FORMAT_Z16, cfg_.depthFps);
                const rs2::pipeline_profile prof = pipe->start(rc);
                logStreamProfiles(prof, cfg_);
                opened = true;
            }
        } catch (const std::exception& e) {
            reason = e.what();
            // 打开失败时 pipeline 没有启动，释放它不需要 stop()
            pipe.reset();
        }

        if (!opened) {
            // 相机不存在/被占用/供电异常等：保持黑帧并不断重试。相同的错误不重复刷屏。
            const int64_t now = nowNs();
            int waitMs = baseRetryMs;
            if (now - openStartNs > msToNs(1000)) {
                growBackoff();
                waitMs = backoffMs;
            }
            if (reason != lastOpenErr || now - lastOpenLogNs > kOpenLogIntervalNs) {
                NXIS_LOGW("[%s] camera %s unavailable (%s); showing black and retrying", name, cfg_.serial.c_str(),
                          reason.c_str());
                lastOpenErr = reason;
                lastOpenLogNs = now;
            }
            sleepInterruptible(waitMs);
            continue;
        }
        lastOpenErr.clear();

        // ---- 采集 ----
        const uint64_t session = beginSession();
        stats_.streaming.store(true);
        NXIS_LOGI("[%s] %s opened", name, cfg_.serial.c_str());

        const int64_t startNs = nowNs();
        int64_t lastFrameNs = startNs;
        int64_t firstFrameNs = 0;

        while (!stop_.load()) {
            // 这一整轮都放在 try 里：除了 try_wait_for_frames()，取到帧之后访问帧数据的调用
            // （get_color_frame()、get_data()、get_stride_in_bytes() 等）出错时同样会抛 rs2::error。
            // 任何一处出错都当作相机掉线处理：结束本次会话，重新打开。
            try {
                rs2::frameset frames;
                // 超时返回 false；设备掉线等真正的错误会抛 rs2::error
                if (!pipe->try_wait_for_frames(&frames, kWaitTimeoutMs)) {
                    // 没有新帧：检查码流是否已经卡死
                    const int limitMs = firstFrameNs ? tuning_.frameTimeoutMs : tuning_.firstFrameTimeoutMs;
                    if (nowNs() - lastFrameNs > msToNs(limitMs)) {
                        reason = "no frame received for " + std::to_string((nowNs() - lastFrameNs) / 1000000) + " ms";
                        break;
                    }
                    continue;
                }
                const int64_t now = nowNs();

                if (firstFrameNs == 0) {
                    firstFrameNs = now;
                    NXIS_LOGI("[%s] video stream is live (first frame after %.0f ms)", name, (now - startNs) / 1e6);
                }
                lastFrameNs = now;
                stats_.captured.fetch_add(1, std::memory_order_relaxed);

                const rs2::video_frame color = frames.get_color_frame();
                const rs2::depth_frame depth = frames.get_depth_frame();

                // 尺寸必须与配置一致：输出流的缓冲区是按配置分配的
                const bool colorOk =
                    color && color.get_width() == cfg_.colorWidth && color.get_height() == cfg_.colorHeight;
                const bool depthOk =
                    depth && depth.get_width() == cfg_.depthWidth && depth.get_height() == cfg_.depthHeight;
                if (colorOk) {
                    copyFrame(color, cfg_.colorWidth * 3, cfg_.colorHeight, colorBuf.data());
                    publish(color_, colorEvent_, colorBuf.data(), colorBuf.size(), now, session);
                }
                if (depthOk) {
                    copyFrame(depth, cfg_.depthWidth * 2, cfg_.depthHeight, depthBuf.data());
                    publish(depth_, depthEvent_, depthBuf.data(), depthBuf.size(), now, session);
                }
                if (colorOk && depthOk) {
                    stats_.decoded.fetch_add(1, std::memory_order_relaxed);
                } else {
                    stats_.decodeFailed.fetch_add(1, std::memory_order_relaxed);
                }
            } catch (const std::exception& e) {
                reason = e.what();
                break;
            }
        }

        endSession();
        stats_.streaming.store(false);
        try {
            pipe->stop();
        } catch (const std::exception& e) {
            // 相机已经掉线时停止会失败，忽略（pipeline 析构时还会再尝试一次）
            NXIS_LOGW("[%s] stopping the camera failed: %s", name, e.what());
        }
        pipe.reset();

        if (!stop_.load()) {
            stats_.reconnects.fetch_add(1, std::memory_order_relaxed);
            // 这次采集稳定出图足够久：下次按基准间隔重连；否则（刚打开就断流/一直不出图）逐次拉长间隔
            const bool healthy = firstFrameNs != 0 && lastFrameNs - firstFrameNs >= msToNs(tuning_.healthySessionMs);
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

#else  // !NXIS_HAVE_REALSENSE

// 没有编译进 RealSense 支持：start() 已经报错，其余方法都是空实现（保证能链接）
void RealsensePipeline::captureLoop() {}

#endif

}  // namespace nxis
