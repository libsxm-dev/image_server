#include "stream_server.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <string>

#include <zstd.h>

#include "common.h"

namespace nxis {

namespace {

constexpr int64_t kSecondNs = 1000000000LL;
// 相机掉线时的补帧间隔。深度流的全 0 帧约 600 KB，只每秒发一帧；JPEG 黑帧只有几 KB，按输出周期发。
constexpr int64_t kDepthOfflinePeriodNs = kSecondNs;

}  // namespace

StreamServer::StreamServer(const AppConfig& cfg) : cfg_(cfg) {}

StreamServer::~StreamServer() { stop(); }

void StreamServer::addUsbStream(const CameraSettings& cam, const char* name, ImageId id) {
    CameraConfig cc;
    cc.name = name;
    cc.device = cam.device;
    cc.width = cam.width;
    cc.height = cam.height;
    cc.fps = cam.fps;
    usbCameras_.emplace_back(new CameraPipeline(cc, CameraTuning(), kJpegSubsamp, id == ImageId::HeadStereo));

    std::unique_ptr<Stream> s(new Stream());
    s->imageId = static_cast<uint8_t>(id);
    s->name = imageIdName(s->imageId);
    s->kind = StreamKind::Jpeg;
    s->source = SourceKind::Usb;
    s->usb = usbCameras_.back().get();
    s->width = cam.width;
    s->height = cam.height;
    s->fps = cam.fps;
    streams_.push_back(std::move(s));
}

void StreamServer::addRealsenseStreams(const CameraSettings& cam, const char* name, ImageId rgbId, ImageId depthId) {
    RealsenseConfig rc;
    rc.name = name;
    rc.serial = cam.device;
    rc.colorWidth = cam.width;
    rc.colorHeight = cam.height;
    rc.colorFps = cam.fps;
    rc.depthWidth = cam.depthWidth;
    rc.depthHeight = cam.depthHeight;
    rc.depthFps = cam.depthFps;
    rsCameras_.emplace_back(new RealsensePipeline(rc, CameraTuning()));

    std::unique_ptr<Stream> rgb(new Stream());
    rgb->imageId = static_cast<uint8_t>(rgbId);
    rgb->name = imageIdName(rgb->imageId);
    rgb->kind = StreamKind::Jpeg;
    rgb->source = SourceKind::RealsenseColor;
    rgb->rs = rsCameras_.back().get();
    rgb->width = cam.width;
    rgb->height = cam.height;
    rgb->fps = cam.fps;
    streams_.push_back(std::move(rgb));

    std::unique_ptr<Stream> depth(new Stream());
    depth->imageId = static_cast<uint8_t>(depthId);
    depth->name = imageIdName(depth->imageId);
    depth->kind = StreamKind::DepthZ16;
    depth->source = SourceKind::RealsenseDepth;
    depth->rs = rsCameras_.back().get();
    depth->width = cam.depthWidth;
    depth->height = cam.depthHeight;
    depth->fps = cam.depthFps;
    streams_.push_back(std::move(depth));
}

void StreamServer::initStreamRate(Stream& s) {
    // 输出节拍：相机每出 N 帧输出 1 帧
    int wantFps = (cfg_.fps > 0) ? std::min(cfg_.fps, s.fps) : s.fps;
    if (s.kind == StreamKind::DepthZ16 && cfg_.depthOutputFps > 0) {
        wantFps = std::min(wantFps, cfg_.depthOutputFps);
    }
    s.decimation = static_cast<unsigned>((s.fps + wantFps - 1) / wantFps);
    if (s.decimation < 1) s.decimation = 1;
    s.outFps = static_cast<double>(s.fps) / s.decimation;
}

bool StreamServer::start(std::string& err) {
    if (started_) return true;
    stop_.store(false);

    // ---- 校验配置 ----
    if (cfg_.staleMs < 1) {
        err = "stale_ms must be positive";
        return false;
    }
    if (cfg_.fps < 0) {
        err = "fps must not be negative";
        return false;
    }
    if (cfg_.statsIntervalSec < 0) {
        err = "stats_interval must not be negative";
        return false;
    }
    if (cfg_.head.type != "usb") {
        err = "head_camera_type must be \"usb\" (the head camera is a stereo USB camera)";
        return false;
    }

    // ---- 建立相机和输出流 ----
    addUsbStream(cfg_.head, "head", ImageId::HeadStereo);
    if (cfg_.left.type == "realsense") {
        addRealsenseStreams(cfg_.left, "left", ImageId::LeftRgb, ImageId::LeftDepth);
    } else {
        addUsbStream(cfg_.left, "left", ImageId::LeftRgb);
    }
    if (cfg_.right.type == "realsense") {
        addRealsenseStreams(cfg_.right, "right", ImageId::RightRgb, ImageId::RightDepth);
    } else {
        addUsbStream(cfg_.right, "right", ImageId::RightRgb);
    }

    for (auto& sp : streams_) {
        Stream& s = *sp;
        initStreamRate(s);

        switch (s.source) {
            case SourceKind::Usb:
                if (!s.yuv.allocate(s.width, s.height, kJpegSubsamp)) {
                    err = "stream '" + s.name + "': unsupported frame geometry " + std::to_string(s.width) + "x" +
                          std::to_string(s.height);
                    return false;
                }
                break;
            case SourceKind::RealsenseColor:
                s.rgb.assign(static_cast<size_t>(s.width) * s.height * 3, 0);
                break;
            case SourceKind::RealsenseDepth:
                s.depth.assign(static_cast<size_t>(s.width) * s.height * 2, 0);
                break;
        }
        if (s.kind == StreamKind::Jpeg) s.encoder.setQuality(cfg_.jpegQuality);

        // 每一路一个独立的发送器（独立的套接字和发送缓冲区）：某一路的链路变慢不会拖累其它路
        s.sender.reset(new UdpSender());
        if (!s.sender->open(cfg_.targets, cfg_.port, cfg_.targetsOnLinkOnly, err)) {
            err = "stream '" + s.name + "': " + err;
            return false;
        }

        std::string format;
        if (s.kind == StreamKind::DepthZ16) {
            format = cfg_.depthZstdLevel ? "Z16 (Zstd level " + std::to_string(cfg_.depthZstdLevel) + ")" : "raw Z16";
        } else {
            format = "JPEG (quality " + std::to_string(cfg_.jpegQuality) + ", 4:2:0)";
            if (s.imageId == static_cast<uint8_t>(ImageId::HeadStereo)) format = "MJPEG passthrough, fallback " + format;
        }
        NXIS_LOGI("stream 0x%02x %-10s %s %dx%d, %.3g fps, UDP -> %s", s.imageId, s.name.c_str(),
                  format.c_str(), s.width, s.height, s.outFps, s.sender->describeTargets().c_str());
    }

    // 从这里开始，任何一步失败都要经过 stop() 回收
    started_ = true;

    // ---- 启动各路相机的采集线程（相机当前不在线不算失败，采集线程会在后台重试）----
    for (auto& cam : usbCameras_) {
        if (!cam->start(err)) {
            stop();
            return false;
        }
    }
    for (auto& cam : rsCameras_) {
        if (!cam->start(err)) {
            stop();
            return false;
        }
    }

    // ---- 启动各路输出线程 ----
    try {
        for (auto& sp : streams_) sp->thread = std::thread(&StreamServer::runStream, this, std::ref(*sp));
    } catch (const std::exception& e) {
        err = std::string("failed to start output threads: ") + e.what();
        stop();
        return false;
    }
    return true;
}

void StreamServer::stop() {
    if (!started_) return;
    stop_.store(true);
    // 先通知所有相机线程退出（同时唤醒正在等待新画面的输出线程），再逐个等待：各路相机并行收尾
    for (auto& cam : usbCameras_) cam->requestStop();
    for (auto& cam : rsCameras_) cam->requestStop();
    for (auto& sp : streams_) {
        if (sp->thread.joinable()) sp->thread.join();
    }
    const int64_t t0 = nowNs();
    for (auto& cam : usbCameras_) cam->stop();
    for (auto& cam : rsCameras_) cam->stop();
    const int64_t waitedMs = (nowNs() - t0) / 1000000;
    if (waitedMs > 1500) {
        NXIS_LOGW("shutdown took %lld ms: a camera driver call was blocked (camera not responding)",
                  static_cast<long long>(waitedMs));
    }
    streams_.clear();
    usbCameras_.clear();
    rsCameras_.clear();
    started_ = false;
}

void StreamServer::run(const volatile std::sig_atomic_t* stopFlag) {
    if (!started_) return;
    // 注意：这里不给线程改名。run() 在主线程里执行，主线程的名字就是进程名（pgrep/killall 靠它查找进程）。

    const int64_t statsNs = static_cast<int64_t>(cfg_.statsIntervalSec) * kSecondNs;
    int64_t lastStatsNs = nowNs();
    while (*stopFlag == 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        if (statsNs > 0) {
            const int64_t t = nowNs();
            if (t - lastStatsNs >= statsNs) {
                printStats((t - lastStatsNs) / 1e9);
                lastStatsNs = t;
            }
        }
    }
}

uint64_t StreamServer::waitForFrames(const Stream& s, uint64_t base, int64_t deadlineNs) const {
    switch (s.source) {
        case SourceKind::Usb: return s.usb->waitForFrame(base, s.decimation, deadlineNs);
        case SourceKind::RealsenseColor: return s.rs->waitForColor(base, s.decimation, deadlineNs);
        case SourceKind::RealsenseDepth: return s.rs->waitForDepth(base, s.decimation, deadlineNs);
    }
    return base;
}

FetchResult StreamServer::fetchFrame(Stream& s, uint64_t& seenSeq, int64_t nowNsValue, int64_t staleNs) {
    switch (s.source) {
        case SourceKind::Usb:
            return s.usb->fetch(seenSeq, nowNsValue, staleNs, [&s](const YuvFrame& yuv, const std::vector<uint8_t>& jpeg) {
                s.mjpeg = jpeg;
                if (s.mjpeg.empty()) s.yuv = yuv;
            });
        case SourceKind::RealsenseColor: return s.rs->fetchColor(seenSeq, nowNsValue, staleNs, s.rgb);
        case SourceKind::RealsenseDepth: return s.rs->fetchDepth(seenSeq, nowNsValue, staleNs, s.depth);
    }
    return FetchResult::Black;
}

bool StreamServer::encodeFrame(Stream& s, const uint8_t*& jpeg, size_t& jpegSize, std::string& err) {
    if (s.source == SourceKind::Usb) return s.encoder.encode(s.yuv, jpeg, jpegSize, err);
    return s.encoder.encodeRgb(s.rgb.data(), s.width, s.height, jpeg, jpegSize, err);
}

// ----------------------------------------------------------------------------
// 输出线程：每一路画面一个
// ----------------------------------------------------------------------------
void StreamServer::runStream(Stream& s) {
    setCurrentThreadName("out_" + s.name);
    const char* name = s.name.c_str();

    const int64_t periodNs = static_cast<int64_t>(std::llround(kSecondNs / s.outFps));
    const int64_t offlineNs = (s.kind == StreamKind::DepthZ16) ? kDepthOfflinePeriodNs : periodNs;
    const int64_t staleNs = static_cast<int64_t>(cfg_.staleMs) * 1000000LL;

    bool live = false;
    bool black = false;  // 缓冲区里当前是不是黑帧/全 0 帧
    uint64_t seenEvents = 0;
    uint64_t seenSeq = 0;
    int64_t lastSendNs = nowNs() - periodNs;
    int64_t lastEncodeErrLogNs = 0;

    const uint8_t* payload = nullptr;
    size_t payloadSize = 0;
    uint8_t encoding = wire::kUncompressed;
    bool havePayload = false;
    uint64_t frameId = 0;

    try {
        std::unique_ptr<ZSTD_CCtx, decltype(&ZSTD_freeCCtx)> zstd(nullptr, ZSTD_freeCCtx);
        std::vector<uint8_t> compressed;
        if (s.kind == StreamKind::DepthZ16 && cfg_.depthZstdLevel) {
            zstd.reset(ZSTD_createCCtx());
            if (zstd) compressed.resize(ZSTD_compressBound(s.depth.size()));
            else NXIS_LOGW("[%s] cannot initialize Zstd, sending raw Z16", name);
        }
        while (!stop_.load()) {
            // ---- 1. 等待触发 ----
            // 相机在线：等它再出 decimation 帧新画面（新帧一发布就立刻编码，延迟最小、不重复不漏帧）；
            //           如果迟迟不来（最多等 2 个周期），也照常走一轮，重发上一帧。
            // 相机掉线：按固定间隔定时走。
            const int64_t deadline = lastSendNs + (live ? periodNs * 2 : offlineNs);
            seenEvents = waitForFrames(s, seenEvents, deadline);
            if (stop_.load()) break;

            const int64_t now = nowNs();
            if (live) {
                lastSendNs = now;
            } else {
                // 定时模式下按理想时刻累加，避免调度抖动造成帧率漂移；落后太多时重新对齐
                lastSendNs += offlineNs;
                if (lastSendNs > now || now - lastSendNs > offlineNs) lastSendNs = now;
            }

            // ---- 2. 取最新画面；没有可用画面时把缓冲区填黑 ----
            const FetchResult r = fetchFrame(s, seenSeq, now, staleNs);
            bool dirty = false;
            if (r == FetchResult::Black) {
                live = false;
                if (!black) {
                    switch (s.source) {
                        case SourceKind::Usb:
                            s.mjpeg.clear();
                            s.yuv.fillBlack();
                            break;
                        case SourceKind::RealsenseColor: std::fill(s.rgb.begin(), s.rgb.end(), 0); break;
                        case SourceKind::RealsenseDepth: std::fill(s.depth.begin(), s.depth.end(), 0); break;
                    }
                    black = true;
                    dirty = true;
                }
            } else {
                live = true;
                if (r == FetchResult::Updated) {
                    black = false;
                    dirty = true;
                }
            }
            s.live.store(live, std::memory_order_relaxed);

            // ---- 3. 画面没变化时复用上次编码的载荷 ----
            if (s.kind == StreamKind::Jpeg) {
                if (!s.mjpeg.empty()) {
                    payload = s.mjpeg.data();
                    payloadSize = s.mjpeg.size();
                    havePayload = true;
                } else if (dirty || !havePayload) {
                    const int64_t t0 = nowNs();
                    std::string encErr;
                    if (!encodeFrame(s, payload, payloadSize, encErr)) {
                        havePayload = false;
                        if (t0 - lastEncodeErrLogNs > 5 * kSecondNs) {
                            NXIS_LOGE("[%s] JPEG encode failed: %s", name, encErr.c_str());
                            lastEncodeErrLogNs = t0;
                        }
                        continue;
                    }
                    havePayload = true;
                    s.encodeNs.fetch_add(static_cast<uint64_t>(nowNs() - t0), std::memory_order_relaxed);
                    s.encodes.fetch_add(1, std::memory_order_relaxed);
                }
            } else if (dirty || !havePayload) {
                payload = s.depth.data();
                payloadSize = s.depth.size();
                encoding = wire::kUncompressed;
                havePayload = true;
                if (zstd) {
                    const int64_t t0 = nowNs();
                    const size_t n = ZSTD_compressCCtx(zstd.get(), compressed.data(), compressed.size(),
                                                        s.depth.data(), s.depth.size(), cfg_.depthZstdLevel);
                    s.encodeNs.fetch_add(static_cast<uint64_t>(nowNs() - t0), std::memory_order_relaxed);
                    s.encodes.fetch_add(1, std::memory_order_relaxed);
                    if (!ZSTD_isError(n) && n < payloadSize) {
                        payload = compressed.data();
                        payloadSize = n;
                        encoding = wire::kDepthZstd;
                    }
                }
            }

            // ---- 4. 发送 ----
            if (!s.sender->sendFrame(s.imageId, frameId, payload, payloadSize, encoding)) {
                s.sendFailures.fetch_add(1, std::memory_order_relaxed);
            }
            ++frameId;
            s.frames.fetch_add(1, std::memory_order_relaxed);
            s.bytes.fetch_add(payloadSize, std::memory_order_relaxed);
        }
    } catch (const std::exception& e) {
        NXIS_LOGE("[%s] output thread stopped: %s", name, e.what());
    }
}

void StreamServer::printStats(double seconds) {
    if (seconds <= 0) return;

    char buf[512];
    // 追加一段格式化文本；缓冲区放不下时不再追加（并保证 n 不会超出缓冲区，后面的追加才安全）
    auto append = [&buf](int& n, const char* fmt, ...) {
        if (n < 0 || n >= static_cast<int>(sizeof(buf))) return;
        va_list ap;
        va_start(ap, fmt);
        const int m = vsnprintf(buf + n, sizeof(buf) - static_cast<size_t>(n), fmt, ap);
        va_end(ap);
        if (m > 0) n = std::min(n + m, static_cast<int>(sizeof(buf)) - 1);
    };

    for (auto& sp : streams_) {
        Stream& s = *sp;
        const uint64_t frames = s.frames.load(std::memory_order_relaxed);
        const uint64_t bytes = s.bytes.load(std::memory_order_relaxed);
        const uint64_t failures = s.sendFailures.load(std::memory_order_relaxed);
        const uint64_t encodes = s.encodes.load(std::memory_order_relaxed);
        const uint64_t encodeNs = s.encodeNs.load(std::memory_order_relaxed);

        // 统计量是累计值，这里取与上次打印之间的差值
        const uint64_t dFrames = frames - s.statFrames;
        const uint64_t dBytes = bytes - s.statBytes;
        const uint64_t dFailures = failures - s.statFailures;
        const uint64_t dEncodes = encodes - s.statEncodes;
        const uint64_t dEncodeNs = encodeNs - s.statEncodeNs;
        s.statFrames = frames;
        s.statBytes = bytes;
        s.statFailures = failures;
        s.statEncodes = encodes;
        s.statEncodeNs = encodeNs;

        int n = 0;
        append(n, "0x%02x %-10s %s %dx%d: out %.1f fps, %.1f KB/frame, %.1f Mbit/s", s.imageId, s.name.c_str(),
               s.kind == StreamKind::Jpeg ? "JPEG" : "Z16 ", s.width, s.height, dFrames / seconds,
               dFrames ? dBytes / 1024.0 / dFrames : 0.0, dBytes * 8.0 / 1e6 / seconds);
        if (dEncodes) append(n, ", encode %.2f ms", dEncodeNs / 1e6 / dEncodes);
        if (dFailures) append(n, ", %llu send failure(s)", static_cast<unsigned long long>(dFailures));
        append(n, ", %s", s.live.load(std::memory_order_relaxed) ? "LIVE" : "BLACK");

        // 相机侧的统计：USB 相机每路都打印；RealSense 相机只在其彩色流那一行打印（深度流与它共用同一个采集线程）
        if (s.source == SourceKind::Usb || s.source == SourceKind::RealsenseColor) {
            const CameraStats& cs = (s.source == SourceKind::Usb) ? s.usb->stats() : s.rs->stats();
            auto& prev = s.camSnap;
            const uint64_t captured = cs.captured.load(std::memory_order_relaxed);
            const uint64_t decoded = cs.decoded.load(std::memory_order_relaxed);
            const uint64_t decodeFailed = cs.decodeFailed.load(std::memory_order_relaxed);
            const uint64_t decodeNs = cs.decodeNs.load(std::memory_order_relaxed);
            const uint64_t reconnects = cs.reconnects.load(std::memory_order_relaxed);
            const uint64_t dDecoded = decoded - prev.decoded;
            const uint64_t dFailed = decodeFailed - prev.decodeFailed;

            append(n, " | cap %.1f dec %.1f fps", (captured - prev.captured) / seconds, dDecoded / seconds);
            if (s.source == SourceKind::Usb) {
                append(n, " %.2f ms", dDecoded ? (decodeNs - prev.decodeNs) / 1e6 / dDecoded : 0.0);
            }
            if (dFailed) append(n, " bad %llu", static_cast<unsigned long long>(dFailed));
            if (reconnects) append(n, " lost %llux", static_cast<unsigned long long>(reconnects));

            prev.captured = captured;
            prev.decoded = decoded;
            prev.decodeFailed = decodeFailed;
            prev.decodeNs = decodeNs;
            prev.reconnects = reconnects;
        }

        NXIS_LOGI("%s", buf);
    }
}

}  // namespace nxis
