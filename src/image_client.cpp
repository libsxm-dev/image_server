// image_client_test：推流的测试接收端（订阅端示例）。
//
// 监听 UDP 端口，按包头里的 image_id 把每一路图像的分包分别重组成完整的帧：
//   0x01 / 0x02 / 0x04  JPEG（quality 100，4:2:0）
//   0x03 / 0x05         深度 Z16（原始或 Zstd 压缩，解压后是 uint16 小端）
// 每秒打印一次每一路的统计（帧率、丢帧、码率、画面尺寸、平均亮度 / 深度范围），并可定期把收到的画面存成文件。
// 同一台机器上可以同时运行多个接收端（SO_REUSEADDR / SO_REUSEPORT）。
//
// 接收线程只做“收包 + 重组”，解码校验和存盘在另一个线程里做：
// 高码率下（例如五路合计约 500 Mbit/s、每秒 4 万多个包）接收线程一旦分心做别的就会丢包。
// 分析线程每次只取每一路最新的完整帧，中间被跳过的帧不分析（重组统计仍然计入）。
//
// 包格式（小端）：frame_id(uint64) + total_packets(uint32) + packet_index(uint32) + payload_len(uint32)
//               + image_id(uint8) + encoding(uint8) + reserved(2 字节) + 数据(<=1400)
//
// 注意：深度帧约 614 KB，是连续突发到达的；接收端内核的接收缓冲区不够大时会丢包（表现为残帧）。
//       建议在接收端调大缓冲区上限：sudo sysctl -w net.core.rmem_max=8388608

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <condition_variable>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <zstd.h>

#include "common.h"
#include "config.h"
#include "image_id.h"
#include "image_wire.h"
#include "turbojpeg.h"

namespace {

constexpr size_t kHeaderSize = 24;
constexpr size_t kMaxPayload = 1400;
constexpr uint32_t kMaxPackets = 20000;  // 约 28 MB，远大于任何正常的一帧
constexpr int kMaxImageId = 5;
// 一次 recvmmsg 最多收这么多包（接收缓冲区只有几百 KB，一次多收一些能减少系统调用次数）
constexpr int kRecvBatch = 64;
// 单个 UDP 包的缓冲区：一帧里最大的包是 24 + 1400 字节
constexpr size_t kPacketBufSize = 2048;

volatile std::sig_atomic_t g_stop = 0;
void onSignal(int) { g_stop = 1; }

uint32_t getLe32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) | (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}
uint64_t getLe64(const uint8_t* p) { return static_cast<uint64_t>(getLe32(p)) | (static_cast<uint64_t>(getLe32(p + 4)) << 32); }

void usage(const char* prog) {
    std::printf(
        "Usage: %s [options]\n"
        "  -p, --port <port>         UDP port to listen on (default 8823)\n"
        "  -n, --count <frames>      exit after this many complete frames, all streams added up (default: run forever)\n"
        "  -d, --duration <seconds>  exit after this many seconds (default: run forever)\n"
        "      --save <dir>          periodically save received pictures as <dir>/<stream>_NNNN.jpg (JPEG streams)\n"
        "                             or <dir>/<stream>_NNNN.bin (depth streams, raw little-endian Z16)\n"
        "      --save-interval <ms>  interval between saved pictures, per stream (default 1000)\n"
        "      --config <path>       camera config, used to check the size of depth frames\n"
        "                             (default: configs/camera.config, see nxis::findConfigPath)\n"
        "  -h, --help\n",
        prog);
}

bool writeFile(const std::string& path, const uint8_t* data, size_t size) {
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return false;
    const bool ok = std::fwrite(data, 1, size, f) == size;
    return std::fclose(f) == 0 && ok;
}

// 接收线程与分析线程之间共享的状态
struct Shared {
    std::mutex mutex;
    std::condition_variable cv;
    bool stop = false;
};

// 正在重组的一帧（只在接收线程里访问）
struct Assembly {
    bool active = false;
    uint64_t frameId = 0;
    uint32_t totalPackets = 0;
    uint8_t encoding = nxis::wire::kUncompressed;
    uint32_t received = 0;
    size_t lastPacketLen = 0;
    int64_t lastPacketNs = 0;
    std::vector<uint8_t> data;
    std::vector<uint8_t> got;

    void begin(uint64_t id, uint32_t total, uint8_t frameEncoding) {
        active = true;
        frameId = id;
        totalPackets = total;
        encoding = frameEncoding;
        received = 0;
        lastPacketLen = 0;
        data.resize(static_cast<size_t>(total) * kMaxPayload);
        got.assign(total, 0);
    }
};

// 分析一帧的结果（分析线程产出）
struct FrameStats {
    bool ok = false;
    int width = 0;
    int height = 0;
    double luma = 0;   // JPEG：平均亮度
    double valid = 0;  // 深度：有效像素（非 0）占比
    double lo = 0, hi = 0, mean = 0;
};

// 一路图像的接收状态和统计
struct Stream {
    uint8_t id = 0;
    const char* name = "";
    bool isDepth = false;

    // 深度帧的期望尺寸（来自配置文件）；dimsKnown 为 false 时不校验
    bool dimsKnown = false;
    size_t expectBytes = 0;

    // ---- 接收线程 ----
    Assembly cur;
    bool haveLastId = false;
    uint64_t lastCompleteId = 0;
    bool haveSender = false;
    sockaddr_in lastSender;
    uint64_t sComplete = 0, sIncomplete = 0, sSkipped = 0, sBytes = 0, sPackets = 0;
    uint64_t totalComplete = 0, totalIncomplete = 0, totalSkipped = 0;
    // 最新的完整帧，交给分析线程（shared.mutex 保护）
    std::vector<uint8_t> pending;  // 缓冲区按整包数分配，比这一帧的实际长度大
    size_t pendingSize = 0;        // 这一帧的实际长度
    uint8_t pendingEncoding = nxis::wire::kUncompressed;
    bool hasPending = false;

    // ---- 分析线程 ----
    tjhandle tj = nullptr;  // 每个 JPEG 流一个解码句柄
    std::vector<uint8_t> gray;
    int64_t lastSaveNs = 0;
    unsigned saveIndex = 0;

    // ---- 分析结果（shared.mutex 保护；每秒由接收线程读出并清零）----
    int lastW = 0;
    int lastH = 0;
    uint64_t sBad = 0;
    double lumaSum = 0;  // JPEG：平均亮度的累计
    uint64_t lumaCount = 0;
    double validSum = 0;  // 深度：有效像素占比的累计
    double minSum = 0, maxSum = 0, meanSum = 0;
    uint64_t depthCount = 0;

    void finishIncomplete() {
        if (cur.active) {
            ++sIncomplete;
            ++totalIncomplete;
            cur.active = false;
        }
    }

    // 解码成灰度图：校验 JPEG 可以正常解码，并计算平均亮度
    FrameStats analyzeJpeg(const uint8_t* jpeg, size_t size) {
        FrameStats r;
        if (!tj) tj = tj3Init(TJINIT_DECOMPRESS);
        if (tj && tj3DecompressHeader(tj, jpeg, size) == 0) {
            const int w = tj3Get(tj, TJPARAM_JPEGWIDTH);
            const int h = tj3Get(tj, TJPARAM_JPEGHEIGHT);
            if (w > 0 && h > 0 && static_cast<int64_t>(w) * h <= 64LL * 1000 * 1000) {
                gray.resize(static_cast<size_t>(w) * h);
                if (tj3Decompress8(tj, jpeg, size, gray.data(), w, TJPF_GRAY) == 0) {
                    r.ok = true;
                    r.width = w;
                    r.height = h;
                    uint64_t sum = 0, cnt = 0;
                    for (int y = 0; y < h; y += 4) {  // 每隔 4 个像素取样即可
                        const uint8_t* row = gray.data() + static_cast<size_t>(y) * w;
                        for (int x = 0; x < w; x += 4) {
                            sum += row[x];
                            ++cnt;
                        }
                    }
                    r.luma = cnt ? static_cast<double>(sum) / cnt : 0.0;
                    return r;
                }
            }
        }
        // 头部解析出错后 TurboJPEG 句柄的内部状态不会复位，必须重建，否则后面正常的帧也会被拒绝
        if (tj) tj3Destroy(tj);
        tj = nullptr;
        return r;
    }

    // 校验深度帧的尺寸，并统计有效像素占比和深度范围（单位与相机输出的一致，D405 一般是 0.1 毫米）
    FrameStats analyzeDepth(const uint8_t* data, size_t size) {
        FrameStats r;
        if (dimsKnown && size != expectBytes) return r;
        if (size == 0 || (size & 1)) return r;
        const size_t pixels = size / 2;
        uint64_t valid = 0, sum = 0;
        uint16_t lo = 0xffff, hi = 0;
        for (size_t i = 0; i < pixels; ++i) {
            const uint16_t v = static_cast<uint16_t>(data[2 * i] | (data[2 * i + 1] << 8));
            if (v == 0) continue;  // 0 表示该像素没有有效深度
            ++valid;
            sum += v;
            lo = std::min(lo, v);
            hi = std::max(hi, v);
        }
        r.ok = true;
        r.valid = static_cast<double>(valid) / pixels;
        r.lo = lo;
        r.hi = hi;
        r.mean = valid ? static_cast<double>(sum) / valid : 0.0;
        return r;
    }
};

// 分析线程：每次取一路最新的完整帧，解码/校验、累计统计、按需存盘
void analyzeLoop(std::vector<Stream>& streams, Shared& shared, const std::string& saveDir, long saveIntervalMs) {
    std::unique_lock<std::mutex> lk(shared.mutex);
    size_t next = 1;
    std::vector<uint8_t> frame;
    std::vector<uint8_t> rawDepth;
    for (;;) {
        // 轮着取，避免序号小的流一直优先
        int pick = -1;
        for (size_t k = 0; k < streams.size(); ++k) {
            const size_t i = (next + k) % streams.size();
            if (i != 0 && streams[i].hasPending) {
                pick = static_cast<int>(i);
                break;
            }
        }
        if (pick < 0) {
            if (shared.stop) return;
            shared.cv.wait(lk);
            continue;
        }
        next = static_cast<size_t>(pick) + 1;

        Stream& s = streams[static_cast<size_t>(pick)];
        frame.swap(s.pending);  // 只交换缓冲区指针，不拷贝
        size_t frameSize = s.pendingSize;
        const auto encoding = s.pendingEncoding;
        s.hasPending = false;
        lk.unlock();

        const uint8_t* pixels = frame.data();
        if (encoding == nxis::wire::kDepthZstd) {
            const auto size = ZSTD_getFrameContentSize(frame.data(), frameSize);
            if (size > 0 && size <= kMaxPackets * kMaxPayload && (!s.dimsKnown || size == s.expectBytes)) {
                rawDepth.resize(static_cast<size_t>(size));
                const auto decoded = ZSTD_decompress(rawDepth.data(), rawDepth.size(), frame.data(), frameSize);
                frameSize = decoded == rawDepth.size() ? decoded : 0;
                pixels = rawDepth.data();
            } else {
                frameSize = 0;
            }
        }
        const FrameStats r = s.isDepth ? s.analyzeDepth(pixels, frameSize) : s.analyzeJpeg(pixels, frameSize);

        if (!saveDir.empty() && r.ok) {
            const int64_t now = nxis::nowNs();
            if (now - s.lastSaveNs >= saveIntervalMs * 1000000LL) {
                char tail[64];
                std::snprintf(tail, sizeof(tail), "_%04u.%s", s.saveIndex++, s.isDepth ? "bin" : "jpg");
                const std::string path = saveDir + "/" + s.name + tail;
                if (!writeFile(path, pixels, frameSize)) {
                    std::fprintf(stderr, "failed to write %s\n", path.c_str());
                }
                s.lastSaveNs = now;
            }
        }

        lk.lock();
        if (r.ok) {
            if (s.isDepth) {
                s.validSum += r.valid;
                s.minSum += r.lo;
                s.maxSum += r.hi;
                s.meanSum += r.mean;
                ++s.depthCount;
            } else {
                s.lastW = r.width;
                s.lastH = r.height;
                s.lumaSum += r.luma;
                ++s.lumaCount;
            }
        } else {
            ++s.sBad;
        }
    }
}

}  // namespace

int main(int argc, char** argv) {
    int port = 8823;
    long maxFrames = -1;
    long durationSec = -1;
    std::string saveDir;
    long saveIntervalMs = 1000;
    std::string configPath;

    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto value = [&]() -> const char* {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "option %s requires a value\n", a.c_str());
                std::exit(2);
            }
            return argv[++i];
        };
        if (a == "-h" || a == "--help") {
            usage(argv[0]);
            return 0;
        } else if (a == "-p" || a == "--port") {
            port = std::atoi(value());
        } else if (a == "-n" || a == "--count") {
            maxFrames = std::atol(value());
        } else if (a == "-d" || a == "--duration") {
            durationSec = std::atol(value());
        } else if (a == "--save") {
            saveDir = value();
        } else if (a == "--save-interval") {
            saveIntervalMs = std::atol(value());
        } else if (a == "--config") {
            configPath = value();
        } else {
            std::fprintf(stderr, "unknown option: %s\n", a.c_str());
            usage(argv[0]);
            return 2;
        }
    }
    if (port < 1 || port > 65535) {
        std::fprintf(stderr, "invalid port\n");
        return 2;
    }

    // ---- 每一路图像一个接收状态 ----
    std::vector<Stream> streams(kMaxImageId + 1);
    for (int id = 1; id <= kMaxImageId; ++id) {
        Stream& s = streams[id];
        s.id = static_cast<uint8_t>(id);
        s.name = nxis::imageIdName(s.id);
        s.isDepth = (id == static_cast<int>(nxis::ImageId::LeftDepth) || id == static_cast<int>(nxis::ImageId::RightDepth));
        std::memset(&s.lastSender, 0, sizeof(s.lastSender));
    }

    // ---- 深度帧的尺寸来自配置文件 ----
    {
        if (configPath.empty()) configPath = nxis::findConfigPath();
        nxis::AppConfig cfg;
        std::string err;
        if (nxis::loadConfig(configPath, cfg, err)) {
            const nxis::CameraSettings* cams[2] = {&cfg.left, &cfg.right};
            const int ids[2] = {static_cast<int>(nxis::ImageId::LeftDepth), static_cast<int>(nxis::ImageId::RightDepth)};
            for (int k = 0; k < 2; ++k) {
                Stream& s = streams[ids[k]];
                s.expectBytes = static_cast<size_t>(cams[k]->depthWidth) * cams[k]->depthHeight * 2;
                s.dimsKnown = true;
                s.lastW = cams[k]->depthWidth;
                s.lastH = cams[k]->depthHeight;
            }
        } else {
            std::printf("note: cannot read %s (%s); the size of depth frames is not checked\n", configPath.c_str(),
                        err.c_str());
        }
    }

    struct sigaction sa;
    std::memset(&sa, 0, sizeof(sa));
    sa.sa_handler = onSignal;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);

    int fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (fd < 0) {
        std::perror("socket");
        return 1;
    }
    int on = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
    setsockopt(fd, SOL_SOCKET, SO_REUSEPORT, &on, sizeof(on));
    // 一帧的所有分包是连续突发到达的，接收缓冲区要足够大，否则内核会丢包
    // （实际大小受 net.core.rmem_max 限制，见文件头的说明）
    int rcvbuf = 8 * 1024 * 1024;
    setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
    int actualRcvbuf = 0;
    socklen_t optLen = sizeof(actualRcvbuf);
    getsockopt(fd, SOL_SOCKET, SO_RCVBUF, &actualRcvbuf, &optLen);

    sockaddr_in addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);  // 绑定 0.0.0.0 才能收到广播包
    addr.sin_port = htons(static_cast<uint16_t>(port));
    if (bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        std::perror("bind");
        return 1;
    }
    std::printf("listening on UDP port %d (receive buffer %d bytes)\n", port, actualRcvbuf);
    std::fflush(stdout);

    Shared shared;
    std::thread analyzer(analyzeLoop, std::ref(streams), std::ref(shared), std::cref(saveDir), saveIntervalMs);

    // ---- 批量收包用的缓冲区 ----
    std::vector<std::vector<uint8_t>> packetBufs(kRecvBatch, std::vector<uint8_t>(kPacketBufSize));
    std::vector<iovec> iovs(kRecvBatch);
    std::vector<sockaddr_in> senders(kRecvBatch);
    std::vector<mmsghdr> msgs(kRecvBatch);
    for (int i = 0; i < kRecvBatch; ++i) {
        iovs[i].iov_base = packetBufs[i].data();
        iovs[i].iov_len = packetBufs[i].size();
        std::memset(&msgs[i], 0, sizeof(mmsghdr));
        msgs[i].msg_hdr.msg_name = &senders[i];
        msgs[i].msg_hdr.msg_namelen = sizeof(senders[i]);
        msgs[i].msg_hdr.msg_iov = &iovs[i];
        msgs[i].msg_hdr.msg_iovlen = 1;
    }

    uint64_t unknownIdPackets = 0;
    const int64_t startNs = nxis::nowNs();
    int64_t lastStatNs = startNs;

    // 处理一个收到的 UDP 包
    auto handlePacket = [&](const uint8_t* packet, size_t n, const sockaddr_in& src) {
        if (n < kHeaderSize) return;

        const uint64_t frameId = getLe64(packet);
        const uint32_t total = getLe32(packet + 8);
        const uint32_t index = getLe32(packet + 12);
        const uint32_t len = getLe32(packet + 16);
        const uint8_t imageId = packet[20];
        const uint8_t encoding = packet[21];
        if (total == 0 || total > kMaxPackets || index >= total || len > kMaxPayload || n != kHeaderSize + len) {
            return;  // 不是本协议的包
        }
        if (imageId < 1 || imageId > kMaxImageId) {
            ++unknownIdPackets;
            return;
        }
        if (!nxis::wire::validEncoding(imageId, encoding) || packet[22] || packet[23]) return;
        // 除最后一个包外，其余包的数据长度必须是 1400
        if (index + 1 < total && len != kMaxPayload) return;

        Stream& s = streams[imageId];
        s.lastSender = src;
        s.haveSender = true;
        ++s.sPackets;

        Assembly& cur = s.cur;
        if (!cur.active && s.haveLastId && frameId == s.lastCompleteId) return;  // 已收完的那一帧的重复分包
        const int64_t rxNs = nxis::nowNs();
        if (!cur.active || frameId != cur.frameId) {
            // 迟到的旧帧分包直接丢弃。但如果当前这帧已经 200 ms 没有收到新分包（发送端重启后帧号从 0 重新开始），
            // 就放弃它，接受新的帧号。
            if (cur.active && frameId < cur.frameId && cur.frameId - frameId < 1000 && rxNs - cur.lastPacketNs < 200000000LL) {
                return;
            }
            s.finishIncomplete();
            cur.begin(frameId, total, encoding);
            cur.lastPacketNs = rxNs;
        }
        if (total != cur.totalPackets || encoding != cur.encoding || cur.got[index]) return;

        std::memcpy(cur.data.data() + static_cast<size_t>(index) * kMaxPayload, packet + kHeaderSize, len);
        cur.got[index] = 1;
        ++cur.received;
        cur.lastPacketNs = rxNs;
        if (index + 1 == total) cur.lastPacketLen = len;

        if (cur.received == cur.totalPackets) {
            const size_t size = static_cast<size_t>(total - 1) * kMaxPayload + cur.lastPacketLen;
            ++s.sComplete;
            ++s.totalComplete;
            s.sBytes += size;
            if (s.haveLastId && frameId > s.lastCompleteId + 1) {
                // 中间有整帧完全没收全
                const uint64_t gap = frameId - s.lastCompleteId - 1;
                s.sSkipped += gap;
                s.totalSkipped += gap;
            }
            s.haveLastId = true;
            s.lastCompleteId = frameId;
            cur.active = false;

            // 把这一帧交给分析线程：只交换缓冲区指针。分析线程还在处理上一帧时，
            // 这里再收到的完整帧会直接顶掉它（只分析最新的）。
            {
                std::lock_guard<std::mutex> lk(shared.mutex);
                s.pending.swap(cur.data);
                s.pendingSize = size;
                s.pendingEncoding = encoding;
                s.hasPending = true;
            }
            shared.cv.notify_one();
        }
    };

    while (!g_stop) {
        const int64_t now = nxis::nowNs();
        if (now - lastStatNs >= 1000000000LL) {
            const double sec = (now - lastStatNs) / 1e9;
            // 分析线程的统计：持锁期间只拷贝和清零，打印放到锁外（打印可能被终端阻塞，接收线程不能等它）
            struct Snap {
                int w = 0, h = 0;
                uint64_t bad = 0;
                double lumaSum = 0;
                uint64_t lumaCount = 0;
                double validSum = 0, minSum = 0, maxSum = 0, meanSum = 0;
                uint64_t depthCount = 0;
            } snaps[kMaxImageId + 1];
            {
                std::lock_guard<std::mutex> lk(shared.mutex);
                for (int id = 1; id <= kMaxImageId; ++id) {
                    Stream& s = streams[id];
                    Snap& d = snaps[id];
                    d.w = s.lastW;
                    d.h = s.lastH;
                    d.bad = s.sBad;
                    d.lumaSum = s.lumaSum;
                    d.lumaCount = s.lumaCount;
                    d.validSum = s.validSum;
                    d.minSum = s.minSum;
                    d.maxSum = s.maxSum;
                    d.meanSum = s.meanSum;
                    d.depthCount = s.depthCount;
                    s.sBad = 0;
                    s.lumaSum = 0;
                    s.lumaCount = 0;
                    s.validSum = s.minSum = s.maxSum = s.meanSum = 0;
                    s.depthCount = 0;
                }
            }

            bool any = false;
            for (int id = 1; id <= kMaxImageId; ++id) {
                Stream& s = streams[id];
                const Snap& d = snaps[id];
                if (s.sPackets == 0) continue;
                any = true;
                char from[INET_ADDRSTRLEN] = "-";
                if (s.haveSender) inet_ntop(AF_INET, &s.lastSender.sin_addr, from, sizeof(from));

                std::printf("0x%02x %-10s %s %4dx%-4d %5.1f fps %7.1f KB/frame %6.1f Mbit/s | complete %llu incomplete %llu "
                            "missed %llu bad %llu | ",
                            s.id, s.name, s.isDepth ? "Z16 " : "JPEG", d.w, d.h, s.sComplete / sec,
                            s.sComplete ? s.sBytes / 1024.0 / s.sComplete : 0.0,
                            (s.sPackets * kHeaderSize + s.sBytes) * 8.0 / 1e6 / sec,
                            static_cast<unsigned long long>(s.sComplete),
                            static_cast<unsigned long long>(s.sIncomplete), static_cast<unsigned long long>(s.sSkipped),
                            static_cast<unsigned long long>(d.bad));
                if (s.isDepth) {
                    if (!d.depthCount) {
                        std::printf("no depth frame checked");
                    } else if (d.validSum <= 0) {
                        std::printf("all pixels invalid (checked %llu)", static_cast<unsigned long long>(d.depthCount));
                    } else {
                        std::printf("valid %.0f%% min %.0f max %.0f mean %.0f (checked %llu)", 100.0 * d.validSum / d.depthCount,
                                    d.minSum / d.depthCount, d.maxSum / d.depthCount, d.meanSum / d.depthCount,
                                    static_cast<unsigned long long>(d.depthCount));
                    }
                } else {
                    if (d.lumaCount) {
                        std::printf("luma %.0f (checked %llu)", d.lumaSum / d.lumaCount,
                                    static_cast<unsigned long long>(d.lumaCount));
                    } else {
                        std::printf("no JPEG checked");
                    }
                }
                std::printf(" | from %s\n", from);

                s.sComplete = s.sIncomplete = s.sSkipped = s.sBytes = s.sPackets = 0;
            }
            if (unknownIdPackets) {
                std::printf("ignored %llu packet(s) with an unknown image_id\n",
                            static_cast<unsigned long long>(unknownIdPackets));
                unknownIdPackets = 0;
            }
            if (!any && !unknownIdPackets) std::printf("no packets\n");
            std::fflush(stdout);
            lastStatNs = now;
        }

        uint64_t totalComplete = 0;
        for (int id = 1; id <= kMaxImageId; ++id) totalComplete += streams[id].totalComplete;
        if (durationSec >= 0 && now - startNs >= durationSec * 1000000000LL) break;
        if (maxFrames >= 0 && static_cast<long>(totalComplete) >= maxFrames) break;

        pollfd pfd;
        pfd.fd = fd;
        pfd.events = POLLIN;
        pfd.revents = 0;
        const int pr = poll(&pfd, 1, 100);
        if (pr <= 0) continue;

        const int got = recvmmsg(fd, msgs.data(), kRecvBatch, MSG_DONTWAIT, nullptr);
        for (int i = 0; i < got; ++i) {
            handlePacket(packetBufs[i].data(), msgs[i].msg_len, senders[i]);
            msgs[i].msg_hdr.msg_namelen = sizeof(senders[i]);  // 下一轮重新填满
        }
    }

    {
        std::lock_guard<std::mutex> lk(shared.mutex);
        shared.stop = true;
    }
    shared.cv.notify_all();
    analyzer.join();

    std::printf("total:\n");
    for (int id = 1; id <= kMaxImageId; ++id) {
        Stream& s = streams[id];
        if (s.totalComplete == 0 && s.totalIncomplete == 0 && s.totalSkipped == 0) continue;
        std::printf("  0x%02x %-10s %llu complete frame(s), %llu incomplete, %llu missed entirely\n", s.id, s.name,
                    static_cast<unsigned long long>(s.totalComplete), static_cast<unsigned long long>(s.totalIncomplete),
                    static_cast<unsigned long long>(s.totalSkipped));
        if (s.tj) tj3Destroy(s.tj);
    }
    close(fd);
    return 0;
}
