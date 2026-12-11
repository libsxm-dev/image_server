#include "udp_sender.h"

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <linux/sockios.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <mutex>

#include "common.h"

namespace nxis {

namespace {

constexpr int64_t kAutoRefreshNs = 2LL * 1000000000LL;
constexpr int64_t kProblemLogIntervalNs = 5LL * 1000000000LL;
// 每次最多连续发这么多包（约 90 KB 数据）；发下一批之前，只等内核发送队列（SIOCOUTQ）降到 kInFlightLimitBytes
// （64 KB）以下，而不是等它完全排空。所以同一时刻还在内核队列里的数据最多是 64 KB + 约 90 KB ≈ 155 KB（约 110 个包）。
// SIOCOUTQ 统计的是“还没有交给网卡”的字节数：经过真实网卡时，一批包要等网卡真正发出去才算排空，
// 所以接收端看到的是分批的小突发，而不是一整帧一口气压过来。
// 接收缓冲区要按最坏情况（约 155 KB，再算上内核按 skb truesize 记账的放大）来估：
// 默认的 net.core.rmem_max = 212992 并不保证够用，接收端建议调大。
// 注意：发往本机回环地址时，内核在把包放进接收端队列的那一刻就算排空了，这里不会产生任何节奏控制；
// 同机收发时，最大的几帧仍可能因为接收缓冲区太小而丢几个包。
constexpr unsigned kSendBatch = 64;
// 内核发送队列里“还没发出去”的字节数（SIOCOUTQ）超过这个值时，先等一等再发下一批
constexpr int kInFlightLimitBytes = 64 * 1024;
// 检查内核队列的间隔
constexpr int kInFlightPollUs = 250;
// 发送缓冲区：请求 2 MB。实际值受 net.core.wmem_max 限制（常见的默认值 212992，内核会把设置值翻倍用于记账），
// 比它大的帧（深度帧约 614 KB）放不进缓冲区，由 sendToTarget() 边等内核腾出空间边发。
constexpr int kSendBufferBytes = 2 * 1024 * 1024;
// 一帧在一个目标上等待发送缓冲区腾出空间的预算：100 毫秒 + 每 KB 1 毫秒
// （深度帧约 0.7 秒，JPEG 帧约 0.35 秒），大约相当于“不低于 8 Mbit/s 的链路”。
// 正常链路上等的时间只有几毫秒；链路比码流慢时，输出线程会等这一帧整个交给内核后再取下一帧，
// 于是相机 mailbox 里只留最新的一帧，订阅端收到的是完整但帧率降低的画面，不会出现残帧。
constexpr int64_t kFrameWaitBaseMs = 100;
constexpr int64_t kFrameWaitMsPerKb = 1;
// 一帧里花在等缓冲区上的时间超过这个值，就认为链路比码流慢（只用于打印提示）
constexpr int64_t kSlowLinkWaitNs = 50LL * 1000000LL;

inline void putLe32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v);
    p[1] = static_cast<uint8_t>(v >> 8);
    p[2] = static_cast<uint8_t>(v >> 16);
    p[3] = static_cast<uint8_t>(v >> 24);
}

inline void putLe64(uint8_t* p, uint64_t v) {
    putLe32(p, static_cast<uint32_t>(v));
    putLe32(p + 4, static_cast<uint32_t>(v >> 32));
}

std::string addrToString(const sockaddr_in& a) {
    char ip[INET_ADDRSTRLEN] = {0};
    inet_ntop(AF_INET, &a.sin_addr, ip, sizeof(ip));
    return std::string(ip) + ":" + std::to_string(ntohs(a.sin_port));
}

bool sameAddr(const sockaddr_in& a, const sockaddr_in& b) {
    return a.sin_addr.s_addr == b.sin_addr.s_addr && a.sin_port == b.sin_port;
}

bool sameAddrList(const std::vector<sockaddr_in>& a, const std::vector<sockaddr_in>& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i) {
        if (!sameAddr(a[i], b[i])) return false;
    }
    return true;
}

std::string joinAddrs(const std::vector<sockaddr_in>& v) {
    std::string s;
    for (const sockaddr_in& a : v) {
        if (!s.empty()) s += ", ";
        s += addrToString(a);
    }
    return s.empty() ? "(none)" : s;
}

bool parsePort(const std::string& s, uint16_t& port) {
    if (s.empty() || s.size() > 5) return false;
    for (char c : s) {
        if (c < '0' || c > '9') return false;
    }
    long v = std::strtol(s.c_str(), nullptr, 10);
    if (v < 1 || v > 65535) return false;
    port = static_cast<uint16_t>(v);
    return true;
}

// "IP" 或 "IP:端口"
bool parseTarget(const std::string& spec, uint16_t defaultPort, sockaddr_in& out, std::string& err) {
    std::string ip = spec;
    uint16_t port = defaultPort;
    const size_t colon = spec.rfind(':');
    if (colon != std::string::npos) {
        ip = spec.substr(0, colon);
        if (!parsePort(spec.substr(colon + 1), port)) {
            err = "invalid port in target '" + spec + "'";
            return false;
        }
    }
    std::memset(&out, 0, sizeof(out));
    out.sin_family = AF_INET;
    out.sin_port = htons(port);
    if (inet_pton(AF_INET, ip.c_str(), &out.sin_addr) != 1) {
        err = "invalid IPv4 address in target '" + spec + "'";
        return false;
    }
    return true;
}

bool isVirtualInterface(const char* name) {
    static const char* const prefixes[] = {"docker", "veth", "br-", "virbr"};
    for (const char* p : prefixes) {
        if (std::strncmp(name, p, std::strlen(p)) == 0) return true;
    }
    return false;
}

// 枚举本机处于 UP 状态的网卡的 IPv4 子网广播地址。
// 广播地址由“地址 | ~掩码”计算得到，不使用 ifa_broadaddr：
// 地址没有配置 broadcast 属性时（例如用 `ip addr add x.x.x.x/24 dev ...` 手工添加），glibc 在该字段里填的是本机地址。
std::vector<sockaddr_in> enumerateBroadcast(uint16_t port, bool physicalOnly) {
    std::vector<sockaddr_in> result;
    ifaddrs* list = nullptr;
    if (getifaddrs(&list) != 0) return result;
    for (ifaddrs* p = list; p; p = p->ifa_next) {
        if (!p->ifa_addr || p->ifa_addr->sa_family != AF_INET || !p->ifa_netmask) continue;
        if (!(p->ifa_flags & IFF_UP) || !(p->ifa_flags & IFF_BROADCAST) || (p->ifa_flags & IFF_LOOPBACK)) continue;
        if (physicalOnly && isVirtualInterface(p->ifa_name)) continue;
        sockaddr_in addr, mask;
        std::memcpy(&addr, p->ifa_addr, sizeof(addr));
        std::memcpy(&mask, p->ifa_netmask, sizeof(mask));
        if (addr.sin_addr.s_addr == 0) continue;
        if (ntohl(mask.sin_addr.s_addr) >= 0xfffffffeu) continue;  // /31、/32 没有广播地址
        sockaddr_in a;
        std::memset(&a, 0, sizeof(a));
        a.sin_family = AF_INET;
        a.sin_port = htons(port);
        a.sin_addr.s_addr = (addr.sin_addr.s_addr & mask.sin_addr.s_addr) | ~mask.sin_addr.s_addr;
        bool dup = false;
        for (const sockaddr_in& e : result) dup = dup || sameAddr(e, a);
        if (!dup) result.push_back(a);
    }
    freeifaddrs(list);
    return result;
}

}  // namespace

bool UdpSender::openTarget(Target& t, std::string& err) {
    // 每个目标一个套接字：发送缓冲区各自记账，慢的链路不会拖累其它目标
    t.fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (t.fd < 0) {
        err = "socket: " + errnoString(errno);
        return false;
    }
    // 允许向广播地址发送
    int on = 1;
    if (setsockopt(t.fd, SOL_SOCKET, SO_BROADCAST, &on, sizeof(on)) != 0) {
        err = "setsockopt(SO_BROADCAST): " + errnoString(errno);
        ::close(t.fd);
        t.fd = -1;
        return false;
    }
    // 请求更大的发送缓冲区；失败无妨，使用系统默认值（实际大小受 net.core.wmem_max 限制）
    int sndbuf = kSendBufferBytes;
    setsockopt(t.fd, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));
    return true;
}

void UdpSender::closeTargets(std::vector<Target>& v) {
    for (Target& t : v) {
        if (t.fd >= 0) ::close(t.fd);
    }
    v.clear();
}

bool UdpSender::open(const std::vector<std::string>& targets, uint16_t defaultPort, bool fixedTargetsOnLink,
                     std::string& err) {
    close();
    defaultPort_ = defaultPort;
    autoMode_ = false;
    autoEmptyLogged_ = false;

    for (const std::string& spec : targets) {
        if (spec == "auto") {
            autoMode_ = true;
            continue;
        }
        Target t;
        if (!parseTarget(spec, defaultPort, t.addr, err)) {
            close();
            return false;
        }
        bool dup = false;
        for (const Target& e : fixedTargets_) dup = dup || sameAddr(e.addr, t.addr);
        if (dup) continue;
        t.onLink = fixedTargetsOnLink;
        if (!openTarget(t, err)) {
            close();
            return false;
        }
        fixedTargets_.push_back(t);
    }
    if (!autoMode_ && fixedTargets_.empty()) {
        err = "no UDP target configured";
        return false;
    }
    opened_ = true;

    // 提示：固定目标如果不是本机任何网卡的广播地址，局域网内的其它设备可能收不到。
    // 每一路各有一个发送器，同一条提示整个进程只打印一次。
    static std::once_flag noteOnce;
    std::call_once(noteOnce, [&]() {
        const std::vector<sockaddr_in> local = enumerateBroadcast(defaultPort, false);
        for (const Target& t : fixedTargets_) {
            bool match = false;
            for (const sockaddr_in& l : local) match = match || (l.sin_addr.s_addr == t.addr.sin_addr.s_addr);
            const bool limitedBroadcast = (ntohl(t.addr.sin_addr.s_addr) == 0xffffffffu);
            if (!match && !limitedBroadcast) {
                NXIS_LOGI("note: target %s is not the broadcast address of any interface that is currently up "
                          "(local broadcast addresses: %s). This is fine for a unicast/multicast target or if the "
                          "network comes up later.",
                          addrToString(t.addr).c_str(), joinAddrs(local).c_str());
            }
        }
    });

    if (autoMode_) refreshAutoTargets(true);
    return true;
}

void UdpSender::close() {
    closeTargets(fixedTargets_);
    closeTargets(autoTargets_);
    opened_ = false;
}

std::string UdpSender::describeTargets() const {
    std::vector<sockaddr_in> all;
    for (const Target& t : fixedTargets_) all.push_back(t.addr);
    for (const Target& t : autoTargets_) all.push_back(t.addr);
    std::string s = joinAddrs(all);
    if (autoMode_) s += " [auto]";
    return s;
}

void UdpSender::refreshAutoTargets(bool force) {
    const int64_t now = nowNs();
    if (!force && now - lastAutoRefreshNs_ < kAutoRefreshNs) return;
    lastAutoRefreshNs_ = now;

    std::vector<sockaddr_in> found = enumerateBroadcast(defaultPort_, true);
    // 去掉与固定目标重复的地址
    found.erase(std::remove_if(found.begin(), found.end(),
                               [&](const sockaddr_in& a) {
                                   for (const Target& f : fixedTargets_) {
                                       if (sameAddr(f.addr, a)) return true;
                                   }
                                   return false;
                               }),
                found.end());

    std::vector<sockaddr_in> current;
    for (const Target& t : autoTargets_) current.push_back(t.addr);
    if (!sameAddrList(found, current)) {
        closeTargets(autoTargets_);
        for (const sockaddr_in& a : found) {
            Target t;
            t.addr = a;
            t.onLink = true;  // 子网广播地址一定在直连网段上
            std::string err;
            if (!openTarget(t, err)) {
                NXIS_LOGW("cannot create socket for %s: %s", addrToString(a).c_str(), err.c_str());
                continue;
            }
            autoTargets_.push_back(t);
        }
        NXIS_LOGI("auto broadcast targets: %s", joinAddrs(found).c_str());
        autoEmptyLogged_ = false;
    }
    if (autoTargets_.empty() && fixedTargets_.empty() && !autoEmptyLogged_) {
        NXIS_LOGW("no network interface with a broadcast address is up yet; frames are dropped until one appears");
        autoEmptyLogged_ = true;
    }
}

bool UdpSender::sendFrame(uint8_t imageId, uint64_t frameId, const uint8_t* data, size_t size, uint8_t encoding) {
    if (!opened_ || !data || size == 0 || !wire::validEncoding(imageId, encoding)) return false;
    if (autoMode_) refreshAutoTargets(false);
    if (fixedTargets_.empty() && autoTargets_.empty()) return false;

    const size_t total = (size + kMaxPayload - 1) / kMaxPayload;
    if (total > 0xffffffffu) return false;

    headers_.resize(total * kHeaderSize);
    iov_.resize(total * 2);
    msgs_.resize(total);

    // 包头与数据通过 iovec 拼接，JPEG 数据不需要再拷贝一遍
    for (size_t i = 0; i < total; ++i) {
        const size_t offset = i * kMaxPayload;
        const uint32_t len = static_cast<uint32_t>(std::min<size_t>(kMaxPayload, size - offset));
        uint8_t* h = headers_.data() + i * kHeaderSize;
        putLe64(h, frameId);
        putLe32(h + 8, static_cast<uint32_t>(total));
        putLe32(h + 12, static_cast<uint32_t>(i));
        putLe32(h + 16, len);
        h[20] = imageId;
        h[21] = encoding;
        h[22] = 0;
        h[23] = 0;

        iov_[2 * i].iov_base = h;
        iov_[2 * i].iov_len = kHeaderSize;
        iov_[2 * i + 1].iov_base = const_cast<uint8_t*>(data + offset);
        iov_[2 * i + 1].iov_len = len;

        std::memset(&msgs_[i], 0, sizeof(mmsghdr));
        msgs_[i].msg_hdr.msg_iov = &iov_[2 * i];
        msgs_[i].msg_hdr.msg_iovlen = 2;
    }

    bool ok = true;
    for (Target& t : fixedTargets_) ok = sendToTarget(t, total, size) && ok;
    for (Target& t : autoTargets_) ok = sendToTarget(t, total, size) && ok;
    return ok;
}

void UdpSender::reportProblem(const Target& t, const char* what) {
    ++problemsSinceLog_;
    const int64_t now = nowNs();
    if (now - lastProblemLogNs_ > kProblemLogIntervalNs) {
        NXIS_LOGW("UDP -> %s: %s (%llu frame(s) affected since last report); will keep trying",
                  addrToString(t.addr).c_str(), what, static_cast<unsigned long long>(problemsSinceLog_));
        lastProblemLogNs_ = now;
        problemsSinceLog_ = 0;
    }
}

bool UdpSender::sendToTarget(Target& t, size_t packetCount, size_t frameBytes) {
    for (size_t i = 0; i < packetCount; ++i) {
        msgs_[i].msg_hdr.msg_name = &t.addr;
        msgs_[i].msg_hdr.msg_namelen = sizeof(t.addr);
    }

    const int flags = MSG_DONTWAIT | (t.onLink ? MSG_DONTROUTE : 0);
    const int64_t budgetMs = kFrameWaitBaseMs + static_cast<int64_t>(frameBytes / 1024) * kFrameWaitMsPerKb;
    const int64_t deadline = nowNs() + budgetMs * 1000000LL;
    int64_t waitedNs = 0;
    size_t sent = 0;
    while (sent < packetCount) {
        // 上一批（或上一帧）还在内核队列里：等它排到限值以下再发下一批。
        // 链路比码流慢时，时间主要花在这里：这一帧整个交给内核之后，调用方才会去取相机的最新一帧。
        for (;;) {
            int queued = 0;
            if (ioctl(t.fd, SIOCOUTQ, &queued) != 0 || queued <= kInFlightLimitBytes) break;
            const int64_t waitStart = nowNs();
            if (waitStart >= deadline) {
                reportProblem(t, "link is slower than the stream; rest of the frame dropped");
                return false;
            }
            usleep(kInFlightPollUs);
            waitedNs += nowNs() - waitStart;
        }

        const unsigned batch = static_cast<unsigned>(std::min<size_t>(packetCount - sent, kSendBatch));
        const int n = sendmmsg(t.fd, &msgs_[sent], batch, flags);
        if (n > 0) {
            sent += static_cast<size_t>(n);
            continue;
        }
        const int e = (n == 0) ? EIO : errno;
        if (e == EINTR) continue;
        if (e == EAGAIN || e == EWOULDBLOCK || e == ENOBUFS) {
            // 发送缓冲区已满：内核会在网卡把包发出去之后腾出空间。在这一帧的时间预算内等它。
            const int64_t remainNs = deadline - nowNs();
            if (remainNs <= 0) {
                reportProblem(t, "send buffer stayed full, rest of the frame dropped");
                return false;
            }
            const int64_t waitStart = nowNs();
            if (e == ENOBUFS) {
                usleep(kInFlightPollUs);
            } else {
                pollfd pfd;
                pfd.fd = t.fd;
                pfd.events = POLLOUT;
                pfd.revents = 0;
                poll(&pfd, 1, static_cast<int>(remainNs / 1000000) + 1);
            }
            waitedNs += nowNs() - waitStart;
            continue;
        }

        // 网络不可达/网卡未就绪等：放弃这一帧剩余的包，下一帧再试
        reportProblem(t, ("send failed: " + errnoString(e)).c_str());
        return false;
    }
    if (waitedNs > kSlowLinkWaitNs) {
        reportProblem(t, "link is slower than the stream; frames are being skipped, output rate reduced");
    }
    return true;
}

}  // namespace nxis
