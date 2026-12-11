// UDP 推流：在 reference/image_server.cpp 的协议基础上增加了图像标识（image_id）。
//
// 一帧图像被切成若干个 UDP 包，每个包 = 24 字节包头 + 最多 1400 字节数据（避免 IP 分片）：
//   偏移  0  uint64  frame_id       帧序号，每一路图像各自从 0 开始递增
//   偏移  8  uint32  total_packets  这一帧总共的包数
//   偏移 12  uint32  packet_index   本包在这一帧中的序号（从 0 开始）
//   偏移 16  uint32  payload_len    本包数据长度
//   偏移 20  uint8   image_id       图像标识，见 include/image_id.h
//   偏移 21  uint8   encoding      0：原有载荷格式，1：Zstd（仅深度）
//   偏移 22  uint8   reserved[2]    保留，恒为 0
//   偏移 24  数据
// 所有字段均为小端字节序（与参考实现在 x86 / ARM 上直接 memcpy 的结果相同）。
//
// 载荷内容由 image_id 决定：
//   0x01 / 0x02 / 0x04  JPEG
//   0x03 / 0x05         深度 Z16（uint16 小端，行优先，宽×高×2 字节），可用 Zstd 无损压缩
//
// 目标地址默认为子网广播地址，同一局域网内的所有设备只要监听对应端口即可订阅。
#pragma once

#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/uio.h>

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "image_wire.h"

namespace nxis {

class UdpSender {
public:
    static constexpr uint32_t kHeaderSize = 24;
    static constexpr uint32_t kMaxPayload = 1400;

    UdpSender() = default;
    ~UdpSender() { close(); }
    UdpSender(const UdpSender&) = delete;
    UdpSender& operator=(const UdpSender&) = delete;

    // targets 中每一项为 "IP"、"IP:端口" 或 "auto"。
    //   - IP 可以是广播地址（如 192.168.123.255）、单播地址或组播地址；
    //   - "auto" 表示向本机所有物理网卡的子网广播地址发送（定期重新枚举，网卡晚于程序启动也没关系）。
    // 未写端口的项使用 defaultPort。
    // fixedTargetsOnLink 为 true 时，targets 中的地址只允许从“直连该网段”的网卡发出（MSG_DONTROUTE）：
    // 对应网段的网卡还没配置好时发送会直接失败并被统计，而不是被默认路由悄悄转发到别的网络（例如 WiFi 网关）。
    // 只应在目标确定是本机直连网段的广播地址时使用（程序内置的默认目标）。
    bool open(const std::vector<std::string>& targets, uint16_t defaultPort, bool fixedTargetsOnLink, std::string& err);
    void close();

    // 发送一帧。imageId 写进每个包的包头；frameId 是这一路图像自己的帧序号。
    // 所有目标的所有分包都交给内核时返回 true。
    // 每个目标使用独立的非阻塞套接字，互不拖累：
    //   - 网络暂时不可用（网线未插、网卡未就绪等）：该目标这一帧发送失败，返回 false，下一帧继续尝试；
    //   - 一帧的数据分批交给内核（每批 64 个包），并等内核发送队列降到 64 KB 以下再发下一批（不是等它排空），
    //     同一时刻还在内核队列里的数据最多约 155 KB，接收端看到的是分批的小突发，而不是一整帧一口气压过来。
    //     默认大小的接收缓冲区并不保证够用，接收端建议调大 net.core.rmem_max。
    //     （只对经过真实网卡的发送有效：发往本机回环地址时内核不统计在途数据，没有这个限制。）
    //   - 链路比码流慢（内核发送队列排不空）：在这一帧的时间预算内（100 毫秒 + 每 KB 1 毫秒）等内核把包发出去，
    //     整帧交给内核后才返回。调用方随后取到的是相机的最新一帧，中间产生的帧自然被跳过：
    //     订阅端看到的是完整但帧率降低的画面，不会出现残帧，延迟也不会越积越大；
    //   - 超出预算仍发不完（链路非常慢或被暂停）：放弃这一帧剩余的分包，返回 false。
    // 一个 UdpSender 实例不是线程安全的：每一路输出流各用一个实例。
    bool sendFrame(uint8_t imageId, uint64_t frameId, const uint8_t* data, size_t size,
                   uint8_t encoding = wire::kUncompressed);

    // 当前目标地址列表（用于日志）
    std::string describeTargets() const;

private:
    struct Target {
        sockaddr_in addr;
        int fd = -1;
        bool onLink = false;  // 发送时使用 MSG_DONTROUTE
    };

    bool openTarget(Target& t, std::string& err);
    static void closeTargets(std::vector<Target>& v);
    void refreshAutoTargets(bool force);
    bool sendToTarget(Target& t, size_t packetCount, size_t frameBytes);
    void reportProblem(const Target& t, const char* what);

    uint16_t defaultPort_ = 0;
    bool autoMode_ = false;
    bool opened_ = false;
    std::vector<Target> fixedTargets_;
    std::vector<Target> autoTargets_;
    int64_t lastAutoRefreshNs_ = 0;
    bool autoEmptyLogged_ = false;

    // 复用的发送缓冲区，稳态下没有内存分配
    std::vector<uint8_t> headers_;
    std::vector<iovec> iov_;
    std::vector<mmsghdr> msgs_;

    int64_t lastProblemLogNs_ = 0;
    uint64_t problemsSinceLog_ = 0;
};

}  // namespace nxis
