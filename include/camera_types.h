// 相机相关的基础数据结构：采集配置、调参、统计计数。
#pragma once

#include <atomic>
#include <cstdint>
#include <string>

namespace nxis {

// 输出线程向采集流水线取最新画面的结果
enum class FetchResult {
    Black,      // 当前没有可用画面（掉线/尚未出图/画面过期）
    Unchanged,  // 画面与上次取走的相同
    Updated     // 有新画面，已经拷贝给调用者
};

struct CameraConfig {
    std::string name;    // 日志中显示的名字，例如 "head"
    std::string device;  // 设备节点，例如 /dev/cam_head
    int width = 640;
    int height = 480;
    int fps = 30;
};

// 采集/重连相关的时间参数
struct CameraTuning {
    int retryIntervalMs = 500;        // 相机打不开/掉线后的重试间隔（基准值）
    int maxRetryIntervalMs = 4000;    // 反复失败时重试间隔逐次加倍，最长到这个值（避免频繁重开折腾不稳定的相机）
    int healthySessionMs = 10000;     // 一次采集持续出图超过这么久才算恢复正常，重试间隔回到基准值
    int firstFrameTimeoutMs = 3000;   // 开始采集后，这么久还没有第一帧则重新打开
    int frameTimeoutMs = 1000;        // 采集过程中，这么久没有新帧则认为码流卡死，重新打开
    int decodeFailTimeoutMs = 3000;   // 有帧到达但连续这么久都解不出画面，则重新打开
};

// 统计计数（累计值，可在任意线程读取）
struct CameraStats {
    std::atomic<uint64_t> captured{0};        // 采集到的帧数
    std::atomic<uint64_t> decoded{0};         // 成功解码并发布的帧数
    std::atomic<uint64_t> decodeFailed{0};    // 解码失败/被丢弃的帧数
    std::atomic<uint64_t> overwritten{0};     // 来不及处理而被新帧覆盖的帧数
    std::atomic<uint64_t> corruptBuffers{0};  // 驱动标记为损坏的缓冲区数
    std::atomic<uint64_t> reconnects{0};      // 采集中断（掉线）次数
    std::atomic<uint64_t> decodeNs{0};        // 解码累计耗时
    std::atomic<bool> streaming{false};       // 当前是否处于采集状态
};

}  // namespace nxis
