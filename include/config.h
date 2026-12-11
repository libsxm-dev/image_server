// 配置文件（configs/camera.config）的读取与校验。
// 程序不接受任何命令行参数，所有参数都来自这个文件。
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace nxis {

// 一路相机的配置
struct CameraSettings {
    std::string type = "usb";  // "usb"（V4L2 + MJPEG）或 "realsense"（D405）
    std::string device;        // usb：设备节点，例如 /dev/cam_wrist_left；realsense：相机序列号
    int width = 640;           // RGB / 双目图像的宽
    int height = 480;          // RGB / 双目图像的高
    int fps = 30;              // RGB / 双目图像的帧率
    // 以下三项只在 type 为 "realsense" 时使用
    int depthWidth = 640;      // 深度图的宽
    int depthHeight = 480;     // 深度图的高
    int depthFps = 30;         // 深度图的帧率
};

struct AppConfig {
    // UDP 目标："IP"、"IP:端口" 或 "auto"，可以有多个。默认与参考实现一致：子网广播。
    std::vector<std::string> targets{"192.168.123.255"};
    uint16_t port = 8823;
    // targets 是否只允许从直连网段的网卡发出（不经过默认路由）。
    // 内置的默认广播目标（192.168.123.255）使用 true；配置了其它目标时为 false。
    bool targetsOnLinkOnly = true;

    int fps = 0;              // 输出帧率上限。0 表示跟随各相机自己的帧率
    int depthOutputFps = 0;   // 深度输出的额外帧率上限，不改变相机采集设置
    int jpegQuality = 100;    // 需编码的 JPEG 质量，不影响原样发送的头部 MJPEG
    int depthZstdLevel = 0;   // 0：维持旧协议的原始 Z16，1..5：无损压缩
    int staleMs = 500;        // 某路画面超过这么久没有更新就发送黑帧
    int statsIntervalSec = 5; // 统计信息打印间隔（秒），0 表示不打印

    CameraSettings head;   // 头部双目相机（只支持 usb）
    CameraSettings left;   // 左手腕相机
    CameraSettings right;  // 右手腕相机
};

// 读取并校验配置文件。失败返回 false，err 中为失败原因。
// 配置文件是带 # 或 // 注释的类 JSON 文本，未知的键只给出警告。
bool loadConfig(const std::string& path, AppConfig& cfg, std::string& err);

// 定位配置文件：优先用当前目录下的 configs/camera.config，
// 其次用可执行文件所在目录上一级里的 configs/camera.config（例如从 build/ 目录启动）。
// 都找不到时返回 "configs/camera.config"，让调用者报出这个名字。
std::string findConfigPath();

}  // namespace nxis
