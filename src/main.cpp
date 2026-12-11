// nx_image_server：三路相机采集 -> 编码 -> UDP 广播推流。
//
// 每一路画面单独成帧推流，包头里的 image_id 区分每一路（见 include/image_id.h）：
//   0x01  head_camera 的双目图像        JPEG
//   0x02  left_camera 的 RGB 图像       JPEG
//   0x03  left_camera 的深度图像        Z16，可用 Zstd 压缩（仅 realsense）
//   0x04  right_camera 的 RGB 图像      JPEG
//   0x05  right_camera 的深度图像       Z16，可用 Zstd 压缩（仅 realsense）
//
// 程序不接受任何命令行参数，所有参数都从 configs/camera.config 读取。
// 相机缺失或停止出图时，对应那一路发送黑帧（深度流发送全 0 帧），并在后台自动重新打开。

#include <csignal>
#include <cstdio>
#include <cstring>
#include <string>

#include "common.h"
#include "config.h"
#include "stream_server.h"

namespace {

volatile std::sig_atomic_t g_stop = 0;

void onSignal(int) { g_stop = 1; }

void describeCamera(const char* label, const nxis::CameraSettings& cam) {
    if (cam.type == "realsense") {
        NXIS_LOGI("%s camera: realsense %s, color %dx%d @ %d fps, depth %dx%d @ %d fps", label, cam.device.c_str(),
                  cam.width, cam.height, cam.fps, cam.depthWidth, cam.depthHeight, cam.depthFps);
    } else {
        NXIS_LOGI("%s camera: usb %s, %dx%d @ %d fps", label, cam.device.c_str(), cam.width, cam.height, cam.fps);
    }
}

}  // namespace

int main() {
    // Ctrl+C / kill / 终端关闭时干净退出
    struct sigaction sa;
    std::memset(&sa, 0, sizeof(sa));
    sa.sa_handler = onSignal;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);
    sigaction(SIGHUP, &sa, nullptr);
    std::signal(SIGPIPE, SIG_IGN);

    const std::string configPath = nxis::findConfigPath();
    nxis::AppConfig cfg;
    std::string err;
    if (!nxis::loadConfig(configPath, cfg, err)) {
        NXIS_LOGE("invalid configuration: %s", err.c_str());
        return 1;
    }
    NXIS_LOGI("config: %s", configPath.c_str());
    describeCamera("head ", cfg.head);
    describeCamera("left ", cfg.left);
    describeCamera("right", cfg.right);

    nxis::StreamServer server(cfg);
    if (!server.start(err)) {
        NXIS_LOGE("failed to start: %s", err.c_str());
        return 1;
    }

    server.run(&g_stop);

    NXIS_LOGI("stopping...");
    server.stop();
    NXIS_LOGI("bye");
    return 0;
}
