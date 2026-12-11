// 图像标识：UDP 包头中的 image_id 字段，接收端据此区分每一路画面。
#pragma once

#include <cstdint>

namespace nxis {

enum class ImageId : uint8_t {
    HeadStereo = 0x01,  // head_camera 的双目图像（左右并排的一幅图）
    LeftRgb = 0x02,     // left_camera 的 RGB 图像
    LeftDepth = 0x03,   // left_camera 的深度图像（仅 realsense 相机有）
    RightRgb = 0x04,    // right_camera 的 RGB 图像
    RightDepth = 0x05,  // right_camera 的深度图像（仅 realsense 相机有）
};

inline const char* imageIdName(uint8_t id) {
    switch (id) {
        case static_cast<uint8_t>(ImageId::HeadStereo): return "head";
        case static_cast<uint8_t>(ImageId::LeftRgb): return "left_rgb";
        case static_cast<uint8_t>(ImageId::LeftDepth): return "left_depth";
        case static_cast<uint8_t>(ImageId::RightRgb): return "right_rgb";
        case static_cast<uint8_t>(ImageId::RightDepth): return "right_depth";
        default: return "unknown";
    }
}

}  // namespace nxis
