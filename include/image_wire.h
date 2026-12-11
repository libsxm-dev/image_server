#pragma once

#include <cstdint>

#include "image_id.h"

namespace nxis::wire {

// UDP 包头偏移 21。旧包的这一字节为 0，偏移 22、23 保持为 0。
constexpr std::uint8_t kUncompressed = 0;
constexpr std::uint8_t kDepthZstd = 1;

constexpr bool isDepth(std::uint8_t id) {
    return id == static_cast<std::uint8_t>(ImageId::LeftDepth) ||
           id == static_cast<std::uint8_t>(ImageId::RightDepth);
}

constexpr bool validEncoding(std::uint8_t id, std::uint8_t encoding) {
    return encoding == kUncompressed || (encoding == kDepthZstd && isDepth(id));
}

}  // namespace nxis::wire
