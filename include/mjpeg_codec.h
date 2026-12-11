// 基于 libjpeg-turbo (TurboJPEG 3 API) 的 MJPEG 解码器和 JPEG 编码器封装
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "yuv_frame.h"

namespace nxis {

// 把一帧 MJPEG 解码成指定尺寸/色度采样的平面 YUV 图像。
//  - 快速路径：源图尺寸与目标一致时直接解码到 YUV 平面（不做色彩空间转换）；
//    色度采样不同（如相机输出 4:2:2、目标为 4:2:0）时只对色度平面做一次重采样。
//  - 兼容路径：尺寸不一致或遇到少见的采样格式时，先解码成 RGB，居中裁剪/补黑边后再转成 YUV。
// 每个解码线程各自持有一个实例（非线程安全）。
class MjpegDecoder {
public:
    enum class Result {
        Ok,             // 解码成功
        OkWithWarning,  // 解码完成，但 libjpeg 报告了警告（数据可能有损坏），lastMessage() 为警告内容
        Failed          // 无法解码，dst 内容不可用，lastMessage() 为错误原因
    };

    MjpegDecoder();
    ~MjpegDecoder();
    MjpegDecoder(const MjpegDecoder&) = delete;
    MjpegDecoder& operator=(const MjpegDecoder&) = delete;

    // dst 必须已经 allocate()。
    Result decode(const uint8_t* jpeg, size_t size, YuvFrame& dst);

    const std::string& lastMessage() const { return message_; }

    // 最近一次 decode() 得到的源图信息
    int srcWidth() const { return srcWidth_; }
    int srcHeight() const { return srcHeight_; }
    int srcSubsamp() const { return srcSubsamp_; }  // TJSAMP_*，未知为 -1
    bool usedFastPath() const { return fastPath_; }

private:
    Result decodeImpl(const uint8_t* jpeg, size_t size, YuvFrame& dst);
    void resetDecompressor();
    Result decodeFast(const uint8_t* jpeg, size_t size, YuvFrame& dst, int w, int h, int subsamp);
    Result decodeViaRgb(const uint8_t* jpeg, size_t size, YuvFrame& dst, int w, int h);
    // 检查 TurboJPEG 调用的返回值；致命错误返回 false。警告时置 warned = true。
    bool checkCall(void* handle, int rc, bool& warned);

    void* dec_ = nullptr;  // tjhandle（解码）
    void* enc_ = nullptr;  // tjhandle（仅兼容路径的 RGB->YUV 转换使用，按需创建）
    std::vector<uint8_t> scratch_[2];  // 源采样格式的 U/V 平面
    std::vector<uint8_t> rgb_;         // 兼容路径：源尺寸 RGB
    std::vector<uint8_t> rgbFit_;      // 兼容路径：裁剪/补边后的目标尺寸 RGB
    std::string message_;
    int srcWidth_ = 0;
    int srcHeight_ = 0;
    int srcSubsamp_ = -1;
    bool fastPath_ = false;
};

// 把平面 YUV 图像编码成 JPEG（基线、默认哈夫曼表），输出色度采样固定为 4:2:0。
class JpegEncoder {
public:
    JpegEncoder();
    ~JpegEncoder();
    JpegEncoder(const JpegEncoder&) = delete;
    JpegEncoder& operator=(const JpegEncoder&) = delete;

    void setQuality(int quality);  // 1..100
    int quality() const { return quality_; }

    // 编码成功返回 true；jpeg 指向内部缓冲区，在下一次 encode() 之前有效。
    // 输出色度采样固定为 TJSAMP_420：输入的 YuvFrame 也必须是 4:2:0 的，其它采样格式会被拒绝。
    bool encode(const YuvFrame& frame, const uint8_t*& jpeg, size_t& size, std::string& err);

    // 把 RGB8 图像（行优先，每像素 3 字节，行间无填充）直接编码成 JPEG。
    // 输出色度采样固定为 TJSAMP_420。jpeg 指向内部缓冲区，在下一次 encode()/encodeRgb() 之前有效。
    bool encodeRgb(const uint8_t* rgb, int width, int height, const uint8_t*& jpeg, size_t& size, std::string& err);

private:
    void* enc_ = nullptr;  // tjhandle
    int quality_ = 100;
    std::vector<uint8_t> buffer_;
};

// "4:2:0" 之类的可读名称
const char* subsampName(int subsamp);

}  // namespace nxis
