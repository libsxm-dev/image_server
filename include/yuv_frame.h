// 平面 YUV（YCbCr，JPEG 全范围）图像缓冲区。
// 整条流水线都在 YUV 域工作：MJPEG 解码到 YUV 平面 -> 按行拷贝拼接 -> 直接从 YUV 平面编码 JPEG，
// 省掉两次 RGB<->YUV 色彩转换，速度更快且没有额外的色彩损失。
#pragma once

#include <cstdint>
#include <vector>

namespace nxis {

class YuvFrame {
public:
    // 色度下采样的移位量：444 -> (0,0)，422 -> (1,0)，420 -> (1,1)，440 -> (0,1)。
    // subsamp 使用 TurboJPEG 的 TJSAMP_* 取值；不支持的类型返回 false。
    static bool chromaShift(int subsamp, int& hShift, int& vShift);

    // 分配缓冲区。subsamp 只支持 TJSAMP_444 / TJSAMP_422 / TJSAMP_420，
    // 且宽（422/420）和高（420）必须是偶数。失败返回 false。
    bool allocate(int width, int height, int subsamp);

    int width() const { return width_; }
    int height() const { return height_; }
    int subsamp() const { return subsamp_; }
    int hShift() const { return hShift_; }
    int vShift() const { return vShift_; }

    int planeWidth(int i) const { return i == 0 ? width_ : width_ >> hShift_; }
    int planeHeight(int i) const { return i == 0 ? height_ : height_ >> vShift_; }
    int stride(int i) const { return planeWidth(i); }  // 行与行之间没有填充

    uint8_t* plane(int i) { return planes_[i].data(); }
    const uint8_t* plane(int i) const { return planes_[i].data(); }

    // 整幅填充为黑色（Y=0，U=V=128）
    void fillBlack();

private:
    int width_ = 0;
    int height_ = 0;
    int subsamp_ = -1;
    int hShift_ = 0;
    int vShift_ = 0;
    std::vector<uint8_t> planes_[3];
};

}  // namespace nxis
