#include "mjpeg_codec.h"

#include <algorithm>
#include <cstring>

#include "turbojpeg.h"

namespace nxis {

namespace {

// 解码输入的像素数上限（足以覆盖任何常见的 UVC 分辨率），防止损坏的码流头部导致分配超大内存、长时间卡住解码线程
constexpr int kMaxPixels = 4096 * 2304;

// libjpeg 的“警告”（非致命，解码仍会完成）消息前缀，取自 libjpeg-turbo 的 jerror.h。
// 需要靠它区分警告和致命错误：一次调用里如果先出现警告、随后又发生致命错误，
// tj3GetErrorCode() 仍然返回 TJERR_WARNING，此时错误文本是致命错误的文本。
bool isLibjpegWarningText(const std::string& msg) {
    static const char* const prefixes[] = {
        "Corrupt JPEG data:",
        "Premature end of JPEG file",
        "Warning: unknown JFIF revision number",
        "Unknown Adobe color transform code",
        "Inconsistent progression sequence",
        "Invalid SOS parameters for sequential JPEG",
        "Application transferred too many scanlines",
    };
    for (const char* p : prefixes) {
        if (msg.compare(0, std::strlen(p), p) == 0) return true;
    }
    return false;
}

// 色度平面重采样（各方向只支持 1:1、2:1 缩小、1:2 放大）。
// srcShift/dstShift 为下采样移位量（0 或 1）。缩小用相邻像素取平均，放大用最近邻复制。
void resamplePlane(const uint8_t* src, int srcW, int srcH, int srcHShift, int srcVShift, uint8_t* dst, int dstW,
                   int dstH, int dstStride, int dstHShift, int dstVShift) {
    const int hMode = dstHShift - srcHShift;  // 0: 相同  1: 水平缩小一半  -1: 水平放大一倍
    const int vMode = dstVShift - srcVShift;

    for (int y = 0; y < dstH; ++y) {
        int y0, y1;
        if (vMode == 0) {
            y0 = y1 = y;
        } else if (vMode > 0) {
            y0 = 2 * y;
            y1 = 2 * y + 1;
        } else {
            y0 = y1 = y / 2;
        }
        y0 = std::min(y0, srcH - 1);
        y1 = std::min(y1, srcH - 1);
        const uint8_t* s0 = src + static_cast<size_t>(y0) * srcW;
        const uint8_t* s1 = src + static_cast<size_t>(y1) * srcW;
        uint8_t* d = dst + static_cast<size_t>(y) * dstStride;

        if (hMode == 0) {
            const int n = std::min(dstW, srcW);
            if (s0 == s1) {
                std::memcpy(d, s0, static_cast<size_t>(n));
            } else {
                for (int x = 0; x < n; ++x) d[x] = static_cast<uint8_t>((s0[x] + s1[x] + 1) >> 1);
            }
            for (int x = n; x < dstW; ++x) d[x] = 128;
        } else if (hMode > 0) {
            const int n = std::min(dstW, srcW / 2);
            for (int x = 0; x < n; ++x) {
                d[x] = static_cast<uint8_t>((s0[2 * x] + s0[2 * x + 1] + s1[2 * x] + s1[2 * x + 1] + 2) >> 2);
            }
            for (int x = n; x < dstW; ++x) d[x] = 128;
        } else {
            for (int x = 0; x < dstW; ++x) {
                const int sx = std::min(x / 2, srcW - 1);
                d[x] = static_cast<uint8_t>((s0[sx] + s1[sx] + 1) >> 1);
            }
        }
    }
}

}  // namespace

const char* subsampName(int subsamp) {
    switch (subsamp) {
        case TJSAMP_444: return "4:4:4";
        case TJSAMP_422: return "4:2:2";
        case TJSAMP_420: return "4:2:0";
        case TJSAMP_GRAY: return "gray";
        case TJSAMP_440: return "4:4:0";
        case TJSAMP_411: return "4:1:1";
        case TJSAMP_441: return "4:4:1";
        default: return "unknown";
    }
}

// ----------------------------------------------------------------------------
// MjpegDecoder
// ----------------------------------------------------------------------------

MjpegDecoder::MjpegDecoder() { resetDecompressor(); }

void MjpegDecoder::resetDecompressor() {
    if (dec_) tj3Destroy(dec_);
    dec_ = tj3Init(TJINIT_DECOMPRESS);
    if (dec_) tj3Set(dec_, TJPARAM_MAXPIXELS, kMaxPixels);
}

MjpegDecoder::~MjpegDecoder() {
    if (dec_) tj3Destroy(dec_);
    if (enc_) tj3Destroy(enc_);
}

bool MjpegDecoder::checkCall(void* handle, int rc, bool& warned) {
    if (rc == 0) return true;
    const char* s = tj3GetErrorStr(handle);
    message_ = s ? s : "unknown TurboJPEG error";
    if (tj3GetErrorCode(handle) == TJERR_WARNING && isLibjpegWarningText(message_)) {
        warned = true;
        return true;
    }
    return false;
}

MjpegDecoder::Result MjpegDecoder::decode(const uint8_t* jpeg, size_t size, YuvFrame& dst) {
    const Result r = decodeImpl(jpeg, size, dst);
    if (r == Result::Failed) {
        // 解码失败后必须重建解压句柄：libjpeg-turbo 的 tj3DecompressHeader() 在头部解析出错时不会复位内部状态，
        // 句柄会停留在“正在读头部”的状态，之后所有正常的帧都会被拒绝（相机将永远黑屏）。重建的开销不到 1 微秒。
        resetDecompressor();
    }
    return r;
}

MjpegDecoder::Result MjpegDecoder::decodeImpl(const uint8_t* jpeg, size_t size, YuvFrame& dst) {
    message_.clear();
    fastPath_ = false;
    srcWidth_ = srcHeight_ = 0;
    srcSubsamp_ = -1;

    if (!dec_) {
        message_ = "TurboJPEG decompressor not initialized";
        return Result::Failed;
    }
    if (!jpeg || size < 4) {
        message_ = "frame too small";
        return Result::Failed;
    }
    if (dst.width() <= 0 || dst.height() <= 0) {
        message_ = "destination frame not allocated";
        return Result::Failed;
    }

    bool warned = false;
    if (!checkCall(dec_, tj3DecompressHeader(dec_, jpeg, size), warned)) return Result::Failed;

    const int w = tj3Get(dec_, TJPARAM_JPEGWIDTH);
    const int h = tj3Get(dec_, TJPARAM_JPEGHEIGHT);
    const int subsamp = tj3Get(dec_, TJPARAM_SUBSAMP);
    const int colorspace = tj3Get(dec_, TJPARAM_COLORSPACE);
    if (w <= 0 || h <= 0) {
        message_ = "invalid JPEG dimensions";
        return Result::Failed;
    }
    if (static_cast<int64_t>(w) * h > kMaxPixels) {
        message_ = "JPEG dimensions " + std::to_string(w) + "x" + std::to_string(h) + " exceed the supported size";
        return Result::Failed;
    }
    if (tj3Get(dec_, TJPARAM_PRECISION) != 8 || tj3Get(dec_, TJPARAM_LOSSLESS) == 1) {
        message_ = "unsupported JPEG type (only 8-bit lossy JPEG is supported)";
        return Result::Failed;
    }
    srcWidth_ = w;
    srcHeight_ = h;
    srcSubsamp_ = subsamp;

    // 快速路径的条件：尺寸一致、YCbCr 或灰度、色度采样是 444/422/420/440/灰度之一
    bool fast = (w == dst.width() && h == dst.height());
    if (fast) {
        if (subsamp == TJSAMP_GRAY) {
            fast = (colorspace == TJCS_GRAY);
        } else {
            int hs = 0, vs = 0;
            fast = (colorspace == TJCS_YCbCr) && YuvFrame::chromaShift(subsamp, hs, vs) &&
                   (w & ((1 << hs) - 1)) == 0 && (h & ((1 << vs) - 1)) == 0;
        }
    }

    Result r = fast ? decodeFast(jpeg, size, dst, w, h, subsamp) : decodeViaRgb(jpeg, size, dst, w, h);
    fastPath_ = fast;
    if (r == Result::Ok && warned) r = Result::OkWithWarning;
    return r;
}

MjpegDecoder::Result MjpegDecoder::decodeFast(const uint8_t* jpeg, size_t size, YuvFrame& dst, int w, int h,
                                              int subsamp) {
    unsigned char* planes[3] = {dst.plane(0), nullptr, nullptr};
    int strides[3] = {dst.stride(0), 0, 0};

    const bool gray = (subsamp == TJSAMP_GRAY);
    const bool direct = (subsamp == dst.subsamp());
    int hs = 0, vs = 0, cw = 0, ch = 0;
    if (!gray) {
        YuvFrame::chromaShift(subsamp, hs, vs);
        cw = w >> hs;
        ch = h >> vs;
        if (direct) {
            planes[1] = dst.plane(1);
            planes[2] = dst.plane(2);
            strides[1] = dst.stride(1);
            strides[2] = dst.stride(2);
        } else {
            const size_t n = static_cast<size_t>(cw) * static_cast<size_t>(ch);
            if (scratch_[0].size() < n) scratch_[0].resize(n);
            if (scratch_[1].size() < n) scratch_[1].resize(n);
            planes[1] = scratch_[0].data();
            planes[2] = scratch_[1].data();
            strides[1] = cw;
            strides[2] = cw;
        }
    }

    bool warned = false;
    if (!checkCall(dec_, tj3DecompressToYUVPlanes8(dec_, jpeg, size, planes, strides), warned)) return Result::Failed;

    if (gray) {
        for (int i = 1; i < 3; ++i) {
            std::memset(dst.plane(i), 128, static_cast<size_t>(dst.planeWidth(i)) * dst.planeHeight(i));
        }
    } else if (!direct) {
        for (int i = 1; i < 3; ++i) {
            resamplePlane(scratch_[i - 1].data(), cw, ch, hs, vs, dst.plane(i), dst.planeWidth(i), dst.planeHeight(i),
                          dst.stride(i), dst.hShift(), dst.vShift());
        }
    }
    return warned ? Result::OkWithWarning : Result::Ok;
}

MjpegDecoder::Result MjpegDecoder::decodeViaRgb(const uint8_t* jpeg, size_t size, YuvFrame& dst, int w, int h) {
    const int outW = dst.width();
    const int outH = dst.height();

    const size_t srcBytes = static_cast<size_t>(w) * static_cast<size_t>(h) * 3;
    if (rgb_.size() < srcBytes) rgb_.resize(srcBytes);

    bool warned = false;
    if (!checkCall(dec_, tj3Decompress8(dec_, jpeg, size, rgb_.data(), w * 3, TJPF_RGB), warned)) {
        return Result::Failed;
    }
    std::string warning = message_;

    // 尺寸不一致时居中裁剪 / 四周补黑边
    const uint8_t* src = rgb_.data();
    if (w != outW || h != outH) {
        rgbFit_.assign(static_cast<size_t>(outW) * static_cast<size_t>(outH) * 3, 0);
        const int copyW = std::min(w, outW);
        const int copyH = std::min(h, outH);
        const int sx = (w - copyW) / 2, sy = (h - copyH) / 2;
        const int dx = (outW - copyW) / 2, dy = (outH - copyH) / 2;
        for (int y = 0; y < copyH; ++y) {
            std::memcpy(rgbFit_.data() + (static_cast<size_t>(dy + y) * outW + dx) * 3,
                        rgb_.data() + (static_cast<size_t>(sy + y) * w + sx) * 3, static_cast<size_t>(copyW) * 3);
        }
        src = rgbFit_.data();
    }

    if (!enc_) {
        enc_ = tj3Init(TJINIT_COMPRESS);
        if (!enc_) {
            message_ = "failed to create TurboJPEG compressor for color conversion";
            return Result::Failed;
        }
    }
    tj3Set(enc_, TJPARAM_SUBSAMP, dst.subsamp());
    unsigned char* planes[3] = {dst.plane(0), dst.plane(1), dst.plane(2)};
    int strides[3] = {dst.stride(0), dst.stride(1), dst.stride(2)};
    bool encWarned = false;
    if (!checkCall(enc_, tj3EncodeYUVPlanes8(enc_, src, outW, outW * 3, outH, TJPF_RGB, planes, strides), encWarned)) {
        return Result::Failed;
    }

    if (warned) {
        message_ = warning;
        return Result::OkWithWarning;
    }
    return Result::Ok;
}

// ----------------------------------------------------------------------------
// JpegEncoder
// ----------------------------------------------------------------------------

JpegEncoder::JpegEncoder() { enc_ = tj3Init(TJINIT_COMPRESS); }

JpegEncoder::~JpegEncoder() {
    if (enc_) tj3Destroy(enc_);
}

void JpegEncoder::setQuality(int quality) { quality_ = std::max(1, std::min(100, quality)); }

bool JpegEncoder::encode(const YuvFrame& frame, const uint8_t*& jpeg, size_t& size, std::string& err) {
    if (!enc_) {
        err = "TurboJPEG compressor not initialized";
        return false;
    }
    if (frame.width() <= 0 || frame.height() <= 0) {
        err = "frame not allocated";
        return false;
    }
    // 输出固定为 4:2:0，TurboJPEG 按这个采样格式解释输入的色度平面；其它格式的输入会被错误地采样
    if (frame.subsamp() != TJSAMP_420) {
        err = "encode() needs a 4:2:0 frame (the output subsampling is fixed to 4:2:0)";
        return false;
    }

    // 预先分配“最坏情况”大小的输出缓冲区并禁止库内部重新分配，稳态下没有任何内存分配
    const size_t need = tj3JPEGBufSize(frame.width(), frame.height(), TJSAMP_420);
    if (need == 0) {
        err = "invalid frame size for JPEG";
        return false;
    }
    if (buffer_.size() < need) buffer_.resize(need);

    if (tj3Set(enc_, TJPARAM_SUBSAMP, TJSAMP_420) != 0 || tj3Set(enc_, TJPARAM_QUALITY, quality_) != 0 ||
        tj3Set(enc_, TJPARAM_NOREALLOC, 1) != 0) {
        const char* s = tj3GetErrorStr(enc_);
        err = s ? s : "tj3Set failed";
        return false;
    }

    const unsigned char* planes[3] = {frame.plane(0), frame.plane(1), frame.plane(2)};
    const int strides[3] = {frame.stride(0), frame.stride(1), frame.stride(2)};
    unsigned char* out = buffer_.data();
    size_t outSize = buffer_.size();
    if (tj3CompressFromYUVPlanes8(enc_, planes, frame.width(), strides, frame.height(), &out, &outSize) != 0) {
        const char* s = tj3GetErrorStr(enc_);
        err = s ? s : "tj3CompressFromYUVPlanes8 failed";
        return false;
    }
    jpeg = out;
    size = outSize;
    return true;
}

bool JpegEncoder::encodeRgb(const uint8_t* rgb, int width, int height, const uint8_t*& jpeg, size_t& size,
                            std::string& err) {
    if (!enc_) {
        err = "TurboJPEG compressor not initialized";
        return false;
    }
    if (!rgb || width <= 0 || height <= 0) {
        err = "invalid RGB frame";
        return false;
    }

    const size_t need = tj3JPEGBufSize(width, height, TJSAMP_420);
    if (need == 0) {
        err = "invalid frame size for JPEG";
        return false;
    }
    if (buffer_.size() < need) buffer_.resize(need);

    if (tj3Set(enc_, TJPARAM_SUBSAMP, TJSAMP_420) != 0 || tj3Set(enc_, TJPARAM_QUALITY, quality_) != 0 ||
        tj3Set(enc_, TJPARAM_NOREALLOC, 1) != 0) {
        const char* s = tj3GetErrorStr(enc_);
        err = s ? s : "tj3Set failed";
        return false;
    }

    unsigned char* out = buffer_.data();
    size_t outSize = buffer_.size();
    // pitch 传 0：让库按 width*3 计算（RGB8，行间无填充）
    if (tj3Compress8(enc_, rgb, width, 0, height, TJPF_RGB, &out, &outSize) != 0) {
        const char* s = tj3GetErrorStr(enc_);
        err = s ? s : "tj3Compress8 failed";
        return false;
    }
    jpeg = out;
    size = outSize;
    return true;
}

}  // namespace nxis
