#include "yuv_frame.h"

#include <cstring>

#include "turbojpeg.h"

namespace nxis {

bool YuvFrame::chromaShift(int subsamp, int& hShift, int& vShift) {
    switch (subsamp) {
        case TJSAMP_444: hShift = 0; vShift = 0; return true;
        case TJSAMP_422: hShift = 1; vShift = 0; return true;
        case TJSAMP_420: hShift = 1; vShift = 1; return true;
        case TJSAMP_440: hShift = 0; vShift = 1; return true;
        default: return false;
    }
}

bool YuvFrame::allocate(int width, int height, int subsamp) {
    if (width <= 0 || height <= 0) return false;
    if (subsamp != TJSAMP_444 && subsamp != TJSAMP_422 && subsamp != TJSAMP_420) return false;
    int hs = 0, vs = 0;
    chromaShift(subsamp, hs, vs);
    if ((width & ((1 << hs) - 1)) != 0 || (height & ((1 << vs) - 1)) != 0) return false;

    width_ = width;
    height_ = height;
    subsamp_ = subsamp;
    hShift_ = hs;
    vShift_ = vs;
    for (int i = 0; i < 3; ++i) {
        planes_[i].assign(static_cast<size_t>(planeWidth(i)) * static_cast<size_t>(planeHeight(i)), 0);
    }
    fillBlack();
    return true;
}

void YuvFrame::fillBlack() {
    if (width_ <= 0) return;
    std::memset(planes_[0].data(), 0, planes_[0].size());
    std::memset(planes_[1].data(), 128, planes_[1].size());
    std::memset(planes_[2].data(), 128, planes_[2].size());
}

}  // namespace nxis
