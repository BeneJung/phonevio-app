// OpenCV's image operations for the Swift port of ORB-SLAM3, and ORB-SLAM3's own ORB
// extractor as the reference to check that port against. Declared in orbslam3_c.h.
#include "orbslam3_c.h"

#include <algorithm>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>

#include "ORBextractor.h"

namespace {
cv::Mat wrap(const unsigned char* p, int w, int h, int stride) {
    return cv::Mat(h, w, CV_8UC1, const_cast<unsigned char*>(p), static_cast<size_t>(stride));
}
}  // namespace

extern "C" {

void orbcv_resize_linear(const unsigned char* src, int src_width, int src_height, int src_stride,
                         unsigned char* dst, int dst_width, int dst_height, int dst_stride) {
    cv::Mat s = wrap(src, src_width, src_height, src_stride);
    cv::Mat d = wrap(dst, dst_width, dst_height, dst_stride);
    cv::resize(s, d, cv::Size(dst_width, dst_height), 0, 0, cv::INTER_LINEAR);
}

void orbcv_gaussian_blur7(const unsigned char* src, unsigned char* dst, int width, int height,
                          int src_stride, int dst_stride) {
    cv::Mat s = wrap(src, width, height, src_stride);
    cv::Mat d = wrap(dst, width, height, dst_stride);
    cv::GaussianBlur(s, d, cv::Size(7, 7), 2, 2, cv::BORDER_REFLECT_101);
}

int orbcv_fast(const unsigned char* gray, int width, int height, int stride, int threshold,
               float* xyr, int capacity) {
    std::vector<cv::KeyPoint> keys;
    cv::FAST(wrap(gray, width, height, stride), keys, threshold, true);
    const int n = static_cast<int>(keys.size());
    for (int i = 0; i < std::min(n, capacity); ++i) {
        xyr[3 * i] = keys[i].pt.x;
        xyr[3 * i + 1] = keys[i].pt.y;
        xyr[3 * i + 2] = keys[i].response;
    }
    return n;
}

float orbcv_fast_atan2(float y, float x) { return cv::fastAtan2(y, x); }

int orbslam3_extract_orb(const unsigned char* gray, int width, int height, int stride,
                         int n_features, float scale_factor, int n_levels, int ini_fast, int min_fast,
                         int lap_x0, int lap_x1, float* keypoints, unsigned char* descriptors,
                         int capacity) {
    ORB_SLAM3::ORBextractor extractor(n_features, scale_factor, n_levels, ini_fast, min_fast);
    std::vector<cv::KeyPoint> keys;
    cv::Mat desc;
    std::vector<int> lapping = {lap_x0, lap_x1};
    extractor(wrap(gray, width, height, stride), cv::Mat(), keys, desc, lapping);
    const int n = static_cast<int>(keys.size());
    for (int i = 0; i < std::min(n, capacity); ++i) {
        float* k = keypoints + 6 * i;
        k[0] = keys[i].pt.x; k[1] = keys[i].pt.y; k[2] = keys[i].angle;
        k[3] = static_cast<float>(keys[i].octave); k[4] = keys[i].response; k[5] = keys[i].size;
        std::copy(desc.ptr<unsigned char>(i), desc.ptr<unsigned char>(i) + 32, descriptors + 32 * i);
    }
    return n;
}

}  // extern "C"
