// Stand-in for OpenCV's highgui module (windows, image files), which this build leaves out.
// ORB-SLAM3 reads and writes an image file in one debugging branch of LoopClosing.cc; the
// two functions are declared here and defined in stubs/highgui_stub.cc to do nothing.
#pragma once
#include <opencv2/core/core.hpp>
#include <vector>

#ifndef CV_LOAD_IMAGE_UNCHANGED
#define CV_LOAD_IMAGE_UNCHANGED -1
#endif

namespace orbslam3_stub {
cv::Mat imread(const cv::String& filename, int flags = 1);
bool imwrite(const cv::String& filename, cv::InputArray img, const std::vector<int>& params = std::vector<int>());
}  // namespace orbslam3_stub
