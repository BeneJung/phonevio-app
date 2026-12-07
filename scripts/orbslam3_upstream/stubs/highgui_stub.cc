#include <opencv2/highgui/highgui.hpp>

namespace orbslam3_stub {
cv::Mat imread(const cv::String&, int) { return cv::Mat(); }
bool imwrite(const cv::String&, cv::InputArray, const std::vector<int>&) { return false; }
}  // namespace orbslam3_stub
