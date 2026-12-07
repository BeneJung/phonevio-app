// MapDrawer without drawing: ORB-SLAM3's tracking hands it the current camera pose; the
// OpenGL drawing of the original (Pangolin) is left out.
#include "MapDrawer.h"

namespace ORB_SLAM3 {

MapDrawer::MapDrawer(Atlas* pAtlas, const string&, Settings*) : mpAtlas(pAtlas) {}
void MapDrawer::newParameterLoader(Settings*) {}
bool MapDrawer::ParseViewerParamFile(cv::FileStorage&) { return true; }
void MapDrawer::DrawMapPoints() {}
void MapDrawer::DrawKeyFrames(const bool, const bool, const bool, const bool) {}
void MapDrawer::DrawCurrentCamera(pangolin::OpenGlMatrix&) {}
void MapDrawer::SetCurrentCameraPose(const Sophus::SE3f& Tcw) {
    unique_lock<mutex> lock(mMutexCamera);
    mCameraPose = Tcw.inverse();
}
void MapDrawer::SetReferenceKeyFrame(KeyFrame*) {}
void MapDrawer::GetCurrentOpenGLCameraMatrix(pangolin::OpenGlMatrix& M, pangolin::OpenGlMatrix& MOw) {
    M.SetIdentity();
    MOw.SetIdentity();
}

}  // namespace ORB_SLAM3
