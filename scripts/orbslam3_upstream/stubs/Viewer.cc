// Viewer without a window. ORB-SLAM3 is always started without its viewer in this build;
// the class exists so that the rest of the code links.
#include "Viewer.h"

namespace ORB_SLAM3 {

Viewer::Viewer(System* pSystem, FrameDrawer* pFrameDrawer, MapDrawer* pMapDrawer, Tracking* pTracking, const string&, Settings*)
    : both(false), mpSystem(pSystem), mpFrameDrawer(pFrameDrawer), mpMapDrawer(pMapDrawer), mpTracker(pTracking),
      mbFinishRequested(false), mbFinished(true), mbStopped(true), mbStopRequested(false) {}
void Viewer::newParameterLoader(Settings*) {}
bool Viewer::ParseViewerParamFile(cv::FileStorage&) { return true; }
void Viewer::Run() { SetFinish(); }
void Viewer::RequestFinish() { unique_lock<mutex> lock(mMutexFinish); mbFinishRequested = true; }
bool Viewer::CheckFinish() { unique_lock<mutex> lock(mMutexFinish); return mbFinishRequested; }
void Viewer::SetFinish() { unique_lock<mutex> lock(mMutexFinish); mbFinished = true; }
bool Viewer::isFinished() { unique_lock<mutex> lock(mMutexFinish); return mbFinished; }
void Viewer::RequestStop() { unique_lock<mutex> lock(mMutexStop); mbStopped = true; }
bool Viewer::isStopped() { unique_lock<mutex> lock(mMutexStop); return mbStopped; }
bool Viewer::isStepByStep() { return false; }
bool Viewer::Stop() { return true; }
void Viewer::Release() { unique_lock<mutex> lock(mMutexStop); mbStopped = false; }

}  // namespace ORB_SLAM3
