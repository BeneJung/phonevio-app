#include "orbslam3_c.h"

#include <algorithm>
#include <fstream>
#include <string>
#include <vector>

#include "Atlas.h"
#include "Frame.h"
#include "KeyFrame.h"
#include "Map.h"
#include "MapPoint.h"
#include "System.h"

struct orbslam3_system {
    ORB_SLAM3::System* slam = nullptr;
    bool inertial = false;
    bool stopped = false;
    // IMU samples of frames that were left out (see orbslam3_track), for the next frame.
    std::vector<ORB_SLAM3::IMU::Point> held;
    bool started = false;
    int state = ORBSLAM3_NOT_READY;
};

extern "C" {

orbslam3_system* orbslam3_create(const char* vocabulary_path, const char* settings_path, int sensor) {
    {
        std::ifstream v(vocabulary_path), s(settings_path);
        if (!v.good() || !s.good()) return nullptr;
    }
    // Frame keeps the camera's intrinsics, its undistorted image bounds and grid in static
    // members, computed only while mbInitialComputations is true, which the first frame of the
    // process sets false. Without this a second system in the same app session (the next
    // recording) would use the first recording's intrinsics. Set back for each new system.
    ORB_SLAM3::Frame::mbInitialComputations = true;
    auto* out = new orbslam3_system();
    out->inertial = sensor == ORBSLAM3_IMU_MONOCULAR;
    out->slam = new ORB_SLAM3::System(vocabulary_path, settings_path,
                                      out->inertial ? ORB_SLAM3::System::IMU_MONOCULAR : ORB_SLAM3::System::MONOCULAR,
                                      false);
    return out;
}

int orbslam3_track(orbslam3_system* system, const unsigned char* gray, int width, int height, int stride,
                   double time, const double* imu, int n_imu, float* pose) {
    if (!system || !system->slam || system->stopped) return ORBSLAM3_NOT_READY;
    // The image is copied: ORB-SLAM3 keeps frames beyond this call.
    cv::Mat image = cv::Mat(height, width, CV_8UC1, const_cast<unsigned char*>(gray), stride).clone();
    float scale = system->slam->GetImageScale();
    if (scale != 1.f) cv::resize(image, image, cv::Size(int(width * scale), int(height * scale)));
    std::vector<ORB_SLAM3::IMU::Point> samples;
    if (system->inertial) {
        samples.reserve(n_imu);
        for (int i = 0; i < n_imu; ++i) {
            const double* s = imu + 7 * i;
            samples.emplace_back(float(s[1]), float(s[2]), float(s[3]), float(s[4]), float(s[5]), float(s[6]), s[0]);
        }
    }
    if (system->inertial) {
        // ORB-SLAM3 needs at least two IMU samples between two frames: with one it skips
        // the preintegration and later reads the object that was never made (a crash, met
        // on a phone when two frames came 17 ms apart). Such a frame is left out and its
        // samples go to the next one. The very first frame comes without samples.
        system->held.insert(system->held.end(), samples.begin(), samples.end());
        if (system->started && system->held.size() < 2) return system->state;
        samples.swap(system->held);
        system->held.clear();
        system->started = true;
    }
    Sophus::SE3f Tcw = system->slam->TrackMonocular(image, time, samples);
    int state = system->slam->GetTrackingState();
    system->state = state;
    if (pose && (state == ORBSLAM3_OK || state == ORBSLAM3_OK_KLT || state == ORBSLAM3_RECENTLY_LOST)) {
        Sophus::SE3f Twc = Tcw.inverse();
        Eigen::Vector3f t = Twc.translation();
        Eigen::Quaternionf q = Twc.unit_quaternion();
        pose[0] = t.x(); pose[1] = t.y(); pose[2] = t.z();
        pose[3] = q.x(); pose[4] = q.y(); pose[5] = q.z(); pose[6] = q.w();
    }
    return state;
}

int orbslam3_map_points(orbslam3_system* system, float* xyz, int capacity) {
    if (!system || !system->slam) return 0;
    // The map the trajectory is written for: the one with the most keyframes. Its points
    // are put into the frame the trajectory is written in, which starts at the first
    // keyframe (the device's pose there with the IMU, the camera's without).
    ORB_SLAM3::Map* biggest = nullptr;
    size_t most = 0;
    for (ORB_SLAM3::Map* map : system->slam->GetAtlas()->GetAllMaps()) {
        size_t n = map->GetAllKeyFrames().size();
        if (n > most) { most = n; biggest = map; }
    }
    if (!biggest || most == 0) return 0;
    std::vector<ORB_SLAM3::KeyFrame*> keyframes = biggest->GetAllKeyFrames();
    std::sort(keyframes.begin(), keyframes.end(), ORB_SLAM3::KeyFrame::lId);
    Sophus::SE3f start = system->inertial ? keyframes[0]->GetImuPose() : keyframes[0]->GetPoseInverse();
    Sophus::SE3f toStart = start.inverse();
    int n = 0;
    for (ORB_SLAM3::MapPoint* p : biggest->GetAllMapPoints()) {
        if (!p || p->isBad()) continue;
        if (xyz && n < capacity) {
            Eigen::Vector3f x = toStart * p->GetWorldPos();
            xyz[3 * n] = x.x(); xyz[3 * n + 1] = x.y(); xyz[3 * n + 2] = x.z();
        }
        ++n;
    }
    return n;
}

int orbslam3_map_count(orbslam3_system* system) {
    return system && system->slam ? system->slam->GetAtlas()->CountMaps() : 0;
}

int orbslam3_keyframe_count(orbslam3_system* system) {
    return system && system->slam ? int(system->slam->GetAtlas()->KeyFramesInMap()) : 0;
}

void orbslam3_shutdown(orbslam3_system* system) {
    if (!system || !system->slam || system->stopped) return;
    system->slam->Shutdown();
    // Shutdown() only asks ORB-SLAM3's threads to stop. The map and the trajectory are read
    // after this call, so they are waited for, but not for long: on some recordings the
    // local mapping thread does not come to rest at all (cause not found).
    system->slam->WaitForThreads(5);
    system->stopped = true;
}

int orbslam3_save_trajectory(orbslam3_system* system, const char* frames_path, const char* keyframes_path) {
    if (!system || !system->slam) return 1;
    // ORB-SLAM3's own saving reads the first keyframe without looking whether there is one.
    size_t most = 0;
    for (ORB_SLAM3::Map* map : system->slam->GetAtlas()->GetAllMaps()) most = std::max(most, map->GetAllKeyFrames().size());
    if (most == 0) return 2;
    if (frames_path) system->slam->SaveTrajectoryEuRoC(frames_path);
    if (keyframes_path) system->slam->SaveKeyFrameTrajectoryEuRoC(keyframes_path);
    return 0;
}

void orbslam3_destroy(orbslam3_system* system) {
    if (!system) return;
    orbslam3_shutdown(system);
    // ORB-SLAM3's System has no destructor. The parts that hold nearly all of its memory
    // (vocabulary, keyframes, map points) are freed here; the system object itself and the
    // small objects of its threads are left in place, as in its own examples.
    if (system->slam) system->slam->Release();
    delete system;
}

int orbslam3_convert_vocabulary(const char* text_path, const char* binary_path) {
    ORB_SLAM3::ORBVocabulary voc;
    if (!voc.loadFromTextFile(text_path)) return 1;
    return voc.saveToBinaryFile(binary_path) ? 0 : 2;
}

}  // extern "C"
