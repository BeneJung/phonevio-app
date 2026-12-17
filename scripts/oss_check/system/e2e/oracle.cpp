//
//  oracle.cpp (scripts/oss_check/system/e2e)
//  phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), unit "system" (layer-3 verify, 4 Dec 2026).
//
//  Runs the ORIGINAL ORB_SLAM3::System (liborbslam3.a, its own threads) through System::TrackMonocular /
//  TrackStereo / TrackRGBD in any of the six sensor modes, fed as the examples feed it (cv::imread
//  IMREAD_UNCHANGED; the EuRoC loaders of Examples/*/..._euroc.cc; TUM RGB-D associations as rgbd_tum.cc), for
//  the cases the reference runs (~/.orbslam3-upstream/reference) do not have: RGB-D-inertial (the synthetic V1_01 of
//  rgbdi/render_depth.py: euroc layout with mav0/depth0/data) and the localisation-only mode.
//  Not paced: with --sync the caller waits after every frame until the mapper is idle (no keyframe queued,
//  AcceptKeyFrames() true, or stopped) and the loop closer's queue is empty, which is the schedule of the Swift
//  port with System.mMapperLatencyFrames = 0 (OSS_MAPPER_LATENCY=0); without it the threads run freely, unpaced.
//  The C++ is not deterministic even with --sync (std::set / std::map of pointers iterate by address; the loop
//  closer runs alongside the next frame), so its runs are compared by statistics, the early frames also line by line.
//
//  usage: oracle <voc> <settings.yaml> <sensor> <dataset> <root> <outdir> [--times f] [--imu f] [--assoc f]
//                [--max-frames n] [--sync] [--localize-at n] [--mapping-at m]
//    sensor: mono | mono_inertial | stereo | stereo_inertial | rgbd | rgbd_inertial;  dataset: euroc | tumrgbd
//  writes into outdir: frames.txt (one line per frame: k state nKF nMP drawerState N nMap nVO and the 12 floats of
//  Tcw's 3x4 matrix as hex bits; state = Tracking::mState after the frame (after the mapper with --sync); the four
//  drawer values: FrameDrawer::Update's mState, N and its true mvbMap / mvbVO flags; nKF / nMP of the current map), f_x.txt / kf_x.txt
//  (SaveTrajectoryEuRoC / SaveKeyFrameTrajectoryEuRoC for euroc, SaveTrajectoryTUM / SaveKeyFrameTrajectoryTUM for
//  tumrgbd), and prints "REFSTATS maps=.. kf_per_map=a,b loc_kf_added=.." after Shutdown.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <sstream>
#include <iostream>
#include <string>
#include <vector>
#include <thread>
#include <mutex>
#include <map>
#include <set>
#include <list>
#include <unistd.h>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#define private public
#define protected public
#include "System.h"
#include "Tracking.h"
#include "LocalMapping.h"
#include "LoopClosing.h"
#include "FrameDrawer.h"
#include "Atlas.h"
#undef private
#undef protected

using namespace std;

static void LoadImagesEuRoC(const string& root, const string& times, bool right, bool depth, vector<string>& L,
                            vector<string>& R, vector<string>& D, vector<double>& T) {
    ifstream f(times.c_str());
    while (!f.eof()) {
        string s; getline(f, s);
        if (!s.empty()) {
            stringstream ss; ss << s;
            L.push_back(root + "/mav0/cam0/data/" + ss.str() + ".png");
            if (right) R.push_back(root + "/mav0/cam1/data/" + ss.str() + ".png");
            if (depth) D.push_back(root + "/mav0/depth0/data/" + ss.str() + ".png");
            double t; ss >> t;
            T.push_back(t / 1e9);
        }
    }
}

// as Examples/*-Inertial/*_euroc.cc LoadIMU
static void LoadIMU(const string& path, vector<double>& T, vector<cv::Point3f>& A, vector<cv::Point3f>& G) {
    ifstream f(path.c_str());
    while (!f.eof()) {
        string s; getline(f, s);
        if (s[0] == '#') continue;
        if (!s.empty()) {
            string item; size_t pos = 0; double data[7]; int count = 0;
            while ((pos = s.find(',')) != string::npos) { item = s.substr(0, pos); data[count++] = stod(item); s.erase(0, pos + 1); }
            item = s.substr(0, pos); data[6] = stod(item);
            T.push_back(data[0] / 1e9);
            A.push_back(cv::Point3f(data[4], data[5], data[6]));
            G.push_back(cv::Point3f(data[1], data[2], data[3]));
        }
    }
}

// as Examples/RGB-D/rgbd_tum.cc LoadImages
static void LoadAssoc(const string& path, vector<string>& L, vector<string>& D, vector<double>& T) {
    ifstream f(path.c_str());
    while (!f.eof()) {
        string s; getline(f, s);
        if (!s.empty()) {
            stringstream ss; ss << s; double t; string a, b;
            ss >> t; T.push_back(t); ss >> a; L.push_back(a); ss >> t; ss >> b; D.push_back(b);
        }
    }
}

static string hexf(float v) { uint32_t u; memcpy(&u, &v, 4); char b[16]; snprintf(b, sizeof b, "%08x", u); return b; }

int main(int argc, char** argv) {
    if (argc < 7) { fprintf(stderr, "usage: oracle <voc> <yaml> <sensor> <dataset> <root> <outdir> [options]\n"); return 1; }
    string voc = argv[1], yaml = argv[2], sensorS = argv[3], dataset = argv[4], root = argv[5], out = argv[6];
    string times, imuPath, assoc; int maxFrames = 1 << 30, locAt = -1, mapAt = -1; bool sync = false;
    for (int i = 7; i < argc; ++i) {
        string a = argv[i];
        if (a == "--times") times = argv[++i];
        else if (a == "--imu") imuPath = argv[++i];
        else if (a == "--assoc") assoc = argv[++i];
        else if (a == "--max-frames") maxFrames = atoi(argv[++i]);
        else if (a == "--sync") sync = true;
        else if (a == "--localize-at") locAt = atoi(argv[++i]);
        else if (a == "--mapping-at") mapAt = atoi(argv[++i]);
        else { fprintf(stderr, "unknown %s\n", a.c_str()); return 1; }
    }
    map<string, ORB_SLAM3::System::eSensor> sensors = {
        {"mono", ORB_SLAM3::System::MONOCULAR}, {"mono_inertial", ORB_SLAM3::System::IMU_MONOCULAR},
        {"stereo", ORB_SLAM3::System::STEREO}, {"stereo_inertial", ORB_SLAM3::System::IMU_STEREO},
        {"rgbd", ORB_SLAM3::System::RGBD}, {"rgbd_inertial", ORB_SLAM3::System::IMU_RGBD}};
    if (!sensors.count(sensorS)) { fprintf(stderr, "unknown sensor\n"); return 1; }
    ORB_SLAM3::System::eSensor sensor = sensors[sensorS];
    bool stereo = sensor == ORB_SLAM3::System::STEREO || sensor == ORB_SLAM3::System::IMU_STEREO;
    bool rgbd = sensor == ORB_SLAM3::System::RGBD || sensor == ORB_SLAM3::System::IMU_RGBD;
    bool inertial = sensor == ORB_SLAM3::System::IMU_MONOCULAR || sensor == ORB_SLAM3::System::IMU_STEREO ||
                    sensor == ORB_SLAM3::System::IMU_RGBD;

    vector<string> L, R, D; vector<double> T, tImu; vector<cv::Point3f> acc, gyr;
    if (dataset == "euroc") {
        LoadImagesEuRoC(root, times, stereo, rgbd, L, R, D, T);
        if (inertial) LoadIMU(imuPath.empty() ? root + "/mav0/imu0/data.csv" : imuPath, tImu, acc, gyr);
    } else {
        LoadAssoc(assoc, L, D, T);
        for (auto& s : L) s = root + "/" + s;
        for (auto& s : D) s = root + "/" + s;
    }
    int n = min((int)L.size(), maxFrames);
    int firstImu = 0;
    if (inertial) {
        while (tImu[firstImu] <= T[0]) firstImu++;
        firstImu--;
    }

    ORB_SLAM3::System SLAM(voc, yaml, sensor, false);
    ORB_SLAM3::LocalMapping* lm = SLAM.mpLocalMapper;
    ORB_SLAM3::LoopClosing* lc = SLAM.mpLoopCloser;
    FILE* fr = fopen((out + "/frames.txt").c_str(), "w");
    int kfAtLoc = -1, locKfAdded = 0;
    for (int ni = 0; ni < n; ++ni) {
        if (ni == locAt) { SLAM.ActivateLocalizationMode(); }
        if (ni == mapAt) { SLAM.DeactivateLocalizationMode(); }
        cv::Mat im = cv::imread(L[ni], cv::IMREAD_UNCHANGED), imR, dep;
        if (im.empty()) { fprintf(stderr, "Failed to load image at: %s\n", L[ni].c_str()); return 1; }
        if (stereo) imR = cv::imread(R[ni], cv::IMREAD_UNCHANGED);
        if (rgbd) dep = cv::imread(D[ni], cv::IMREAD_UNCHANGED);
        vector<ORB_SLAM3::IMU::Point> vImu;
        if (inertial && ni > 0)
            while (tImu[firstImu] <= T[ni]) {
                vImu.push_back(ORB_SLAM3::IMU::Point(acc[firstImu].x, acc[firstImu].y, acc[firstImu].z,
                                                     gyr[firstImu].x, gyr[firstImu].y, gyr[firstImu].z, tImu[firstImu]));
                firstImu++;
            }
        Sophus::SE3f Tcw;
        if (stereo) Tcw = SLAM.TrackStereo(im, imR, T[ni], vImu);
        else if (rgbd) Tcw = SLAM.TrackRGBD(im, dep, T[ni], vImu);
        else Tcw = SLAM.TrackMonocular(im, T[ni], vImu);
        if (sync) {
            while (!lm->isStopped() && !(lm->KeyframesInQueue() == 0 && lm->AcceptKeyFrames())) usleep(200);
            while (lc->CheckNewKeyFrames()) usleep(200);
        }
        ORB_SLAM3::Map* cm = SLAM.mpAtlas->GetCurrentMap();
        int nKF = (int)cm->KeyFramesInMap(), nMP = (int)cm->MapPointsInMap();
        if (locAt >= 0 && ni == locAt) kfAtLoc = (int)ORB_SLAM3::KeyFrame::nNextId;
        if (locAt >= 0 && ni >= locAt && (mapAt < 0 || ni < mapAt)) locKfAdded = (int)ORB_SLAM3::KeyFrame::nNextId - kfAtLoc;
        ORB_SLAM3::FrameDrawer* fd = SLAM.mpFrameDrawer;
        int fdN, fdT = 0, fdV = 0, fdS;   // FrameDrawer::Update's N, true mvbMap / mvbVO flags, mState
        { unique_lock<mutex> lock(fd->mMutex); fdN = fd->N; fdS = fd->mState;
          for (bool b : fd->mvbMap) fdT += b; for (bool b : fd->mvbVO) fdV += b; }
        Eigen::Matrix<float, 3, 4> M = Tcw.matrix3x4();
        fprintf(fr, "%d %d %d %d %d %d %d %d", ni, (int)SLAM.mpTracker->mState, nKF, nMP, fdS, fdN, fdT, fdV);
        for (int r = 0; r < 3; ++r) for (int c = 0; c < 4; ++c) fprintf(fr, " %s", hexf(M(r, c)).c_str());
        fprintf(fr, "\n");
    }
    fclose(fr);
    SLAM.Shutdown();
    for (int i = 0; i < 6000 && !(lm->isFinished() && lc->isFinished() && !lc->isRunningGBA()); ++i) usleep(5000);
    string fx = out + "/f_x.txt", kfx = out + "/kf_x.txt";
    if (dataset == "euroc") { SLAM.SaveTrajectoryEuRoC(fx); SLAM.SaveKeyFrameTrajectoryEuRoC(kfx); }
    else { SLAM.SaveTrajectoryTUM(fx); SLAM.SaveKeyFrameTrajectoryTUM(kfx); }
    vector<ORB_SLAM3::Map*> maps = SLAM.mpAtlas->GetAllMaps();
    string kpm; int nm = 0;
    for (auto* m : maps) { if (m->KeyFramesInMap() == 0) continue; nm++; kpm += (kpm.empty() ? "" : ",") + to_string(m->KeyFramesInMap()); }
    printf("REFSTATS maps=%d kf_per_map=%s loc_kf_added=%d\n", nm, kpm.c_str(), locKfAdded);
    fflush(stdout);
    _exit(0);   // the C++ System has no destructor that stops its threads
}
