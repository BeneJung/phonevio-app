//
//  oracle.cpp (scripts/oss_check/system/exact)
//  phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), end-to-end stage of the extensions
//  workflow (round 2, 5 Dec 2026). A copy of scripts/oss_check/system/e2e/oracle.cpp (the ORIGINAL ORB_SLAM3::System,
//  its own threads, --sync = the port's OSS_MAPPER_LATENCY=0 schedule) with three additions:
//  - TUM-VI input as the examples (IMREAD_GRAYSCALE, CLAHE 3.0 / 8x8; dataset "tumvi") and the loop closer's
//    counters per frame ("L k ..." lines in frames.txt);
//  - OSS_BUMP=1: the bump allocator of scripts/oss_check/local-mapping/oracle.cpp for blocks of exactly
//    sizeof(KeyFrame), sizeof(MapPoint), sizeof(Map), so the C++'s pointer-ordered containers iterate in creation
//    (mnId) order, as the port's (known deviation 3). With it the C++ --sync runs are repeatable and comparable
//    with the port line by line over whole sequences;
//  - OSS_DUMP_AT=k1,k2,..: after frame k a file dump_k.txt with every keyframe of the current map (pose bits,
//    map point matches), its KeyFrameCulling statistic (CULL, computed with the C++'s own past-the-end reads),
//    for two-camera keyframes what those reads return (UB), every map point (position bits, observations) and
//    the current frame's matches, plus "ADDRORDER 1" when the address order equals the id order.
//  main.swift of this folder writes the same files from the port.
//
//  usage: oracle <voc> <settings.yaml> <sensor> <dataset> <root> <outdir> [--times f] [--imu f] [--assoc f]
//                [--max-frames n] [--sync] [--localize-at n] [--mapping-at m]      (dataset: euroc | tumvi | tumrgbd)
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
#include <atomic>
#include <sys/mman.h>
#include <malloc/malloc.h>
// ext_e2e r2 scratch: bump allocator of scripts/oss_check/local-mapping/oracle.cpp (OSS_BUMP=1): blocks of exactly
// sizeof(KeyFrame), sizeof(MapPoint), sizeof(Map) come from an arena whose addresses grow with creation, so the
// C++'s pointer-ordered containers iterate in mnId order, as the port's (known deviation 3).
static char* gArena = nullptr;
static std::atomic<size_t> gUsed(0);
static const size_t kArena = size_t(8) << 30;
static size_t gBumpSizes[3] = {0, 0, 0};
static inline bool inArena(const void* p) { return gArena && (const char*)p >= gArena && (const char*)p < gArena + kArena; }
static void* bumpAlloc(size_t n) {
    if (!gArena) {
        void* p = mmap(nullptr, kArena, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANON, -1, 0);
        if (p == MAP_FAILED) { static const char m[] = "mmap failed\n"; write(2, m, sizeof m - 1); abort(); }
        gArena = (char*)p;
    }
    size_t sz = ((n + 15) & ~size_t(15)) + 16;
    size_t off = gUsed.fetch_add(sz);
    if (off + sz > kArena) { static const char m[] = "arena exhausted\n"; write(2, m, sizeof m - 1); abort(); }
    char* p = gArena + off + 16;
    ((size_t*)p)[-2] = n;
    return p;
}
static inline bool bumped(size_t n) { return n != 0 && (n == gBumpSizes[0] || n == gBumpSizes[1] || n == gBumpSizes[2]); }
static void* myAlloc(size_t n) { return bumped(n) ? bumpAlloc(n) : malloc_zone_malloc(malloc_default_zone(), n ? n : 1); }
static void myFree(void* p) {
    if (!p || inArena(p)) return;
    malloc_zone_t* z = malloc_zone_from_ptr(p);
    if (z) malloc_zone_free(z, p);
}
extern "C" {
void* malloc(size_t n) { return myAlloc(n); }
void* calloc(size_t a, size_t b) { size_t n = a * b; if (bumped(n)) return bumpAlloc(n); return malloc_zone_calloc(malloc_default_zone(), a, b); }
void free(void* p) { myFree(p); }
void* realloc(void* p, size_t n) {
    if (!p) return myAlloc(n);
    if (!inArena(p)) { malloc_zone_t* z = malloc_zone_from_ptr(p); if (z) return malloc_zone_realloc(z, p, n); }
    size_t old = inArena(p) ? ((size_t*)p)[-2] : 0;
    void* q = myAlloc(n); std::memcpy(q, p, old < n ? old : n); return q;
}
int posix_memalign(void** out, size_t al, size_t n) { *out = malloc_zone_memalign(malloc_default_zone(), al, n); return *out ? 0 : 12; }
void* aligned_alloc(size_t al, size_t n) { return malloc_zone_memalign(malloc_default_zone(), al, n); }
void* valloc(size_t n) { return malloc_zone_valloc(malloc_default_zone(), n); }
}
void* operator new(std::size_t n) { return myAlloc(n); }
void* operator new[](std::size_t n) { return myAlloc(n); }
void* operator new(std::size_t n, const std::nothrow_t&) noexcept { return myAlloc(n); }
void* operator new[](std::size_t n, const std::nothrow_t&) noexcept { return myAlloc(n); }
void operator delete(void* p) noexcept { myFree(p); }
void operator delete[](void* p) noexcept { myFree(p); }
void operator delete(void* p, std::size_t) noexcept { myFree(p); }
void operator delete[](void* p, std::size_t) noexcept { myFree(p); }
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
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


// ext_e2e r2 scratch: map dump after frame k (OSS_DUMP_AT=k1,k2,...)
static std::set<int> dumpAt;
static void dumpState(ORB_SLAM3::System& SLAM, int k, const std::string& dir) {
    FILE* o = fopen((dir + "/dump_" + std::to_string(k) + ".txt").c_str(), "w");
    ORB_SLAM3::Map* cm = SLAM.mpAtlas->GetCurrentMap();
    std::vector<ORB_SLAM3::KeyFrame*> kfs = cm->GetAllKeyFrames();
    std::sort(kfs.begin(), kfs.end(), [](ORB_SLAM3::KeyFrame* a, ORB_SLAM3::KeyFrame* b) { return a->mnId < b->mnId; });
    for (auto* kf : kfs) {
        Eigen::Matrix<float, 3, 4> M = kf->GetPose().matrix3x4();
        fprintf(o, "KF %lu bad %d", kf->mnId, (int)kf->isBad());
        for (int r = 0; r < 3; ++r) for (int c = 0; c < 4; ++c) fprintf(o, " %s", hexf(M(r, c)).c_str());
        fprintf(o, "\nKFMP %lu", kf->mnId);
        std::vector<ORB_SLAM3::MapPoint*> mps = kf->GetMapPointMatches();
        for (size_t i = 0; i < mps.size(); ++i) if (mps[i]) fprintf(o, " %zu:%lu", i, mps[i]->mnId);
        fprintf(o, "\n");
        {   // KeyFrameCulling's statistic for this keyframe, verbatim (with the C++'s own past-the-end reads)
            int nRed = 0, nMPs = 0, nRedR = 0, nMPsR = 0;
            for (size_t i = 0; i < mps.size(); ++i) { ORB_SLAM3::MapPoint* pMP = mps[i]; if (!pMP || pMP->isBad()) continue;
                if (kf->mvDepth.data()[i] > kf->mThDepth || kf->mvDepth.data()[i] < 0) continue;
                nMPs++; if ((int)i >= kf->NLeft && kf->NLeft != -1) nMPsR++;
                if (pMP->Observations() > 3) {
                    const int scaleLevel = (kf->NLeft == -1) ? kf->mvKeysUn[i].octave : ((int)i < kf->NLeft) ? kf->mvKeys[i].octave : kf->mvKeysRight.data()[i].octave;
                    const map<ORB_SLAM3::KeyFrame*, tuple<int,int>> observations = pMP->GetObservations();
                    int nObs = 0;
                    for (auto mit = observations.begin(); mit != observations.end(); mit++) { ORB_SLAM3::KeyFrame* pKFi = mit->first; if (pKFi == kf) continue;
                        int leftIndex = get<0>(mit->second), rightIndex = get<1>(mit->second); int scaleLeveli = -1;
                        if (pKFi->NLeft == -1) scaleLeveli = pKFi->mvKeysUn[leftIndex].octave;
                        else { if (leftIndex != -1) scaleLeveli = pKFi->mvKeys[leftIndex].octave;
                               if (rightIndex != -1) { int rl = pKFi->mvKeysRight[rightIndex - pKFi->NLeft].octave; scaleLeveli = (scaleLeveli == -1 || scaleLeveli > rl) ? rl : scaleLeveli; } }
                        if (scaleLeveli <= scaleLevel + 1) { nObs++; if (nObs > 3) break; } }
                    if (nObs > 3) { nRed++; if ((int)i >= kf->NLeft && kf->NLeft != -1) nRedR++; } } }
            fprintf(o, "CULL %lu nMPs %d nRed %d right nMPs %d nRed %d\n", kf->mnId, nMPs, nRed, nMPsR, nRedR);
        }
        if (kf->NLeft != -1) {   // what KeyFrameCulling reads past the ends (UB): mvDepth[i], mvKeysRight[i].octave for i >= NLeft
            int nmp = 0, z0 = 0, zin = 0, zbig = 0, zneg = 0, znan = 0, oct0 = 0, octok = 0, octbad = 0, insideR = 0;
            for (int i = kf->NLeft; i < (int)mps.size(); ++i) { if (!mps[i] || mps[i]->isBad()) continue; nmp++;
                float d = kf->mvDepth.data()[i];
                if (d != d) znan++; else if (d == 0) z0++; else if (d < 0) zneg++; else if (d > kf->mThDepth) zbig++; else zin++;
                if (i < (int)kf->mvKeysRight.size()) insideR++;
                int oc = kf->mvKeysRight.data()[i].octave; if (oc == 0) oct0++; else if (oc > 0 && oc < 8) octok++; else octbad++; }
            fprintf(o, "UB %lu NLeft %d N %d NRight %zu rightMPs %d depth: zero %d in %d big %d neg %d nan %d; octave: 0 %d 1..7 %d other %d; i<NRight %d\n",
                kf->mnId, kf->NLeft, kf->N, kf->mvKeysRight.size(), nmp, z0, zin, zbig, zneg, znan, oct0, octok, octbad, insideR);
        }
    }
    std::vector<ORB_SLAM3::MapPoint*> mps = cm->GetAllMapPoints();
    std::sort(mps.begin(), mps.end(), [](ORB_SLAM3::MapPoint* a, ORB_SLAM3::MapPoint* b) { return a->mnId < b->mnId; });
    for (auto* mp : mps) { Eigen::Vector3f p = mp->GetWorldPos();
        fprintf(o, "MP %lu bad %d obs %d %s %s %s\n", mp->mnId, (int)mp->isBad(), mp->Observations(), hexf(p(0)).c_str(), hexf(p(1)).c_str(), hexf(p(2)).c_str()); }
    ORB_SLAM3::Frame& f = SLAM.mpTracker->mCurrentFrame;
    fprintf(o, "CF %lu N %d", f.mnId, f.N);
    for (int i = 0; i < f.N; ++i) if (f.mvpMapPoints[i]) fprintf(o, " %d:%lu%s", i, f.mvpMapPoints[i]->mnId, f.mvbOutlier[i] ? "o" : "");
    { bool ok = true; for (size_t i = 1; i < kfs.size(); ++i) ok &= kfs[i-1] < kfs[i]; for (size_t i = 1; i < mps.size(); ++i) ok &= mps[i-1] < mps[i]; fprintf(o, "ADDRORDER %d\n", (int)ok); }
    fprintf(o, "\n"); fclose(o);
}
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
    if (dataset == "euroc" || dataset == "tumvi") {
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

    if (const char* e = getenv("OSS_DUMP_AT")) { std::stringstream ss(e); std::string t; while (std::getline(ss, t, ',')) dumpAt.insert(atoi(t.c_str())); }
    if (getenv("OSS_BUMP")) { gBumpSizes[0] = sizeof(ORB_SLAM3::KeyFrame); gBumpSizes[1] = sizeof(ORB_SLAM3::MapPoint); gBumpSizes[2] = sizeof(ORB_SLAM3::Map); fprintf(stderr, "bump sizes %zu %zu %zu\n", gBumpSizes[0], gBumpSizes[1], gBumpSizes[2]); }
    ORB_SLAM3::System SLAM(voc, yaml, sensor, false);
    ORB_SLAM3::LocalMapping* lm = SLAM.mpLocalMapper;
    ORB_SLAM3::LoopClosing* lc = SLAM.mpLoopCloser;
    FILE* fr = fopen((out + "/frames.txt").c_str(), "w");
    int kfAtLoc = -1, locKfAdded = 0;
    for (int ni = 0; ni < n; ++ni) {
        if (ni == locAt) { SLAM.ActivateLocalizationMode(); }
        if (ni == mapAt) { SLAM.DeactivateLocalizationMode(); }
        bool tv = dataset == "tumvi";   // ext_e2e scratch: as Examples/*/*_tum_vi.cc (IMREAD_GRAYSCALE, CLAHE 3 / 8x8)
        cv::Mat im = cv::imread(L[ni], tv ? cv::IMREAD_GRAYSCALE : cv::IMREAD_UNCHANGED), imR, dep;
        if (im.empty()) { fprintf(stderr, "Failed to load image at: %s\n", L[ni].c_str()); return 1; }
        if (stereo) imR = cv::imread(R[ni], tv ? cv::IMREAD_GRAYSCALE : cv::IMREAD_UNCHANGED);
        if (tv) { static cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(3.0, cv::Size(8, 8)); clahe->apply(im, im); if (stereo) clahe->apply(imR, imR); }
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
        fprintf(fr, "L %d %d %d %d %lu\n", ni, (int)lc->mbLoopDetected, lc->mnLoopNumCoincidences, lc->mnLoopNumNotFound, (unsigned long)lc->mLastLoopKFid);
        fprintf(fr, "%d %d %d %d %d %d %d %d", ni, (int)SLAM.mpTracker->mState, nKF, nMP, fdS, fdN, fdT, fdV);
        for (int r = 0; r < 3; ++r) for (int c = 0; c < 4; ++c) fprintf(fr, " %s", hexf(M(r, c)).c_str());
        fprintf(fr, "\n");
        if (dumpAt.count(ni)) dumpState(SLAM, ni, out);
    }
    fclose(fr);
    SLAM.Shutdown();
    for (int i = 0; i < 6000 && !(lm->isFinished() && lc->isFinished() && !lc->isRunningGBA()); ++i) usleep(5000);
    string fx = out + "/f_x.txt", kfx = out + "/kf_x.txt";
    if (dataset != "tumrgbd") { SLAM.SaveTrajectoryEuRoC(fx); SLAM.SaveKeyFrameTrajectoryEuRoC(kfx); }
    else { SLAM.SaveTrajectoryTUM(fx); SLAM.SaveKeyFrameTrajectoryTUM(kfx); }
    vector<ORB_SLAM3::Map*> maps = SLAM.mpAtlas->GetAllMaps();
    string kpm; int nm = 0;
    for (auto* m : maps) { if (m->KeyFramesInMap() == 0) continue; nm++; kpm += (kpm.empty() ? "" : ",") + to_string(m->KeyFramesInMap()); }
    printf("REFSTATS maps=%d kf_per_map=%s loc_kf_added=%d\n", nm, kpm.c_str(), locKfAdded);
    fflush(stdout);
    _exit(0);   // the C++ System has no destructor that stops its threads
}
