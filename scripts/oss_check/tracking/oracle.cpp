// scripts/oss_check/tracking/oracle.cpp  (phonevio, OrbSlamSwift verification, unit "tracking")
//
// C++ oracle of the tracking check. It drives the ORIGINAL ORB_SLAM3::Tracking of the C++ ORB-SLAM3 Mac
// library (~/.orbslam3-upstream/build/macos/liborbslam3.a) through ORB_SLAM3::System::TrackMonocular on
// a real recording in EuRoC layout, with the frames and IMU samples fed exactly as the C++ runner
// mono_inertial.cpp + orbslam3_track (api/orbslam3_c.cpp) feed them, and writes a dump of the
// tracker's state after every processed frame (format: see dumpFrame / dumpInit below).
//
//   tracking_oracle <vocabulary> <settings.yaml> <euroc folder> <mono|imu|mono+|imu+|mono-seq|imu-seq> <nframes|0=all> <dump.txt>
//
// "Inert mapper" mode. The C++ System starts LocalMapping and LoopClosing on their own threads;
// that makes a run non-deterministic. Here the System is built normally, its two threads are
// finished and joined at once, and FRESH LocalMapping / LoopClosing objects, wired as System
// wires them but with no thread, replace them. Tracking therefore sees an idle mapper whose
// keyframe queue only grows (keyframes are queued, never processed: no new map points, no IMU
// initialisation, no loop closing). The only part of the threads that still runs is
// ResetIfRequested of both objects (a small servant thread), because Tracking::ResetActiveMap /
// Reset block until the mapper and loop closer have reset; the Swift port runs that reset inside
// the request (PORTING.md section 2), so the two behave the same. The Swift check (main.swift)
// drives OrbSlamSwift's Tracking the same way (System.TrackMonocular without the
// LocalMapping.Run / LoopClosing.Run passes), so both runs are deterministic and are compared
// line by line, every float as its bit pattern. This exercises the monocular initialisation
// (MonocularInitialization, CreateInitialMapMonocular with its global BA), TrackReferenceKeyFrame,
// TrackWithMotionModel, TrackLocalMap (UpdateLocalMap, SearchLocalPoints, PoseOptimization),
// NeedNewKeyFrame, CreateNewKeyFrame, the IMU preintegration (PreintegrateIMU) and the
// lost / reset / re-initialisation cycle over a whole recording.
//
// The modes "mono+" / "imu+" add a few emulated effects of the mapper and loop closer, done the
// same way in main.swift, to reach the code paths an inert mapper never opens: after every
// successful initialisation the map's keyframes are added to the KeyFrameDatabase (as
// LoopClosing does), so that Relocalization finds candidates (SearchByBoW, MLPnPsolver,
// PoseOptimization, SearchByProjection with sFound); with the IMU ("imu+") the keyframes also get
// a zero velocity, the map is marked IMU-initialised and changed (IncreaseChangeIndex) and
// Tracking::UpdateFrameIMU(1, Bias(), mpLastKeyFrame) is called (as LocalMapping::InitializeIMU
// does), so the following frames run PredictStateIMU, TrackWithMotionModel's IMU branch, PoseInertialOptimizationLastFrame, the
// IMU branches of UpdateLocalKeyFrames / NeedNewKeyFrame / CreateNewKeyFrame / SearchLocalPoints
// and the IMU loss handling; and every 7th frame of an IMU-initialised map counts as a map change
// (Map::IncreaseChangeIndex, as the local BA does), so that mbMapUpdated opens PredictStateIMU's
// last-keyframe branch and PoseInertialOptimizationLastKeyFrame. (The emulated state is not
// physical, e.g. the map is not gravity-aligned; only the equality of the two runs matters.)
//
// The modes "mono-seq" / "imu-seq" instead run the full C++ pipeline in the port's sequential
// order (the real threads, waited for after every frame): see runSeq below.
//
// Container order. std::map / std::set of KeyFrame* / MapPoint* are ordered by address in the
// C++ and by mnId in the port (PORTING.md section 4). The oracle checks after every frame that the
// address order of all keyframes and map points of the current map equals their id order and
// prints "ADDRORDER ok" or the first violation into the dump (the Swift side always prints ok).
//
// phonevio, GPLv3 (it links ORB-SLAM3). ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos,
// Richard Elvira, Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of
// Zaragoza. Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <unistd.h>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <Eigen/Geometry>
#include <opencv2/core/core.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/features2d/features2d.hpp>
#include <opencv2/core/persistence.hpp>
#include <sophus/se3.hpp>
#include <sophus/sim3.hpp>
#include <boost/serialization/serialization.hpp>
#include <boost/serialization/vector.hpp>
#include <boost/serialization/map.hpp>
#include <boost/serialization/base_object.hpp>
#include <boost/serialization/array.hpp>
#include <boost/serialization/set.hpp>
#include <boost/serialization/list.hpp>
#include <boost/serialization/string.hpp>
#include <ImageIO/ImageIO.h>
#include <CoreGraphics/CoreGraphics.h>
#include "Thirdparty/g2o/g2o/types/types_six_dof_expmap.h"
#include "Thirdparty/g2o/g2o/types/types_seven_dof_expmap.h"
#include "Thirdparty/DBoW2/DBoW2/BowVector.h"
#include "Thirdparty/DBoW2/DBoW2/FeatureVector.h"
#include "SerializationUtils.h"
#include "Converter.h"
#include "GeometricTools.h"
#include "ORBVocabulary.h"
#include "ORBextractor.h"

// The protected / private members of Tracking, System, LocalMapping, LoopClosing are read directly.
#define private public
#define protected public
#include "ImuTypes.h"
#include "CameraModels/GeometricCamera.h"
#include "CameraModels/Pinhole.h"
#include "Frame.h"
#include "KeyFrame.h"
#include "MapPoint.h"
#include "Map.h"
#include "Atlas.h"
#include "LocalMapping.h"
#include "LoopClosing.h"
#include "Tracking.h"
#include "System.h"
#undef private
#undef protected

using namespace ORB_SLAM3;

// ---- allocation: zero-filled memory, and keyframes / map points in creation (= id) order ----
// 1. Every C++ `new` and every malloc starts as zeros (as mono_inertial's ZERO_NEW and fresh memory on Linux;
//    malloc too, because EIGEN_MAKE_ALIGNED_OPERATOR_NEW classes such as Tracking allocate with std::malloc):
//    Tracking::mnFramesToResetIMU is never assigned by newParameterLoader and is therefore 0, as
//    the port assumes (PORTING.md section 2).
// 2. KeyFrame and MapPoint have EIGEN_MAKE_ALIGNED_OPERATOR_NEW, i.e. they are allocated with
//    std::malloc(sizeof(T)). This program defines malloc / free / calloc / realloc itself (the
//    static ORB-SLAM3 library linked into it binds to them; the system's dylibs keep the system
//    allocator): blocks of exactly sizeof(KeyFrame) or sizeof(MapPoint) come from a bump
//    allocator that never reuses memory, so the address order of keyframes and map points is
//    their creation order, which is their mnId order (both constructors take nNextId++). Without
//    it the Mac allocator reuses freed slots: measured on iphone-lego1 (mono), the initial map's
//    MP 529 lies below MP 2, which changes e.g. the order in which GlobalBundleAdjustemnt adds
//    its vertices and edges. The port orders these containers by mnId (PORTING.md section 4).
//    Everything else goes to the system allocator (malloc_zone_* of the default zone; free
//    finds the owning zone).
#include <sys/mman.h>
#include <malloc/malloc.h>
#include <os/lock.h>
static char* gBumpBase = nullptr;
static size_t gBumpUsed = 0;
static const size_t kBumpSize = (size_t)16 << 30;  // 16 GiB of address space, touched lazily
static const size_t kBumpHeader = 64;              // keeps the block size, keeps 64-byte alignment
static const size_t gBumpSizes[2] = {sizeof(ORB_SLAM3::KeyFrame), sizeof(ORB_SLAM3::MapPoint)};
static os_unfair_lock gBumpLock = OS_UNFAIR_LOCK_INIT;
static bool isBump(const void* p) { return gBumpBase && (const char*)p >= gBumpBase && (const char*)p < gBumpBase + kBumpSize; }
static void* bumpAlloc(size_t n) {
    os_unfair_lock_lock(&gBumpLock);
    if (!gBumpBase) {
        gBumpBase = (char*)mmap(nullptr, kBumpSize, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANON, -1, 0);
        if (gBumpBase == (char*)MAP_FAILED) abort();
    }
    size_t a = (n + kBumpHeader + 63) & ~(size_t)63;
    if (gBumpUsed + a > kBumpSize) abort();
    char* p = gBumpBase + gBumpUsed;
    gBumpUsed += a;
    os_unfair_lock_unlock(&gBumpLock);
    *(size_t*)p = n;
    return p + kBumpHeader;  // mmap memory is zero
}
extern "C" {
void* malloc(size_t n) {
    if (n == gBumpSizes[0] || n == gBumpSizes[1]) return bumpAlloc(n);
    // zero-filled as well: classes with EIGEN_MAKE_ALIGNED_OPERATOR_NEW (Tracking, System, ...) are allocated with
    // std::malloc, not with the operator new below (found 4 Dec 2026: Tracking::mnFramesToResetIMU was heap garbage
    // in some runs, e.g. -783091208, and EuRoC MH_01 mono-inertial then took another branch at frame 3)
    return malloc_zone_calloc(malloc_default_zone(), 1, n);
}
void* calloc(size_t c, size_t n) {
    if (c == 1 && (n == gBumpSizes[0] || n == gBumpSizes[1])) return bumpAlloc(n);
    return malloc_zone_calloc(malloc_default_zone(), c, n);
}
void free(void* p) {
    if (!p || isBump(p)) return;  // bump blocks are never reused
    malloc_zone_t* z = malloc_zone_from_ptr(p);
    if (z) malloc_zone_free(z, p); else malloc_zone_free(malloc_default_zone(), p);
}
void* realloc(void* p, size_t n) {
    if (!p) return malloc(n);
    if (isBump(p)) {
        void* q = malloc(n);
        size_t old = *(size_t*)((char*)p - kBumpHeader);
        memcpy(q, p, old < n ? old : n);
        return q;
    }
    malloc_zone_t* z = malloc_zone_from_ptr(p);
    return malloc_zone_realloc(z ? z : malloc_default_zone(), p, n);
}
}
static void* zeroNew(std::size_t n) {
    void* p = calloc(1, n ? n : 1);
    if (!p) throw std::bad_alloc();
    return p;
}
void* operator new(std::size_t n) { return zeroNew(n); }
void* operator new[](std::size_t n) { return zeroNew(n); }
void operator delete(void* p) noexcept { free(p); }
void operator delete[](void* p) noexcept { free(p); }
void operator delete(void* p, std::size_t) noexcept { free(p); }
void operator delete[](void* p, std::size_t) noexcept { free(p); }

// ---- the PNG as 8-bit DeviceGray (mono_inertial.cpp readGray, NO_IMGCODECS branch) ----
static cv::Mat readGray(const std::string& path) {
    CFURLRef url = CFURLCreateFromFileSystemRepresentation(nullptr, (const UInt8*)path.c_str(), path.size(), false);
    CGImageSourceRef src = CGImageSourceCreateWithURL(url, nullptr);
    CFRelease(url);
    if (!src) return cv::Mat();
    CGImageRef img = CGImageSourceCreateImageAtIndex(src, 0, nullptr);
    CFRelease(src);
    if (!img) return cv::Mat();
    cv::Mat out((int)CGImageGetHeight(img), (int)CGImageGetWidth(img), CV_8UC1);
    CGColorSpaceRef gray = CGColorSpaceCreateDeviceGray();
    CGContextRef ctx = CGBitmapContextCreate(out.data, out.cols, out.rows, 8, out.step, gray, kCGImageAlphaNone);
    CGContextSetInterpolationQuality(ctx, kCGInterpolationNone);
    CGContextDrawImage(ctx, CGRectMake(0, 0, out.cols, out.rows), img);
    CGContextRelease(ctx); CGColorSpaceRelease(gray); CGImageRelease(img);
    return out;
}

// ---- dump helpers: floats / doubles as bit patterns ----
static FILE* gOut = nullptr;
static std::string F(float f) { uint32_t u; memcpy(&u, &f, 4); char b[12]; snprintf(b, sizeof b, "%08x", u); return b; }
static std::string D(double d) { uint64_t u; memcpy(&u, &d, 8); char b[20]; snprintf(b, sizeof b, "%016llx", (unsigned long long)u); return b; }
static std::string V3(const Eigen::Vector3f& v) { return F(v.x()) + "," + F(v.y()) + "," + F(v.z()); }
static std::string M3(const Eigen::Matrix3f& m) {
    std::string s;
    for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) { if (r || c) s += ","; s += F(m(r, c)); }
    return s;
}
static std::string SE3(const Sophus::SE3f& T) {
    const Eigen::Quaternionf& q = T.unit_quaternion();
    return F(q.x()) + "," + F(q.y()) + "," + F(q.z()) + "," + F(q.w()) + "|" + V3(T.translation());
}
static uint64_t fnv(uint64_t h, const void* p, size_t n) {
    const unsigned char* c = (const unsigned char*)p;
    for (size_t i = 0; i < n; i++) { h ^= c[i]; h *= 1099511628211ULL; }
    return h;
}
static std::string bias(const IMU::Bias& b) {
    return F(b.bax) + "," + F(b.bay) + "," + F(b.baz) + "," + F(b.bwx) + "," + F(b.bwy) + "," + F(b.bwz);
}
static std::string preint(IMU::Preintegrated* p) {
    if (!p) return "none";
    // A preintegration over the gap since a reset is undefined in the C++: PreintegrateIMU extrapolates the first
    // sample to mpPrevFrame->mTimeStamp, and after a reset mLastFrame is a default Frame whose mTimeStamp is never
    // initialised (Frame::Frame(); measured 0, so dT ~ 1.4e9 s on EuRoC). The rates extrapolated over that gap
    // overflow (NaN, or finite at the float limit depending on rounding), and Eigen's JacobiSVD in
    // IMU::NormalizeRotation returns InvalidInput with U, V unset. Only dT is compared (as ext/oracle.cpp).
    // Found on EuRoC MH_01 mono-inertial (--run-euroc), 4 Dec 2026; never reached on the recordings of code/runs.
    if (p->dT > 1e6f) return F(p->dT) + ";from-reset";
    return F(p->dT) + ";" + M3(p->dR) + ";" + V3(p->dV) + ";" + V3(p->dP) + ";" + bias(p->b);
}

// Address order == id order of the keyframes and map points of the current map?
static std::string addrOrder(Map* pMap) {
    std::vector<KeyFrame*> kfs = pMap->GetAllKeyFrames();   // set order = address order
    for (size_t i = 1; i < kfs.size(); i++)
        if (kfs[i - 1]->mnId > kfs[i]->mnId) return "KF " + std::to_string(kfs[i - 1]->mnId) + ">" + std::to_string(kfs[i]->mnId);
    std::vector<MapPoint*> mps = pMap->GetAllMapPoints();
    for (size_t i = 1; i < mps.size(); i++)
        if (mps[i - 1]->mnId > mps[i]->mnId) return "MP " + std::to_string(mps[i - 1]->mnId) + ">" + std::to_string(mps[i]->mnId);
    return "ok";
}
static int gAddrViolations = 0;

static void dumpInit(Tracking* tr, Atlas* atlas) {
    Map* pMap = atlas->GetCurrentMap();
    std::vector<KeyFrame*> kfs = pMap->GetAllKeyFrames();
    std::sort(kfs.begin(), kfs.end(), KeyFrame::lId);
    std::vector<MapPoint*> mps = pMap->GetAllMapPoints();
    std::sort(mps.begin(), mps.end(), [](MapPoint* a, MapPoint* b) { return a->mnId < b->mnId; });
    fprintf(gOut, "INIT frame=%lu kfs=%zu mps=%zu\n", tr->mCurrentFrame.mnId, kfs.size(), mps.size());
    for (KeyFrame* k : kfs)
        fprintf(gOut, " KF %lu frame=%lu pose=%s\n", k->mnId, k->mnFrameId, SE3(k->GetPose()).c_str());
    for (MapPoint* p : mps)
        fprintf(gOut, " PT %lu x=%s n=%s d=%s,%s obs=%d\n", p->mnId, V3(p->GetWorldPos()).c_str(), V3(p->GetNormal()).c_str(),
                F(p->GetMinDistanceInvariance()).c_str(), F(p->GetMaxDistanceInvariance()).c_str(), p->Observations());
}

static void dumpFrame(size_t k, Tracking* tr, Atlas* atlas, LocalMapping* lm, uint64_t imgHash, bool imu) {
    Frame& f = tr->mCurrentFrame;
    Map* pMap = atlas->GetCurrentMap();
    fprintf(gOut, "FRAME k=%zu id=%lu t=%s img=%016llx\n", k, f.mnId, D(f.mTimeStamp).c_str(), (unsigned long long)imgHash);
    fprintf(gOut, " S st=%d lps=%d ready=%d inl=%d vel=%d V=%s\n", (int)tr->mState, (int)tr->mLastProcessedState,
            (int)tr->mbReadyToInitializate, tr->mnMatchesInliers, (int)tr->mbVelocity, SE3(tr->mVelocity).c_str());
    fprintf(gOut, " P set=%d pose=%s N=%d\n", (int)f.isSet(), SE3(f.GetPose()).c_str(), f.N);
    // E13a: the pose Tracking handed to the map drawer (MapDrawer::SetCurrentCameraPose calls of Track and the
    // initialisations; System creates the drawer)
    fprintf(gOut, " DRW %s\n", SE3(tr->mpMapDrawer->mCameraPose).c_str());
    fprintf(gOut, " MAP maps=%zu kfs=%lu mps=%lu q=%d ref=%ld last=%ld lastKFid=%u nrel=%zu nlost=%zu first=%u init=%u reloc=%u\n",
            atlas->GetAllMaps().size(), pMap->KeyFramesInMap(), pMap->MapPointsInMap(), lm->KeyframesInQueue(),
            tr->mpReferenceKF ? (long)tr->mpReferenceKF->mnId : -1L, tr->mpLastKeyFrame ? (long)tr->mpLastKeyFrame->mnId : -1L,
            tr->mnLastKeyFrameId, tr->mlRelativeFramePoses.size(), tr->mlbLost.size(), tr->mnFirstFrameId, tr->mnInitialFrameId,
            tr->mnLastRelocFrameId);
    std::string s = " LKF";
    for (KeyFrame* p : tr->mvpLocalKeyFrames) s += " " + std::to_string(p->mnId);
    fprintf(gOut, "%s\n", s.c_str());
    uint64_t h = 1469598103934665603ULL;
    for (MapPoint* p : tr->mvpLocalMapPoints) { unsigned long id = p->mnId; h = fnv(h, &id, sizeof id); }
    fprintf(gOut, " LMP n=%zu h=%016llx\n", tr->mvpLocalMapPoints.size(), (unsigned long long)h);
    s = " MP";
    int n = 0;
    for (int i = 0; i < f.N && i < (int)f.mvpMapPoints.size(); i++) {
        MapPoint* p = f.mvpMapPoints[i];
        if (!p) continue;
        n++;
        s += " " + std::to_string(i) + ":" + std::to_string(p->mnId) + (f.mvbOutlier[i] ? "o" : "");
    }
    fprintf(gOut, " MPN %d\n%s\n", n, s.c_str());
    if (imu) {
        // The velocity only when the frame has one: Frame(..., pPrevF, ImuCalib) leaves mVw
        // uninitialised when pPrevF has no velocity, and `mCurrentFrame = Frame(...)` copies that
        // stack garbage (measured: a stale velocity of an earlier frame); the port has 0 there.
        fprintf(gOut, " IMU b=%s pb=%s hv=%d v=%s\n", bias(f.mImuBias).c_str(), bias(f.mPredBias).c_str(), (int)f.HasVelocity(),
                f.HasVelocity() ? V3(f.GetVelocity()).c_str() : "-");
        fprintf(gOut, " PF %s\n", preint(f.mpImuPreintegratedFrame).c_str());
        fprintf(gOut, " PK %s\n", preint(tr->mpImuPreintegratedFromLastKF).c_str());
        fprintf(gOut, " QI %zu\n", tr->mlQueueImuData.size());
    }
    std::string ao = addrOrder(pMap);
    if (ao != "ok") gAddrViolations++;
    fprintf(gOut, " ADDRORDER %s\n", ao.c_str());
}

// ---- "seq" modes: the real threads, made sequential by waiting ----
// mono-seq / imu-seq keep the System's own LocalMapping and LoopClosing threads (the full C++
// pipeline) but, after every TrackMonocular, wait until both are idle: the mapper's queue is
// empty and it accepts keyframes again (it sets mbAcceptKeyFrames back to true only at the end
// of a pass, after it has popped and processed the keyframe), it is not stopped, and the loop
// closer's queue is empty, it has processed the mapper's last keyframe (or its queue has been
// empty for 0.3 s: some paths `continue` without recording it) and no global BA runs. That is
// the sequential order of the port (PORTING.md section 2) on the original code. The mbBadImu
// latch of the port (LocalMapping.mbBadImuForTracking) is reproduced: the mapper's
// "Not enough motion for initializing" message is caught on std::cout, and after the wait
// mbBadImu is set again so that Track sees it, as the port's Tracking does. Results are not
// expected to be bit-identical to the port (PORTING.md section 8: the local BA's Schur products,
// LAPACK in the inertial edges); the check reports where the two first differ.
struct SeqWatch : std::streambuf {
    std::streambuf* out = std::cout.rdbuf();
    std::mutex m;
    std::string tail;
    std::atomic<bool> badImu{false};
    int overflow(int c) override {
        std::lock_guard<std::mutex> lock(m);
        if (c != EOF) {
            tail.push_back((char)c);
            if (tail.size() > 64) tail.erase(0, tail.size() - 64);
            if (tail.find("Not enough motion for initializing") != std::string::npos) { badImu = true; tail.clear(); }
        }
        return out->sputc((char)c);
    }
    int sync() override { return out->pubsync(); }
};
static SeqWatch gWatch;

static void waitIdle(System* sys) {
    LocalMapping* lm = sys->mpLocalMapper;
    LoopClosing* lc = sys->mpLoopCloser;
    int stableRounds = 0;
    auto emptySince = std::chrono::steady_clock::now();
    bool lcWasEmpty = false;
    while (stableRounds < 3) {
        usleep(1000);
        bool lmIdle;
        {
            std::unique_lock<std::mutex> lock(lm->mMutexNewKFs);
            lmIdle = lm->mlNewKeyFrames.empty();
        }
        lmIdle = lmIdle && lm->AcceptKeyFrames() && !lm->isStopped() && !lm->stopRequested();
        bool lcEmpty;
        {
            std::unique_lock<std::mutex> lock(lc->mMutexLoopQueue);
            lcEmpty = lc->mlpLoopKeyFrameQueue.empty();
        }
        auto now = std::chrono::steady_clock::now();
        if (lcEmpty && !lcWasEmpty) emptySince = now;
        lcWasEmpty = lcEmpty;
        bool lcDone = lcEmpty && (lc->mpLastCurrentKF == lm->mpCurrentKeyFrame ||
                                  std::chrono::duration<double>(now - emptySince).count() > 0.3);
        bool idle = lmIdle && lcDone && !lc->isRunningGBA();
        stableRounds = idle ? stableRounds + 1 : 0;
    }
}

static int runSeq(System* sys, const std::vector<long long>& stamps, const std::vector<std::vector<double>>& imu,
                  const std::string& root, bool mono, long nframes) {
    Tracking* tr = sys->mpTracker;
    Atlas* atlas = sys->mpAtlas;
    size_t next = 0;
    while (next < imu.size() && imu[next][0] <= stamps[0] * 1e-9) ++next;
    if (next > 0) --next;
    std::vector<IMU::Point> held;
    bool started = false;
    size_t total = stamps.size();
    if (nframes > 0 && (size_t)nframes < total) total = (size_t)nframes;
    for (size_t k = 0; k < total; ++k) {
        cv::Mat im = readGray(root + "/mav0/cam0/data/" + std::to_string(stamps[k]) + ".png");
        if (im.empty()) { fprintf(stderr, "cannot read image %lld\n", stamps[k]); return 1; }
        uint64_t imgHash = 1469598103934665603ULL;
        for (int r = 0; r < im.rows; r++) imgHash = fnv(imgHash, im.ptr(r), im.cols);
        double t = stamps[k] * 1e-9;
        std::vector<IMU::Point> samples;
        if (k > 0) {
            while (next < imu.size() && imu[next][0] <= t) {
                const std::vector<double>& s = imu[next];
                if (!mono) samples.emplace_back(float(s[1]), float(s[2]), float(s[3]), float(s[4]), float(s[5]), float(s[6]), s[0]);
                ++next;
            }
        }
        if (!mono) {
            held.insert(held.end(), samples.begin(), samples.end());
            if (started && held.size() < 2) { fprintf(gOut, "SKIP k=%zu\n", k); continue; }
            samples.swap(held);
            held.clear();
            started = true;
        }
        cv::Mat image = im.clone();
        sys->TrackMonocular(image, t, samples);
        waitIdle(sys);
        if (gWatch.badImu.exchange(false)) {
            sys->mpLocalMapper->mbBadImu = true;  // the port's latch (see above)
            fprintf(gOut, "SEQ bad-imu latched\n");
        }
        bool initNow = tr->mLastProcessedState == Tracking::NOT_INITIALIZED && tr->mState == Tracking::OK;
        if (initNow) dumpInit(tr, atlas);
        dumpFrame(k, tr, atlas, sys->mpLocalMapper, imgHash, !mono);
        fflush(gOut);
    }
    fprintf(gOut, "END addr_violations=%d\n", gAddrViolations);
    fclose(gOut);
    fprintf(stderr, "oracle (seq): %zu frames, address-order violations %d\n", total, gAddrViolations);
    _exit(0);
}

int main(int argc, char** argv) {
    if (argc < 7) {
        fprintf(stderr, "usage: tracking_oracle <vocabulary> <settings.yaml> <euroc folder> <mono|imu> <nframes|0> <dump.txt>\n");
        return 1;
    }
    std::string root = argv[3];
    const std::string mode = argv[4];
    bool mono = mode == "mono" || mode == "mono+" || mode == "mono-seq";
    bool plus = mode == "mono+" || mode == "imu+";
    bool seq = mode == "mono-seq" || mode == "imu-seq";
    long nframes = atol(argv[5]);
    gOut = fopen(argv[6], "w");
    if (!gOut) { fprintf(stderr, "cannot write %s\n", argv[6]); return 1; }

    // Frames and IMU samples as mono_inertial.cpp reads them.
    std::vector<long long> stamps;
    { std::ifstream f(root + "/timestamps.txt"); long long t; while (f >> t) stamps.push_back(t); }
    std::vector<std::vector<double>> imu;  // t ax ay az gx gy gz
    {
        std::ifstream f(root + "/mav0/imu0/data.csv");
        std::string line;
        while (std::getline(f, line)) {
            if (line.empty() || line[0] == '#') continue;
            std::replace(line.begin(), line.end(), ',', ' ');
            std::stringstream ss(line);
            double t, gx, gy, gz, ax, ay, az;
            ss >> t >> gx >> gy >> gz >> ax >> ay >> az;
            imu.push_back({t * 1e-9, ax, ay, az, gx, gy, gz});
        }
    }
    if (stamps.empty() || imu.empty()) { fprintf(stderr, "no frames or no IMU in %s\n", root.c_str()); return 1; }

    if (seq) std::cout.rdbuf(&gWatch);  // the mapper's "Not enough motion" message (see SeqWatch)
    System* sys = new System(argv[1], argv[2], mono ? System::MONOCULAR : System::IMU_MONOCULAR, false);
    if (seq) return runSeq(sys, stamps, imu, root, mono, nframes);

    // Stop the mapper and loop-closer threads and put fresh, thread-less objects in their place.
    sys->mpLocalMapper->RequestFinish();
    sys->mpLoopCloser->RequestFinish();
    sys->mptLocalMapping->join();
    sys->mptLoopClosing->join();
    const System::eSensor sensor = sys->mSensor;
    LocalMapping* lm = new LocalMapping(sys, sys->mpAtlas, sensor == System::MONOCULAR || sensor == System::IMU_MONOCULAR,
                                        sensor == System::IMU_MONOCULAR || sensor == System::IMU_STEREO || sensor == System::IMU_RGBD, "");
    lm->mThFarPoints = sys->settings_->thFarPoints();
    lm->mbFarPoints = lm->mThFarPoints != 0;
    LoopClosing* lc = new LoopClosing(sys->mpAtlas, sys->mpKeyFrameDatabase, sys->mpVocabulary, sensor != System::MONOCULAR,
                                      sys->mpLoopCloser->mbActiveLC);
    sys->mpLocalMapper = lm;
    sys->mpLoopCloser = lc;
    sys->mpTracker->SetLocalMapper(lm);
    sys->mpTracker->SetLoopClosing(lc);
    lm->SetTracker(sys->mpTracker);
    lm->SetLoopCloser(lc);
    lc->SetTracker(sys->mpTracker);
    lc->SetLocalMapper(lm);
    // The servant: only the reset part of the two threads (see the header).
    std::atomic<bool> stopServant(false);
    std::thread servant([&] {
        while (!stopServant) { lm->ResetIfRequested(); lc->ResetIfRequested(); usleep(200); }
    });

    Tracking* tr = sys->mpTracker;
    Atlas* atlas = sys->mpAtlas;
    fprintf(stderr, "oracle: mnFramesToResetIMU = %d (zero-filled new)\n", tr->mnFramesToResetIMU);

    size_t next = 0;
    while (next < imu.size() && imu[next][0] <= stamps[0] * 1e-9) ++next;
    if (next > 0) --next;
    std::vector<IMU::Point> held;  // orbslam3_track's hold-back
    bool started = false;
    size_t total = stamps.size();
    if (nframes > 0 && (size_t)nframes < total) total = (size_t)nframes;
    for (size_t k = 0; k < total; ++k) {
        cv::Mat im = readGray(root + "/mav0/cam0/data/" + std::to_string(stamps[k]) + ".png");
        if (im.empty()) { fprintf(stderr, "cannot read image %lld\n", stamps[k]); return 1; }
        uint64_t imgHash = 1469598103934665603ULL;
        for (int r = 0; r < im.rows; r++) imgHash = fnv(imgHash, im.ptr(r), im.cols);
        double t = stamps[k] * 1e-9;
        std::vector<IMU::Point> samples;
        if (k > 0) {
            while (next < imu.size() && imu[next][0] <= t) {
                const std::vector<double>& s = imu[next];
                if (!mono) samples.emplace_back(float(s[1]), float(s[2]), float(s[3]), float(s[4]), float(s[5]), float(s[6]), s[0]);
                ++next;
            }
        }
        if (!mono) {
            held.insert(held.end(), samples.begin(), samples.end());
            if (started && held.size() < 2) { fprintf(gOut, "SKIP k=%zu\n", k); continue; }
            samples.swap(held);
            held.clear();
            started = true;
        }
        cv::Mat image = im.clone();
        sys->TrackMonocular(image, t, samples);
        bool initNow = tr->mLastProcessedState == Tracking::NOT_INITIALIZED && tr->mState == Tracking::OK;
        if (initNow) dumpInit(tr, atlas);
        dumpFrame(k, tr, atlas, lm, imgHash, !mono);
        fflush(gOut);  // per frame: the check judges a stalled run by its last complete frame
        if (plus) {
            // Emulated mapper / loop-closer effects (identical in main.swift), see the header.
            Map* pMap = atlas->GetCurrentMap();
            if (initNow) {
                std::vector<KeyFrame*> kfs = pMap->GetAllKeyFrames();
                std::sort(kfs.begin(), kfs.end(), KeyFrame::lId);
                for (KeyFrame* pKF : kfs) sys->mpKeyFrameDatabase->add(pKF);
                if (!mono) {
                    for (KeyFrame* pKF : kfs) pKF->SetVelocity(Eigen::Vector3f::Zero());
                    pMap->SetImuInitialized();
                    pMap->IncreaseChangeIndex();
                    tr->UpdateFrameIMU(1.0f, IMU::Bias(), tr->mpLastKeyFrame);
                    fprintf(gOut, "EMU imu-initialised\n");
                }
            }
            if (!mono && pMap->isImuInitialized() && k % 7 == 0) {
                pMap->IncreaseChangeIndex();
                fprintf(gOut, "EMU map-changed\n");
            }
        }
        fflush(gOut);
    }
    fprintf(gOut, "END addr_violations=%d\n", gAddrViolations);
    fclose(gOut);
    stopServant = true;
    servant.join();
    fprintf(stderr, "oracle: %zu frames, address-order violations %d\n", total, gAddrViolations);
    _exit(0);  // skip the destructors of the half-torn-down System
}
