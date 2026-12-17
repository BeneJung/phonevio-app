// scripts/oss_check/tracking/ext/oracle.cpp  (phonevio, OrbSlamSwift verification, unit "tracking",
// extensions: stereo, stereo-inertial, two-camera fisheye, RGB-D, RGB-D-inertial, localisation only)
//
// C++ oracle of the extension part of the tracking check. It drives the ORIGINAL ORB_SLAM3::Tracking of
// the C++ ORB-SLAM3 Mac library (~/.orbslam3-upstream/build/macos/liborbslam3.a) through ORB_SLAM3::System::TrackStereo
// / TrackRGBD (the original System: rectification with Settings' maps, mode and reset checks, GrabImuData)
// on real datasets, and writes a dump of the tracker's state after every frame (dumpFrame below). The
// Swift check (ext/main.swift) writes the same dump from OrbSlamSwift; both are compared line by line,
// every float / double as its bit pattern.
//
//   tracking_ext_oracle plan <euroc|tumvi|tumrgbd> <dataset> <timestamps|associations> <imu file|euroc|-> <nframes> <plan.txt>
//       writes the frame list as the reference programs (Examples/Stereo*/stereo*_euroc.cc,
//       stereo*_tum_vi.cc, RGB-D/rgbd_tum.cc) read it: timestamps (t/1e9 for EuRoC / TUM-VI, the
//       association file's seconds for TUM RGB-D), image paths, and the IMU samples handed to each frame
//       (first_imu logic of stereo_inertial_euroc.cc; cv::Point3f -> float). TUM RGB-D has no gyroscope:
//       with an IMU file (its accelerometer.txt) the samples get a zero angular velocity (a synthetic
//       RGB-D-inertial input: not physical, only equality counts). The Swift side reads the same plan, so
//       both get identical inputs.
//   tracking_ext_oracle run <vocabulary> <settings.yaml> <stereo|imu_stereo|rgbd|imu_rgbd> <plan.txt>
//                           <inert|plus|loc> <locFrame> <dump.txt> [sysfeed]
//
// Images: 8-bit PNGs through ImageIO as DeviceGray (as tracking/oracle.cpp; colour TUM RGB-D images are
// converted to grey by CoreGraphics, the same function on both sides: the colour conversion of
// GrabImageRGBD is the runner's / app's in the port), 16-bit depth PNGs through ImageIO as raw samples.
// Both are checked against cv::imread(IMREAD_UNCHANGED) for every frame (grey 1-channel files and depth),
// the oracle stops if they differ. TUM-VI images are fed without the CLAHE of the example programs
// (preprocessing of the runner, not of Tracking).
//
// Modes (all deterministic: the mapper and loop closer are inert, as in tracking/oracle.cpp: the System's
// threads are finished and thread-less objects replace them; only ResetIfRequested runs on a servant):
//   inert  Tracking alone: StereoInitialization, TrackReferenceKeyFrame / TrackWithMotionModel /
//          TrackLocalMap with stereo / depth points, NeedNewKeyFrame with close points, CreateNewKeyFrame
//          with the map points from depth (all of them are made by Tracking itself), the IMU paths of
//          IMU_STEREO / IMU_RGBD, lost / reset. Keyframes are queued, never processed (not in the map).
//   plus   inert + emulated mapper effects, done identically in ext/main.swift: after every frame the
//          mapper's queue is emptied with the ORIGINAL LocalMapping::ProcessNewKeyFrame (BoW, observations,
//          UpdateConnections, Atlas::AddKeyFrame) and every processed keyframe is added to the
//          KeyFrameDatabase (Relocalization finds candidates); with an IMU, on the first frame tracked OK
//          after the initialisation the keyframes get a zero velocity, the map is marked IMU-initialised and changed and
//          UpdateFrameIMU(1, Bias(), last KF) is called; every 7th frame of an IMU-initialised map is a map
//          change (as tracking/oracle.cpp's imu+).
//   loc    plus, and from frame <locFrame> on localisation-only mode, as System::TrackStereo / TrackRGBD
//          switch it (LocalMapping::RequestStop, the mapper stops: Stop(), Tracking::InformOnlyTracking(true)):
//          mbOnlyTracking branches of Track, the VO points of UpdateLastFrame, mbVO, Relocalization.
//
// The C++ stereo Frame constructor reads the uninitialised member mb (ComputeStereoMatches before
// mb = mbf/fx, see scripts/oss_check/frame); the port passes mbf/K(0,0). Stereo frames are therefore fed
// by feedStereo (a literal copy of System::TrackStereo that primes the stack with mbf/K(0,0) before
// GrabImageStereo, see there); "sysfeed" calls System::TrackStereo instead and shows the effect of the
// uninitialised read (measured: EuRoC MH_01 frame 4, right after a reset, one stereo match more; TUM-VI:
// the fisheye constructor leaves mbIsSet uninitialised, 0xd7 = true on lost frames).
// Other undefined C++ values are not compared (both sides print the same placeholder): the fields of a
// default-constructed mCurrentFrame after CreateMapInAtlas / a reset (state NO_IMAGES_YET), and a
// preintegration over the gap since a reset (dT > 1e6 s; see preint()).
//
// phonevio, GPLv3 (it links ORB-SLAM3). ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira,
// Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C)
// 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós.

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


#include <opencv2/imgcodecs.hpp>

// ---- 16-bit depth PNG through ImageIO: the raw samples ----
static cv::Mat readDepth16(const std::string& path) {
    CFURLRef url = CFURLCreateFromFileSystemRepresentation(nullptr, (const UInt8*)path.c_str(), path.size(), false);
    CGImageSourceRef src = CGImageSourceCreateWithURL(url, nullptr);
    CFRelease(url);
    if (!src) return cv::Mat();
    CGImageRef img = CGImageSourceCreateImageAtIndex(src, 0, nullptr);
    CFRelease(src);
    if (!img) return cv::Mat();
    size_t w = CGImageGetWidth(img), h = CGImageGetHeight(img), bpr = CGImageGetBytesPerRow(img);
    if (CGImageGetBitsPerComponent(img) != 16 || CGImageGetBitsPerPixel(img) != 16) { CGImageRelease(img); return cv::Mat(); }
    bool little = (CGImageGetBitmapInfo(img) & kCGBitmapByteOrderMask) == kCGBitmapByteOrder16Little;
    CFDataRef data = CGDataProviderCopyData(CGImageGetDataProvider(img));
    const UInt8* p = CFDataGetBytePtr(data);
    cv::Mat out((int)h, (int)w, CV_16U);
    for (size_t r = 0; r < h; r++)
        for (size_t c = 0; c < w; c++) {
            const UInt8* q = p + r * bpr + 2 * c;
            out.at<uint16_t>((int)r, (int)c) = little ? (uint16_t)(q[0] | (q[1] << 8)) : (uint16_t)((q[0] << 8) | q[1]);
        }
    CFRelease(data);
    CGImageRelease(img);
    return out;
}

// ---- dump helpers: floats / doubles as bit patterns ----
static FILE* gOut = nullptr;
static std::string F(float f) { uint32_t u; memcpy(&u, &f, 4); char b[12]; snprintf(b, sizeof b, "%08x", u); return b; }
static std::string D(double d) { uint64_t u; memcpy(&u, &d, 8); char b[20]; snprintf(b, sizeof b, "%016llx", (unsigned long long)u); return b; }
static std::string H(uint64_t h) { char b[20]; snprintf(b, sizeof b, "%016llx", (unsigned long long)h); return b; }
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
static const uint64_t kFnv0 = 1469598103934665603ULL;
static uint64_t fnv(uint64_t h, const void* p, size_t n) {
    const unsigned char* c = (const unsigned char*)p;
    for (size_t i = 0; i < n; i++) { h ^= c[i]; h *= 1099511628211ULL; }
    return h;
}
static uint64_t fnvU(uint64_t h, uint64_t v) { return fnv(h, &v, 8); }
static uint64_t fnvF(uint64_t h, float f) { return fnv(h, &f, 4); }
static uint64_t fnvV3(uint64_t h, const Eigen::Vector3f& v) { h = fnvF(h, v.x()); h = fnvF(h, v.y()); return fnvF(h, v.z()); }
static uint64_t imgHash(const cv::Mat& im) {
    uint64_t h = kFnv0;
    for (int r = 0; r < im.rows; r++) h = fnv(h, im.ptr(r), im.cols * im.elemSize());
    return h;
}
static std::string bias(const IMU::Bias& b) {
    return F(b.bax) + "," + F(b.bay) + "," + F(b.baz) + "," + F(b.bwx) + "," + F(b.bwy) + "," + F(b.bwz);
}
static std::string preint(IMU::Preintegrated* p) {
    if (!p) return "none";
    // A preintegration over the gap since a reset (mLastFrame = Frame(): time stamp 0, i.e. dT ~ 1.4e9 s) is
    // undefined in the C++: the extrapolated rates overflow, ExpSO3 gives NaN, and Eigen's JacobiSVD (in
    // IMU::NormalizeRotation) returns with InvalidInput and leaves U, V unset (stack contents: measured zeros
    // in one program, NaN in another); the port returns identity there. Only dT is compared.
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

static std::vector<KeyFrame*> sortedKFs(Map* pMap) {
    std::vector<KeyFrame*> kfs = pMap->GetAllKeyFrames();
    std::sort(kfs.begin(), kfs.end(), KeyFrame::lId);
    return kfs;
}
static std::vector<MapPoint*> sortedMPs(Map* pMap) {
    std::vector<MapPoint*> mps = pMap->GetAllMapPoints();
    std::sort(mps.begin(), mps.end(), [](MapPoint* a, MapPoint* b) { return a->mnId < b->mnId; });
    return mps;
}

static void dumpInit(Tracking* tr, Atlas* atlas) {
    Map* pMap = atlas->GetCurrentMap();
    std::vector<KeyFrame*> kfs = sortedKFs(pMap);
    std::vector<MapPoint*> mps = sortedMPs(pMap);
    fprintf(gOut, "INIT frame=%lu kfs=%zu mps=%zu\n", tr->mCurrentFrame.mnId, kfs.size(), mps.size());
    for (KeyFrame* k : kfs)
        fprintf(gOut, " KF %lu frame=%lu pose=%s\n", k->mnId, k->mnFrameId, SE3(k->GetPose()).c_str());
    for (MapPoint* p : mps)
        fprintf(gOut, " PT %lu x=%s n=%s d=%s,%s obs=%d\n", p->mnId, V3(p->GetWorldPos()).c_str(), V3(p->GetNormal()).c_str(),
                F(p->GetMinDistanceInvariance()).c_str(), F(p->GetMaxDistanceInvariance()).c_str(), p->Observations());
}

static void dumpFrame(size_t k, Tracking* tr, Atlas* atlas, LocalMapping* lm, const std::string& imgs, bool imu) {
    Frame& f = tr->mCurrentFrame;
    Map* pMap = atlas->GetCurrentMap();
    if (tr->mState == Tracking::NO_IMAGES_YET) {
        // CreateMapInAtlas / a reset left mCurrentFrame = Frame(): its id, time stamp, N, Nleft, pose are
        // uninitialised in the C++ (default constructor); only the tracker and the map are dumped.
        fprintf(gOut, "FRAME k=%zu default-frame img=%s\n S st=%d lps=%d\n", k, imgs.c_str(), (int)tr->mState, (int)tr->mLastProcessedState);
        fprintf(gOut, " MAP maps=%zu kfs=%lu mps=%lu q=%d lastKFid=%u nrel=%zu nkf=%lu nmp=%lu\n", atlas->GetAllMaps().size(),
                pMap->KeyFramesInMap(), pMap->MapPointsInMap(), lm->KeyframesInQueue(), tr->mnLastKeyFrameId,
                tr->mlRelativeFramePoses.size(), KeyFrame::nNextId, MapPoint::nNextId);
        return;
    }
    fprintf(gOut, "FRAME k=%zu id=%lu t=%s img=%s\n", k, f.mnId, D(f.mTimeStamp).c_str(), imgs.c_str());
    fprintf(gOut, " S st=%d lps=%d ready=%d inl=%d vel=%d V=%s vo=%d only=%d\n", (int)tr->mState, (int)tr->mLastProcessedState,
            (int)tr->mbReadyToInitializate, tr->mnMatchesInliers, (int)tr->mbVelocity, SE3(tr->mVelocity).c_str(),
            (int)tr->mbVO, (int)tr->mbOnlyTracking);
    fprintf(gOut, " P set=%d pose=%s N=%d Nleft=%d\n", (int)f.isSet(), SE3(f.GetPose()).c_str(), f.N, f.Nleft);
    // E13a: the pose Tracking handed to the map drawer (SetCurrentCameraPose calls of Track / the initialisations)
    fprintf(gOut, " DRW %s\n", SE3(tr->mpMapDrawer->mCameraPose).c_str());
    {
        uint64_t hd = kFnv0, hu = kFnv0;
        int nd = 0;
        for (float z : f.mvDepth) { hd = fnvF(hd, z); if (z > 0) nd++; }
        for (float u : f.mvuRight) hu = fnvF(hu, u);
        uint64_t hl = kFnv0;
        for (int v : f.mvLeftToRightMatch) hl = fnvU(hl, (uint64_t)(int64_t)v);
        fprintf(gOut, " ST sd=%zu su=%zu nd=%d hd=%s hu=%s l2r=%zu hl=%s\n", f.mvDepth.size(), f.mvuRight.size(), nd, H(hd).c_str(),
                H(hu).c_str(), f.mvLeftToRightMatch.size(), H(hl).c_str());
    }
    fprintf(gOut, " MAP maps=%zu kfs=%lu mps=%lu q=%d ref=%ld last=%ld lastKFid=%u nrel=%zu nlost=%zu first=%u init=%u reloc=%u nkf=%lu nmp=%lu\n",
            atlas->GetAllMaps().size(), pMap->KeyFramesInMap(), pMap->MapPointsInMap(), lm->KeyframesInQueue(),
            tr->mpReferenceKF ? (long)tr->mpReferenceKF->mnId : -1L, tr->mpLastKeyFrame ? (long)tr->mpLastKeyFrame->mnId : -1L,
            tr->mnLastKeyFrameId, tr->mlRelativeFramePoses.size(), tr->mlbLost.size(), tr->mnFirstFrameId, tr->mnInitialFrameId,
            tr->mnLastRelocFrameId, KeyFrame::nNextId, MapPoint::nNextId);
    std::string s = " LKF";
    for (KeyFrame* p : tr->mvpLocalKeyFrames) s += " " + std::to_string(p->mnId);
    fprintf(gOut, "%s\n", s.c_str());
    uint64_t h = kFnv0;
    for (MapPoint* p : tr->mvpLocalMapPoints) h = fnvU(h, p->mnId);
    fprintf(gOut, " LMP n=%zu h=%s\n", tr->mvpLocalMapPoints.size(), H(h).c_str());
    s = " MP";
    int n = 0;
    uint64_t hx = kFnv0;
    for (int i = 0; i < f.N && i < (int)f.mvpMapPoints.size(); i++) {
        MapPoint* p = f.mvpMapPoints[i];
        if (!p) continue;
        n++;
        s += " " + std::to_string(i) + ":" + std::to_string(p->mnId) + (f.mvbOutlier[i] ? "o" : "");
        hx = fnvU(hx, (uint64_t)i); hx = fnvU(hx, p->mnId); hx = fnvV3(hx, p->GetWorldPos());
    }
    fprintf(gOut, " MPN %d\n%s\n MPX %s\n", n, s.c_str(), H(hx).c_str());
    if (imu) {
        // The velocity only when the frame has one (tracking/oracle.cpp: the C++ leaves mVw uninitialised).
        fprintf(gOut, " IMU b=%s pb=%s hv=%d v=%s\n", bias(f.mImuBias).c_str(), bias(f.mPredBias).c_str(), (int)f.HasVelocity(),
                f.HasVelocity() ? V3(f.GetVelocity()).c_str() : "-");
        fprintf(gOut, " PF %s\n", preint(f.mpImuPreintegratedFrame).c_str());
        fprintf(gOut, " PK %s\n", preint(tr->mpImuPreintegratedFromLastKF).c_str());
        fprintf(gOut, " QI %zu\n", tr->mlQueueImuData.size());
    }
    // The whole current map: keyframes (id, pose, number of map points) and map points (id, position,
    // normal, distance bounds, observations, bad).
    {
        std::vector<KeyFrame*> kfs = sortedKFs(pMap);
        uint64_t hk = kFnv0;
        for (KeyFrame* p : kfs) {
            hk = fnvU(hk, p->mnId);
            Sophus::SE3f T = p->GetPose();
            hk = fnvV3(hk, T.translation());
            const Eigen::Quaternionf& q = T.unit_quaternion();
            hk = fnvF(hk, q.x()); hk = fnvF(hk, q.y()); hk = fnvF(hk, q.z()); hk = fnvF(hk, q.w());
            hk = fnvU(hk, (uint64_t)p->GetMapPoints().size());
        }
        std::vector<MapPoint*> mps = sortedMPs(pMap);
        uint64_t hm = kFnv0;
        for (MapPoint* p : mps) {
            hm = fnvU(hm, p->mnId);
            hm = fnvV3(hm, p->GetWorldPos());
            hm = fnvV3(hm, p->GetNormal());
            hm = fnvF(hm, p->GetMinDistanceInvariance());
            hm = fnvF(hm, p->GetMaxDistanceInvariance());
            hm = fnvU(hm, (uint64_t)p->Observations());
            hm = fnvU(hm, (uint64_t)p->isBad());
        }
        fprintf(gOut, " ALL kfs=%zu hk=%s mps=%zu hm=%s\n", kfs.size(), H(hk).c_str(), mps.size(), H(hm).c_str());
    }
    std::string ao = addrOrder(pMap);
    if (ao != "ok") gAddrViolations++;
    fprintf(gOut, " ADDRORDER %s\n", ao.c_str());
}

// ---- the plan: the frame list as the reference programs read it ----
struct PlanFrame { double t; std::string a, b; std::vector<IMU::Point> imu; };

static bool readCsvImu(const std::string& path, std::vector<double>& ts, std::vector<cv::Point3f>& acc, std::vector<cv::Point3f>& gyr) {
    // LoadIMU of stereo_inertial_euroc.cc / stereo_inertial_tum_vi.cc
    std::ifstream fImu(path.c_str());
    if (!fImu) return false;
    while (!fImu.eof()) {
        std::string s;
        getline(fImu, s);
        if (s[0] == '#') continue;
        if (!s.empty()) {
            std::string item;
            size_t pos = 0;
            double data[7];
            int count = 0;
            while ((pos = s.find(',')) != std::string::npos) {
                item = s.substr(0, pos);
                data[count++] = stod(item);
                s.erase(0, pos + 1);
            }
            item = s.substr(0, pos);
            data[6] = stod(item);
            ts.push_back(data[0] / 1e9);
            acc.push_back(cv::Point3f(data[4], data[5], data[6]));
            gyr.push_back(cv::Point3f(data[1], data[2], data[3]));
        }
    }
    return true;
}

static bool readTumAccel(const std::string& path, std::vector<double>& ts, std::vector<cv::Point3f>& acc, std::vector<cv::Point3f>& gyr) {
    // TUM RGB-D accelerometer.txt: "t ax ay az"; no gyroscope (zero)
    std::ifstream f(path.c_str());
    if (!f) return false;
    std::string s;
    while (getline(f, s)) {
        if (s.empty() || s[0] == '#') continue;
        std::stringstream ss(s);
        double t, ax, ay, az;
        ss >> t >> ax >> ay >> az;
        ts.push_back(t);
        acc.push_back(cv::Point3f(ax, ay, az));
        gyr.push_back(cv::Point3f(0, 0, 0));
    }
    return true;
}

static int makePlan(int argc, char** argv) {
    if (argc < 8) { fprintf(stderr, "usage: plan <euroc|tumvi|tumrgbd> <dataset> <timestamps|associations> <imu|euroc|-> <nframes> <plan.txt>\n"); return 1; }
    std::string kind = argv[2], ds = argv[3], times = argv[4], imuArg = argv[5];
    long nframes = atol(argv[6]);
    std::vector<PlanFrame> frames;
    if (kind == "euroc" || kind == "tumvi") {
        // LoadImages (stereo_euroc.cc) / LoadImagesTUMVI (stereo_tum_vi.cc)
        std::ifstream fTimes(times.c_str());
        if (!fTimes) { fprintf(stderr, "cannot read %s\n", times.c_str()); return 1; }
        while (!fTimes.eof()) {
            std::string s;
            getline(fTimes, s);
            if (!s.empty()) {
                if (s[0] == '#') continue;
                std::stringstream ss;
                ss << s;
                PlanFrame pf;
                pf.a = ds + "/mav0/cam0/data/" + ss.str() + ".png";
                pf.b = ds + "/mav0/cam1/data/" + ss.str() + ".png";
                double t;
                ss >> t;
                pf.t = t / 1e9;
                frames.push_back(pf);
            }
        }
    } else if (kind == "tumrgbd") {
        // LoadImages (rgbd_tum.cc)
        std::ifstream fAssociation(times.c_str());
        if (!fAssociation) { fprintf(stderr, "cannot read %s\n", times.c_str()); return 1; }
        while (!fAssociation.eof()) {
            std::string s;
            getline(fAssociation, s);
            if (!s.empty()) {
                std::stringstream ss;
                ss << s;
                double t;
                std::string sRGB, sD;
                ss >> t;
                PlanFrame pf;
                pf.t = t;
                ss >> sRGB;
                pf.a = ds + "/" + sRGB;
                ss >> t;
                ss >> sD;
                pf.b = ds + "/" + sD;
                frames.push_back(pf);
            }
        }
    } else { fprintf(stderr, "unknown kind %s\n", kind.c_str()); return 1; }
    if (nframes > 0 && (size_t)nframes < frames.size()) frames.resize(nframes);

    if (imuArg != "-") {
        std::vector<double> ts; std::vector<cv::Point3f> acc, gyr;
        bool ok = kind == "tumrgbd" ? readTumAccel(imuArg, ts, acc, gyr)
                                    : readCsvImu(imuArg == "euroc" ? ds + "/mav0/imu0/data.csv" : imuArg, ts, acc, gyr);
        if (!ok || ts.empty()) { fprintf(stderr, "cannot read the IMU\n"); return 1; }
        // first_imu (stereo_inertial_euroc.cc): the last sample at or before the first frame
        size_t first_imu = 0;
        while (ts[first_imu] <= frames[0].t) first_imu++;
        first_imu--;
        for (size_t ni = 0; ni < frames.size(); ni++) {
            if (ni > 0)
                while (first_imu < ts.size() && ts[first_imu] <= frames[ni].t) {
                    frames[ni].imu.push_back(IMU::Point(acc[first_imu].x, acc[first_imu].y, acc[first_imu].z,
                                                        gyr[first_imu].x, gyr[first_imu].y, gyr[first_imu].z, ts[first_imu]));
                    first_imu++;
                }
        }
    }
    FILE* o = fopen(argv[7], "w");
    if (!o) { fprintf(stderr, "cannot write %s\n", argv[7]); return 1; }
    for (const PlanFrame& pf : frames) {
        fprintf(o, "F\t%s\t%s\t%s\t%zu\n", D(pf.t).c_str(), pf.a.c_str(), pf.b.c_str(), pf.imu.size());
        for (const IMU::Point& p : pf.imu)
            fprintf(o, "I\t%s\t%s\t%s\t%s\t%s\t%s\t%s\n", F(p.a.x()).c_str(), F(p.a.y()).c_str(), F(p.a.z()).c_str(),
                    F(p.w.x()).c_str(), F(p.w.y()).c_str(), F(p.w.z()).c_str(), D(p.t).c_str());
    }
    fclose(o);
    fprintf(stderr, "plan: %zu frames\n", frames.size());
    return 0;
}

static float hexF(const std::string& s) { uint32_t u = (uint32_t)strtoul(s.c_str(), nullptr, 16); float f; memcpy(&f, &u, 4); return f; }
static double hexD(const std::string& s) { uint64_t u = strtoull(s.c_str(), nullptr, 16); double d; memcpy(&d, &u, 8); return d; }

static std::vector<PlanFrame> readPlan(const std::string& path) {
    std::vector<PlanFrame> frames;
    std::ifstream f(path.c_str());
    std::string line;
    while (getline(f, line)) {
        std::vector<std::string> tok;
        std::stringstream ss(line);
        std::string t;
        while (getline(ss, t, '\t')) tok.push_back(t);
        if (tok.empty()) continue;
        if (tok[0] == "F") {
            PlanFrame pf; pf.t = hexD(tok[1]); pf.a = tok[2]; pf.b = tok[3];
            frames.push_back(pf);
        } else if (tok[0] == "I") {
            frames.back().imu.push_back(IMU::Point(hexF(tok[1]), hexF(tok[2]), hexF(tok[3]), hexF(tok[4]), hexF(tok[5]), hexF(tok[6]), hexD(tok[7])));
        }
    }
    return frames;
}

static cv::Mat readGrayChecked(const std::string& path) {
    cv::Mat im = readGray(path);
    if (im.empty()) { fprintf(stderr, "cannot read image %s\n", path.c_str()); exit(1); }
    cv::Mat ref = cv::imread(path, cv::IMREAD_UNCHANGED);
    if (ref.channels() == 1 && ref.type() == CV_8U) {
        if (ref.size() != im.size() || cv::norm(ref, im, cv::NORM_INF) != 0) {
            fprintf(stderr, "ImageIO and cv::imread differ for %s\n", path.c_str()); exit(1);
        }
    }
    return im;
}

static cv::Mat readDepthChecked(const std::string& path) {
    cv::Mat d = readDepth16(path);
    cv::Mat ref = cv::imread(path, cv::IMREAD_UNCHANGED);
    if (d.empty() || ref.type() != CV_16U || ref.size() != d.size() || cv::norm(ref, d, cv::NORM_INF) != 0) {
        fprintf(stderr, "depth: ImageIO and cv::imread differ (or unreadable) for %s\n", path.c_str()); exit(1);
    }
    return d;
}

// ---- the stereo feed with a defined mb ----
// Frame's stereo constructor reads its member mb before setting it (ComputeStereoMatches: maxD =
// mbf/mb). System::TrackStereo -> Tracking::GrabImageStereo builds the Frame temporary on the stack;
// what the slot holds depends on what ran there before (cv::remap, a reset, ...). The port passes
// mb = mbf / K(0,0), which is what the slot holds when the previous temporary was the last user of
// the stack there. feedStereo does exactly what System::TrackStereo does (rectification with Settings'
// maps, the reset check, GrabImuData) and then fills 1 MB of stack below its own frame with
// mbf / K(0,0) right before GrabImageStereo, so that the temporary (inside GrabImageStereo's frame)
// finds that value: the defined behaviour the port implements. "sysfeed" runs call System::TrackStereo
// itself (the slot as it happens), to show where the uninitialised read changes the result.
__attribute__((noinline)) static void primeStack(float v) {
    volatile float buf[262144];
    for (int i = 0; i < 262144; i++) buf[i] = v;
}
__attribute__((noinline)) static void feedStereo(System* sys, const cv::Mat& imLeft, const cv::Mat& imRight, double timestamp,
                                                 const std::vector<IMU::Point>& vImuMeas) {
    cv::Mat imLeftToFeed, imRightToFeed;
    if (sys->settings_ && sys->settings_->needToRectify()) {
        cv::remap(imLeft, imLeftToFeed, sys->settings_->M1l(), sys->settings_->M2l(), cv::INTER_LINEAR);
        cv::remap(imRight, imRightToFeed, sys->settings_->M1r(), sys->settings_->M2r(), cv::INTER_LINEAR);
    } else if (sys->settings_ && sys->settings_->needToResize()) {
        fprintf(stderr, "resize: not used by these datasets\n"); exit(1);
    } else {
        imLeftToFeed = imLeft.clone();
        imRightToFeed = imRight.clone();
    }
    {
        std::unique_lock<std::mutex> lock(sys->mMutexReset);
        if (sys->mbReset) {
            sys->mpTracker->Reset();
            sys->mbReset = false;
            sys->mbResetActiveMap = false;
        } else if (sys->mbResetActiveMap) {
            sys->mpTracker->ResetActiveMap();
            sys->mbResetActiveMap = false;
        }
    }
    if (sys->mSensor == System::IMU_STEREO)
        for (size_t i_imu = 0; i_imu < vImuMeas.size(); i_imu++) sys->mpTracker->GrabImuData(vImuMeas[i_imu]);
    Tracking* tr = sys->mpTracker;
    // pinhole stereo: mb = mbf / K(0,0) (read by ComputeStereoMatches); two cameras: mb is not read, the slot
    // of the uninitialised mbIsSet of the fisheye constructor gets 0, i.e. false as in every other constructor
    // and in the port (the measured stack value 0xd7 made isSet() true on lost frames).
    primeStack(tr->mpCamera2 ? 0.0f : tr->mbf / tr->mK.at<float>(0, 0));
    tr->GrabImageStereo(imLeftToFeed, imRightToFeed, timestamp, "");
    std::unique_lock<std::mutex> lock2(sys->mMutexState);
    sys->mTrackingState = tr->mState;
    sys->mTrackedMapPoints = tr->mCurrentFrame.mvpMapPoints;
    sys->mTrackedKeyPointsUn = tr->mCurrentFrame.mvKeysUn;
}

// ---- "full": the real C++ System with its threads, localisation-only mode switched on at a frame ----
// tracking_ext_oracle full <voc> <yaml> <mono|imu_mono|stereo|imu_stereo|rgbd|imu_rgbd> <plan> <locFrame> <out>
// Frames are paced as the example programs pace them (each frame waits until the next frame's time stamp
// relative to the start), so the mapper thread runs as in the reference runs. At frame <locFrame>,
// System::ActivateLocalizationMode() is called before the frame (System::Track* then stops the mapper and
// calls InformOnlyTracking(true)). One line per frame: k, state, keyframes / map points of the current
// map, maps, and for a tracked frame (state OK) its time stamp (ns) and Twc as EuRoC trajectory columns.
// Not deterministic (threads): compared statistically (ext/locstats.py).
//
// tracking_ext_oracle fullseq <same arguments>: no pacing; after every frame the oracle waits until the
// mapper and the loop closer are idle (as the "seq" modes of ../oracle.cpp: queue empty, keyframes accepted
// again, loop closer done, no global BA; a mapper stopped by localisation-only mode counts as idle). That is
// the C++ pipeline in the port's order with mapper latency 0 (OrbSlamSwift with OSS_MAPPER_LATENCY=0,0): it
// separates effects of the schedule from effects of the code (the local BA is not bit-exact by design, so
// not expected to be identical; diagnostic, not a pass criterion).
static void waitIdleFull(System* sys) {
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
        lmIdle = lmIdle && (lm->isStopped() || (lm->AcceptKeyFrames() && !lm->stopRequested()));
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

static int runFull(int argc, char** argv) {
    const bool seqOrder = std::string(argv[1]) == "fullseq";
    if (argc < 8) { fprintf(stderr, "usage: full <voc> <yaml> <sensor> <plan> <locFrame> <out>\n"); return 1; }
    const std::string sensorName = argv[4];
    System::eSensor sensor = sensorName == "mono" ? System::MONOCULAR : sensorName == "imu_mono" ? System::IMU_MONOCULAR
                           : sensorName == "stereo" ? System::STEREO : sensorName == "imu_stereo" ? System::IMU_STEREO
                           : sensorName == "rgbd" ? System::RGBD : System::IMU_RGBD;
    std::vector<PlanFrame> frames = readPlan(argv[5]);
    long locFrame = atol(argv[6]);
    FILE* o = fopen(argv[7], "w");
    if (!o || frames.empty()) { fprintf(stderr, "bad arguments\n"); return 1; }
    System* sys = new System(argv[2], argv[3], sensor, false);
    Tracking* tr = sys->mpTracker;
    auto t0 = std::chrono::steady_clock::now();
    for (size_t k = 0; k < frames.size(); ++k) {
        const PlanFrame& pf = frames[k];
        cv::Mat a = readGrayChecked(pf.a);
        if ((long)k == locFrame) sys->ActivateLocalizationMode();
        Sophus::SE3f Tcw;
        if (sensor == System::MONOCULAR || sensor == System::IMU_MONOCULAR) Tcw = sys->TrackMonocular(a, pf.t, pf.imu);
        else if (sensor == System::STEREO || sensor == System::IMU_STEREO) Tcw = sys->TrackStereo(a, readGrayChecked(pf.b), pf.t, pf.imu);
        else Tcw = sys->TrackRGBD(a, readDepthChecked(pf.b), pf.t, pf.imu);
        Map* pMap = sys->mpAtlas->GetCurrentMap();
        fprintf(o, "%zu %d %lu %lu %zu", k, (int)tr->mState, pMap->KeyFramesInMap(), pMap->MapPointsInMap(), sys->mpAtlas->GetAllMaps().size());
        if (tr->mState == Tracking::OK) {
            Sophus::SE3f Twc = Tcw.inverse();
            Eigen::Quaternionf q = Twc.unit_quaternion();
            Eigen::Vector3f t = Twc.translation();
            fprintf(o, " %.0f %.9f %.9f %.9f %.9f %.9f %.9f %.9f", pf.t * 1e9, t.x(), t.y(), t.z(), q.x(), q.y(), q.z(), q.w());
        }
        fprintf(o, "\n");
        fflush(o);
        if (seqOrder) { waitIdleFull(sys); continue; }
        // pacing (the example programs: wait until the next frame is due)
        if (k + 1 < frames.size()) {
            double due = frames[k + 1].t - frames[0].t;
            double now = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
            if (due > now) usleep((useconds_t)((due - now) * 1e6));
        }
    }
    fclose(o);
    fprintf(stderr, "full: %zu frames, localisation from %ld\n", frames.size(), locFrame);
    _exit(0);
}

int main(int argc, char** argv) {
    if (argc >= 2 && std::string(argv[1]) == "plan") return makePlan(argc, argv);
    if (argc >= 2 && (std::string(argv[1]) == "full" || std::string(argv[1]) == "fullseq")) return runFull(argc, argv);
    if (argc < 9 || std::string(argv[1]) != "run") {
        fprintf(stderr, "usage: tracking_ext_oracle plan ... | run <voc> <yaml> <stereo|imu_stereo|rgbd|imu_rgbd> <plan> <inert|plus|loc> <locFrame> <dump> [sysfeed]\n");
        return 1;
    }
    const std::string sensorName = argv[4], mode = argv[6];
    System::eSensor sensorArg = sensorName == "stereo" ? System::STEREO : sensorName == "imu_stereo" ? System::IMU_STEREO
                              : sensorName == "rgbd" ? System::RGBD : System::IMU_RGBD;
    const bool stereo = sensorArg == System::STEREO || sensorArg == System::IMU_STEREO;
    const bool imu = sensorArg == System::IMU_STEREO || sensorArg == System::IMU_RGBD;
    const bool plus = mode == "plus" || mode == "loc";
    const long locFrame = mode == "loc" ? atol(argv[7]) : -1;
    const bool sysfeed = argc > 9 && std::string(argv[9]) == "sysfeed";
    std::vector<PlanFrame> frames = readPlan(argv[5]);
    if (frames.empty()) { fprintf(stderr, "empty plan\n"); return 1; }
    gOut = fopen(argv[8], "w");
    if (!gOut) { fprintf(stderr, "cannot write %s\n", argv[8]); return 1; }

    System* sys = new System(argv[2], argv[3], sensorArg, false);
    // Stop the mapper and loop-closer threads and put fresh, thread-less objects in their place
    // (tracking/oracle.cpp).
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
    std::atomic<bool> stopServant(false);
    std::thread servant([&] {
        while (!stopServant) { lm->ResetIfRequested(); lc->ResetIfRequested(); usleep(200); }
    });

    Tracking* tr = sys->mpTracker;
    Atlas* atlas = sys->mpAtlas;
    fprintf(stderr, "oracle: sensor %s, %zu frames, mode %s, rectify %d, mbf %s, thDepth %s, depthMapFactor %s\n",
            sensorName.c_str(), frames.size(), mode.c_str(), (int)(sys->settings_ && sys->settings_->needToRectify()),
            F(tr->mbf).c_str(), F(tr->mThDepth).c_str(), F(tr->mDepthMapFactor).c_str());

    bool imuInitPending = false;
    for (size_t k = 0; k < frames.size(); ++k) {
        const PlanFrame& pf = frames[k];
        cv::Mat a = readGrayChecked(pf.a);
        cv::Mat b = stereo ? readGrayChecked(pf.b) : readDepthChecked(pf.b);
        std::string imgs = H(imgHash(a)) + "," + H(imgHash(b));
        if (stereo && sys->settings_ && sys->settings_->needToRectify()) {
            // the images Tracking gets (System::TrackStereo's cv::remap)
            cv::Mat l, r;
            cv::remap(a, l, sys->settings_->M1l(), sys->settings_->M2l(), cv::INTER_LINEAR);
            cv::remap(b, r, sys->settings_->M1r(), sys->settings_->M2r(), cv::INTER_LINEAR);
            imgs += " rect=" + H(imgHash(l)) + "," + H(imgHash(r));
        }
        if ((long)k == locFrame) {
            // System::TrackStereo / TrackRGBD, mbActivateLocalizationMode: RequestStop, wait for the mapper
            // to stop (the inert mapper stops here), InformOnlyTracking(true)
            lm->RequestStop();
            lm->Stop();
            tr->InformOnlyTracking(true);
            fprintf(gOut, "LOC on k=%zu stopped=%d\n", k, (int)lm->isStopped());
        }
        if (stereo && sysfeed) sys->TrackStereo(a, b, pf.t, pf.imu);
        else if (stereo) feedStereo(sys, a, b, pf.t, pf.imu);
        else sys->TrackRGBD(a, b, pf.t, pf.imu);
        bool initNow = tr->mLastProcessedState == Tracking::NOT_INITIALIZED && tr->mState == Tracking::OK;
        if (initNow) dumpInit(tr, atlas);
        dumpFrame(k, tr, atlas, lm, imgs, imu);
        if (plus) {
            // Emulated mapper / loop-closer effects (identical in ext/main.swift), see the header.
            std::string ids;
            while (lm->KeyframesInQueue() > 0) {
                lm->ProcessNewKeyFrame();
                sys->mpKeyFrameDatabase->add(lm->mpCurrentKeyFrame);
                ids += " " + std::to_string(lm->mpCurrentKeyFrame->mnId);
            }
            if (!ids.empty()) fprintf(gOut, "EMU proc%s\n", ids.c_str());
            Map* pMap = atlas->GetCurrentMap();
            // IMU initialisation emulated on the first frame tracked OK after the initialisation (UpdateFrameIMU
            // reads mLastFrame.mpLastKeyFrame, which PreintegrateIMU sets only from the frame after the
            // initialisation on: on the initialisation frame itself it is NULL and both programs crash).
            if (imu && initNow) imuInitPending = true;
            else if (imu && imuInitPending && tr->mState == Tracking::OK && tr->mpLastKeyFrame) {
                imuInitPending = false;
                std::vector<KeyFrame*> kfs = sortedKFs(pMap);
                for (KeyFrame* pKF : kfs) pKF->SetVelocity(Eigen::Vector3f::Zero());
                pMap->SetImuInitialized();
                pMap->IncreaseChangeIndex();
                tr->UpdateFrameIMU(1.0f, IMU::Bias(), tr->mpLastKeyFrame);
                fprintf(gOut, "EMU imu-initialised\n");
            }
            if (imu && pMap->isImuInitialized() && k % 7 == 0) {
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
    fprintf(stderr, "oracle: %zu frames, address-order violations %d\n", frames.size(), gAddrViolations);
    _exit(0);
}
