// scripts/oss_check/local-mapping/oracle.cpp
// phonevio: C++ side of the check of the OrbSlamSwift unit "local-mapping" (LocalMapping.swift).
//
// Three subcommands, "replay" (below), "stop" (see stopMain) and "run" (see runMain). README.md says
// what is compared and how to run it (build.sh run).
// "replay": drives the ORIGINAL ORB-SLAM3 LocalMapping (the C++ ORB-SLAM3 build in ~/.orbslam3-upstream, linked
// from build/macos/liborbslam3.a) deterministically, on real data, and writes the state after every
// mapping pass. main.swift ("replay") does exactly the same with the Swift port and compares.
//
//   oracle replay <ORBvoc.bin> <settings.yaml> <data folder> <trajectory> <mode> <out.txt> [full pass]
//     mode: inertial | mono | inertial-init (our recordings), stereo | stereo-inertial |
//     stereo-inertial-init (EuRoC, TUM-VI: pinhole rectified or two fisheye cameras), rgbd (TUM RGB-D)
//   oracle stop <ORBvoc.bin> <settings.yaml> <image.png> <out.txt>
//   oracle run <ORBvoc.bin> <settings.yaml> <euroc folder> <name> [mono] [fast|seq]
//
// Stereo / RGB-D (E1-E5): the System is made with STEREO / IMU_STEREO / RGBD; Frames by the stereo
// (rectified with Settings' maps when the settings ask for it, or the two-camera fisheye constructor)
// or RGB-D constructor; the first keyframe gets Tracking::StereoInitialization's map points, every later
// one Tracking::CreateNewKeyFrame's close points (see the replay loop); the passes run with the
// sensor's own mbMonocular = false, so CreateNewMapPoints takes the stereo branches (bStereo1/2,
// two-camera poses) and KeyFrameCulling the depth / right-index ones. stereo-inertial-init calls
// InitializeIMU(1e2, 1e5, true), as Run does for non-monocular sensors.
//
// The scenario (identical in main.swift):
//   - ORB_SLAM3::System(voc, yaml, IMU_MONOCULAR or MONOCULAR, no viewer) gives the Tracking (camera,
//     ORB extractor, IMU calibration), the Atlas and the LocalMapping. The mapper and loop-closer
//     threads are finished right away (RequestFinish) before anything is queued, so every
//     LocalMapping function below runs on this thread only.
//   - Keyframe poses come from a trajectory (code/runs/<rec>/f_inertial.txt: t[ns] and Twb); every
//     4th pose becomes a keyframe (at most 150, or $LM_MAX_KFS): Frame(image, t, extractor, voc, camera, distCoef, bf, thDepth[,
//     previous frame, IMU calib]), SetPose(Tcw = (Twb * Tbc)^-1) (Tbc of Settings(yaml, IMU_MONOCULAR)); its map points come from a fixed
//     "local search" (Frame::isInFrustum(pMP, 0.5) + IncreaseVisible over all map points in id order,
//     ORBmatcher(0.8).SearchByProjection(F, candidates, 3), IncreaseFound for the matches); for
//     IMU-monocular it gets an IMU::Preintegrated (zero bias, the samples since the previous keyframe,
//     dt = sample spacing) and mPrevKF / mNextKF links (also set in mono; only the inertial code reads
//     them).
//   - The keyframe goes through LocalMapping::InsertKeyFrame and one mapping pass, which is the body of
//     LocalMapping::Run without the optimisations (local BA, InitializeIMU, ScaleRefinement belong to
//     the optimizer units and to the end-to-end part):
//       ProcessNewKeyFrame; MapPointCulling; CreateNewMapPoints; mbAbortBA = false;
//       if(!CheckNewKeyFrames()) SearchInNeighbors();
//       if(!CheckNewKeyFrames() && !stopRequested()) KeyFrameCulling();
//     The first two keyframes are queued together (as CreateInitialMapMonocular does), and so are
//     keyframes 5+10k and 6+10k (the threaded mapper lagging), so the "queue not empty" branches run.
//     The first two passes, and every pass while the map has no map point yet, bootstrap the map: they
//     run with mbInertial = true (in mono too: there is no
//     covisibility yet, the inertial previous-keyframe neighbour gives the first triangulation) and
//     mbMonocular = false (so CreateNewMapPoints takes the baseline test instead of
//     KF0->ComputeSceneMedianDepth(2) on a keyframe without map points, which reads vDepths[-1] in the
//     C++; ORB-SLAM3 itself never gets there: its first keyframes come with the initial map).
//     Later keyframes without map points (advio-15) still reach that read through a neighbour. It
//     yields 0.0f here (arena memory) and on Linux/glibc; the port must give the same (KeyFrame.swift).
//   - inertial-init: after every pass, LocalMapping::InitializeIMU(1e2, 1e10, true), as Run calls it
//     for IMU-monocular while the map is not IMU-initialised (its own keyframe-count and time checks
//     apply), until the map is IMU-initialised; then the result
//     (scale, Rwg, biases, keyframes, map points) in decimal, compared with a tolerance by main.swift.
//   - After every pass: one digest line (FNV-1a 64 of the canonical state text: every keyframe, every
//     map point of the map, the mapper's recent-points list); at pass <full pass> and at the end the
//     full text. Floats are written as their bit patterns, so the comparison is bit for bit.
// Determinism: KeyFrame, MapPoint and Map objects come from a bump allocator (never freed), so their
// addresses grow with creation, and the std::set / std::map<KeyFrame*|MapPoint*> orders (address order) equal
// the mnId order that the port's RefSet / RefMap use (PORTING.md section 4). The oracle checks this
// and reports "ADDRESS ORDER == ID ORDER: yes/no".
//
// This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General Public
// License, version 3 or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira,
// Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
// Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdarg>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <iostream>
#include <list>
#include <map>
#include <mutex>
#include <new>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <tuple>
#include <vector>
#include <sys/mman.h>
#include <unistd.h>

#include <CoreGraphics/CoreGraphics.h>
#include <ImageIO/ImageIO.h>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <opencv2/core/core.hpp>
#include <opencv2/features2d/features2d.hpp>
#include <opencv2/imgproc/imgproc.hpp>

// ---- bump allocator for KeyFrame, MapPoint and Map: their addresses grow with creation ----
// malloc and the global operator new of this executable are replaced (KeyFrame, MapPoint, Map ... are
// allocated by Eigen's aligned operator new (EIGEN_MAKE_ALIGNED_OPERATOR_NEW), which calls std::malloc
// with the object size, Eigen's malloc being 16-byte aligned already on arm64). Blocks of exactly
// sizeof(KeyFrame), sizeof(MapPoint) or sizeof(Map) come from a bump arena and are never freed;
// everything else goes to the system's default zone as usual (the replay allocates tens of GB in
// total). Memory that a system library allocated is freed by its zone.
#include <malloc/malloc.h>
static char* gArena = nullptr;
static std::atomic<size_t> gUsed(0);
static const size_t kArena = size_t(8) << 30;
static size_t gBumpSizes[3] = {0, 0, 0};   // set in main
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
// The pinhole stereo Frame constructor reads mb (in ComputeStereoMatches: minZ = mb, maxD = mbf/minZ)
// before it sets it (mb = mbf/fx): an uninitialised member. Tracking's frames are temporaries in the
// same stack slot every frame, so there it holds the previous frame's mb = mbf/fx from the second frame
// on, which is also what the port uses (FrameStereo.swift). Here every Frame comes from new: a block of
// exactly sizeof(Frame) gets mbf/fx written at the place of mb (set in main before the first Frame),
// so that the C++ is defined and equal to Tracking's steady state.
static size_t gFrameSize = 0, gFrameMbOffset = 0;
static float gFrameMb = 0;
static const bool* gFrameInit = nullptr;   // &Frame::mbInitialComputations (set in main)
static void* myAlloc(size_t n) {
    void* p = bumped(n) ? bumpAlloc(n) : malloc_zone_malloc(malloc_default_zone(), n ? n : 1);
    // (5 Dec 2026) 0 instead while Frame::mbInitialComputations is true, i.e. for the first Frame of the process: what the
    // C++ reads there in practice (zero-filled memory) and what the port passes (Frame.swift); bf / fx after that.
    if (gFrameSize && n == gFrameSize) { const float v = (gFrameInit && *gFrameInit) ? 0.f : gFrameMb; std::memcpy((char*)p + gFrameMbOffset, &v, sizeof(float)); }
    return p;
}
static void myFree(void* p) {
    if (!p || inArena(p)) return;
    malloc_zone_t* z = malloc_zone_from_ptr(p);
    if (z) malloc_zone_free(z, p);
}
extern "C" {
void* malloc(size_t n) { return myAlloc(n); }
void* calloc(size_t a, size_t b) {
    size_t n = a * b;
    if (bumped(n)) return bumpAlloc(n);   // fresh anonymous pages are zero
    return malloc_zone_calloc(malloc_default_zone(), a, b);
}
void free(void* p) { myFree(p); }
void* realloc(void* p, size_t n) {
    if (!p) return myAlloc(n);
    if (!inArena(p)) {
        malloc_zone_t* z = malloc_zone_from_ptr(p);
        if (z) return malloc_zone_realloc(z, p, n);
    }
    size_t old = inArena(p) ? ((size_t*)p)[-2] : 0;
    void* q = myAlloc(n);
    std::memcpy(q, p, old < n ? old : n);
    return q;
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

// The LocalMapping functions are protected and the System / Tracking members private: the oracle
// reaches them by making everything public (it changes no layout).
#define protected public
#define private public
#include "System.h"
#include "Tracking.h"
#include "LocalMapping.h"
#include "LoopClosing.h"
#include "KeyFrame.h"
#include "MapPoint.h"
#include "Map.h"
#include "Atlas.h"
#include "Frame.h"
#include "ORBmatcher.h"
#include "ImuTypes.h"
#undef protected
#undef private

using namespace ORB_SLAM3;

// mono_inertial.cpp's readGray (Core Graphics, DeviceGray, interpolation none).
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

// A 16-bit grey PNG (TUM RGB-D depth) as decoded by ImageIO, without any colour conversion (the
// samples of the data provider; byte order from the bitmap info, PNG's big endian by default).
// main.swift readDepth16 does the same.
static cv::Mat readDepth16(const std::string& path) {
    CFURLRef url = CFURLCreateFromFileSystemRepresentation(nullptr, (const UInt8*)path.c_str(), path.size(), false);
    CGImageSourceRef src = CGImageSourceCreateWithURL(url, nullptr);
    CFRelease(url);
    if (!src) return cv::Mat();
    CGImageRef img = CGImageSourceCreateImageAtIndex(src, 0, nullptr);
    CFRelease(src);
    if (!img) return cv::Mat();
    if (CGImageGetBitsPerComponent(img) != 16 || CGImageGetBitsPerPixel(img) != 16) { CGImageRelease(img); return cv::Mat(); }
    bool little = (CGImageGetBitmapInfo(img) & kCGBitmapByteOrderMask) == kCGBitmapByteOrder16Little;
    CFDataRef data = CGDataProviderCopyData(CGImageGetDataProvider(img));
    const UInt8* b = CFDataGetBytePtr(data);
    size_t bpr = CGImageGetBytesPerRow(img);
    cv::Mat out((int)CGImageGetHeight(img), (int)CGImageGetWidth(img), CV_16UC1);
    for (int r = 0; r < out.rows; ++r)
        for (int c = 0; c < out.cols; ++c) {
            const UInt8* p = b + r * bpr + 2 * c;
            out.at<uint16_t>(r, c) = little ? uint16_t(p[0] | (p[1] << 8)) : uint16_t((p[0] << 8) | p[1]);
        }
    CFRelease(data); CGImageRelease(img);
    return out;
}

// The canonical state text (main.swift stateLines writes the same). It is built in a static buffer and
// handed line by line to emit(), from the members directly: the bump allocator never frees, so the
// dump itself must not allocate per line (GetObservations() & co. copy their containers).
static char gLine[1 << 22];
static size_t gLen = 0;
static void add(const char* fmt, ...) {
    va_list ap; va_start(ap, fmt);
    int n = std::vsnprintf(gLine + gLen, sizeof gLine - gLen, fmt, ap);
    va_end(ap);
    if (n > 0) gLen += size_t(n);
    if (gLen >= sizeof gLine) { std::fprintf(stderr, "line buffer too small\n"); std::abort(); }
}
static uint32_t fb(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }
static long kfid(KeyFrame* k) { return k ? (long)k->mnId : -1; }

static uint64_t fnv(uint64_t h, const char* s, size_t n) {
    for (size_t i = 0; i < n; ++i) { h ^= (unsigned char)s[i]; h *= 1099511628211ULL; }
    h ^= '\n'; h *= 1099511628211ULL;
    return h;
}

static std::vector<KeyFrame*> gKFs;
static std::vector<MapPoint*> gMPs;
template <class Emit>
static size_t stateLines(Atlas* atlas, LocalMapping* lm, Emit emit) {
    size_t count = 0;
    Map* map = atlas->GetCurrentMap();
    gKFs.assign(map->mspKeyFrames.begin(), map->mspKeyFrames.end());
    std::sort(gKFs.begin(), gKFs.end(), [](KeyFrame* a, KeyFrame* b) { return a->mnId < b->mnId; });
    for (KeyFrame* k : gKFs) {
        gLen = 0;
        add("K %lu bad %d prev %ld next %ld parent %ld conn", k->mnId, (int)k->mbBad, kfid(k->mPrevKF), kfid(k->mNextKF), kfid(k->mpParent));
        for (size_t i = 0; i < k->mvpOrderedConnectedKeyFrames.size(); ++i)
            add(" %lu:%d", k->mvpOrderedConnectedKeyFrames[i]->mnId, k->mvOrderedWeights[i]);
        add(" ch");
        for (KeyFrame* c : k->mspChildrens) add(" %lu", c->mnId);
        add(" mp");
        for (size_t i = 0; i < k->mvpMapPoints.size(); ++i) if (k->mvpMapPoints[i]) add(" %zu:%lu", i, k->mvpMapPoints[i]->mnId);
        if (k->mpImuPreintegrated) {
            IMU::Preintegrated* p = k->mpImuPreintegrated;
            add(" imu %08x %zu", fb(p->dT), p->mvMeasurements.size());
            for (int r = 0; r < 3; ++r) add(" %08x %08x", fb(p->dP(r)), fb(p->dV(r)));
            for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) add(" %08x", fb(p->dR(r, c)));
        }
        emit(gLine, gLen); ++count;
    }
    gMPs.assign(map->mspMapPoints.begin(), map->mspMapPoints.end());
    std::sort(gMPs.begin(), gMPs.end(), [](MapPoint* a, MapPoint* b) { return a->mnId < b->mnId; });
    for (MapPoint* p : gMPs) {
        gLen = 0;
        const Eigen::Vector3f& X = p->mWorldPos;
        const Eigen::Vector3f& n = p->mNormalVector;
        add("M %lu bad %d first %ld ref %ld pos %08x %08x %08x nrm %08x %08x %08x d %08x %08x vis %d found %d desc ",
            p->mnId, (int)p->mbBad, (long)p->mnFirstKFid, kfid(p->mpRefKF), fb(X(0)), fb(X(1)), fb(X(2)), fb(n(0)), fb(n(1)), fb(n(2)),
            fb(p->mfMinDistance), fb(p->mfMaxDistance), p->mnVisible, p->mnFound);
        const cv::Mat& d = p->mDescriptor;
        for (int i = 0; i < d.cols; ++i) add("%02x", d.at<unsigned char>(0, i));
        add(" obs");
        // (the right-camera index only where there is one: two-camera keyframes)
        for (auto& o : p->mObservations) {
            add(" %lu:%d", o.first->mnId, std::get<0>(o.second));
            if (std::get<1>(o.second) != -1) add("/%d", std::get<1>(o.second));
        }
        emit(gLine, gLen); ++count;
    }
    gLen = 0;
    add("L queue %zu recent", lm->mlNewKeyFrames.size());
    for (MapPoint* p : lm->mlpRecentAddedMapPoints) add(" %lu", p->mnId);
    emit(gLine, gLen); ++count;
    return count;
}

// Address order == id order, over every keyframe and map point of the map (see the header).
static bool addressOrderIsIdOrder(Atlas* atlas) {
    Map* map = atlas->GetCurrentMap();
    std::vector<KeyFrame*> kfs = map->GetAllKeyFrames();   // std::set order = address order
    for (size_t i = 1; i < kfs.size(); ++i) if (kfs[i - 1]->mnId >= kfs[i]->mnId) {
        if (getenv("LM_DEBUG")) std::fprintf(stderr, "KF order %lu %p, %lu %p\n", kfs[i-1]->mnId, (void*)kfs[i-1], kfs[i]->mnId, (void*)kfs[i]);
        return false; }
    std::vector<MapPoint*> mps = map->GetAllMapPoints();
    for (size_t i = 1; i < mps.size(); ++i) if (mps[i - 1]->mnId >= mps[i]->mnId) {
        if (getenv("LM_DEBUG")) std::fprintf(stderr, "MP order %lu %p, %lu %p\n", mps[i-1]->mnId, (void*)mps[i-1], mps[i]->mnId, (void*)mps[i]);
        return false; }
    return true;
}

// "run": the C++ runner mono_inertial.cpp (through the same steps as orbslam3_track: the IMU samples
// since the previous frame, frames with fewer than two held back; real-time pacing) on the ORIGINAL
// threaded System, with a per-frame log of what the tracking thread sees of LocalMapping after the
// frame: "F <t since first frame> <AcceptKeyFrames> <KeyframesInQueue> <KFs in map> <imuInit> <BA1>
// <BA2> <mTinit> <GetCurrKFTime - first frame time> <Tracking::mnMatchesInliers> <map points in map>" (racy reads of the mapper's state, for
// statistics only), plus "[lm] <event> <t>" lines in the format of main.swift run (frame time of the
// frame after which the tracking thread first sees the event).
// "seq" and mbBadImu: LocalMapping sets mbBadImu ("Not enough motion for initializing") and clears it
// again in the ResetIfRequested of the same pass, so a tracking thread that waits for an idle mapper
// would never see it. The port models "Tracking sees it" (PORTING.md section 2, mbBadImuForTracking: the
// paced C++ tracks frames while the rest of that pass runs). The seq runner does the same: a filter on
// std::cout notices the mapper's message, and once the mapper is idle the runner sets mbBadImu again,
// so the next Track() takes its "Reset map because local mapper set the bad imu flag" branch (the
// active-map reset that follows clears it, as in the port).
struct BadImuWatch : std::streambuf {
    std::streambuf* out;
    std::string line;
    std::atomic<bool> seen{false};
    std::mutex m;
    explicit BadImuWatch(std::streambuf* o) : out(o) {}
    int overflow(int c) override {
        if (c == EOF) return out->sputc(c);
        std::lock_guard<std::mutex> lock(m);
        if (c == '\n') { if (line.find("Not enough motion for initializing") != std::string::npos) seen = true; line.clear(); }
        else line.push_back((char)c);
        return out->sputc((char)c);
    }
    int sync() override { return out->pubsync(); }
};
static BadImuWatch* gBadImuWatch = nullptr;

// "seq": after each frame, wait until LocalMapping has processed everything queued (queue empty and
// AcceptKeyFrames true: Run sets it false before taking a keyframe and true after the whole pass) and
// LoopClosing has caught up (queue empty, last processed == current keyframe, no GBA running), i.e.
// the C++ threads emulate the port's sequential execution (PORTING.md section 2): the tracking thread
// always sees an idle mapper. No pacing.
static void waitIdle(System* sys) {
    LocalMapping* lm = sys->mpLocalMapper;
    LoopClosing* lc = sys->mpLoopCloser;
    auto start = std::chrono::steady_clock::now();
    for (;;) {
        bool lmIdle;
        { std::unique_lock<std::mutex> lock(lm->mMutexNewKFs); lmIdle = lm->mlNewKeyFrames.empty(); }
        lmIdle = lmIdle && lm->AcceptKeyFrames() && !lm->mbResetRequested && !lm->mbResetRequestedActiveMap;
        if (lmIdle) {
            // AcceptKeyFrames may still be true from the previous pass while the loop has not woken
            // up yet for a keyframe that has just been queued: then the queue was not empty above.
            bool lcIdle;
            { std::unique_lock<std::mutex> lock(lc->mMutexLoopQueue); lcIdle = lc->mlpLoopKeyFrameQueue.empty(); }
            // (mpLastCurrentKF = mpCurrentKF ends a processed keyframe; a "continue" path skips it, so
            // that part of the test gives up after 100 ms)
            bool lcDone = lc->mpCurrentKF == lc->mpLastCurrentKF ||
                std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() > 0.1;
            lcIdle = lcIdle && lcDone && !lc->isRunningGBA();
            if (lcIdle) {
                // make sure: the same state still after one mapper loop period (3 ms)
                std::this_thread::sleep_for(std::chrono::microseconds(4000));
                bool again;
                { std::unique_lock<std::mutex> lock(lm->mMutexNewKFs); again = lm->mlNewKeyFrames.empty(); }
                if (again && lm->AcceptKeyFrames()) return;
            }
        }
        std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
}

static int runMain(int argc, char** argv) {
    if (argc < 6) { std::fprintf(stderr, "usage: oracle run <voc> <settings.yaml> <euroc folder> <name> [mono] [fast|seq]\n"); return 1; }
    std::string root = argv[4], name = argv[5];
    bool mono = false, fast = false, seq = false;
    for (int i = 6; i < argc; ++i) {
        std::string o = argv[i];
        if (o == "mono") mono = true;
        if (o == "fast") fast = true;
        if (o == "seq") { seq = true; fast = true; }
    }
    std::vector<long long> stamps;
    { std::ifstream f(root + "/timestamps.txt"); long long t; while (f >> t) stamps.push_back(t); }
    std::vector<std::vector<double>> imu;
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
    if (seq) { gBadImuWatch = new BadImuWatch(std::cout.rdbuf()); std::cout.rdbuf(gBadImuWatch); }
    System* sys = new System(argv[2], argv[3], mono ? System::MONOCULAR : System::IMU_MONOCULAR, false);
    LocalMapping* lm = sys->mpLocalMapper;
    size_t next = 0;
    while (next < imu.size() && imu[next][0] <= stamps[0] * 1e-9) ++next;
    if (next > 0) --next;
    std::vector<IMU::Point> held;
    bool started = false;
    double t0 = stamps[0] * 1e-9;
    Map* lastMap = nullptr;
    bool seenKF = false, seenImu = false, seen1 = false, seen2 = false;
    int located = 0, state = -1;
    for (size_t k = 0; k < stamps.size(); ++k) {
        cv::Mat im = readGray(root + "/mav0/cam0/data/" + std::to_string(stamps[k]) + ".png");
        double t = stamps[k] * 1e-9;
        std::vector<IMU::Point> samples;
        if (k > 0) while (next < imu.size() && imu[next][0] <= t) {
            const std::vector<double>& s = imu[next];
            samples.emplace_back(float(s[1]), float(s[2]), float(s[3]), float(s[4]), float(s[5]), float(s[6]), s[0]);
            ++next;
        }
        auto a = std::chrono::steady_clock::now();
        bool skip = false;
        if (!mono) {
            held.insert(held.end(), samples.begin(), samples.end());
            if (started && held.size() < 2) skip = true;
            else { samples.swap(held); held.clear(); started = true; }
        } else samples.clear();
        if (!skip) {
            sys->TrackMonocular(im.clone(), t, samples);
            state = sys->GetTrackingState();
            if (seq) {
                waitIdle(sys);
                if (gBadImuWatch->seen.exchange(false)) sys->mpLocalMapper->mbBadImu = true;
            }
        }
        if (state == Tracking::OK) ++located;
        Map* map = sys->mpAtlas->GetCurrentMap();
        char rel[32]; std::snprintf(rel, sizeof rel, "%.4f", t - t0);
        if (map != lastMap) { if (lastMap) std::printf("[lm] RESET %s\n", rel); lastMap = map; seenKF = seenImu = seen1 = seen2 = false; }
        if (!seenKF && map->KeyFramesInMap() > 0) { seenKF = true; std::printf("[lm] MAPINIT %s\n", rel); }
        if (!seenImu && map->isImuInitialized()) { seenImu = true; std::printf("[lm] IMUINIT %s\n", rel); }
        if (!seen1 && map->GetIniertialBA1()) { seen1 = true; std::printf("[lm] VIBA1 %s\n", rel); }
        if (!seen2 && map->GetIniertialBA2()) { seen2 = true; std::printf("[lm] VIBA2 %s\n", rel); }
        std::printf("F %s %d %d %ld %d %d %d %.4f %.4f %d %ld\n", rel, (int)lm->mbAcceptKeyFrames, lm->KeyframesInQueue(), (long)map->KeyFramesInMap(),
                    (int)map->isImuInitialized(), (int)map->GetIniertialBA1(), (int)map->GetIniertialBA2(), lm->mTinit, lm->GetCurrKFTime() - t0,
                    sys->mpTracker->mnMatchesInliers, (long)map->MapPointsInMap());
        std::fflush(stdout);
        double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - a).count();
        if (!fast && k + 1 < stamps.size()) {
            double wait = (stamps[k + 1] - stamps[k]) * 1e-9 - took;
            if (wait > 0) std::this_thread::sleep_for(std::chrono::duration<double>(wait));
        }
    }
    int maps = (int)sys->mpAtlas->CountMaps(), keyframes = (int)sys->mpAtlas->KeyFramesInMap();
    sys->Shutdown();
    sys->WaitForThreads(5);
    sys->SaveTrajectoryEuRoC("f_" + name + ".txt");
    sys->SaveKeyFrameTrajectoryEuRoC("kf_" + name + ".txt");
    std::printf("\nframes %zu, located %d, maps %d, keyframes %d\n", stamps.size(), located, maps, keyframes);
    std::fflush(stdout);
    std::_Exit(0);
}

// "stop": the stop / release / finish handshakes of the ORIGINAL threaded LocalMapping (its Run loop in
// the thread the System starts), step by step, with what Tracking, LoopClosing and System can observe
// after each step once the mapper thread has settled (polled until the expected change, at most 2 s,
// then 30 ms more): isStopped, stopRequested, isFinished, KeyframesInQueue, keyframes in the map and
// the return value of SetNotStop. main.swift "stop" runs the same steps on the sequential port (Run()
// standing for "the mapper thread had its turn") and on the port's threads mode (RunThread on a
// CppThread, OrbSlamOptions.threads) and compares with these lines.
//   oracle stop <voc> <settings.yaml> <image.png> <out.txt>
// AcceptKeyFrames is not compared: the C++ loop leaves it false while stopped (SetAcceptKeyFrames(false)
// at the top of the iteration that takes the Stop() branch) and toggles it every 3 ms when idle; the
// sequential port keeps it true when idle and stopped. Tracking reads it only after isStopped() /
// stopRequested() (NeedNewKeyFrame), so the difference is not observable.
static int stopMain(int argc, char** argv) {
    if (argc < 6) { std::fprintf(stderr, "usage: oracle stop <voc> <settings.yaml> <image.png> <out.txt>\n"); return 1; }
    System* sys = new System(argv[2], argv[3], System::MONOCULAR, false);
    LocalMapping* lm = sys->mpLocalMapper;
    Tracking* tr = sys->mpTracker;
    Atlas* atlas = sys->mpAtlas;
    cv::Mat im = readGray(argv[4]);
    if (im.empty()) { std::fprintf(stderr, "cannot read %s\n", argv[4]); return 1; }
    auto makeKF = [&](double t) {
        Frame* F = new Frame(im, t, tr->mpORBextractorLeft, sys->mpVocabulary, tr->mpCamera, tr->mDistCoef, tr->mbf, tr->mThDepth);
        F->SetPose(Sophus::SE3f());
        return new KeyFrame(*F, atlas->GetCurrentMap(), sys->mpKeyFrameDatabase);
    };
    std::FILE* out = std::fopen(argv[5], "w");
    auto settle = [&](std::function<bool()> done) {
        auto start = std::chrono::steady_clock::now();
        while (!done() && std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() < 2.0) usleep(1000);
        usleep(30000);
    };
    auto obs = [&](const char* step, int ret) {
        std::fprintf(out, "%s stopped %d req %d fin %d queue %d kfs %ld", step, (int)lm->isStopped(), (int)lm->stopRequested(),
                     (int)lm->isFinished(), lm->KeyframesInQueue(), (long)atlas->KeyFramesInMap());
        if (ret >= 0) std::fprintf(out, " ret %d", ret);
        std::fprintf(out, "\n");
    };
    settle([&] { return !lm->isFinished(); });
    obs("S0 start", -1);
    lm->RequestStop();
    settle([&] { return lm->isStopped(); });
    obs("S1 RequestStop", -1);
    int r = lm->SetNotStop(true);
    obs("S2 SetNotStop(true) while stopped", r);
    lm->InsertKeyFrame(makeKF(1.0));
    settle([&] { return false; });
    obs("S3 InsertKeyFrame while stopped", -1);
    lm->Release();
    settle([&] { return !lm->isStopped(); });
    obs("S4 Release", -1);
    r = lm->SetNotStop(true);
    obs("S5 SetNotStop(true)", r);
    lm->RequestStop();
    settle([&] { return false; });
    obs("S6 RequestStop with NotStop", -1);
    lm->InsertKeyFrame(makeKF(2.0));
    r = lm->SetNotStop(false);
    settle([&] { return lm->isStopped(); });
    obs("S7 InsertKeyFrame, SetNotStop(false)", r);
    lm->Release();
    settle([&] { return !lm->isStopped(); });
    obs("S8 Release", -1);
    // Keyframes queued when the stop is requested: the mapper finishes them first (stopRequested() is
    // true, so without local BA and KeyFrameCulling), then stops; Release then finds the queue empty.
    lm->InsertKeyFrame(makeKF(3.0));
    lm->InsertKeyFrame(makeKF(4.0));
    lm->RequestStop();
    settle([&] { return lm->isStopped(); });
    obs("S8a InsertKeyFrame x2, RequestStop", -1);
    lm->Release();
    settle([&] { return !lm->isStopped(); });
    obs("S8b Release", -1);
    lm->RequestStop();
    settle([&] { return lm->isStopped(); });
    obs("S9 RequestStop", -1);
    lm->RequestFinish();
    settle([&] { return lm->isFinished(); });
    obs("S10 RequestFinish while stopped", -1);
    lm->Release();
    settle([&] { return false; });
    obs("S11 Release after finish", -1);
    std::fclose(out);
    std::printf("[oracle] stop: done\n");
    std::fflush(stdout);
    std::_Exit(0);
}

int main(int argc, char** argv) {
    if (argc >= 2 && std::string(argv[1]) == "run") return runMain(argc, argv);
    if (argc >= 2 && std::string(argv[1]) == "stop") return stopMain(argc, argv);
    if (argc < 8 || std::string(argv[1]) != "replay") {
        std::fprintf(stderr, "usage: oracle replay <voc> <settings.yaml> <data folder> <trajectory> <mode> <out.txt> [full pass]\n"
                             "  mode: inertial | mono | inertial-init (our recordings, euroc layout + timestamps.txt),\n"
                             "        stereo | stereo-inertial | stereo-inertial-init (EuRoC / TUM-VI layout; two-camera if the settings say so),\n"
                             "        rgbd (TUM RGB-D; association file in $LM_ASSOC)\n");
        return 1;
    }
    std::string voc = argv[2], yaml = argv[3], root = argv[4], traj = argv[5], outPath = argv[7];
    std::string modeArg = argv[6];
    // Kinds: monocular recordings (the first check), stereo (pinhole rectified or two fisheye cameras)
    // and RGB-D; "-inertial" adds the IMU, "-init" InitializeIMU (see the header).
    enum Kind { MONO, STEREO, RGBD } kind = MONO;
    if (modeArg.compare(0, 6, "stereo") == 0) kind = STEREO;
    else if (modeArg == "rgbd") kind = RGBD;
    else if (modeArg != "inertial" && modeArg != "mono" && modeArg != "inertial-init") { std::fprintf(stderr, "unknown mode %s\n", modeArg.c_str()); return 1; }
    bool initMode = modeArg.size() > 5 && modeArg.compare(modeArg.size() - 5, 5, "-init") == 0;
    bool inertial = modeArg.find("inertial") != std::string::npos;
    long fullPass = argc > 8 ? std::atol(argv[8]) : -1;
    long maxKFs = getenv("LM_MAX_KFS") ? std::atol(getenv("LM_MAX_KFS")) : 150;

    // Frames (ns) and IMU samples (as mono_inertial.cpp reads them).
    std::vector<long long> stamps;
    std::vector<std::string> rgbFiles, depthFiles;   // RGB-D: per stamp
    std::vector<double> rgbTimes;
    if (kind == MONO) {
        std::ifstream f(root + "/timestamps.txt"); long long t; while (f >> t) stamps.push_back(t);
    } else if (kind == STEREO) {
        // mav0/cam0/data.csv: "<ns>,<ns>.png" (EuRoC, TUM-VI)
        std::ifstream f(root + "/mav0/cam0/data.csv");
        std::string line;
        while (std::getline(f, line)) { if (line.empty() || line[0] == '#') continue; stamps.push_back(std::atoll(line.c_str())); }
    } else {
        // association file: "<t rgb> rgb/<t>.png <t depth> depth/<t>.png" (TUM, seconds)
        const char* assoc = getenv("LM_ASSOC");
        if (!assoc) { std::fprintf(stderr, "rgbd: set LM_ASSOC to the association file\n"); return 1; }
        std::ifstream f(assoc);
        std::string line;
        while (std::getline(f, line)) {
            if (line.empty() || line[0] == '#') continue;
            std::stringstream ss(line);
            std::string ta, fa, td, fd;
            ss >> ta >> fa >> td >> fd;
            rgbTimes.push_back(std::strtod(ta.c_str(), nullptr)); rgbFiles.push_back(fa); depthFiles.push_back(fd);
        }
    }
    std::vector<IMU::Point> imu;
    if (kind != RGBD) {
        std::ifstream f(root + "/mav0/imu0/data.csv");
        std::string line;
        while (std::getline(f, line)) {
            if (line.empty() || line[0] == '#') continue;
            std::replace(line.begin(), line.end(), ',', ' ');
            std::stringstream ss(line);
            double t, gx, gy, gz, ax, ay, az;
            ss >> t >> gx >> gy >> gz >> ax >> ay >> az;
            imu.emplace_back(float(ax), float(ay), float(az), float(gx), float(gy), float(gz), t * 1e-9);
        }
    }
    // Trajectory: t tx ty tz qx qy qz qw, every 4th line a keyframe. Monocular / stereo: t in ns and
    // Twb (an IMU run of the C++: code/runs/<rec>/f_inertial.txt, reference/stereo_inertial_*/run1/f_*.txt),
    // matched to the image stamps within 2 ns (ours) or 1 us (the C++ writes 1e9 * t of a double, which
    // rounds TUM-VI's stamps by up to ~120 ns). RGB-D: TUM format, t in s, Twc (reference/rgbd_tum/<seq>/
    // run1/CameraTrajectory.txt), matched to the association's rgb times within 50 us.
    struct Pose { long long ns; long idx; double t; double v[7]; };
    std::vector<Pose> poses;
    {
        std::ifstream f(traj);
        std::string line;
        int k = 0;
        long long tol = kind == STEREO ? 1000 : 2;
        while (std::getline(f, line)) {
            if (line.empty() || line[0] == '#') continue;
            double t; Pose p;
            std::stringstream ss(line);
            ss >> t; for (double& x : p.v) ss >> x;
            if (k++ % 4 != 0) continue;
            if ((long)poses.size() >= maxKFs) break;
            if (kind == RGBD) {
                long best = -1;
                for (size_t i = 0; i < rgbTimes.size(); ++i) if (std::fabs(rgbTimes[i] - t) <= 5e-5) { best = (long)i; break; }
                if (best < 0) continue;
                p.idx = best; p.t = rgbTimes[best]; p.ns = 0;
            } else {
                long long ns = (long long)std::llround(t);
                long long best = -1;
                for (long long s : stamps) if (std::llabs(s - ns) <= tol) { best = s; break; }
                if (best < 0) continue;
                p.ns = best; p.idx = -1; p.t = best * 1e-9;
            }
            poses.push_back(p);
        }
    }

    gBumpSizes[0] = sizeof(KeyFrame); gBumpSizes[1] = sizeof(MapPoint); gBumpSizes[2] = sizeof(Map);
    System::eSensor sensor = kind == MONO ? (inertial ? System::IMU_MONOCULAR : System::MONOCULAR)
                           : kind == STEREO ? (inertial ? System::IMU_STEREO : System::STEREO)
                           : (inertial ? System::IMU_RGBD : System::RGBD);
    System* sys = new System(voc, yaml, sensor, false);
    LocalMapping* lm = sys->mpLocalMapper;
    LoopClosing* lc = sys->mpLoopCloser;
    lm->RequestFinish();
    lc->RequestFinish();
    while (!lm->isFinished() || !lc->isFinished()) usleep(1000);
    Tracking* tr = sys->mpTracker;
    Atlas* atlas = sys->mpAtlas;
    // Tbc (camera to IMU body) from the settings read with the IMU (the non-inertial Tracking has no
    // IMU calib); for rectified stereo it includes the rectification (Settings::precomputeRectificationMaps).
    Sophus::SE3f Tbc;
    if (kind == MONO) Tbc = Settings(yaml, System::IMU_MONOCULAR).Tbc();
    else if (kind == STEREO) Tbc = Settings(yaml, System::IMU_STEREO).Tbc();
    bool twoCams = tr->mpCamera2 != nullptr;
    if (kind == STEREO && !twoCams) { gFrameSize = sizeof(Frame); gFrameMbOffset = offsetof(Frame, mb); gFrameMb = tr->mbf / tr->mK.at<float>(0, 0); gFrameInit = &Frame::mbInitialComputations; }
    bool rectify = kind == STEREO && sys->settings_ && sys->settings_->needToRectify();

    std::FILE* out = std::fopen(outPath.c_str(), "w");
    if (!out) { std::fprintf(stderr, "cannot write %s\n", outPath.c_str()); return 1; }
    std::fprintf(out, "# replay %s keyframes %zu\n", modeArg.c_str(), poses.size());

    Frame* prevF = nullptr;
    KeyFrame* lastKF = nullptr;
    double lastT = 0;
    long pass = 0;
    bool addrOK = true;
    long nStereoMPs = 0;
    ORBmatcher search(0.8f, true);

    auto makeKF = [&](const Pose& p) -> KeyFrame* {
        double t = p.t;
        Frame* F = nullptr;
        if (kind == MONO) {
            cv::Mat im = readGray(root + "/mav0/cam0/data/" + std::to_string(p.ns) + ".png");
            if (im.empty()) { std::fprintf(stderr, "cannot read image %lld\n", p.ns); std::exit(1); }
            F = inertial
                ? new Frame(im, t, tr->mpORBextractorLeft, sys->mpVocabulary, tr->mpCamera, tr->mDistCoef, tr->mbf, tr->mThDepth, prevF, *tr->mpImuCalib)
                : new Frame(im, t, tr->mpORBextractorLeft, sys->mpVocabulary, tr->mpCamera, tr->mDistCoef, tr->mbf, tr->mThDepth);
        } else if (kind == STEREO) {
            cv::Mat imL = readGray(root + "/mav0/cam0/data/" + std::to_string(p.ns) + ".png");
            cv::Mat imR = readGray(root + "/mav0/cam1/data/" + std::to_string(p.ns) + ".png");
            if (imL.empty() || imR.empty()) { std::fprintf(stderr, "cannot read images %lld\n", p.ns); std::exit(1); }
            if (rectify) {
                // System::TrackStereo
                cv::Mat l, r;
                cv::remap(imL, l, sys->settings_->M1l(), sys->settings_->M2l(), cv::INTER_LINEAR);
                cv::remap(imR, r, sys->settings_->M1r(), sys->settings_->M2r(), cv::INTER_LINEAR);
                imL = l; imR = r;
            }
            // Tracking::GrabImageStereo
            if (!twoCams)
                F = inertial
                    ? new Frame(imL, imR, t, tr->mpORBextractorLeft, tr->mpORBextractorRight, sys->mpVocabulary, tr->mK, tr->mDistCoef, tr->mbf, tr->mThDepth, tr->mpCamera, prevF, *tr->mpImuCalib)
                    : new Frame(imL, imR, t, tr->mpORBextractorLeft, tr->mpORBextractorRight, sys->mpVocabulary, tr->mK, tr->mDistCoef, tr->mbf, tr->mThDepth, tr->mpCamera);
            else
                F = inertial
                    ? new Frame(imL, imR, t, tr->mpORBextractorLeft, tr->mpORBextractorRight, sys->mpVocabulary, tr->mK, tr->mDistCoef, tr->mbf, tr->mThDepth, tr->mpCamera, tr->mpCamera2, tr->mTlr, prevF, *tr->mpImuCalib)
                    : new Frame(imL, imR, t, tr->mpORBextractorLeft, tr->mpORBextractorRight, sys->mpVocabulary, tr->mK, tr->mDistCoef, tr->mbf, tr->mThDepth, tr->mpCamera, tr->mpCamera2, tr->mTlr);
            if (twoCams) {
                // Two-camera frames have mvuRight / mvDepth for the left keypoints only, but
                // LocalMapping reads them with right-camera indices too (KeyFrameCulling mvDepth[i],
                // CreateNewMapPoints mvuRight[idx]): past the end, undefined. Padded with what the port
                // reads there (mvuRight -1, mvDepth 0 since 5 Dec 2026, before -1), so that the C++ is
                // defined and the check bit-exact. (KeyFrameCulling's mvKeysRight[i]: see the keyframe below.)
                F->mvuRight.resize(F->N, -1.0f);
                F->mvDepth.resize(F->N, 0.0f);
            }
        } else {
            cv::Mat im = readGray(root + "/" + rgbFiles[p.idx]);
            cv::Mat depth = readDepth16(root + "/" + depthFiles[p.idx]);
            if (im.empty() || depth.empty()) { std::fprintf(stderr, "cannot read %s\n", rgbFiles[p.idx].c_str()); std::exit(1); }
            // Tracking::GrabImageRGBD
            if ((std::fabs(tr->mDepthMapFactor - 1.0f) > 1e-5) || depth.type() != CV_32F) depth.convertTo(depth, CV_32F, tr->mDepthMapFactor);
            F = new Frame(im, depth, t, tr->mpORBextractorLeft, sys->mpVocabulary, tr->mK, tr->mDistCoef, tr->mbf, tr->mThDepth, tr->mpCamera);
        }
        if (const char* dump = getenv("LM_DUMP_FRAMES")) {
            // debugging aid: the frame as LocalMapping gets it (main.swift writes the same)
            std::FILE* fd = std::fopen(dump, "a");
            std::fprintf(fd, "F %.9f N %d Nleft %d\n", t, F->N, F->Nleft);
            for (int i = 0; i < F->N; ++i) {
                const cv::KeyPoint& kp = (F->Nleft == -1 || i < F->Nleft) ? F->mvKeys[i] : F->mvKeysRight[i - F->Nleft];
                const cv::KeyPoint& ku = F->Nleft == -1 ? F->mvKeysUn[i] : kp;
                std::fprintf(fd, "%d %08x %08x %08x %08x %d %08x %08x\n", i, fb(kp.pt.x), fb(kp.pt.y), fb(ku.pt.x), fb(ku.pt.y), kp.octave,
                             i < (int)F->mvuRight.size() ? fb(F->mvuRight[i]) : 0u, i < (int)F->mvDepth.size() ? fb(F->mvDepth[i]) : 0u);
            }
            std::fclose(fd);
        }
        Eigen::Quaternionf q(float(p.v[6]), float(p.v[3]), float(p.v[4]), float(p.v[5]));
        Sophus::SE3f Tx(q, Eigen::Vector3f(float(p.v[0]), float(p.v[1]), float(p.v[2])));
        Sophus::SE3f Tcw = kind == RGBD ? Tx.inverse() : (Tx * Tbc).inverse();
        F->SetPose(Tcw);
        // Local search (fixed, see the header).
        std::vector<MapPoint*> all = atlas->GetCurrentMap()->GetAllMapPoints();
        std::sort(all.begin(), all.end(), [](MapPoint* a, MapPoint* b) { return a->mnId < b->mnId; });
        std::vector<MapPoint*> cand;
        for (MapPoint* m : all) {
            if (m->isBad()) continue;
            if (F->isInFrustum(m, 0.5f)) { m->IncreaseVisible(); cand.push_back(m); }
        }
        search.SearchByProjection(*F, cand, 3);
        for (MapPoint* m : F->mvpMapPoints) if (m) m->IncreaseFound();
        if (inertial && lastKF) {
            IMU::Preintegrated* pre = new IMU::Preintegrated(IMU::Bias(), *tr->mpImuCalib);
            std::vector<const IMU::Point*> win;
            for (const IMU::Point& s : imu) if (s.t > lastT && s.t <= t) win.push_back(&s);
            for (size_t i = 0; i + 1 < win.size(); ++i)
                pre->IntegrateNewMeasurement(win[i]->a, win[i]->w, float(win[i + 1]->t - win[i]->t));
            F->mpImuPreintegrated = pre;
        }
        KeyFrame* kf = new KeyFrame(*F, atlas->GetCurrentMap(), sys->mpKeyFrameDatabase);
        if (twoCams) {
            // KeyFrameCulling reads mvKeysRight[i] for i >= NLeft, past the end for i >= NRight (5 Dec 2026):
            // the keyframe's buffer gets capacity N and the slots [NRight, N) hold mvKeysRight[i - NLeft], the
            // keypoint the port reads there. The size stays NRight: BundleAdjustment / FullInertialBA test
            // `rightIndex < mvKeysRight.size()` with the unshifted index, which must not change.
            std::vector<cv::KeyPoint>& vr = const_cast<std::vector<cv::KeyPoint>&>(kf->mvKeysRight);
            vr.reserve(kf->N);
            cv::KeyPoint* d = vr.data();
            for (int j = std::max((int)vr.size(), kf->NLeft); j < kf->N; ++j) new (d + j) cv::KeyPoint(d[j - kf->NLeft]);   // only i >= NLeft is read
        }
        if (lastKF) { kf->mPrevKF = lastKF; lastKF->mNextKF = kf; }
        if (kind != MONO) {
            Map* map = atlas->GetCurrentMap();
            if (!lastKF) {
                // Tracking::StereoInitialization: a map point for every keypoint with depth (stereo
                // match), the keyframe in the map.
                atlas->AddKeyFrame(kf);
                if (!twoCams) {
                    for (int i = 0; i < F->N; i++) {
                        float z = F->mvDepth[i];
                        if (z > 0) {
                            Eigen::Vector3f x3D;
                            F->UnprojectStereo(i, x3D);
                            MapPoint* pNewMP = new MapPoint(x3D, kf, map);
                            pNewMP->AddObservation(kf, i);
                            kf->AddMapPoint(pNewMP, i);
                            pNewMP->ComputeDistinctiveDescriptors();
                            pNewMP->UpdateNormalAndDepth();
                            atlas->AddMapPoint(pNewMP);
                            F->mvpMapPoints[i] = pNewMP;
                            ++nStereoMPs;
                        }
                    }
                } else {
                    for (int i = 0; i < F->Nleft; i++) {
                        int rightIndex = F->mvLeftToRightMatch[i];
                        if (rightIndex != -1) {
                            Eigen::Vector3f x3D = F->mvStereo3Dpoints[i];
                            MapPoint* pNewMP = new MapPoint(x3D, kf, map);
                            pNewMP->AddObservation(kf, i);
                            pNewMP->AddObservation(kf, rightIndex + F->Nleft);
                            kf->AddMapPoint(pNewMP, i);
                            kf->AddMapPoint(pNewMP, rightIndex + F->Nleft);
                            pNewMP->ComputeDistinctiveDescriptors();
                            pNewMP->UpdateNormalAndDepth();
                            atlas->AddMapPoint(pNewMP);
                            F->mvpMapPoints[i] = pNewMP;
                            F->mvpMapPoints[rightIndex + F->Nleft] = pNewMP;
                            ++nStereoMPs;
                        }
                    }
                }
            } else {
                // Tracking::CreateNewKeyFrame, stereo / RGB-D part: the close points (by measured depth)
                // that have no map point get one, at least the 100 closest.
                F->UpdatePoseMatrices();
                int maxPoint = 100;
                std::vector<std::pair<float, int> > vDepthIdx;
                int N = (F->Nleft != -1) ? F->Nleft : F->N;
                vDepthIdx.reserve(F->N);
                for (int i = 0; i < N; i++) {
                    float z = F->mvDepth[i];
                    if (z > 0) vDepthIdx.push_back(std::make_pair(z, i));
                }
                if (!vDepthIdx.empty()) {
                    std::sort(vDepthIdx.begin(), vDepthIdx.end());
                    int nPoints = 0;
                    for (size_t j = 0; j < vDepthIdx.size(); j++) {
                        int i = vDepthIdx[j].second;
                        bool bCreateNew = false;
                        MapPoint* pMP = F->mvpMapPoints[i];
                        if (!pMP) bCreateNew = true;
                        else if (pMP->Observations() < 1) { bCreateNew = true; F->mvpMapPoints[i] = nullptr; }
                        if (bCreateNew) {
                            Eigen::Vector3f x3D;
                            if (F->Nleft == -1) F->UnprojectStereo(i, x3D);
                            else x3D = F->UnprojectStereoFishEye(i);
                            MapPoint* pNewMP = new MapPoint(x3D, kf, map);
                            pNewMP->AddObservation(kf, i);
                            if (F->Nleft != -1 && F->mvLeftToRightMatch[i] >= 0) {
                                F->mvpMapPoints[F->Nleft + F->mvLeftToRightMatch[i]] = pNewMP;
                                pNewMP->AddObservation(kf, F->Nleft + F->mvLeftToRightMatch[i]);
                                kf->AddMapPoint(pNewMP, F->Nleft + F->mvLeftToRightMatch[i]);
                            }
                            kf->AddMapPoint(pNewMP, i);
                            pNewMP->ComputeDistinctiveDescriptors();
                            pNewMP->UpdateNormalAndDepth();
                            atlas->AddMapPoint(pNewMP);
                            F->mvpMapPoints[i] = pNewMP;
                            nPoints++;
                            ++nStereoMPs;
                        } else {
                            nPoints++;
                        }
                        if (vDepthIdx[j].first > tr->mThDepth && nPoints > maxPoint) break;
                    }
                }
            }
        }
        if (!lastKF) atlas->GetCurrentMap()->mvpKeyFrameOrigins.push_back(kf);   // as CreateInitialMapMonocular / StereoInitialization
        lastKF = kf; lastT = t; prevF = F;
        return kf;
    };
    auto runPass = [&]() {
        bool savedInertial = lm->mbInertial, savedMonocular = lm->mbMonocular;
        if (kind == MONO && (pass < 2 || atlas->GetCurrentMap()->MapPointsInMap() == 0)) { lm->mbInertial = true; lm->mbMonocular = false; }
        lm->ProcessNewKeyFrame();
        lm->MapPointCulling();
        lm->CreateNewMapPoints();
        lm->mbAbortBA = false;
        if (!lm->CheckNewKeyFrames()) lm->SearchInNeighbors();
        if (!lm->CheckNewKeyFrames() && !lm->stopRequested()) lm->KeyFrameCulling();
        lm->mbInertial = savedInertial; lm->mbMonocular = savedMonocular;
        uint64_t h = 1469598103934665603ULL;
        size_t nLines = stateLines(atlas, lm, [&](const char* l, size_t n) { h = fnv(h, l, n); });
        addrOK = addrOK && addressOrderIsIdOrder(atlas);
        if (getenv("LM_DEBUG")) std::fprintf(stderr, "pass %ld arena %.2f GB\n", pass, gUsed.load() / 1e9);
        std::fprintf(out, "P %ld kf %lu lines %zu digest %016llx\n", pass, lm->mpCurrentKeyFrame->mnId, nLines, (unsigned long long)h);
        if (pass == fullPass) stateLines(atlas, lm, [&](const char* l, size_t n) { std::fwrite(l, 1, n, out); std::fputc('\n', out); });
        ++pass;
    };

    // inertial-init: LocalMapping::InitializeIMU(1e2, 1e10, true) after every pass, as Run calls it,
    // until the map is IMU-initialised; then the state with decimal numbers and the replay ends.
    bool initDone = false;
    auto tryInit = [&]() {
        if (!initMode || initDone || atlas->isImuInitialized()) return;
        // The Tracking's frames as UpdateFrameIMU needs them: no keyframe / preintegration of their own
        // (so it only sets their bias), mCurrentFrame preintegrated (it waits for that; the default
        // Frame has no IMU mutex).
        for (Frame* f : {&tr->mCurrentFrame, &tr->mLastFrame}) { f->mpLastKeyFrame = nullptr; f->mpImuPreintegrated = nullptr; }
        if (!tr->mCurrentFrame.mpMutexImu) tr->mCurrentFrame.mpMutexImu = new std::mutex();
        tr->mCurrentFrame.setIntegrated();
        if (getenv("LM_PERTURB")) {
            // sensitivity probe (README): LM_PERTURB=1 moves the first map point by one float ulp in x
            // before InitializeIMU; LM_PERTURB=every<k> every k-th map point (rounding differences
            // spread over the map, as between the port and the C++; every map point, k = 1, makes the
            // C++ FullInertialBA crash on EuRoC MH_01)
            std::string pm = getenv("LM_PERTURB");
            long every = pm.compare(0, 5, "every") == 0 ? std::max(1L, std::atol(pm.c_str() + 5)) : 0;
            std::vector<MapPoint*> mps = atlas->GetCurrentMap()->GetAllMapPoints();
            std::sort(mps.begin(), mps.end(), [](MapPoint* a, MapPoint* b) { return a->mnId < b->mnId; });
            long idx = 0;
            for (MapPoint* m : mps) if (!m->isBad()) {
                if (every == 0 || idx++ % every == 0) {
                    Eigen::Vector3f X = m->GetWorldPos();
                    X(0) = std::nextafter(X(0), INFINITY);
                    m->SetWorldPos(X);
                }
                if (every == 0) break;
            }
        }
        // as Run: InitializeIMU(1e2, 1e10, true) for IMU-monocular, (1e2, 1e5, true) otherwise
        if (lm->mbMonocular) lm->InitializeIMU(1e2, 1e10, true); else lm->InitializeIMU(1e2, 1e5, true);
        if (!atlas->isImuInitialized()) return;
        initDone = true;
        std::fprintf(out, "INIT pass %ld kf %lu\n", pass - 1, lm->mpCurrentKeyFrame->mnId);
        std::fprintf(out, "S %.17g", lm->mScale);
        for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) std::fprintf(out, " %.17g", lm->mRwg(r, c));
        for (int r = 0; r < 3; ++r) std::fprintf(out, " %.17g", lm->mbg(r));
        for (int r = 0; r < 3; ++r) std::fprintf(out, " %.17g", lm->mba(r));
        std::fprintf(out, "\n");
        std::vector<KeyFrame*> kfs = atlas->GetCurrentMap()->GetAllKeyFrames();
        std::sort(kfs.begin(), kfs.end(), [](KeyFrame* a, KeyFrame* b) { return a->mnId < b->mnId; });
        for (KeyFrame* k : kfs) {
            Sophus::SE3f T = k->GetPoseInverse();
            Eigen::Vector3f t = T.translation(), v = k->GetVelocity();
            Eigen::Matrix3f R = T.rotationMatrix();
            IMU::Bias b = k->GetImuBias();
            std::fprintf(out, "IK %lu %d %d", k->mnId, (int)k->isBad(), (int)k->bImu);
            for (int r = 0; r < 3; ++r) std::fprintf(out, " %.9g", t(r));
            for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) std::fprintf(out, " %.9g", R(r, c));
            for (int r = 0; r < 3; ++r) std::fprintf(out, " %.9g", v(r));
            std::fprintf(out, " %.9g %.9g %.9g %.9g %.9g %.9g\n", b.bax, b.bay, b.baz, b.bwx, b.bwy, b.bwz);
        }
        std::vector<MapPoint*> mps = atlas->GetCurrentMap()->GetAllMapPoints();
        std::sort(mps.begin(), mps.end(), [](MapPoint* a, MapPoint* b) { return a->mnId < b->mnId; });
        for (MapPoint* m : mps) {
            Eigen::Vector3f X = m->GetWorldPos();
            std::fprintf(out, "IM %lu %d %.9g %.9g %.9g\n", m->mnId, (int)m->isBad(), X(0), X(1), X(2));
        }
    };

    size_t j = 0;
    while (j < poses.size() && !initDone) {
        bool two = (j == 0) || (j % 10 == 5);
        if (two && j + 1 < poses.size()) {
            KeyFrame* a = makeKF(poses[j]);
            KeyFrame* b = makeKF(poses[j + 1]);
            lm->InsertKeyFrame(a); lm->InsertKeyFrame(b);
            runPass(); tryInit(); if (!initDone) { runPass(); tryInit(); }
            j += 2;
        } else {
            lm->InsertKeyFrame(makeKF(poses[j]));
            runPass(); tryInit();
            j += 1;
        }
    }
    size_t nFinal = stateLines(atlas, lm, [](const char*, size_t) {});
    if (!initMode) {
        std::fprintf(out, "FINAL %zu\n", nFinal);
        stateLines(atlas, lm, [&](const char* l, size_t n) { std::fwrite(l, 1, n, out); std::fputc('\n', out); });
    }
    std::fclose(out);
    std::printf("[oracle] %s: %ld passes, %zu keyframes and map points in the final state, %ld stereo / depth map points made by the replay%s; ADDRESS ORDER == ID ORDER: %s (arena %.2f GB)\n",
                modeArg.c_str(), pass, nFinal - 1, nStereoMPs, twoCams ? " (two cameras)" : "", addrOK ? "yes" : "no", gUsed.load() / 1e9);
    std::fflush(stdout);
    std::_Exit(0);
}
