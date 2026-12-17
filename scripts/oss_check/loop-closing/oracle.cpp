//
//  oracle.cpp  (scripts/oss_check/loop-closing)  -> lc_oracle
//  phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), unit "loop-closing"
//  (LoopClosing.swift: Run, NewDetectCommonRegions, DetectAndReffineSim3FromLastKF,
//  DetectCommonRegionsFromBoW, DetectCommonRegionsFromLastKF, FindMatchesByProjection, SearchAndFuse,
//  CorrectLoop, MergeLocal, RunGlobalBundleAdjustment).
//
//  The C++ side of a dump-and-replay check. It runs the ORIGINAL ORB-SLAM3 of the C++ ORB-SLAM3 static
//  library (~/.orbslam3-upstream/build/macos/liborbslam3.a) on the first <nframes> frames of a real
//  recording (EuRoC layout + orbslam3.yaml; MONOCULAR, or IMU_MONOCULAR with the real IMU samples),
//  paced in real time like mono_inertial (or as fast as possible with "fast"), then Shutdown +
//  WaitForThreads. Then it
//    1. processes what the finished local mapper still holds in its queue (EmptyQueue) and resets every
//       marker the port's freshly built objects start with (query / BA / fuse / correction markers,
//       mTcwGBA, mTcwMerge, ...), so that both sides start from the same state;
//    2. writes the whole Atlas to <outdir>/dump.bin: every map (flags, origins, keyframe and map point
//       sets in their std::set order), every keyframe reachable from them (raw pose, keypoints mvKeys /
//       mvKeysUn, descriptors, BoW and feature vectors, grid, map point matches, covisibility map and
//       ordered list, spanning tree, loop / merge edges, flags, IMU data incl. the preintegration),
//       every map point (position, normal, descriptor, distances, reference keyframe, observations,
//       counters), the KeyFrameDatabase's inverted file (list order), the static Frame calibration, the
//       camera, the id counters;
//    3. builds the test cases (<outdir>/cases.bin), each a list of steps on the loop closer:
//         seqall     ("nolc" only) the run keeps the loop closer inactive (mbActiveLC = false: the
//                    ORIGINAL NewDetectCommonRegions returns at once, so every keyframe stays queued and
//                    the KeyFrameDatabase stays empty); the case replays the whole queue in its order
//                    (good keyframes) on the activated loop closer: InsertKeyFrame + Run() each. This is
//                    the loop closing of the real run, keyframe by keyframe, on the final map: the real
//                    "*Loop detected" / "*Merge detected" with CorrectLoop + GBA / MergeLocal happen here;
//         seq        (not "nolc") a fresh loop closer gets the last keyframes of the newest map (and, with more than
//                    one map, every keyframe of the newest map) one by one: InsertKeyFrame + Run() (the
//                    replayed keyframes are first erased from the KeyFrameDatabase, Run adds them back).
//                    A real loop / merge is detected here if the data has one;
//         floop      "forced loop": the loop closer's state is set as after two consecutive
//                    detections (mnLoopNumCoincidences = 2) of a pseudo loop: current keyframe X, matched
//                    keyframe Z = an older keyframe of the same map whose neighbourhood has the most
//                    map points that FindMatchesByProjection finds in X with X's own pose (same place,
//                    other time, at least 100 matches), mg2oLoopSlw = the previous keyframe's pose
//                    perturbed by a small Sim3; then X and its two successors are inserted + Run():
//                    DetectAndReffineSim3FromLastKF -> "*Loop detected" -> CorrectLoop -> essential
//                    graph (Sim3 or 4DoF) -> global BA (thread joined at once), then two normal runs;
//         floopfail  the same with a large perturbation (DetectAndReffine fails: mnLoopNumNotFound path)
//                    and with mnLoopNumNotFound = 1 (the reset path);
//         cloop      CorrectLoop() called directly with mg2oLoopScw = X's pose perturbed by a Sim3 with
//                    scale 1.02 and the matches of FindMatchesByProjection(X, Z) as mvpLoopMatchedMPs;
//         cloopany   (no pseudo loop found) the same CorrectLoop() between the biggest map's newest keyframe
//                    and its oldest keyframe at least 20 ids older that is not covisible;
//         merge      (MONOCULAR, at least two maps) MergeLocal() called directly: current keyframe = the
//                    newest map's newest keyframe, merge keyframe = a keyframe of the other map,
//                    mg2oMergeScw = that keyframe's pose (scale 0.9);
//       Each case runs in a fork() of the process (a private copy of the whole state) with the DUtils
//       random generator seeded; Run() is the ORIGINAL LoopClosing::Run (mbFinishRequested is set by
//       Shutdown, so one call processes one queued keyframe); the GBA thread that CorrectLoop starts is
//       joined right after the call. The child writes <outdir>/res_<k>.bin: the loop closer's state after
//       every step and the complete state of the atlas afterwards.
//  KeyFrame, MapPoint and Map objects are allocated from a bump arena (malloc defined in this
//  executable for blocks of exactly their size), so std::set / std::map keyed by these pointers iterate
//  in creation (= mnId) order, which is the order of the port's RefSet / RefMap (PORTING.md section 4);
//  dump.bin records whether that holds (it is checked again for every container on the way).
//
//  Extensions (second workflow, 4 Dec 2026):
//    - public data: "rgbd" (TUM RGB-D, upstream's association file assoc=<file>, RGB-D with mbFixScale: the
//      fixed-scale Sim3Solver / OptimizeSim3 / essential graph), "mono" with ts=<file> and "clahe" (TUM-VI
//      room1, KannalaBrandt8 camera, the CLAHE of upstream's mono_tum_vi), paced in real time;
//    - split=<a>:<b> (E8, several sessions in one atlas): frames [0, a), System::ChangeDataset (a new map,
//      the second session), frames [b, end); with nolc the seqall replay merges the second session into the
//      first map, as ORB-SLAM3 does;
//    - seqall_loaded (several maps, nolc): Atlas::PreSave + Atlas::PostLoad in place (what System::LoadAtlas
//      does around the archive, PostLoad putting every saved keyframe into the KeyFrameDatabase), then the
//      newest map's keyframes are taken out of the database and replayed: a merge into a loaded map.
//      Before PreSave the observations by keyframes that are bad or not in the point's map are erased
//      ("pre-clean", the Swift side does the same): MapPoint::PreSave erases from mObservations while it
//      iterates it and Map::PreSave's range-for over mspMapPoints can erase its current point (undefined
//      behaviour; it crashed the case with SIGSEGV on room1-split and 76f5cdbb01). LC_NOPRECLEAN=1 skips it.
//      A crashing case prints a backtrace (signal handler in the case's fork);
//    - *_gbarun: the first direct CorrectLoop case and the merge case with a global BA marked as running
//      (the "abort the running GBA" branches and MergeLocal's relaunch of the GBA);
//    - *_ulp1: every direct CorrectLoop / MergeLocal case (gbarun included) again with t.x of mg2oLoopScw /
//      mg2oMergeScw moved by one ulp: the C++'s own 1-ulp sensitivity, by which lc_check judges a BA case
//      that differs by more than 1e-4 (PORTING.md, optimizer-inertial);
//    - fn.bin: per-function tests of Sim3Solver (RANSAC, fixed and free scale) and Optimizer::OptimizeSim3
//      (fixed and free scale) on keyframe pairs of the dump (see writeFnTests).
//    The loop closer state written after every step also has mnFullBAIdx and mbStopGBA.
//  Usage:  lc_oracle <ORBvoc.bin> <settings.yaml> <data folder> <nframes> <outdir> [mono|rgbd] [fast] [nolc]
//                    [ts=<file>] [assoc=<file>] [clahe] [split=<a>:<b>]
//          (nframes 0 = all; nolc: loop closer inactive during the run, then the seqall case).
//  Diagnostics: LC_DIAG=1 prints, for the pseudo loops, the projection and OptimizeSim3 counts. Build: build.sh in this folder; main.swift (lc_check) replays the cases.
//
//  This program uses ORB-SLAM3 and is therefore under the GNU General Public License, version 3
//  or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez
//  Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  DBoW2: BSD licence, Copyright (C) 2012 Dorian Galvez-Lopez, University of Zaragoza.
//  g2o: BSD licence, Copyright (C) 2011 Rainer Kuemmerle, Giorgio Grisetti, Hauke Strasdat,
//  Kurt Konolige, and Wolfram Burgard. Sophus: MIT licence.
//
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <list>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>
#include <unistd.h>
#include <execinfo.h>
#include <signal.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <malloc/malloc.h>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <opencv2/core/core.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/features2d/features2d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <sophus/se3.hpp>
#include <sophus/sim3.hpp>
#include <boost/serialization/base_object.hpp>
#include <boost/serialization/export.hpp>
#include <boost/serialization/list.hpp>
#include <boost/serialization/map.hpp>
#include <boost/serialization/serialization.hpp>
#include <boost/serialization/vector.hpp>
#include <boost/serialization/set.hpp>
#include <boost/serialization/string.hpp>
#include <boost/serialization/array.hpp>
#include <boost/algorithm/string.hpp>
#include <ImageIO/ImageIO.h>
#include <CoreGraphics/CoreGraphics.h>
#include "Thirdparty/g2o/g2o/types/types_seven_dof_expmap.h"
#include "Thirdparty/g2o/g2o/types/types_six_dof_expmap.h"
#include "Thirdparty/DBoW2/DBoW2/BowVector.h"
#include "Thirdparty/DBoW2/DBoW2/FeatureVector.h"
#include "Thirdparty/DBoW2/DUtils/Random.h"
#include "SerializationUtils.h"
#include "Converter.h"
#include "ORBVocabulary.h"

// Private members are read and set directly; the access specifiers do not change the class layout.
#define private public
#define protected public
#include "System.h"
#include "Tracking.h"
#include "LocalMapping.h"
#include "LoopClosing.h"
#include "KeyFrameDatabase.h"
#include "Atlas.h"
#include "Map.h"
#include "KeyFrame.h"
#include "MapPoint.h"
#include "Frame.h"
#include "ImuTypes.h"
#include "G2oTypes.h"
#include "Optimizer.h"
#include "Sim3Solver.h"
#include "CameraModels/GeometricCamera.h"
#include "CameraModels/Pinhole.h"
#include "CameraModels/KannalaBrandt8.h"
#undef private
#undef protected

using namespace std;
using namespace ORB_SLAM3;

// MARK: - allocation in id order (see the header)
static char* gArena = nullptr;
static const size_t ARENA_SIZE = size_t(16) << 30;
static std::atomic<size_t> gArenaOff{0};
static size_t gSizeKF = 0, gSizeMP = 0, gSizeMap = 0;
extern "C" void* malloc(size_t n) {
    if (gArena && n != 0 && (n == gSizeKF || n == gSizeMP || n == gSizeMap)) {
        size_t sz = (n + 63) & ~size_t(63);
        size_t off = gArenaOff.fetch_add(sz);
        if (off + sz <= ARENA_SIZE) return gArena + off;
    }
    return malloc_zone_malloc(malloc_default_zone(), n);
}
extern "C" void free(void* p) {
    if (!p) return;
    if (gArena && (char*)p >= gArena && (char*)p < gArena + ARENA_SIZE) return;
    malloc_zone_t* z = malloc_zone_from_ptr(p);
    malloc_zone_free(z ? z : malloc_default_zone(), p);
}
static void initArena() {
    gSizeKF = sizeof(KeyFrame);
    gSizeMP = sizeof(MapPoint);
    gSizeMap = sizeof(Map);
    void* a = mmap(nullptr, ARENA_SIZE, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANON | MAP_NORESERVE, -1, 0);
    if (a == MAP_FAILED) { perror("mmap"); exit(2); }
    gArena = (char*)a;
}
static bool inArena(const void* p) { return gArena && (const char*)p >= gArena && (const char*)p < gArena + ARENA_SIZE; }

// MARK: - images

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

// MARK: - binary output (int64 / float32 / float64, little endian)

struct Out {
    vector<uint8_t> b;
    void i(long long v) { int64_t x = v; app(&x, 8); }
    void s(float v) { app(&v, 4); }
    void d(double v) { app(&v, 8); }
    void app(const void* p, size_t n) { const uint8_t* c = (const uint8_t*)p; b.insert(b.end(), c, c + n); }
    void tag(const char* t) { app(t, 8); }
    void v3f(const Eigen::Vector3f& v) { s(v.x()); s(v.y()); s(v.z()); }
    void m3f(const Eigen::Matrix3f& m) { for (int c = 0; c < 3; ++c) for (int r = 0; r < 3; ++r) s(m(r, c)); }
    void se3f(const Sophus::SE3f& T) {
        const Eigen::Quaternionf& q = T.unit_quaternion();
        s(q.x()); s(q.y()); s(q.z()); s(q.w());
        v3f(T.translation());
    }
    void sim3(const g2o::Sim3& S) {
        const Eigen::Quaterniond& q = S.rotation();
        d(q.x()); d(q.y()); d(q.z()); d(q.w());
        d(S.translation().x()); d(S.translation().y()); d(S.translation().z()); d(S.scale());
    }
    void bias(const IMU::Bias& b) { s(b.bax); s(b.bay); s(b.baz); s(b.bwx); s(b.bwy); s(b.bwz); }
    void calib(const IMU::Calib& c) {
        se3f(c.mTcb); se3f(c.mTbc);
        for (int k = 0; k < 6; ++k) s(c.Cov.diagonal()(k));
        for (int k = 0; k < 6; ++k) s(c.CovWalk.diagonal()(k));
        i(c.mbIsSet ? 1 : 0);
    }
    void preint(IMU::Preintegrated* p) {
        if (!p) { i(0); return; }
        i(1);
        s(p->dT);
        for (int c = 0; c < 15; ++c) for (int r = 0; r < 15; ++r) s(p->C(r, c));
        for (int c = 0; c < 15; ++c) for (int r = 0; r < 15; ++r) s(p->Info(r, c));
        for (int k = 0; k < 6; ++k) s(p->Nga.diagonal()(k));
        for (int k = 0; k < 6; ++k) s(p->NgaWalk.diagonal()(k));
        bias(p->b);
        m3f(p->dR); v3f(p->dV); v3f(p->dP);
        m3f(p->JRg); m3f(p->JVg); m3f(p->JVa); m3f(p->JPg); m3f(p->JPa);
        v3f(p->avgA); v3f(p->avgW);
        bias(p->bu);
        for (int k = 0; k < 6; ++k) s(p->db(k));
        i((long long)p->mvMeasurements.size());
        for (auto& m : p->mvMeasurements) { v3f(m.a); v3f(m.w); s(m.t); }
    }
    bool save(const string& p) {
        FILE* fp = fopen(p.c_str(), "wb"); if (!fp) return false;
        size_t w = fwrite(b.data(), 1, b.size(), fp); fclose(fp); return w == b.size();
    }
};

static long long idOf(KeyFrame* p) { return p ? (long long)p->mnId : -1; }
static long long idOf(MapPoint* p) { return p ? (long long)p->mnId : -1; }

// MARK: - the state

static System* gSys = nullptr;
static vector<Map*> gMaps;              // atlas maps + bad maps, in creation (address) order
static map<Map*, long long> gMapRank;   // creation rank = the port's mnCreationId
static vector<KeyFrame*> gKFs;          // closure, by mnId
static vector<MapPoint*> gMPs;          // closure, by mnId
static map<unsigned long, KeyFrame*> gKFById;
static map<unsigned long, MapPoint*> gMPById;
static bool gOrderOK = true;
static bool gNoLC = false;              // "nolc": the run keeps the loop closer inactive (mbActiveLC = false)
static int gSensor = System::IMU_MONOCULAR;   // System::eSensor of the run
static bool gFixScale = false;          // the loop closer's mbFixScale (every sensor but the monocular ones)
static bool gImuSensor = true;
static vector<KeyFrame*> gQueue;        // the loop closer's queue at the end of the run            // every pointer-keyed container iterated in id order
static string gOrderNote;

static long long mapRank(Map* m) {
    if (!m) return -1;
    auto it = gMapRank.find(m);
    if (it == gMapRank.end()) { fprintf(stderr, "unknown map %p\n", (void*)m); _exit(4); }
    return it->second;
}

template <class C, class F>
static void checkOrder(const C& c, F key, const char* what) {
    long long last = -1;
    for (auto& e : c) {
        long long k = key(e);
        if (k < last) { if (gOrderOK) { gOrderNote = what; } gOrderOK = false; }
        last = k;
    }
}

static void collect() {
    Atlas* A = gSys->mpAtlas;
    set<Map*> maps(A->mspMaps.begin(), A->mspMaps.end());
    maps.insert(A->mspBadMaps.begin(), A->mspBadMaps.end());
    set<KeyFrame*> kfs; set<MapPoint*> mps;
    vector<KeyFrame*> qk; vector<MapPoint*> qm;
    auto addK = [&](KeyFrame* k) { if (k && kfs.insert(k).second) qk.push_back(k); };
    auto addM = [&](MapPoint* p) { if (p && mps.insert(p).second) qm.push_back(p); };
    set<Map*> expanded;   // maps whose contents are in the closure (maps found on the way are expanded too)
    auto expand = [&]() {
        bool any = false;
        for (Map* m : maps) {
            if (!expanded.insert(m).second) continue;
            any = true;
            for (KeyFrame* k : m->mspKeyFrames) addK(k);
            for (MapPoint* p : m->mspMapPoints) addM(p);
            for (KeyFrame* k : m->mvpKeyFrameOrigins) addK(k);
            addK(m->mpKFinitial); addK(m->mpKFlowerID); addK(m->mpFirstRegionKF);
            for (MapPoint* p : m->mvpReferenceMapPoints) addM(p);
        }
        return any;
    };
    expand();
    for (KeyFrame* k : gQueue) addK(k);
    addK(gSys->mpTracker->mpLastKeyFrame);
    for (auto& l : gSys->mpKeyFrameDatabase->mvInvertedFile) for (KeyFrame* k : l) addK(k);
    do {
        while (!qk.empty() || !qm.empty()) {
            if (!qk.empty()) {
                KeyFrame* k = qk.back(); qk.pop_back();
                for (MapPoint* p : k->mvpMapPoints) addM(p);
                for (auto& c : k->mConnectedKeyFrameWeights) addK(c.first);
                for (KeyFrame* c : k->mvpOrderedConnectedKeyFrames) addK(c);
                addK(k->mpParent);
                for (KeyFrame* c : k->mspChildrens) addK(c);
                for (KeyFrame* c : k->mspLoopEdges) addK(c);
                for (KeyFrame* c : k->mspMergeEdges) addK(c);
                addK(k->mPrevKF); addK(k->mNextKF);
                if (k->mpMap) maps.insert(k->mpMap);
            } else {
                MapPoint* p = qm.back(); qm.pop_back();
                for (auto& o : p->mObservations) addK(o.first);
                addK(p->mpRefKF);
                addM(p->mpReplaced);
                if (p->mpMap) maps.insert(p->mpMap);
            }
        }
    } while (expand());
    gMaps.assign(maps.begin(), maps.end());   // address order = creation order (arena)
    for (size_t r = 0; r < gMaps.size(); ++r) gMapRank[gMaps[r]] = (long long)r;
    gKFs.assign(kfs.begin(), kfs.end());
    gMPs.assign(mps.begin(), mps.end());
    checkOrder(gKFs, [](KeyFrame* k) { return (long long)k->mnId; }, "keyframe addresses");
    checkOrder(gMPs, [](MapPoint* p) { return (long long)p->mnId; }, "map point addresses");
    sort(gKFs.begin(), gKFs.end(), [](KeyFrame* a, KeyFrame* b) { return a->mnId < b->mnId; });
    sort(gMPs.begin(), gMPs.end(), [](MapPoint* a, MapPoint* b) { return a->mnId < b->mnId; });
    for (KeyFrame* k : gKFs) {
        if (gKFById.count(k->mnId)) { fprintf(stderr, "duplicate keyframe id %lu\n", k->mnId); exit(1); }
        if (!inArena(k)) { gOrderOK = false; gOrderNote = "keyframe outside the arena"; }
        gKFById[k->mnId] = k;
    }
    for (MapPoint* p : gMPs) {
        if (gMPById.count(p->mnId)) { fprintf(stderr, "duplicate map point id %lu\n", p->mnId); exit(1); }
        if (!inArena(p)) { gOrderOK = false; gOrderNote = "map point outside the arena"; }
        gMPById[p->mnId] = p;
    }
    for (Map* m : gMaps) if (!inArena(m)) { gOrderOK = false; gOrderNote = "map outside the arena"; }
}

// The markers the port's fresh objects start with.
static void resetMarkers() {
    for (KeyFrame* k : gKFs) {
        k->mnTrackReferenceForFrame = 0; k->mnFuseTargetForKF = 0; k->mnBALocalForKF = 0; k->mnBAFixedForKF = 0;
        k->mnNumberOfOpt = 0; k->mnLoopQuery = 0; k->mnLoopWords = 0; k->mLoopScore = 0; k->mnRelocQuery = 0;
        k->mnRelocWords = 0; k->mRelocScore = 0; k->mnMergeQuery = 0; k->mnMergeWords = 0; k->mMergeScore = 0;
        k->mnPlaceRecognitionQuery = 0; k->mnPlaceRecognitionWords = 0; k->mPlaceRecognitionScore = 0;
        k->mbCurrentPlaceRecognition = false;
        k->mTcwGBA = Sophus::SE3f(); k->mTcwBefGBA = Sophus::SE3f(); k->mVwbGBA.setZero(); k->mVwbBefGBA.setZero();
        k->mBiasGBA = IMU::Bias(); k->mnBAGlobalForKF = 0;
        k->mTcwMerge = Sophus::SE3f(); k->mTcwBefMerge = Sophus::SE3f(); k->mTwcBefMerge = Sophus::SE3f();
        k->mVwbMerge.setZero(); k->mVwbBefMerge.setZero(); k->mBiasMerge = IMU::Bias();
        k->mnMergeCorrectedForKF = 0; k->mnMergeForKF = 0; k->mfScaleMerge = 0; k->mnBALocalForMerge = 0; k->mfScale = 0;
        k->mvpLoopCandKFs.clear(); k->mvpMergeCandKFs.clear();
    }
    for (MapPoint* p : gMPs) {
        p->mnTrackReferenceForFrame = 0; p->mnLastFrameSeen = 0; p->mnBALocalForKF = 0; p->mnFuseCandidateForKF = 0;
        p->mnLoopPointForKF = 0; p->mnCorrectedByKF = 0; p->mnCorrectedReference = 0; p->mPosGBA.setZero();
        p->mnBAGlobalForKF = 0; p->mnBALocalForMerge = 0; p->mPosMerge.setZero(); p->mNormalVectorMerge.setZero();
    }
    for (Map* m : gMaps) { m->msOptKFs.clear(); m->msFixedKFs.clear(); }
}

// MARK: - dump.bin

static void writeKF(Out& o, KeyFrame* k) {
    o.tag("KEYFRAME");
    o.i(k->mnId); o.i(k->mnFrameId); o.d(k->mTimeStamp);
    o.i(k->bImu ? 1 : 0); o.i(k->mbBad ? 1 : 0); o.i(k->mbNotErase ? 1 : 0); o.i(k->mbToBeErased ? 1 : 0);
    o.i(k->mbFirstConnection ? 1 : 0); o.i(mapRank(k->mpMap)); o.i(k->mnOriginMapId);
    o.se3f(k->mTcw); o.se3f(k->mTcp);
    o.v3f(k->mVw); o.i(k->mbHasVelocity ? 1 : 0); o.bias(k->mImuBias); o.calib(k->mImuCalib);
    o.i(idOf(k->mPrevKF)); o.i(idOf(k->mNextKF));
    o.preint(k->mpImuPreintegrated);
    o.s(k->mbf); o.s(k->mb); o.s(k->mThDepth);
    o.i(k->mDistCoef.total());
    for (int j = 0; j < (int)k->mDistCoef.total(); ++j) o.s(k->mDistCoef.at<float>(j));
    o.i(k->N);
    for (int n = 0; n < k->N; ++n) {
        const cv::KeyPoint& a = k->mvKeys[n];
        const cv::KeyPoint& u = k->mvKeysUn[n];
        o.s(a.pt.x); o.s(a.pt.y); o.s(a.angle); o.i(a.octave); o.s(a.response); o.s(a.size);
        o.s(u.pt.x); o.s(u.pt.y); o.s(u.angle); o.i(u.octave); o.s(u.response); o.s(u.size);
        o.s(k->mvuRight[n]); o.s(k->mvDepth[n]);
        o.i(idOf(k->mvpMapPoints[n]));
    }
    if (k->mDescriptors.rows != k->N || k->mDescriptors.cols != 32 || k->mDescriptors.type() != CV_8U) { fprintf(stderr, "descriptors\n"); exit(1); }
    for (int n = 0; n < k->N; ++n) o.app(k->mDescriptors.ptr<uint8_t>(n), 32);
    o.i((long long)k->mBowVec.size());
    for (auto& w : k->mBowVec) { o.i(w.first); o.d(w.second); }
    o.i((long long)k->mFeatVec.size());
    for (auto& f : k->mFeatVec) { o.i(f.first); o.i((long long)f.second.size()); for (unsigned int x : f.second) o.i(x); }
    o.i((long long)k->mGrid.size());
    for (auto& col : k->mGrid) {
        o.i((long long)col.size());
        for (auto& cell : col) { o.i((long long)cell.size()); for (size_t x : cell) o.i((long long)x); }
    }
    o.i((long long)k->mConnectedKeyFrameWeights.size());
    for (auto& c : k->mConnectedKeyFrameWeights) { o.i(idOf(c.first)); o.i(c.second); }
    checkOrder(k->mConnectedKeyFrameWeights, [](const pair<KeyFrame* const, int>& e) { return (long long)e.first->mnId; }, "covisibility map");
    o.i((long long)k->mvpOrderedConnectedKeyFrames.size());
    for (size_t j = 0; j < k->mvpOrderedConnectedKeyFrames.size(); ++j) { o.i(idOf(k->mvpOrderedConnectedKeyFrames[j])); o.i(k->mvOrderedWeights[j]); }
    o.i(idOf(k->mpParent));
    o.i((long long)k->mspChildrens.size()); for (KeyFrame* c : k->mspChildrens) o.i(idOf(c));
    o.i((long long)k->mspLoopEdges.size()); for (KeyFrame* c : k->mspLoopEdges) o.i(idOf(c));
    o.i((long long)k->mspMergeEdges.size()); for (KeyFrame* c : k->mspMergeEdges) o.i(idOf(c));
    checkOrder(k->mspChildrens, [](KeyFrame* e) { return (long long)e->mnId; }, "children");
}

static void writeMP(Out& o, MapPoint* p) {
    o.tag("MAPPOINT");
    o.i(p->mnId); o.i(p->mnFirstKFid); o.i(p->mnFirstFrame); o.i(p->nObs);
    o.i(p->mbBad ? 1 : 0); o.i(mapRank(p->mpMap)); o.i(p->mnOriginMapId);
    o.v3f(p->mWorldPos); o.v3f(p->mNormalVector); o.s(p->mfMinDistance); o.s(p->mfMaxDistance);
    if (p->mDescriptor.cols != 32 || p->mDescriptor.rows != 1) { fprintf(stderr, "map point descriptor\n"); exit(1); }
    o.app(p->mDescriptor.ptr<uint8_t>(0), 32);
    o.i(idOf(p->mpRefKF)); o.i(idOf(p->mpReplaced)); o.i(p->mnVisible); o.i(p->mnFound);
    o.i(p->mnTrackScaleLevel);
    o.i((long long)p->mObservations.size());
    for (auto& ob : p->mObservations) { o.i(idOf(ob.first)); o.i(get<0>(ob.second)); o.i(get<1>(ob.second)); }
    checkOrder(p->mObservations, [](const pair<KeyFrame* const, tuple<int,int>>& e) { return (long long)e.first->mnId; }, "observations");
}

static void writeMapDef(Out& o, Map* m) {
    o.tag("MAPDEF__");
    o.i(mapRank(m)); o.i(m->mnId); o.i(m->mnInitKFid); o.i(m->mnMaxKFid);
    o.i(m->mbImuInitialized); o.i(m->mbIsInertial); o.i(m->mbIMU_BA1); o.i(m->mbIMU_BA2); o.i(m->mbBad);
    o.i(m->mIsInUse); o.i(m->mnBigChangeIdx); o.i(m->mnMapChange); o.i(m->mnMapChangeNotified); o.i(m->mbFail);
    o.i(idOf(m->mpKFinitial)); o.i(idOf(m->mpKFlowerID)); o.i(idOf(m->mpFirstRegionKF));
    o.i((long long)m->mvpKeyFrameOrigins.size()); for (KeyFrame* k : m->mvpKeyFrameOrigins) o.i(idOf(k));
    o.i((long long)m->mspKeyFrames.size()); for (KeyFrame* k : m->mspKeyFrames) o.i(idOf(k));
    o.i((long long)m->mspMapPoints.size()); for (MapPoint* p : m->mspMapPoints) o.i(idOf(p));
    o.i((long long)m->mvpReferenceMapPoints.size()); for (MapPoint* p : m->mvpReferenceMapPoints) o.i(idOf(p));
    checkOrder(m->mspKeyFrames, [](KeyFrame* e) { return (long long)e->mnId; }, "map keyframes");
    checkOrder(m->mspMapPoints, [](MapPoint* e) { return (long long)e->mnId; }, "map points");
}

static void writeAtlasState(Out& o) {
    Atlas* A = gSys->mpAtlas;
    o.tag("ATLAS___");
    o.i(mapRank(A->mpCurrentMap)); o.i(A->mnLastInitKFidMap);
    o.i((long long)A->mspMaps.size()); for (Map* m : A->mspMaps) o.i(mapRank(m));
    o.i((long long)A->mspBadMaps.size()); for (Map* m : A->mspBadMaps) o.i(mapRank(m));
    for (Map* m : gMaps) writeMapDef(o, m);
}

static void writeDump(const string& path) {
    Out o;
    o.tag("OLCDMP02");
    o.i(gSensor);
    o.s(Frame::fx); o.s(Frame::fy); o.s(Frame::cx); o.s(Frame::cy); o.s(Frame::invfx); o.s(Frame::invfy);
    o.s(Frame::mfGridElementWidthInv); o.s(Frame::mfGridElementHeightInv);
    o.s(Frame::mnMinX); o.s(Frame::mnMinY); o.s(Frame::mnMaxX); o.s(Frame::mnMaxY);
    o.i(FRAME_GRID_COLS); o.i(FRAME_GRID_ROWS);
    o.i(KeyFrame::nNextId); o.i(MapPoint::nNextId); o.i(Map::nNextId);
    KeyFrame* k0 = gKFs.front();
    // camera: type (0 Pinhole, 1 KannalaBrandt8), parameters, KannalaBrandt8's precision
    if (Pinhole* cam = dynamic_cast<Pinhole*>(k0->mpCamera)) {
        o.i(0); o.i((long long)cam->mvParameters.size()); for (float v : cam->mvParameters) o.s(v);
    } else if (KannalaBrandt8* kb = dynamic_cast<KannalaBrandt8*>(k0->mpCamera)) {
        o.i(1); o.i((long long)kb->mvParameters.size()); for (float v : kb->mvParameters) o.s(v);
        o.s(kb->precision);
        if (k0->mpCamera2) { fprintf(stderr, "two cameras: not supported by this check\n"); exit(1); }
    } else { fprintf(stderr, "unknown camera\n"); exit(1); }
    o.i(k0->mnScaleLevels); o.s(k0->mfScaleFactor); o.s(k0->mfLogScaleFactor);
    for (int l = 0; l < k0->mnScaleLevels; ++l) { o.s(k0->mvScaleFactors[l]); o.s(k0->mvLevelSigma2[l]); o.s(k0->mvInvLevelSigma2[l]); }
    for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) o.s(k0->mK_(r, c));
    o.i(gSys->mpLoopCloser->mbFixScale ? 1 : 0);
    o.i(idOf(gSys->mpTracker->mpLastKeyFrame));
    o.i((long long)gMaps.size());
    writeAtlasState(o);
    o.i((long long)gKFs.size());
    for (KeyFrame* k : gKFs) {
        if (k->mpCamera != k0->mpCamera) { fprintf(stderr, "more than one camera\n"); exit(1); }
        writeKF(o, k);
    }
    o.i((long long)gMPs.size());
    for (MapPoint* p : gMPs) writeMP(o, p);
    // KeyFrameDatabase: the non-empty word lists in list order
    auto& inv = gSys->mpKeyFrameDatabase->mvInvertedFile;
    long long nw = 0; for (auto& l : inv) if (!l.empty()) ++nw;
    o.tag("KFDB____");
    o.i((long long)inv.size()); o.i(nw);
    for (size_t w = 0; w < inv.size(); ++w) {
        if (inv[w].empty()) continue;
        o.i((long long)w); o.i((long long)inv[w].size());
        for (KeyFrame* k : inv[w]) o.i(idOf(k));
    }
    o.i(gOrderOK ? 1 : 0);
    o.tag("END_DUMP");
    if (!o.save(path)) { fprintf(stderr, "cannot write %s\n", path.c_str()); exit(1); }
}

// MARK: - results

static void writeLCState(Out& o) {
    LoopClosing* lc = gSys->mpLoopCloser;
    o.tag("LCSTATE_");
    o.i(lc->mbLoopDetected); o.i(lc->mnLoopNumCoincidences); o.i(lc->mnLoopNumNotFound);
    o.i(idOf(lc->mpLoopLastCurrentKF)); o.i(idOf(lc->mpLoopMatchedKF));
    o.sim3(lc->mg2oLoopSlw); o.sim3(lc->mg2oLoopScw);
    o.i((long long)lc->mvpLoopMPs.size()); for (MapPoint* p : lc->mvpLoopMPs) o.i(idOf(p));
    o.i((long long)lc->mvpLoopMatchedMPs.size()); for (MapPoint* p : lc->mvpLoopMatchedMPs) o.i(idOf(p));
    o.i(lc->mbMergeDetected); o.i(lc->mnMergeNumCoincidences); o.i(lc->mnMergeNumNotFound);
    o.i(idOf(lc->mpMergeLastCurrentKF)); o.i(idOf(lc->mpMergeMatchedKF));
    o.sim3(lc->mg2oMergeSlw); o.sim3(lc->mg2oMergeSmw); o.sim3(lc->mg2oMergeScw); o.sim3(lc->mSold_new);
    o.i((long long)lc->mvpMergeMPs.size()); for (MapPoint* p : lc->mvpMergeMPs) o.i(idOf(p));
    o.i((long long)lc->mvpMergeMatchedMPs.size()); for (MapPoint* p : lc->mvpMergeMatchedMPs) o.i(idOf(p));
    o.i((long long)lc->mvpMergeConnectedKFs.size()); for (KeyFrame* k : lc->mvpMergeConnectedKFs) o.i(idOf(k));
    o.i(idOf(lc->mpCurrentKF)); o.i(idOf(lc->mpLastCurrentKF));
    o.i((long long)lc->mvpLoopMapPoints.size()); for (MapPoint* p : lc->mvpLoopMapPoints) o.i(idOf(p));
    o.i((long long)lc->mvpCurrentConnectedKFs.size()); for (KeyFrame* k : lc->mvpCurrentConnectedKFs) o.i(idOf(k));
    o.i(lc->mnNumCorrection); o.i(lc->mnCorrectionGBA); o.i(lc->mbRunningGBA); o.i(lc->mbFinishedGBA);
    o.i((long long)lc->mLastLoopKFid); o.i((long long)lc->mlpLoopKeyFrameQueue.size());
    o.i(lc->mpLastMap ? mapRank(lc->mpLastMap) : -1);
    o.i(lc->mnFullBAIdx ? 1 : 0); o.i(lc->mbStopGBA ? 1 : 0);
}

static void writeWorld(Out& o) {
    writeAtlasState(o);
    o.tag("KFSTATE_");
    o.i((long long)gKFs.size());
    for (KeyFrame* k : gKFs) {
        o.i(k->mnId); o.i(k->mbBad); o.i(k->mbNotErase); o.i(k->mbToBeErased); o.i(k->mbFirstConnection);
        o.i(mapRank(k->mpMap)); o.i(k->bImu);
        o.se3f(k->mTcw); o.se3f(k->mTcp); o.v3f(k->mVw); o.i(k->mbHasVelocity); o.bias(k->mImuBias);
        o.se3f(k->mTcwGBA); o.se3f(k->mTcwBefGBA); o.i(k->mnBAGlobalForKF); o.v3f(k->mVwbGBA); o.bias(k->mBiasGBA);
        o.se3f(k->mTcwMerge); o.se3f(k->mTcwBefMerge); o.se3f(k->mTwcBefMerge); o.v3f(k->mVwbMerge);
        o.i(k->mnMergeCorrectedForKF); o.s(k->mfScale); o.i(k->mnBALocalForMerge); o.i(k->mnBALocalForKF); o.i(k->mnBAFixedForKF);
        o.i(k->mnPlaceRecognitionQuery); o.i(k->mnPlaceRecognitionWords); o.s(k->mPlaceRecognitionScore);
        o.i(k->mbCurrentPlaceRecognition);
        o.i(k->N);
        for (int n = 0; n < k->N; ++n) o.i(idOf(k->mvpMapPoints[n]));
        o.i((long long)k->mConnectedKeyFrameWeights.size());
        for (auto& c : k->mConnectedKeyFrameWeights) { o.i(idOf(c.first)); o.i(c.second); }
        o.i((long long)k->mvpOrderedConnectedKeyFrames.size());
        for (size_t j = 0; j < k->mvpOrderedConnectedKeyFrames.size(); ++j) { o.i(idOf(k->mvpOrderedConnectedKeyFrames[j])); o.i(k->mvOrderedWeights[j]); }
        o.i(idOf(k->mpParent));
        o.i((long long)k->mspChildrens.size()); for (KeyFrame* c : k->mspChildrens) o.i(idOf(c));
        o.i((long long)k->mspLoopEdges.size()); for (KeyFrame* c : k->mspLoopEdges) o.i(idOf(c));
        o.i((long long)k->mspMergeEdges.size()); for (KeyFrame* c : k->mspMergeEdges) o.i(idOf(c));
    }
    o.tag("MPSTATE_");
    o.i((long long)gMPs.size());
    for (MapPoint* p : gMPs) {
        o.i(p->mnId); o.i(p->mbBad); o.i(mapRank(p->mpMap)); o.i(p->nObs); o.i(p->mnVisible); o.i(p->mnFound);
        o.v3f(p->mWorldPos); o.v3f(p->mNormalVector); o.s(p->mfMinDistance); o.s(p->mfMaxDistance);
        o.app(p->mDescriptor.ptr<uint8_t>(0), 32);
        o.i(idOf(p->mpRefKF)); o.i(idOf(p->mpReplaced));
        o.v3f(p->mPosGBA); o.i(p->mnBAGlobalForKF); o.i(p->mnCorrectedByKF); o.i(p->mnCorrectedReference);
        o.v3f(p->mPosMerge); o.v3f(p->mNormalVectorMerge); o.i(p->mnBALocalForMerge);
        o.i((long long)p->mObservations.size());
        for (auto& ob : p->mObservations) { o.i(idOf(ob.first)); o.i(get<0>(ob.second)); o.i(get<1>(ob.second)); }
    }
    o.tag("KFDBSTAT");
    auto& inv = gSys->mpKeyFrameDatabase->mvInvertedFile;
    long long nw = 0; for (auto& l : inv) if (!l.empty()) ++nw;
    o.i(nw);
    for (size_t w = 0; w < inv.size(); ++w) {
        if (inv[w].empty()) continue;
        o.i((long long)w); o.i((long long)inv[w].size());
        for (KeyFrame* k : inv[w]) o.i(idOf(k));
    }
}

static bool gFnOnly = false;            // "fnonly": fn.bin and no cases (diagnostics)

// MARK: - cases

enum { OP_RUN = 1, OP_MERGELOCAL = 2, OP_CORRECTLOOP = 3 };

struct LCInit {
    long long loopCoinc = 0, loopNotFound = 0, loopLastCur = -1, loopMatched = -1;
    g2o::Sim3 loopSlw, loopScw;
    vector<long long> loopMPs, loopMatchedMPs, loopMapPoints;
    long long mergeMatched = -1;
    g2o::Sim3 mergeScw;
    long long currentKF = -1;
};

struct Case {
    string name;
    int seed = 0;
    int opts = 0;          // bits: 4 seqall_loaded, 8 *_gbarun (1 and 2 are unused)
    vector<long long> eraseFromDB;
    vector<long long> notErase;
    LCInit st;
    vector<pair<int, long long>> steps;
};

static void putIds(Out& o, const vector<long long>& v) { o.i((long long)v.size()); for (long long x : v) o.i(x); }

static void writeCases(const string& path, const vector<Case>& cs) {
    Out o;
    o.tag("OLCCAS02");
    o.i((long long)cs.size());
    for (const Case& c : cs) {
        o.i((long long)c.name.size()); o.app(c.name.data(), c.name.size());
        o.i(c.seed); o.i(c.opts);
        putIds(o, c.eraseFromDB); putIds(o, c.notErase);
        o.i(c.st.loopCoinc); o.i(c.st.loopNotFound); o.i(c.st.loopLastCur); o.i(c.st.loopMatched);
        o.sim3(c.st.loopSlw); o.sim3(c.st.loopScw);
        putIds(o, c.st.loopMPs); putIds(o, c.st.loopMatchedMPs); putIds(o, c.st.loopMapPoints);
        o.i(c.st.mergeMatched); o.sim3(c.st.mergeScw); o.i(c.st.currentKF);
        o.i((long long)c.steps.size());
        for (auto& s : c.steps) { o.i(s.first); o.i(s.second); }
    }
    if (!o.save(path)) { fprintf(stderr, "cannot write %s\n", path.c_str()); exit(1); }
}

static KeyFrame* KF(long long id) { return id < 0 ? nullptr : gKFById.at((unsigned long)id); }
static MapPoint* MP(long long id) { return id < 0 ? nullptr : gMPById.at((unsigned long)id); }

static g2o::Sim3 sim3Of(const Sophus::SE3f& T) {
    Sophus::SE3d Td = T.cast<double>();
    return g2o::Sim3(Td.unit_quaternion(), Td.translation(), 1.0);
}
// A small Sim3 change: rotation by `ang` rad about a fixed axis, translation `tr` along another, scale s.
static g2o::Sim3 perturbSim3(const g2o::Sim3& S, double ang, double tr, double s) {
    Eigen::Vector3d ax(0.3, -0.8, 0.52); ax.normalize();
    Eigen::Vector3d dir(-0.6, 0.2, 0.77); dir.normalize();
    g2o::Sim3 D(Eigen::Quaterniond(Eigen::AngleAxisd(ang, ax)), tr * dir, s);
    return D * S;
}

static vector<KeyFrame*> goodKFsOf(Map* m) {
    vector<KeyFrame*> v;
    for (KeyFrame* k : m->mspKeyFrames) if (k && !k->isBad()) v.push_back(k);
    sort(v.begin(), v.end(), [](KeyFrame* a, KeyFrame* b) { return a->mnId < b->mnId; });
    return v;
}

// FindMatchesByProjection(X, Z, Sim3(Tcw_X)) of the ORIGINAL loop closer (reads only).
static int pseudoLoopMatches(KeyFrame* X, KeyFrame* Z, vector<MapPoint*>& vpMPs, vector<MapPoint*>& vpMatched) {
    g2o::Sim3 S = sim3Of(X->GetPose());
    set<MapPoint*> sp;
    return gSys->mpLoopCloser->FindMatchesByProjection(X, Z, S, sp, vpMPs, vpMatched);
}

// MARK: - per-function tests (fn.bin)
//
// On the dumped atlas, before any case: for pairs (X, Y) of keyframes of the biggest map (X every 4th keyframe,
// Y = its best covisible keyframe; and Y = a keyframe at least 20 ids older that shares points, if any):
//   SIM3SOLV  Sim3Solver(X, Y, matches, bFixScale, Y-list) with SetRansacParameters(0.99, 20, 300), iterate(20) until
//             it converges or has no more (DUtils seeded per test): converge, inliers, vbInliers, R, t, scale;
//             for bFixScale true and false;
//   OPTSIM3   Optimizer::OptimizeSim3(X, Y, matches, S12, 10, bFixScale, H, bAllPoints) with S12 = the relative pose
//             perturbed (scale 1.03 when free): count, S12 out, the matches left, H (7x7);
//             bFixScale true / false, bAllPoints true / false.
// matches: vpMatches1[i] = X's map point i if Y observes it, and every 9th one replaced by another point of Y
// (an outlier). Runs in a fork (read-only anyway). Written to fn.bin, compared by lc_check before the cases.

static vector<MapPoint*> fnMatches(KeyFrame* X, KeyFrame* Y) {
    vector<MapPoint*> m(X->GetMapPointMatches().size(), nullptr);
    vector<MapPoint*> xm = X->GetMapPointMatches(), ym = Y->GetMapPointMatches();
    vector<MapPoint*> yGood;
    for (MapPoint* p : ym) if (p && !p->isBad()) yGood.push_back(p);
    int k = 0;
    for (size_t i = 0; i < xm.size(); ++i) {
        MapPoint* p = xm[i];
        if (!p || p->isBad()) continue;
        if (get<0>(p->GetIndexInKeyFrame(Y)) < 0) continue;
        ++k;
        if (k % 9 == 0 && !yGood.empty()) m[i] = yGood[(k * 31) % yGood.size()];
        else m[i] = p;
    }
    return m;
}

static void writeFnTests(const string& path) {
    Out o;
    o.tag("OLCFN001");
    vector<Map*> maps;
    for (Map* m : gSys->mpAtlas->mspMaps) if (!m->mbBad && goodKFsOf(m).size() >= 12) maps.push_back(m);
    vector<pair<KeyFrame*, KeyFrame*>> pairs;
    for (Map* m : maps) {
        vector<KeyFrame*> v = goodKFsOf(m);
        for (size_t xi = 3; xi < v.size(); xi += 4) {
            KeyFrame* X = v[xi];
            vector<KeyFrame*> cov = X->GetBestCovisibilityKeyFrames(1);
            if (!cov.empty()) pairs.push_back({X, cov[0]});
            for (KeyFrame* Z : v) {
                if (Z->mnId + 20 > X->mnId) break;
                if (X->GetWeight(Z) >= 15) { pairs.push_back({X, Z}); break; }
            }
        }
    }
    o.i((long long)pairs.size());
    int nconv = 0, nopt = 0;
    for (size_t pi = 0; pi < pairs.size(); ++pi) {
        KeyFrame* X = pairs[pi].first; KeyFrame* Y = pairs[pi].second;
        vector<MapPoint*> m = fnMatches(X, Y);
        o.tag("FNPAIR__"); o.i(X->mnId); o.i(Y->mnId);
        o.i((long long)m.size()); for (MapPoint* p : m) o.i(idOf(p));
        for (int fix = 1; fix >= 0; --fix) {
            DUtils::Random::SeedRand(1000 + (int)pi);
            vector<KeyFrame*> vKF(m.size(), Y);
            Sim3Solver solver(X, Y, m, fix != 0, vKF);
            solver.SetRansacParameters(0.99, 20, 300);
            bool bNoMore = false, bConverge = false; vector<bool> vbInliers; int nInliers = 0;
            Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
            int it = 0;
            while (!bConverge && !bNoMore) { T = solver.iterate(20, bNoMore, vbInliers, nInliers, bConverge); ++it; }
            if (bConverge) ++nconv;
            // trace: the same solver again, one hypothesis per iterate(1): inliers, R, t, s, T12, T21 of each
            {
                DUtils::Random::SeedRand(1000 + (int)pi);
                Sim3Solver s2(X, Y, m, fix != 0, vKF);
                s2.SetRansacParameters(0.99, 20, 300);
                o.tag("SIM3TRAC");
                for (int h = 0; h < 6; ++h) {
                    bool nm = false, cv = false; vector<bool> vi; int ni = 0;
                    s2.iterate(1, nm, vi, ni, cv);
                    o.i(s2.mnIterations); o.i(s2.mnInliersi);
                    for (int c = 0; c < 3; ++c) for (int r = 0; r < 3; ++r) o.s(s2.mR12i(r, c));
                    o.v3f(s2.mt12i); o.s(s2.ms12i);
                    for (int c = 0; c < 4; ++c) for (int r = 0; r < 4; ++r) o.s(s2.mT12i(r, c));
                    for (int c = 0; c < 4; ++c) for (int r = 0; r < 4; ++r) o.s(s2.mT21i(r, c));
                }
            }
            o.tag("SIM3SOLV"); o.i(fix); o.i(it); o.i(bConverge); o.i(bNoMore); o.i(nInliers);
            o.i((long long)vbInliers.size()); for (bool b : vbInliers) o.i(b);
            for (int c = 0; c < 4; ++c) for (int r = 0; r < 4; ++r) o.s(T(r, c));
            Eigen::Matrix3f R = solver.GetEstimatedRotation(); Eigen::Vector3f t = solver.GetEstimatedTranslation();
            for (int c = 0; c < 3; ++c) for (int r = 0; r < 3; ++r) o.s(R(r, c));
            o.v3f(t); o.s(solver.GetEstimatedScale());
        }
        Sophus::SE3d T12 = (X->GetPose() * Y->GetPoseInverse()).cast<double>();
        for (int fix = 1; fix >= 0; --fix) for (int all = 1; all >= 0; --all) {
            g2o::Sim3 S = perturbSim3(g2o::Sim3(T12.unit_quaternion(), T12.translation(), 1.0), 0.01, 0.02, fix ? 1.0 : 1.03);
            vector<MapPoint*> mm = m;
            Eigen::Matrix<double, 7, 7> H; H.setZero();
            o.tag("OPTSIM3_"); o.i(fix); o.i(all); o.sim3(S);
            int n = Optimizer::OptimizeSim3(X, Y, mm, S, 10, fix != 0, H, all != 0);
            if (n > 0) ++nopt;
            o.i(n); o.sim3(S);
            o.i((long long)mm.size()); for (MapPoint* p : mm) o.i(idOf(p));
            for (int c = 0; c < 7; ++c) for (int r = 0; r < 7; ++r) o.d(H(r, c));
        }
    }
    o.tag("END_FN__");
    if (!o.save(path)) { fprintf(stderr, "cannot write %s\n", path.c_str()); _exit(1); }
    printf("oracle: fn.bin: %zu keyframe pairs, Sim3Solver converged in %d of %zu, OptimizeSim3 > 0 in %d of %zu\n",
           pairs.size(), nconv, 2 * pairs.size(), nopt, 4 * pairs.size());
}

static vector<Case> makeCases() {
    vector<Case> cs;
    Atlas* A = gSys->mpAtlas;
    Map* cur = A->mpCurrentMap;
    // the newest map (largest creation rank among the good atlas maps with keyframes)
    vector<Map*> maps;
    for (Map* m : A->mspMaps) if (!m->mbBad && goodKFsOf(m).size() >= 12) maps.push_back(m);
    if (maps.empty()) { fprintf(stderr, "no map with 12 keyframes\n"); return cs; }
    Map* newest = maps.back();
    Map* biggest = maps[0];
    for (Map* m : maps) if (goodKFsOf(m).size() > goodKFsOf(biggest).size()) biggest = m;
    printf("oracle: %zu usable maps; current map rank %lld, newest %lld (%zu KFs), biggest %lld (%zu KFs)\n", maps.size(),
           cur ? mapRank(cur) : -1, mapRank(newest), goodKFsOf(newest).size(), mapRank(biggest), goodKFsOf(biggest).size());

    // seqall ("nolc" runs): the whole queue of the inactive loop closer, in its order (good keyframes)
    if (gNoLC) {
        Case c; c.name = "seqall"; c.seed = 10;
        for (KeyFrame* k : gQueue) if (!k->isBad() && k->mnId != 0) c.steps.push_back({OP_RUN, (long long)k->mnId});
        cs.push_back(c);
        printf("oracle: seqall replays %zu of %zu queued keyframes\n", c.steps.size(), gQueue.size());
        // seqall_loaded (E8, several maps): the atlas as a loaded session gives it. Atlas::PreSave + Atlas::PostLoad
        // run in place (what System::LoadAtlas does around the archive: SetKeyFrameDababase, SetORBVocabulary,
        // PostLoad, which puts every saved keyframe into the KeyFrameDatabase), then the keyframes of the newest map
        // (the session that is running) are taken out of the database again and replayed in queue order; the
        // older maps stay in the database as a loaded atlas has them, so the newest map merges into a loaded map.
        if (maps.size() > 1) {
            Case L; L.name = "seqall_loaded"; L.seed = 13; L.opts = 4;
            for (KeyFrame* k : gQueue)
                if (!k->isBad() && k->mnId != 0 && k->GetMap() == newest) {
                    L.eraseFromDB.push_back(k->mnId); L.steps.push_back({OP_RUN, (long long)k->mnId});
                }
            if (!L.steps.empty()) cs.push_back(L);
            printf("oracle: seqall_loaded replays %zu keyframes of map rank %lld after PreSave + PostLoad\n", L.steps.size(), mapRank(newest));
        }
    }
    // seq: the last 40 keyframes of the newest map; with several maps every keyframe of the newest map too
    if (!gNoLC) {
        vector<KeyFrame*> v = goodKFsOf(newest);
        size_t from = v.size() > 40 ? v.size() - 40 : 0;
        Case c; c.name = "seq_last"; c.seed = 11;
        for (size_t j = from; j < v.size(); ++j) { c.eraseFromDB.push_back(v[j]->mnId); c.steps.push_back({OP_RUN, (long long)v[j]->mnId}); }
        cs.push_back(c);
        if (maps.size() > 1 && from > 0) {
            Case d; d.name = "seq_newmap"; d.seed = 12;
            for (size_t j = 0; j < v.size(); ++j) { d.eraseFromDB.push_back(v[j]->mnId); d.steps.push_back({OP_RUN, (long long)v[j]->mnId}); }
            cs.push_back(d);
        }
    }

    // pseudo loops in the biggest map: X in the last 60 %, Z older than X by at least 20 ids and not covisible
    {
        vector<KeyFrame*> v = goodKFsOf(biggest);
        struct Cand { KeyFrame* X; KeyFrame* prev; KeyFrame* Z; int n; };
        vector<Cand> best;
        size_t start = v.size() * 2 / 5; if (start < 1) start = 1;
        for (size_t xi = start; xi + 2 < v.size(); xi += 3) {
            KeyFrame* X = v[xi];
            set<KeyFrame*> conn = X->GetConnectedKeyFrames();
            KeyFrame* bz = nullptr; int bn = 0;
            for (size_t zi = 0; zi < v.size(); zi += 2) {
                KeyFrame* Z = v[zi];
                if (Z->mnId + 20 > X->mnId || conn.count(Z)) continue;
                vector<MapPoint*> a, b;
                int n = pseudoLoopMatches(X, Z, a, b);
                if (n > bn) { bn = n; bz = Z; }
            }
            if (bz && bn >= 100) best.push_back({X, v[xi - 1], bz, bn});
        }
        sort(best.begin(), best.end(), [](const Cand& a, const Cand& b) { return a.n > b.n || (a.n == b.n && a.X->mnId < b.X->mnId); });
        printf("oracle: %zu pseudo loop candidates", best.size());
        for (size_t j = 0; j < best.size() && j < 4; ++j) printf("  [X %lu Z %lu: %d]", best[j].X->mnId, best[j].Z->mnId, best[j].n);
        printf("\n");
        // cloopany: no pseudo loop (e.g. short inertial maps): CorrectLoop directly between the newest keyframe
        // of the biggest map and its oldest keyframe at least 20 ids older that is not covisible, so that
        // CorrectLoop (Sim3 or 4DoF essential graph, global or full inertial BA) runs on every map
        if (best.empty()) {
            KeyFrame* X = v.back(); KeyFrame* Z = nullptr;
            set<KeyFrame*> conn = X->GetConnectedKeyFrames();
            for (KeyFrame* k : v) if (k->mnId + 20 <= X->mnId && !conn.count(k)) { Z = k; break; }
            if (Z) {
                double dist = (X->GetCameraCenter() - Z->GetCameraCenter()).norm();
                if (dist < 1e-3) dist = 1e-3;
                Case c; c.name = "cloopany_" + to_string(X->mnId) + "_" + to_string(Z->mnId); c.seed = 45;
                vector<MapPoint*> vpMPs, vpMatched;
                int n = pseudoLoopMatches(X, Z, vpMPs, vpMatched);
                c.st.currentKF = X->mnId; c.st.loopMatched = Z->mnId;
                c.st.loopScw = perturbSim3(sim3Of(X->GetPose()), 0.01, 0.03 * dist, gFixScale ? 1.0 : 1.02);
                for (MapPoint* p : vpMPs) c.st.loopMapPoints.push_back(idOf(p));
                for (MapPoint* p : vpMatched) c.st.loopMatchedMPs.push_back(idOf(p));
                c.steps.push_back({OP_CORRECTLOOP, (long long)X->mnId});
                cs.push_back(c);
                printf("oracle: cloopany X %lu Z %lu: %d projection matches\n", X->mnId, Z->mnId, n);
            }
        }
        int made = 0;
        for (size_t j = 0; j < best.size() && made < 2; ++j, ++made) {
            Cand& b = best[j];
            double dist = (b.X->GetCameraCenter() - b.Z->GetCameraCenter()).norm();
            if (dist < 1e-3) dist = 1e-3;
            if (getenv("LC_DIAG")) {
                for (double ang : {0.0, 0.001, 0.004}) {
                    pid_t pid = fork();
                    if (pid == 0) {
                        g2o::Sim3 Slw = perturbSim3(sim3Of(b.prev->GetPose()), ang, ang * 2.5 * dist, 1.0);
                        Sophus::SE3d mTcl = (b.X->GetPose() * b.prev->GetPoseInverse()).cast<double>();
                        g2o::Sim3 gScw = g2o::Sim3(mTcl.unit_quaternion(), mTcl.translation(), 1.0) * Slw;
                        set<MapPoint*> sp; vector<MapPoint*> vpMPs, vpM;
                        int n1 = gSys->mpLoopCloser->FindMatchesByProjection(b.X, b.Z, gScw, sp, vpMPs, vpM);
                        Sophus::SE3d mTwm = b.Z->GetPoseInverse().cast<double>();
                        g2o::Sim3 gScm = gScw * g2o::Sim3(mTwm.unit_quaternion(), mTwm.translation(), 1.0);
                        Eigen::Matrix<double, 7, 7> H;
                        int n2 = Optimizer::OptimizeSim3(b.X, b.Z, vpM, gScm, 10, false, H, true);
                        int nown = 0; for (size_t q = 0; q < vpM.size(); ++q) if (b.X->GetMapPoint(q)) ++nown;
                        printf("oracle: diag X %lu Z %lu ang %g: proj %d, optsim3 %d, X keypoints with MP %d\n", b.X->mnId, b.Z->mnId, ang, n1, n2, nown);
                        fflush(stdout); _exit(0);
                    }
                    int st; waitpid(pid, &st, 0);
                }
            }
            // successors of X in the same map
            vector<long long> succ;
            for (KeyFrame* k : v) if (k->mnId > b.X->mnId && succ.size() < 2) succ.push_back(k->mnId);
            string tag = to_string(b.X->mnId);
            // floop: as after two consecutive detections
            {
                Case c; c.name = "floop_" + tag; c.seed = 21 + made;
                c.st.loopCoinc = 2; c.st.loopLastCur = b.prev->mnId; c.st.loopMatched = b.Z->mnId;
                c.st.loopSlw = perturbSim3(sim3Of(b.prev->GetPose()), 0.004, 0.01 * dist, gFixScale ? 1.0 : 1.01);
                c.notErase = {(long long)b.prev->mnId, (long long)b.Z->mnId};
                c.steps.push_back({OP_RUN, (long long)b.X->mnId});
                for (long long s : succ) c.steps.push_back({OP_RUN, s});
                for (auto& s : c.steps) c.eraseFromDB.push_back(s.second);
                cs.push_back(c);
            }
            if (made == 0) {
                Case c; c.name = "floopfail_" + tag; c.seed = 31;
                c.st.loopCoinc = 1; c.st.loopLastCur = b.prev->mnId; c.st.loopMatched = b.Z->mnId;
                c.st.loopSlw = perturbSim3(sim3Of(b.prev->GetPose()), 0.2, 0.5 * dist, 1.0);
                c.notErase = {(long long)b.prev->mnId, (long long)b.Z->mnId};
                c.steps.push_back({OP_RUN, (long long)b.X->mnId});
                for (long long s : succ) c.steps.push_back({OP_RUN, s});
                for (auto& s : c.steps) c.eraseFromDB.push_back(s.second);
                cs.push_back(c);
                Case d = c; d.name = "floopreset_" + tag; d.seed = 32; d.st.loopNotFound = 1;
                cs.push_back(d);
            }
            // cloop: CorrectLoop directly, with scale
            {
                Case c; c.name = "cloop_" + tag; c.seed = 41 + made;
                vector<MapPoint*> vpMPs, vpMatched;
                pseudoLoopMatches(b.X, b.Z, vpMPs, vpMatched);
                c.st.currentKF = b.X->mnId; c.st.loopMatched = b.Z->mnId;
                c.st.loopScw = perturbSim3(sim3Of(b.X->GetPose()), 0.01, 0.03 * dist, gFixScale ? 1.0 : 1.02);
                for (MapPoint* p : vpMPs) c.st.loopMapPoints.push_back(idOf(p));
                for (MapPoint* p : vpMatched) c.st.loopMatchedMPs.push_back(idOf(p));
                c.steps.push_back({OP_CORRECTLOOP, (long long)b.X->mnId});
                cs.push_back(c);
            }
        }
    }

    // merge: the sensors without IMU (MergeLocal; the IMU sensors use MergeLocal2), two maps
    if (!gImuSensor && maps.size() > 1) {
        vector<KeyFrame*> vn = goodKFsOf(newest);
        Map* other = nullptr;
        for (Map* m : maps) if (m != newest && (!other || goodKFsOf(m).size() > goodKFsOf(other).size())) other = m;
        vector<KeyFrame*> vo = goodKFsOf(other);
        KeyFrame* X = vn.back();
        KeyFrame* Y = vo[vo.size() / 2];
        Case c; c.name = "merge_" + to_string(X->mnId) + "_" + to_string(Y->mnId); c.seed = 51;
        c.st.currentKF = X->mnId; c.st.mergeMatched = Y->mnId;
        g2o::Sim3 S = sim3Of(Y->GetPose());
        c.st.mergeScw = g2o::Sim3(S.rotation(), S.translation(), gFixScale ? 1.0 : 0.9);
        c.steps.push_back({OP_MERGELOCAL, (long long)X->mnId});
        cs.push_back(c);
    }
    // *_gbarun: the first direct CorrectLoop case and the merge case again with a global BA marked as running
    // (mbRunningGBA = true, mbFinishedGBA = false, no thread object): CorrectLoop / MergeLocal take their
    // "abort the running GBA" branch (mbStopGBA = true, mnFullBAIdx++), and MergeLocal relaunches a GBA
    // (bRelaunchBA) on the merged map at its end. The sequential port never reaches these branches by itself.
    {
        size_t n = cs.size();
        bool doneC = false, doneM = false;
        for (size_t j = 0; j < n; ++j) {
            const Case& c = cs[j];
            bool isC = !doneC && c.name.compare(0, 5, "cloop") == 0;
            bool isM = !doneM && c.name.compare(0, 6, "merge_") == 0;
            if (!isC && !isM) continue;
            Case d = c; d.name = c.name + "_gbarun"; d.opts |= 8; cs.push_back(d);
            if (isC) doneC = true; else doneM = true;
        }
    }
    // *_ulp1: every direct CorrectLoop / MergeLocal case once more with its Sim3 input (mg2oLoopScw /
    // mg2oMergeScw) moved by one ulp in t.x: the C++'s own 1-ulp sensitivity, by which lc_check judges a case
    // whose global / welding BA differs from the C++ by more than 1e-4 (PORTING.md, optimizer-inertial).
    {
        size_t n = cs.size();
        for (size_t j = 0; j < n; ++j) {
            const Case& c = cs[j];
            if (c.name.compare(0, 5, "cloop") != 0 && c.name.compare(0, 6, "merge_") != 0) continue;
            Case d = c; d.name = c.name + "_ulp1";
            Eigen::Vector3d t = d.st.loopScw.translation(); t.x() = nextafter(t.x(), INFINITY);
            d.st.loopScw = g2o::Sim3(d.st.loopScw.rotation(), t, d.st.loopScw.scale());
            Eigen::Vector3d tm = d.st.mergeScw.translation(); tm.x() = nextafter(tm.x(), INFINITY);
            d.st.mergeScw = g2o::Sim3(d.st.mergeScw.rotation(), tm, d.st.mergeScw.scale());
            cs.push_back(d);
        }
    }
    return cs;
}

static void joinGBA() {
    LoopClosing* lc = gSys->mpLoopCloser;
    if (lc->mpThreadGBA && lc->mpThreadGBA->joinable()) lc->mpThreadGBA->join();
}

static void runCase(const Case& c, int idx, const string& outdir) {
    LoopClosing* lc = gSys->mpLoopCloser;
    DUtils::Random::SeedRand(c.seed);
    if (c.opts & 4) {   // seqall_loaded (E8): the loaded-atlas state, see makeCases
        Atlas* A = gSys->mpAtlas;
        // Pre-clean (both sides, lc_check does the same): the observations that PreSave erases are erased
        // first, safely. Map::PreSave erases (EraseObservation) those of other maps' / bad keyframes inside its
        // range-for over mspMapPoints, and MapPoint::PreSave those of keyframes outside the map's keyframe set
        // inside its loop over mObservations; EraseObservation can erase the element being iterated
        // (MapPoint::SetBadFlag -> Map::EraseMapPoint, or the observation itself): undefined behaviour in the
        // C++ (a SIGSEGV on room1-split, 4 Dec 2026), which the port avoids by iterating copies (Swift
        // collections are values; MapSerialization.swift). After the pre-clean PreSave erases nothing, so both
        // sides start PreSave from the same state and the C++ has no undefined behaviour.
        // LC_NOPRECLEAN=1 skips it (to see the C++ crash).
        if (!getenv("LC_NOPRECLEAN")) {
            vector<Map*> vMaps(A->mspMaps.begin(), A->mspMaps.end());
            sort(vMaps.begin(), vMaps.end(), [](Map* a, Map* b) { return a->GetId() < b->GetId(); });
            long long nErased = 0;
            for (Map* pM : vMaps) {
                if (!pM || pM->IsBad() || pM->GetAllKeyFrames().size() == 0) continue;
                vector<MapPoint*> vMPs(pM->mspMapPoints.begin(), pM->mspMapPoints.end());
                for (MapPoint* pMP : vMPs) {
                    if (!pMP || pMP->isBad()) continue;
                    map<KeyFrame*, tuple<int,int>> obs = pMP->GetObservations();
                    for (auto& ob : obs) {
                        KeyFrame* pKF = ob.first;
                        if (pKF->GetMap() != pM || pKF->isBad() || !pM->mspKeyFrames.count(pKF)) { pMP->EraseObservation(pKF); ++nErased; }
                    }
                }
            }
            printf("  pre-clean: %lld observations erased before PreSave\n", nErased);
        }
        A->SetKeyFrameDababase(gSys->mpKeyFrameDatabase);
        A->SetORBVocabulary(gSys->mpVocabulary);
        A->PreSave();
        A->PostLoad();
    }
    for (long long id : c.eraseFromDB) gSys->mpKeyFrameDatabase->erase(KF(id));
    for (long long id : c.notErase) KF(id)->SetNotErase();
    lc->mnLoopNumCoincidences = (int)c.st.loopCoinc; lc->mnLoopNumNotFound = (int)c.st.loopNotFound;
    lc->mpLoopLastCurrentKF = KF(c.st.loopLastCur); lc->mpLoopMatchedKF = KF(c.st.loopMatched);
    lc->mg2oLoopSlw = c.st.loopSlw; lc->mg2oLoopScw = c.st.loopScw;
    lc->mvpLoopMPs.clear(); for (long long id : c.st.loopMPs) lc->mvpLoopMPs.push_back(MP(id));
    lc->mvpLoopMatchedMPs.clear(); for (long long id : c.st.loopMatchedMPs) lc->mvpLoopMatchedMPs.push_back(MP(id));
    lc->mvpLoopMapPoints.clear(); for (long long id : c.st.loopMapPoints) lc->mvpLoopMapPoints.push_back(MP(id));
    lc->mpMergeMatchedKF = KF(c.st.mergeMatched); lc->mg2oMergeScw = c.st.mergeScw;
    lc->mpCurrentKF = KF(c.st.currentKF);
    if (c.opts & 8) { lc->mbRunningGBA = true; lc->mbFinishedGBA = false; }   // *_gbarun, see makeCases
    Out o;
    o.tag("OLCRES01");
    o.i((long long)c.steps.size());
    for (auto& s : c.steps) {
        KeyFrame* k = KF(s.second);
        switch (s.first) {
        case OP_RUN: lc->InsertKeyFrame(k); lc->Run(); break;
        case OP_MERGELOCAL: lc->MergeLocal(); break;
        case OP_CORRECTLOOP: lc->CorrectLoop(); break;
        }
        joinGBA();
        printf("  step %s KF %lld: loop coinc %d notfound %d detected %d matched %lld | merge coinc %d notfound %d matched %lld | corrections %d, maps %zu\n",
               s.first == OP_RUN ? "run" : s.first == OP_MERGELOCAL ? "mergelocal" : "correctloop", s.second,
               lc->mnLoopNumCoincidences, lc->mnLoopNumNotFound, (int)lc->mbLoopDetected, idOf(lc->mpLoopMatchedKF),
               lc->mnMergeNumCoincidences, lc->mnMergeNumNotFound, idOf(lc->mpMergeMatchedKF), lc->mnNumCorrection,
               gSys->mpAtlas->mspMaps.size());
        fflush(stdout);
        writeLCState(o);
    }
    writeWorld(o);
    o.i(gOrderOK ? 1 : 0);
    o.tag("END_RES_");
    char name[64]; snprintf(name, sizeof name, "/res_%d.bin", idx);
    if (!o.save(outdir + name)) { fprintf(stderr, "cannot write result %d\n", idx); _exit(1); }
}

// MARK: - main

int main(int argc, char** argv) {
    if (argc < 6) {
        fprintf(stderr, "usage: lc_oracle <ORBvoc.bin> <settings.yaml> <data folder> <nframes> <outdir> [mono|rgbd] [fast] [nolc] "
                        "[ts=<file>] [assoc=<file>] [clahe] [split=<a>:<b>]\n");
        return 2;
    }
    string voc = argv[1], yaml = argv[2], root = argv[3], outdir = argv[5];
    int nframes = atoi(argv[4]);
    bool mono = false, rgbd = false, fast = false, clahe = false;
    string tsFile, assocFile;
    int splitA = -1, splitB = -1;
    for (int a = 6; a < argc; ++a) {
        string arg = argv[a];
        if (arg == "mono") mono = true;
        else if (arg == "rgbd") rgbd = true;
        else if (arg == "fast") fast = true;
        else if (arg == "nolc") gNoLC = true;
        else if (arg == "clahe") clahe = true;
        else if (arg == "fnonly") gFnOnly = true;
        else if (arg.rfind("ts=", 0) == 0) tsFile = arg.substr(3);
        else if (arg.rfind("assoc=", 0) == 0) assocFile = arg.substr(6);
        else if (arg.rfind("split=", 0) == 0) { if (sscanf(arg.c_str() + 6, "%d:%d", &splitA, &splitB) != 2) { fprintf(stderr, "split=<a>:<b>\n"); return 2; } }
        else { fprintf(stderr, "unknown argument %s\n", arg.c_str()); return 2; }
    }
    gSensor = rgbd ? System::RGBD : mono ? System::MONOCULAR : System::IMU_MONOCULAR;
    gImuSensor = gSensor == System::IMU_MONOCULAR;
    initArena();

    // Frames. Our recordings: <root>/timestamps.txt (ns), images <root>/mav0/cam0/data/<ns>.png. ts=<file>: the
    // timestamps of upstream's example programs (EuRoC / TUM-VI, ns, '#' comments). rgbd: upstream's association
    // file (rgb_t rgb_file depth_t depth_file, seconds), as rgbd_tum reads it.
    vector<long long> stamps;
    vector<double> tsec;
    vector<string> rgbFiles, depthFiles;
    if (rgbd) {
        ifstream f(assocFile);
        string line;
        while (getline(f, line)) {
            if (line.empty()) continue;
            stringstream ss(line);
            double t, td; string sr, sd;
            ss >> t >> sr >> td >> sd;
            tsec.push_back(t); rgbFiles.push_back(sr); depthFiles.push_back(sd);
        }
    } else {
        ifstream f(tsFile.empty() ? root + "/timestamps.txt" : tsFile);
        string line;
        while (getline(f, line)) {
            if (line.empty() || line[0] == '#') continue;
            string item = line.substr(0, line.find_first_of(" ,"));
            long long t = stoll(item);
            stamps.push_back(t); tsec.push_back(t * 1e-9);
        }
    }
    if (tsec.empty()) { fprintf(stderr, "no frames in %s\n", root.c_str()); return 1; }
    if (nframes <= 0 || nframes > (int)tsec.size()) nframes = (int)tsec.size();
    // split=<a>:<b>: frames [0, a), then System::ChangeDataset (a new map, the second session of E8), then [b, nframes)
    vector<int> order;
    for (int k = 0; k < nframes; ++k) if (splitA < 0 || k < splitA || k >= splitB) order.push_back(k);
    vector<vector<double>> imu;
    if (gImuSensor) {
        ifstream f(root + "/mav0/imu0/data.csv");
        string line;
        while (getline(f, line)) {
            if (line.empty() || line[0] == '#') continue;
            replace(line.begin(), line.end(), ',', ' ');
            stringstream ss(line);
            double t, gx, gy, gz, ax, ay, az;
            ss >> t >> gx >> gy >> gz >> ax >> ay >> az;
            imu.push_back({t * 1e-9, ax, ay, az, gx, gy, gz});
        }
        if (imu.empty()) { fprintf(stderr, "no IMU\n"); return 1; }
        if (splitA >= 0) { fprintf(stderr, "split is for the sensors without IMU\n"); return 2; }
    }

    gSys = new System(voc, yaml, (System::eSensor)gSensor, false);
    gFixScale = gSys->mpLoopCloser->mbFixScale;
    if (gNoLC) gSys->mpLoopCloser->mbActiveLC = false;   // the loop closer keeps every keyframe queued
    size_t next = 0;
    if (gImuSensor) { while (next < imu.size() && imu[next][0] <= tsec[0]) ++next; if (next > 0) --next; }
    vector<IMU::Point> held;
    bool started = false;
    cv::Ptr<cv::CLAHE> pClahe = cv::createCLAHE(3.0, cv::Size(8, 8));
    for (size_t oi = 0; oi < order.size(); ++oi) {
        int k = order[oi];
        if (splitA >= 0 && k == splitB && oi > 0) {
            printf("oracle: ChangeDataset before frame %d (second session)\n", k);
            gSys->ChangeDataset();
        }
        auto a = chrono::steady_clock::now();
        double t = tsec[k];
        if (rgbd) {
            cv::Mat im = cv::imread(root + "/" + rgbFiles[k], cv::IMREAD_UNCHANGED);
            cv::Mat dep = cv::imread(root + "/" + depthFiles[k], cv::IMREAD_UNCHANGED);
            if (im.empty() || dep.empty()) { fprintf(stderr, "cannot read %s\n", rgbFiles[k].c_str()); return 1; }
            gSys->TrackRGBD(im, dep, t);
        } else {
            cv::Mat im = readGray(root + "/mav0/cam0/data/" + to_string(stamps[k]) + ".png");
            if (im.empty()) { fprintf(stderr, "cannot read image %lld\n", stamps[k]); return 1; }
            if (clahe) pClahe->apply(im, im);
            if (mono) gSys->TrackMonocular(im, t);
            else {
                vector<IMU::Point> samples;
                if (k > 0) {
                    while (next < imu.size() && imu[next][0] <= t) {
                        const vector<double>& s = imu[next];
                        samples.emplace_back(float(s[1]), float(s[2]), float(s[3]), float(s[4]), float(s[5]), float(s[6]), s[0]);
                        ++next;
                    }
                }
                // orbslam3_track: frames with fewer than two IMU samples are held back
                held.insert(held.end(), samples.begin(), samples.end());
                if (!(started && held.size() < 2)) {
                    samples.swap(held); held.clear(); started = true;
                    gSys->TrackMonocular(im, t, samples);
                }
            }
        }
        double took = chrono::duration<double>(chrono::steady_clock::now() - a).count();
        if (!fast && oi + 1 < order.size()) {
            double wait = tsec[order[oi + 1]] - tsec[k] - took;
            if (wait > 0) this_thread::sleep_for(chrono::duration<double>(wait));
        }
    }
    gSys->Shutdown();
    if (!gSys->WaitForThreads(30)) { fprintf(stderr, "threads did not finish\n"); return 1; }
    LoopClosing* lc = gSys->mpLoopCloser;
    if (lc->mpThreadGBA && lc->mpThreadGBA->joinable()) lc->mpThreadGBA->join();
    printf("oracle: %zu frames tracked (sensor %d, fixed scale %d); local mapper queue %zu, loop closer queue %zu\n", order.size(), gSensor, (int)gFixScale,
           gSys->mpLocalMapper->mlNewKeyFrames.size(), lc->mlpLoopKeyFrameQueue.size());
    gSys->mpLocalMapper->EmptyQueue();
    gQueue.assign(lc->mlpLoopKeyFrameQueue.begin(), lc->mlpLoopKeyFrameQueue.end());
    lc->mlpLoopKeyFrameQueue.clear();
    lc->mbActiveLC = true;
    // a fresh loop closer state (constructor values)
    lc->mpLastCurrentKF = nullptr; lc->mpCurrentKF = nullptr; lc->mpLastMap = nullptr;
    lc->mbLoopDetected = false; lc->mnLoopNumCoincidences = 0; lc->mnLoopNumNotFound = 0;
    lc->mpLoopLastCurrentKF = nullptr; lc->mpLoopMatchedKF = nullptr; lc->mg2oLoopSlw = g2o::Sim3(); lc->mg2oLoopScw = g2o::Sim3();
    lc->mvpLoopMPs.clear(); lc->mvpLoopMatchedMPs.clear(); lc->mvpLoopMapPoints.clear(); lc->mvpCurrentConnectedKFs.clear();
    lc->mbMergeDetected = false; lc->mnMergeNumCoincidences = 0; lc->mnMergeNumNotFound = 0;
    lc->mpMergeLastCurrentKF = nullptr; lc->mpMergeMatchedKF = nullptr; lc->mg2oMergeSlw = g2o::Sim3();
    lc->mg2oMergeSmw = g2o::Sim3(); lc->mg2oMergeScw = g2o::Sim3(); lc->mSold_new = g2o::Sim3();
    lc->mvpMergeMPs.clear(); lc->mvpMergeMatchedMPs.clear(); lc->mvpMergeConnectedKFs.clear();
    lc->mnNumCorrection = 0; lc->mnCorrectionGBA = 0; lc->mLastLoopKFid = 0; lc->mnFullBAIdx = 0;
    lc->mbRunningGBA = false; lc->mbFinishedGBA = true; lc->mbStopGBA = false;

    collect();
    resetMarkers();
    writeDump(outdir + "/dump.bin");
    printf("oracle: atlas %zu maps (+ bad), dumped %zu keyframes, %zu map points; ADDRESS ORDER == ID ORDER: %s%s%s\n",
           gMaps.size(), gKFs.size(), gMPs.size(), gOrderOK ? "yes" : "no", gOrderOK ? "" : " - ", gOrderNote.c_str());
    for (Map* m : gMaps)
        printf("oracle: map rank %lld id %lu: %zu keyframes, %zu map points, inertial %d imuinit %d BA2 %d bad %d\n", mapRank(m), m->mnId,
               m->mspKeyFrames.size(), m->mspMapPoints.size(), m->mbIsInertial, m->mbImuInitialized, m->mbIMU_BA2, m->mbBad);
    // The generator under DUtils::Random (DUtils/linux_rand.h) reseeds with 1 on the first next() of a
    // process, so a SeedRand(seed) before that first draw has no effect. A monocular run has drawn
    // (TwoViewReconstruction); an RGB-D / stereo run has not. Draw once here so that every sensor
    // reaches the cases with the flag set and SeedRand(seed) takes effect; lc_check does the same.
    (void)DUtils::Random::RandomInt(0, 1);
    {
        pid_t pid = fork();
        if (pid == 0) { writeFnTests(outdir + "/fn.bin"); fflush(stdout); _exit(0); }
        int st = 0; waitpid(pid, &st, 0);
        if (!WIFEXITED(st) || WEXITSTATUS(st) != 0) { fprintf(stderr, "fn tests failed (status %d)\n", st); }
    }
    vector<Case> cs = gFnOnly ? vector<Case>() : makeCases();
    writeCases(outdir + "/cases.bin", cs);
    printf("oracle: %zu cases\n", cs.size());
    fflush(stdout);
    int failed = 0;
    for (size_t i = 0; i < cs.size(); ++i) {
        printf("---- case %zu %s\n", i, cs[i].name.c_str()); fflush(stdout);
        pid_t pid = fork();
        if (pid == 0) {
            // a crash of the C++ in a case: print its stack (diagnostics)
            auto onCrash = [](int sig) {
                void* fr[64]; int n = backtrace(fr, 64);
                fprintf(stderr, "case crashed with signal %d, stack:\n", sig); backtrace_symbols_fd(fr, n, 2); _exit(128 + sig);
            };
            signal(SIGSEGV, onCrash); signal(SIGBUS, onCrash); signal(SIGABRT, onCrash);
            runCase(cs[i], (int)i, outdir); fflush(stdout); _exit(0);
        }
        int st = 0; waitpid(pid, &st, 0);
        if (!WIFEXITED(st) || WEXITSTATUS(st) != 0) { fprintf(stderr, "case %zu failed (status %d)\n", i, st); ++failed; }
    }
    printf("oracle: %zu cases run, %d failed\n", cs.size(), failed);
    fflush(stdout);
    _exit(failed ? 1 : 0);
}
