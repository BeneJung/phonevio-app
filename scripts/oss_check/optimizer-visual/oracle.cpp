//
//  oracle.cpp  (scripts/oss_check/optimizer-visual)
//  phonevio: C++ oracle for the verification of OrbSlamSwift unit "optimizer-visual" (Optimizer.swift:
//  GlobalBundleAdjustemnt / BundleAdjustment, PoseOptimization, LocalBundleAdjustment (local mapping
//  and merge versions), OptimizeSim3).
//
//  It calls the ORIGINAL code of the C++ ORB-SLAM3 build (~/.orbslam3-upstream/src/ORB_SLAM3, linked
//  from liborbslam3.a):
//    1. ORB_SLAM3::System (MONOCULAR) runs on the first <nframes> frames of a recording in EuRoC
//       layout, paced in real time like mono_inertial (or as fast as possible with "fast"), then
//       Shutdown + WaitForThreads. The map with the most keyframes is the test map.
//    2. The map (keyframes: id, pose (raw quaternion + translation), undistorted keypoints, uRight,
//       map point matches, ordered covisibles; map points: id, position, normal, min/max distance,
//       reference keyframe, observations; camera, scale pyramid) is written to <outdir>/map.bin,
//       together with the bad keyframes / map points that its observations and matches still
//       reference (flagged bad, not in the map's sets), as the threaded C++ leaves them.
//    3. Test cases are generated from the map and written to <outdir>/cases.bin:
//         PoseOptimization  a Frame built from each keyframe's keypoints and map point matches, start pose
//                           = keyframe pose (perturbed or not), with and without injected wrong matches
//                           (also to bad map points), plus cases with only 2 and 8 matches;
//         LocalBundleAdjustment(pKF, ...)   for every keyframe, plus one with *pbStopFlag = true and three
//                                           on a map flagged inertial (setUserLambdaInit(100));
//         GlobalBundleAdjustemnt            nLoopKF = origin (SetPose path) and != origin (mTcwGBA path),
//                                           robust and non-robust, 1 and 10 iterations, *pbStopFlag = true;
//         LocalBundleAdjustment(pMainKF, vpAdjustKF, vpFixedKF, ...)  (merge) on covisible windows, one with
//                           a keyframe in both lists (duplicate vertex id), one with *pbStopFlag = true;
//         OptimizeSim3      two real keyframes, the matches are their shared map points (S12 = T1w T2w^-1,
//                           scale 1), or new map points at the KF2-camera positions divided by a known
//                           scale s (known Sim3 = (R12, t12, s)), with injected wrong matches, matches
//                           that are not seen in KF2 (bAllPoints), matches without a KF1 map point and
//                           matches to bad map points,
//                           start = known Sim3 perturbed, bFixScale true / false.
//    4. Every case runs in a fork() of the process (a private copy of the map), after the BA markers
//       (mnBALocalForKF, mnBAFixedForKF, mnBALocalForMerge, mnBAGlobalForKF) are reset to 0, which is what the Swift
//       side's freshly built map has. The child writes <outdir>/res_<k>.bin: the case's scalar results
//       and the state of every keyframe and map point afterwards.
//  main.swift (ov_check) rebuilds the map from map.bin, runs every case on the Swift port
//  and compares with res_<k>.bin.
//
//  std::set<KeyFrame*> / std::map<KeyFrame*,...> iterate in address order in the C++ and in mnId order
//  in the port (PORTING.md section 4); the oracle reports whether the two orders agree for the test map
//  (keyframes, map points, every observation map). In practice they do not (heap addresses), so the
//  sparse BAs add their edges in a different order than the port: H is summed in another order, which
//  changes the double results in the last bits only (the float results came out identical).
//
//  Usage: oracle <ORBvoc.bin> <settings.yaml> <euroc folder> <nframes> <outdir> [fast]
//  Build: build.sh in this folder.
//
//  This program uses ORB-SLAM3 and is therefore under the GNU General Public License, version 3
//  or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez
//  Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  g2o: BSD licence, Copyright (C) 2011 Rainer Kuemmerle, Giorgio Grisetti, Hauke Strasdat,
//  Kurt Konolige, and Wolfram Burgard. Sophus: MIT licence.
//
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <string>
#include <vector>
#include <list>
#include <set>
#include <map>
#include <mutex>
#include <thread>
#include <chrono>
#include <fstream>
#include <sstream>
#include <iostream>
#include <algorithm>
#include <unordered_set>
#include <unordered_map>
#include <unistd.h>
#include <sys/wait.h>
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

// The protected members of MapPoint (mfMinDistance, mfMaxDistance) are read directly.
#define private public
#define protected public
#include "ImuTypes.h"
#include "CameraModels/GeometricCamera.h"
#include "CameraModels/Pinhole.h"
#include "Frame.h"
#include "KeyFrame.h"
#include "MapPoint.h"
#include "Map.h"
#undef private
#undef protected
#include "System.h"
#include "Atlas.h"
#include "Optimizer.h"

using namespace std;
using namespace ORB_SLAM3;

// ---------------------------------------------------------------------------------------------
// Images (CoreGraphics, as mono_inertial with NO_IMGCODECS)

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

// ---------------------------------------------------------------------------------------------
// Binary writer (little-endian)

struct Writer {
    vector<uint8_t> b;
    void i(int64_t v) { int32_t x = (int32_t)v; app(&x, 4); }
    void f(float v) { app(&v, 4); }
    void d(double v) { app(&v, 8); }
    void app(const void* p, size_t n) { const uint8_t* c = (const uint8_t*)p; b.insert(b.end(), c, c + n); }
    bool save(const string& p) {
        FILE* fp = fopen(p.c_str(), "wb"); if (!fp) return false;
        size_t w = fwrite(b.data(), 1, b.size(), fp); fclose(fp); return w == b.size();
    }
};

static void putSE3f(Writer& w, const Sophus::SE3f& T) {
    const Eigen::Quaternionf& q = T.unit_quaternion();
    w.f(q.x()); w.f(q.y()); w.f(q.z()); w.f(q.w());
    w.f(T.translation().x()); w.f(T.translation().y()); w.f(T.translation().z());
}

// ---------------------------------------------------------------------------------------------
// Deterministic generator for the case choices

struct LCG {
    uint64_t s;
    explicit LCG(uint64_t seed) : s(seed) {}
    uint32_t next() { s = s * 6364136223846793005ULL + 1442695040888963407ULL; return (uint32_t)(s >> 33); }
    int below(int n) { return n <= 0 ? 0 : (int)(next() % (uint32_t)n); }
};

// ---------------------------------------------------------------------------------------------
// Test map
//
// The threaded C++ leaves dangling references behind: map points observed by keyframes that are bad
// (culled while the point was being fused), and keyframes whose matches still hold bad map points.
// Those objects are no longer in the Map's sets, but the optimiser meets them through the observations
// and matches (and skips them through isBad()). The dump therefore holds the closure: every keyframe and
// map point reachable from the map through matches, observations, covisibility and reference keyframes,
// each with its bad flag and whether it is in the map's sets.

static Map* gMap = nullptr;
static vector<KeyFrame*> gKFs;          // the closure, sorted by mnId
static vector<MapPoint*> gMPs;          // the closure, sorted by mnId
static vector<KeyFrame*> gGoodKFs;      // good and in the map
static vector<MapPoint*> gGoodMPs;      // good and in the map
static map<long, KeyFrame*> gKFById;
static map<long, MapPoint*> gMPById;
static set<KeyFrame*> gKFInMap;
static set<MapPoint*> gMPInMap;

static long mpIdOrMinus(MapPoint* p) { return p ? (long)p->mnId : -1; }

// A match that a test case may use: a good map point of the map.
static MapPoint* goodMatch(KeyFrame* pKF, size_t i) {
    MapPoint* p = pKF->GetMapPoint(i);
    if (!p || p->isBad() || !gMPInMap.count(p)) return nullptr;
    return p;
}

static void collect() {
    set<KeyFrame*> kfs; set<MapPoint*> mps;
    vector<KeyFrame*> qk; vector<MapPoint*> qm;
    for (KeyFrame* k : gMap->GetAllKeyFrames()) { gKFInMap.insert(k); if (kfs.insert(k).second) qk.push_back(k); }
    for (MapPoint* p : gMap->GetAllMapPoints()) { if (!p) continue; gMPInMap.insert(p); if (mps.insert(p).second) qm.push_back(p); }
    while (!qk.empty() || !qm.empty()) {
        if (!qk.empty()) {
            KeyFrame* k = qk.back(); qk.pop_back();
            for (MapPoint* p : k->GetMapPointMatches()) if (p && mps.insert(p).second) qm.push_back(p);
            for (KeyFrame* c : k->GetVectorCovisibleKeyFrames()) if (c && kfs.insert(c).second) qk.push_back(c);
        } else {
            MapPoint* p = qm.back(); qm.pop_back();
            for (auto& o : p->GetObservations()) if (kfs.insert(o.first).second) qk.push_back(o.first);
            KeyFrame* r = p->GetReferenceKeyFrame();
            if (r && kfs.insert(r).second) qk.push_back(r);
        }
    }
    gKFs.assign(kfs.begin(), kfs.end());
    gMPs.assign(mps.begin(), mps.end());
    sort(gKFs.begin(), gKFs.end(), [](KeyFrame* a, KeyFrame* b) { return a->mnId < b->mnId; });
    sort(gMPs.begin(), gMPs.end(), [](MapPoint* a, MapPoint* b) { return a->mnId < b->mnId; });
    for (KeyFrame* k : gKFs) {
        if (gKFById.count(k->mnId)) { fprintf(stderr, "duplicate keyframe id %lu\n", k->mnId); exit(1); }
        gKFById[k->mnId] = k;
        if (!k->isBad() && gKFInMap.count(k)) gGoodKFs.push_back(k);
    }
    for (MapPoint* p : gMPs) {
        if (gMPById.count(p->mnId)) { fprintf(stderr, "duplicate map point id %lu\n", p->mnId); exit(1); }
        gMPById[p->mnId] = p;
        if (!p->isBad() && gMPInMap.count(p)) gGoodMPs.push_back(p);
    }
}

static void writeMap(const string& path, bool& kfAddrOrder, bool& mpAddrOrder, bool& obsAddrOrder) {
    Writer w;
    w.app("OSVMAP02", 8);
    KeyFrame* k0 = gGoodKFs[0];
    Pinhole* cam = dynamic_cast<Pinhole*>(k0->mpCamera);
    if (!cam) { fprintf(stderr, "camera is not Pinhole\n"); exit(1); }
    w.i(4); for (int j = 0; j < 4; ++j) w.f(cam->getParameter(j));
    w.i(k0->mnScaleLevels); w.f(k0->mfScaleFactor); w.f(k0->mfLogScaleFactor);
    for (int l = 0; l < k0->mnScaleLevels; ++l) w.f(k0->mvScaleFactors[l]);
    for (int l = 0; l < k0->mnScaleLevels; ++l) w.f(k0->mvLevelSigma2[l]);
    for (int l = 0; l < k0->mnScaleLevels; ++l) w.f(k0->mvInvLevelSigma2[l]);
    w.i(gMap->GetInitKFid()); w.i(gMap->GetOriginKF() ? (long)gMap->GetOriginKF()->mnId : -1); w.i(gMap->IsInertial() ? 1 : 0);
    w.i(KeyFrame::nNextId); w.i(MapPoint::nNextId);
    w.i(gKFs.size());
    for (KeyFrame* pKF : gKFs) {
        if (pKF->mpCamera != k0->mpCamera) { fprintf(stderr, "more than one camera\n"); exit(1); }
        if (pKF->GetMap() != gMap) { fprintf(stderr, "keyframe %lu of another map\n", pKF->mnId); exit(1); }
        w.i(pKF->mnId); w.i(pKF->mnFrameId); w.i(pKF->isBad() ? 1 : 0); w.i(gKFInMap.count(pKF) ? 1 : 0);
        putSE3f(w, pKF->GetPose());
        w.i(pKF->N);
        for (int i = 0; i < pKF->N; ++i) {
            const cv::KeyPoint& kp = pKF->mvKeysUn[i];
            w.f(kp.pt.x); w.f(kp.pt.y); w.i(kp.octave); w.f(pKF->mvuRight[i]);
        }
        for (int i = 0; i < pKF->N; ++i) w.i(mpIdOrMinus(pKF->GetMapPoint(i)));
        vector<KeyFrame*> cov = pKF->GetVectorCovisibleKeyFrames();
        w.i(cov.size());
        for (KeyFrame* c : cov) { w.i(c->mnId); w.i(pKF->GetWeight(c)); }
    }
    w.i(gMPs.size());
    obsAddrOrder = true;
    for (MapPoint* p : gMPs) {
        if (p->GetMap() != gMap) { fprintf(stderr, "map point %lu of another map\n", p->mnId); exit(1); }
        w.i(p->mnId); w.i(p->isBad() ? 1 : 0); w.i(gMPInMap.count(p) ? 1 : 0);
        Eigen::Vector3f X = p->GetWorldPos(), n = p->GetNormal();
        w.f(X.x()); w.f(X.y()); w.f(X.z()); w.f(n.x()); w.f(n.y()); w.f(n.z());
        w.f(p->mfMinDistance); w.f(p->mfMaxDistance);
        KeyFrame* ref = p->GetReferenceKeyFrame();
        w.i(ref ? (long)ref->mnId : -1);
        w.i(p->mnFirstKFid);
        map<KeyFrame*, tuple<int,int>> obs = p->GetObservations();
        long last = -1;
        for (auto& o : obs) { if ((long)o.first->mnId < last) obsAddrOrder = false; last = o.first->mnId; }
        w.i(obs.size());
        for (auto& o : obs) { w.i(o.first->mnId); w.i(get<0>(o.second)); w.i(get<1>(o.second)); }
    }
    // address order (std::set iteration) vs id order
    vector<KeyFrame*> akf = gMap->GetAllKeyFrames();
    vector<MapPoint*> amp = gMap->GetAllMapPoints();
    kfAddrOrder = true; long last = -1;
    for (KeyFrame* k : akf) { if ((long)k->mnId < last) kfAddrOrder = false; last = k->mnId; }
    mpAddrOrder = true; last = -1;
    for (MapPoint* p : amp) { if ((long)p->mnId < last) mpAddrOrder = false; last = p->mnId; }
    w.i(kfAddrOrder ? 1 : 0); w.i(mpAddrOrder ? 1 : 0); w.i(obsAddrOrder ? 1 : 0);
    if (!w.save(path)) { fprintf(stderr, "cannot write %s\n", path.c_str()); exit(1); }
}

// ---------------------------------------------------------------------------------------------
// Cases

enum { CASE_POSE = 1, CASE_LBA = 2, CASE_GBA = 3, CASE_MERGE = 4, CASE_SIM3 = 5 };

struct NewMP { Eigen::Vector3f pos; long refKF; long obsKF; int obsIdx; };

struct Case {
    int type = 0;
    // pose
    long kf = -1; Sophus::SE3f T; vector<long> mpIds;
    // lba (inertial: the map is flagged inertial first, so the solver gets setUserLambdaInit(100))
    int stop = 0, inertial = 0;
    // gba
    int nIter = 0; long nLoopKF = 0; int robust = 1;
    // merge
    vector<long> adj, fix;
    // sim3
    long kf2 = -1; Eigen::Quaterniond q; Eigen::Vector3d t; double s = 1; float th2 = 10; int fixScale = 0, allPoints = 0;
    vector<pair<int,long>> matches;   // (kind 0 none / 1 map point id / 2 new map point index, value)
    vector<NewMP> news;
    double knownS = 1; Eigen::Quaterniond knownQ; Eigen::Vector3d knownT;
};

static void writeCases(const string& path, const vector<Case>& cs) {
    Writer w;
    w.app("OSVCAS03", 8);
    w.i(cs.size());
    for (const Case& c : cs) {
        w.i(c.type);
        switch (c.type) {
        case CASE_POSE:
            w.i(c.kf); putSE3f(w, c.T); w.i(c.mpIds.size()); for (long m : c.mpIds) w.i(m); break;
        case CASE_LBA:
            w.i(c.kf); w.i(c.stop); w.i(c.inertial); break;
        case CASE_GBA:
            w.i(c.nIter); w.i(c.nLoopKF); w.i(c.robust); w.i(c.stop); break;
        case CASE_MERGE:
            w.i(c.kf); w.i(c.adj.size()); for (long k : c.adj) w.i(k); w.i(c.fix.size()); for (long k : c.fix) w.i(k); w.i(c.stop); break;
        case CASE_SIM3:
            w.i(c.kf); w.i(c.kf2);
            w.d(c.q.x()); w.d(c.q.y()); w.d(c.q.z()); w.d(c.q.w()); w.d(c.t.x()); w.d(c.t.y()); w.d(c.t.z()); w.d(c.s);
            w.f(c.th2); w.i(c.fixScale); w.i(c.allPoints);
            w.i(c.matches.size()); for (auto& m : c.matches) { w.i(m.first); w.i(m.second); }
            w.i(c.news.size());
            for (auto& n : c.news) { w.f(n.pos.x()); w.f(n.pos.y()); w.f(n.pos.z()); w.i(n.refKF); w.i(n.obsKF); w.i(n.obsIdx); }
            w.d(c.knownQ.x()); w.d(c.knownQ.y()); w.d(c.knownQ.z()); w.d(c.knownQ.w());
            w.d(c.knownT.x()); w.d(c.knownT.y()); w.d(c.knownT.z()); w.d(c.knownS);
            break;
        }
    }
    if (!w.save(path)) { fprintf(stderr, "cannot write %s\n", path.c_str()); exit(1); }
}

static Sophus::SE3f perturb(const Sophus::SE3f& T, float a, float b) {
    Sophus::SE3f d(Sophus::SO3f::exp(Eigen::Vector3f(0.010f * a, -0.015f * a, 0.020f * a)),
                   Eigen::Vector3f(0.030f * b, -0.020f * b, 0.025f * b));
    return d * T;
}

static vector<Case> makeCases() {
    vector<Case> cs;
    LCG rng(20261203);
    vector<MapPoint*> badMPs;   // bad map points still referenced (they keep their last position)
    for (MapPoint* p : gMPs) if (p->isBad()) badMPs.push_back(p);
    // PoseOptimization
    for (size_t k = 0; k < gGoodKFs.size(); ++k) {
        KeyFrame* pKF = gGoodKFs[k];
        for (int variant = 0; variant < 3; ++variant) {
            Case c; c.type = CASE_POSE; c.kf = pKF->mnId;
            c.mpIds.assign(pKF->N, -1);
            vector<int> withMP;
            for (int i = 0; i < pKF->N; ++i) { MapPoint* p = goodMatch(pKF, i); if (p) { c.mpIds[i] = p->mnId; withMP.push_back(i); } }
            if (variant >= 1 && !withMP.empty()) {
                // wrong matches: every 8th matched keypoint gets the map point of a random other keypoint
                for (size_t j = 3; j < withMP.size(); j += 8) c.mpIds[withMP[j]] = c.mpIds[withMP[rng.below((int)withMP.size())]];
                // keypoints without a map point that get a random map point
                for (int i = 0, n = 0; i < pKF->N && n < 15; ++i)
                    if (c.mpIds[i] < 0 && rng.below(10) == 0) { c.mpIds[i] = gGoodMPs[rng.below((int)gGoodMPs.size())]->mnId; ++n; }
                // and two bad map points (PoseOptimization does not look at isBad())
                for (int i = 0, n = 0; i < pKF->N && n < 2 && !badMPs.empty(); ++i)
                    if (c.mpIds[i] < 0 && rng.below(20) == 0) { c.mpIds[i] = badMPs[rng.below((int)badMPs.size())]->mnId; ++n; }
            }
            c.T = variant == 1 ? pKF->GetPose() : perturb(pKF->GetPose(), 1.0f + 0.5f * (k % 3), variant == 2 ? 2.0f : 1.0f);
            cs.push_back(c);
        }
    }
    {   // few correspondences: 2 (returns 0) and 8 (fewer than 10 edges)
        KeyFrame* pKF = gGoodKFs[gGoodKFs.size() / 2];
        for (int keep : {2, 8}) {
            Case c; c.type = CASE_POSE; c.kf = pKF->mnId; c.mpIds.assign(pKF->N, -1);
            int n = 0;
            for (int i = 0; i < pKF->N && n < keep; ++i) { MapPoint* p = goodMatch(pKF, i); if (p) { c.mpIds[i] = p->mnId; ++n; } }
            c.T = perturb(pKF->GetPose(), 1.0f, 1.0f);
            cs.push_back(c);
        }
    }
    // LocalBundleAdjustment (local mapping)
    for (KeyFrame* pKF : gGoodKFs) { Case c; c.type = CASE_LBA; c.kf = pKF->mnId; cs.push_back(c); }
    { Case c; c.type = CASE_LBA; c.kf = gGoodKFs.back()->mnId; c.stop = 1; cs.push_back(c); }
    for (size_t k = gGoodKFs.size() / 3; k < gGoodKFs.size(); k += max<size_t>(1, gGoodKFs.size() / 3)) {
        Case c; c.type = CASE_LBA; c.kf = gGoodKFs[k]->mnId; c.inertial = 1; cs.push_back(c);
    }
    // GlobalBundleAdjustemnt
    long origin = gMap->GetOriginKF()->mnId;
    long other = gGoodKFs.back()->mnId;
    for (int it : {1, 10}) for (int robust : {1, 0}) {
        Case c; c.type = CASE_GBA; c.nIter = it; c.nLoopKF = origin; c.robust = robust; cs.push_back(c);
    }
    { Case c; c.type = CASE_GBA; c.nIter = 10; c.nLoopKF = other; c.robust = 1; cs.push_back(c); }
    { Case c; c.type = CASE_GBA; c.nIter = 10; c.nLoopKF = origin; c.robust = 1; c.stop = 1; cs.push_back(c); }   // *pbStopFlag = true
    // LocalBundleAdjustment (merge)
    for (size_t k = 2; k < gGoodKFs.size(); k += max<size_t>(1, gGoodKFs.size() / 6)) {
        KeyFrame* pKF = gGoodKFs[k];
        vector<KeyFrame*> cov = pKF->GetVectorCovisibleKeyFrames();
        Case c; c.type = CASE_MERGE; c.kf = pKF->mnId;
        c.adj.push_back(pKF->mnId);
        for (size_t j = 0; j < cov.size(); ++j) {
            if (cov[j]->isBad() || !gKFInMap.count(cov[j])) continue;
            if (c.adj.size() < 5) c.adj.push_back(cov[j]->mnId);
            else if (c.fix.size() < 5) c.fix.push_back(cov[j]->mnId);
        }
        if (c.fix.empty()) continue;
        cs.push_back(c);
        if (k == 2) {   // a keyframe that is both adjustable and fixed (duplicate vertex id); *pbStopFlag = true
            Case d = c; d.adj.push_back(c.fix[0]); cs.push_back(d);
            Case e = c; e.stop = 1; cs.push_back(e);
        }
    }
    // OptimizeSim3
    int nSim3 = 0;
    for (size_t k = 1; k < gGoodKFs.size() && nSim3 < 12; k += max<size_t>(1, gGoodKFs.size() / 6)) {
        KeyFrame* pKF1 = gGoodKFs[k];
        vector<KeyFrame*> cov = pKF1->GetVectorCovisibleKeyFrames();
        if (cov.size() < 3) continue;
        KeyFrame* pKF2 = cov[2];
        if (pKF2->isBad() || !gKFInMap.count(pKF2)) continue;
        // the true relative pose (double)
        Sophus::SE3d T1w = pKF1->GetPose().cast<double>(), T2w = pKF2->GetPose().cast<double>();
        Sophus::SE3d T12 = T1w * T2w.inverse();
        for (int variant = 0; variant < 4; ++variant) {
            Case c; c.type = CASE_SIM3; c.kf = pKF1->mnId; c.kf2 = pKF2->mnId;
            const bool scaled = variant >= 2;
            const double sKnown = scaled ? 1.7 : 1.0;
            c.fixScale = (variant == 1) ? 1 : 0;
            c.allPoints = (variant % 2 == 1) ? 1 : 0;
            c.th2 = 10.0f;
            Eigen::Matrix3f R2w = pKF2->GetRotation(); Eigen::Vector3f t2w = pKF2->GetTranslation();
            for (int i = 0; i < pKF1->N; ++i) {
                MapPoint* p1 = goodMatch(pKF1, i);
                if (!p1) {
                    // a few matches without a KF1 map point: a random map point of KF2
                    if (rng.below(60) == 0) {
                        vector<MapPoint*> v2 = pKF2->GetMapPointMatches();
                        MapPoint* p2 = v2.empty() ? nullptr : v2[rng.below((int)v2.size())];
                        if (p2 && gMPInMap.count(p2) && !p2->isBad()) c.matches.push_back({1, (long)p2->mnId});
                        else c.matches.push_back({0, -1});
                    } else c.matches.push_back({0, -1});
                    continue;
                }
                int i2 = get<0>(p1->GetIndexInKeyFrame(pKF2));
                bool wrong = rng.below(12) == 0;
                MapPoint* p2 = p1;
                if (wrong) p2 = gGoodMPs[rng.below((int)gGoodMPs.size())];
                if (!scaled && !badMPs.empty() && rng.below(40) == 0) {   // a bad map point: nBadMPs path
                    c.matches.push_back({1, (long)badMPs[rng.below((int)badMPs.size())]->mnId}); continue;
                }
                if (i2 < 0 && !wrong && rng.below(3) != 0) { c.matches.push_back({0, -1}); continue; }
                if (!scaled) { c.matches.push_back({1, (long)p2->mnId}); continue; }
                // new map point whose position in the KF2 camera is divided by s
                Eigen::Vector3f X = p2->GetWorldPos();
                Eigen::Vector3f P2c = R2w * X + t2w;
                Eigen::Vector3f P2cs = P2c / (float)sKnown;
                Eigen::Vector3f Xs = R2w.transpose() * (P2cs - t2w);
                NewMP n; n.pos = Xs; n.refKF = pKF2->mnId;
                int j2 = get<0>(p2->GetIndexInKeyFrame(pKF2));
                n.obsKF = j2 >= 0 ? (long)pKF2->mnId : -1; n.obsIdx = j2;
                c.matches.push_back({2, (long)c.news.size()});
                c.news.push_back(n);
            }
            c.knownQ = T12.unit_quaternion(); c.knownT = T12.translation(); c.knownS = sKnown;
            // start: known Sim3 perturbed
            Eigen::Quaterniond dq(Sophus::SO3d::exp(Eigen::Vector3d(0.02, -0.01, 0.015)).unit_quaternion());
            c.q = (dq * T12.unit_quaternion()).normalized();
            c.t = T12.translation() + Eigen::Vector3d(0.03, -0.02, 0.04);
            c.s = sKnown * (c.fixScale ? 1.0 : 1.08);
            cs.push_back(c);
            ++nSim3;
        }
    }
    return cs;
}

// ---------------------------------------------------------------------------------------------
// Results

static void putState(Writer& w) {
    w.i(gKFs.size());
    for (KeyFrame* pKF : gKFs) {
        w.i(pKF->mnId);
        putSE3f(w, pKF->GetPose());
        putSE3f(w, pKF->mTcwGBA);
        w.i(pKF->mnBAGlobalForKF);
        w.i(pKF->N);
        for (int i = 0; i < pKF->N; ++i) { MapPoint* p = pKF->GetMapPoint(i); w.i(p ? (long)p->mnId : -1); }
    }
    w.i(gMPs.size());
    for (MapPoint* p : gMPs) {
        w.i(p->mnId); w.i(p->isBad() ? 1 : 0);
        Eigen::Vector3f X = p->GetWorldPos(), n = p->GetNormal();
        w.f(X.x()); w.f(X.y()); w.f(X.z()); w.f(n.x()); w.f(n.y()); w.f(n.z());
        w.f(p->mfMinDistance); w.f(p->mfMaxDistance);
        bool gba = p->mnBAGlobalForKF != 0;
        w.f(gba ? p->mPosGBA.x() : 0.f); w.f(gba ? p->mPosGBA.y() : 0.f); w.f(gba ? p->mPosGBA.z() : 0.f);
        w.i(p->mnBAGlobalForKF);
        map<KeyFrame*, tuple<int,int>> obs = p->GetObservations();
        vector<long> ids; for (auto& o : obs) ids.push_back(o.first->mnId);
        // observations sorted by keyframe id (the comparison is of the set)
        vector<pair<long, pair<int,int>>> v;
        for (auto& o : obs) v.push_back({(long)o.first->mnId, {get<0>(o.second), get<1>(o.second)}});
        sort(v.begin(), v.end());
        w.i(v.size()); for (auto& o : v) { w.i(o.first); w.i(o.second.first); w.i(o.second.second); }
    }
}

static void resetMarkers() {
    for (KeyFrame* k : gKFs) { k->mnBALocalForKF = 0; k->mnBAFixedForKF = 0; k->mnBALocalForMerge = 0; k->mnBAGlobalForKF = 0; }
    for (MapPoint* p : gMPs) { p->mnBALocalForKF = 0; p->mnBALocalForMerge = 0; p->mnBAGlobalForKF = 0; }
}

static void runCase(const Case& c, int idx, const string& outdir) {
    resetMarkers();
    Writer w;
    w.app("OSVRES01", 8);
    w.i(c.type); w.i(idx);
    vector<long> ints; vector<double> dbls;
    // case specific outputs written after the state
    Writer extra;
    switch (c.type) {
    case CASE_POSE: {
        KeyFrame* pKF = gKFById[c.kf];
        Frame F;
        F.N = pKF->N;
        F.mvKeysUn = pKF->mvKeysUn;
        F.mvKeys = pKF->mvKeysUn;
        F.mvuRight = pKF->mvuRight;
        F.mvInvLevelSigma2 = pKF->mvInvLevelSigma2;
        F.mpCamera = pKF->mpCamera;
        F.mpCamera2 = nullptr;
        F.Nleft = -1;
        F.mvpMapPoints.assign(F.N, nullptr);
        for (int i = 0; i < F.N; ++i) if (c.mpIds[i] >= 0) F.mvpMapPoints[i] = gMPById[c.mpIds[i]];
        F.mvbOutlier.assign(F.N, false);
        F.SetPose(c.T);
        int nIn = Optimizer::PoseOptimization(&F);
        ints.push_back(nIn);
        putSE3f(extra, F.GetPose());
        extra.i(F.N); for (int i = 0; i < F.N; ++i) extra.i(F.mvbOutlier[i] ? 1 : 0);
        break;
    }
    case CASE_LBA: {
        KeyFrame* pKF = gKFById[c.kf];
        bool stop = c.stop != 0;
        int nf = -7, no = -7, nm = -7, ne = -7;
        if (c.inertial) gMap->SetInertialSensor();
        const int changeBefore = gMap->GetMapChangeIndex();
        Optimizer::LocalBundleAdjustment(pKF, c.stop ? &stop : nullptr, gMap, nf, no, nm, ne);
        ints.push_back(nf); ints.push_back(no); ints.push_back(ne); ints.push_back(gMap->GetMapChangeIndex() - changeBefore);
        extra.i(gMap->msOptKFs.size()); for (long k : gMap->msOptKFs) extra.i(k);
        extra.i(gMap->msFixedKFs.size()); for (long k : gMap->msFixedKFs) extra.i(k);
        break;
    }
    case CASE_GBA: {
        bool stop = c.stop != 0;
        Optimizer::GlobalBundleAdjustemnt(gMap, c.nIter, c.stop ? &stop : nullptr, (unsigned long)c.nLoopKF, c.robust != 0);
        break;
    }
    case CASE_MERGE: {
        KeyFrame* pKF = gKFById[c.kf];
        vector<KeyFrame*> adj, fix;
        for (long k : c.adj) adj.push_back(gKFById[k]);
        for (long k : c.fix) fix.push_back(gKFById[k]);
        bool stop = c.stop != 0;
        Optimizer::LocalBundleAdjustment(pKF, adj, fix, &stop);
        break;
    }
    case CASE_SIM3: {
        KeyFrame* pKF1 = gKFById[c.kf];
        KeyFrame* pKF2 = gKFById[c.kf2];
        vector<MapPoint*> news;
        for (const NewMP& n : c.news) {
            MapPoint* p = new MapPoint(n.pos, gKFById[n.refKF], gMap);
            if (n.obsKF >= 0) p->AddObservation(gKFById[n.obsKF], n.obsIdx);
            news.push_back(p);
        }
        vector<MapPoint*> vpMatches1(c.matches.size(), nullptr);
        for (size_t i = 0; i < c.matches.size(); ++i) {
            if (c.matches[i].first == 1) vpMatches1[i] = gMPById[c.matches[i].second];
            else if (c.matches[i].first == 2) vpMatches1[i] = news[c.matches[i].second];
        }
        g2o::Sim3 S12(c.q, c.t, c.s);
        Eigen::Matrix<double,7,7> H;
        int nIn = Optimizer::OptimizeSim3(pKF1, pKF2, vpMatches1, S12, c.th2, c.fixScale != 0, H, c.allPoints != 0);
        ints.push_back(nIn);
        dbls.push_back(S12.rotation().x()); dbls.push_back(S12.rotation().y()); dbls.push_back(S12.rotation().z());
        dbls.push_back(S12.rotation().w());
        dbls.push_back(S12.translation().x()); dbls.push_back(S12.translation().y()); dbls.push_back(S12.translation().z());
        dbls.push_back(S12.scale());
        extra.i(vpMatches1.size());
        for (size_t i = 0; i < vpMatches1.size(); ++i) {
            MapPoint* p = vpMatches1[i];
            long code = -1;
            if (p) {
                if (c.matches[i].first == 2) code = 1000000 + c.matches[i].second; else code = p->mnId;
            }
            extra.i(code);
        }
        break;
    }
    }
    w.i(ints.size()); for (long v : ints) w.i(v);
    w.i(dbls.size()); for (double v : dbls) w.d(v);
    putState(w);
    w.app(extra.b.data(), extra.b.size());
    char name[64]; snprintf(name, sizeof name, "/res_%d.bin", idx);
    if (!w.save(outdir + name)) { fprintf(stderr, "cannot write result %d\n", idx); _exit(1); }
}

// ---------------------------------------------------------------------------------------------

int main(int argc, char** argv) {
    if (argc < 6) { fprintf(stderr, "usage: oracle <ORBvoc.bin> <settings.yaml> <euroc folder> <nframes> <outdir> [fast]\n"); return 2; }
    string voc = argv[1], yaml = argv[2], root = argv[3], outdir = argv[5];
    int nframes = atoi(argv[4]);
    bool fast = argc > 6 && string(argv[6]) == "fast";

    vector<long long> stamps;
    { ifstream f(root + "/timestamps.txt"); long long t; while (f >> t) stamps.push_back(t); }
    if (stamps.empty()) { fprintf(stderr, "no frames in %s\n", root.c_str()); return 1; }
    if (nframes <= 0 || nframes > (int)stamps.size()) nframes = (int)stamps.size();

    System* sys = new System(voc, yaml, System::MONOCULAR, false);
    for (int k = 0; k < nframes; ++k) {
        cv::Mat im = readGray(root + "/mav0/cam0/data/" + to_string(stamps[k]) + ".png");
        if (im.empty()) { fprintf(stderr, "cannot read image %lld\n", stamps[k]); return 1; }
        auto a = chrono::steady_clock::now();
        sys->TrackMonocular(im, stamps[k] * 1e-9);
        double took = chrono::duration<double>(chrono::steady_clock::now() - a).count();
        if (!fast && k + 1 < nframes) {
            double wait = (stamps[k + 1] - stamps[k]) * 1e-9 - took;
            if (wait > 0) this_thread::sleep_for(chrono::duration<double>(wait));
        }
    }
    sys->Shutdown();
    if (!sys->WaitForThreads(10)) { fprintf(stderr, "threads did not finish\n"); return 1; }

    // the map with the most keyframes
    size_t most = 0;
    for (Map* m : sys->GetAtlas()->GetAllMaps()) if (m->GetAllKeyFrames().size() > most) { most = m->GetAllKeyFrames().size(); gMap = m; }
    if (!gMap || most < 5) { fprintf(stderr, "no map with at least 5 keyframes\n"); return 1; }
    collect();
    bool kfo, mpo, obso;
    writeMap(outdir + "/map.bin", kfo, mpo, obso);
    vector<Case> cs = makeCases();
    writeCases(outdir + "/cases.bin", cs);
    printf("oracle: %d frames, map %lu: %zu good keyframes, %zu good map points (origin KF %lu, init KF %lu); "
           "dumped with the bad / unlisted ones they reference: %zu keyframes, %zu map points\n", nframes,
           gMap->GetId(), gGoodKFs.size(), gGoodMPs.size(), gMap->GetOriginKF()->mnId, gMap->GetInitKFid(), gKFs.size(), gMPs.size());
    printf("oracle: ADDRESS ORDER == ID ORDER: keyframes %s, map points %s, observations %s\n",
           kfo ? "yes" : "no", mpo ? "yes" : "no", obso ? "yes" : "no");
    printf("oracle: %zu cases\n", cs.size());
    fflush(stdout);

    int failed = 0;
    for (size_t i = 0; i < cs.size(); ++i) {
        pid_t pid = fork();
        if (pid == 0) { runCase(cs[i], (int)i, outdir); fflush(stdout); _exit(0); }
        int st = 0; waitpid(pid, &st, 0);
        if (!WIFEXITED(st) || WEXITSTATUS(st) != 0) { fprintf(stderr, "case %zu failed (status %d)\n", i, st); ++failed; }
    }
    printf("oracle: %zu cases run, %d failed\n", cs.size(), failed);
    _exit(failed ? 1 : 0);
}
