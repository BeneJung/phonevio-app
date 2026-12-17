//
//  oracle.cpp (scripts/oss_check/optimizer-inertial)
//  phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), unit "optimizer-inertial"
//  (OptimizerInertial.swift: FullInertialBA, LocalInertialBA, MergeInertialBA, Marginalize, the three
//  InertialOptimization overloads, PoseInertialOptimizationLastKeyFrame / LastFrame).
//
//  The C++ side of a dump-and-replay check. It runs the ORIGINAL ORB-SLAM3 of the C++ ORB-SLAM3 static
//  library (~/.orbslam3-upstream/build/macos/liborbslam3.a, the code the app's iOS build compiles) in
//  IMU_MONOCULAR mode on a real recording (EuRoC layout + orbslam3.yaml, normally iphone-lego1), paced
//  in real time like the mono_inertial runner. At chosen moments it stops the local mapper (RequestStop,
//  wait for isStopped, wait for the loop closer's queue to be empty), and fork()s one child process per
//  test. The child has the whole live C++ state; it writes the inputs of one Optimizer call (the map:
//  keyframes with poses, velocities, biases, IMU calibration, preintegrations incl. their measurement
//  lists, keypoints, map point matches; the map points with positions, observations, reference keyframe;
//  the frames of a pose optimisation incl. the previous frame's ConstraintPoseImu) to <name>.in, makes the
//  call on the ORIGINAL objects and writes the complete state afterwards (plus the returned values) to
//  <name>.out. The parent then releases the mapper and the run goes on. main.swift rebuilds the same
//  objects with OrbSlamSwift from <name>.in, makes the same call and compares with <name>.out.
//
//  Moments and tests (all names are listed in <outdir>/tests.txt):
//    S1   map not IMU-initialised, 1.7 s after its first keyframe (the inertial initialisation needs 2 s,
//         so the C++ has not made it yet): the prelude of LocalMapping::InitializeIMU (velocities from
//         positions, Rwg from the gravity direction) is made here, then
//           io_init   InertialOptimization(map, Rwg, scale, bg, ba, bMono, cov, false, false, 1e2, 1e10)
//         and in the same child, after ApplyScaledRotation and bImu = true, as InitializeIMU does:
//           fiba_init FullInertialBA(map, 100, false, curKF id, NULL, bInit = true, 1e2, 1e10)
//    S2a  IMU initialised for 1 s, S2b 8 s later (after VIBA 1): on the current map
//           liba[_large|_recinit|_pert]   LocalInertialBA(newest KF, NULL, map, ..., bLarge, bRecInit)
//           fiba_gba     FullInertialBA(map, 7, false, nLoopKF = newest id, NULL)           (as the GBA)
//           fiba_fixlocal FullInertialBA(map, 10, bFixLocal = true, 0, NULL), 3 newest KFs marked local
//           io_viba1 + fiba_viba1   InertialOptimization(... 1, 1e5) + FullInertialBA(bInit, 1, 1e5)
//           io_viba2 + fiba_viba2   InertialOptimization(... 0, 0)   + FullInertialBA(bInit = false)
//           io_bgba      InertialOptimization(map, bg, ba)
//           io_scale     InertialOptimization(map, Rwg, scale)
//           miba         MergeInertialBA(newest KF, the KF 8 back, NULL, map, corrPoses)
//    F    frames after the IMU initialisation (every 6th frame while tracking is OK): the current frame
//         (the C++ tracked it; with "_pert" its pose and velocity are perturbed first) with the previous
//         frame as it was after its own tracking (ConstraintPoseImu deep-copied then, because tracking
//         the current frame deletes it)
//           pio_lkf[_pert]_<frame>   PoseInertialOptimizationLastKeyFrame(frame)
//           pio_lf[_pert]_<frame>    PoseInertialOptimizationLastFrame(frame)
//    For every FullInertialBA test also <name>.sens: the same call after moving one input value (the
//    newest keyframe's velocity x) by one float ulp, to show how strongly the C++ result itself reacts
//    to rounding-size changes (diagnostic, not part of the verdict).
//    marg  Optimizer::Marginalize on seeded random symmetric positive (semi-)definite matrices
//          (30x30 with (0,14) as PoseInertialOptimizationLastFrame calls it, other blocks and sizes,
//          rank-deficient ones whose singular values fall under the 1e-6 threshold).
//  It also writes, per moment, whether the address order of std::set<KeyFrame*> / std::set<MapPoint*> /
//  the observation maps equals the mnId order the port uses (PORTING.md §4); the replay is only
//  meaningful where it does (order.txt).
//
//  Binary format: int64, float32, float64 little endian, as written by struct Out below; main.swift
//  reads it in the same order.
//
//  Usage: oracle run <ORBvoc.bin> <orbslam3.yaml> <euroc folder> <outdir>
//         oracle marg <outdir>
//  Build: build.sh next to this file.
//
//  This file is part of phonevio's translation of ORB-SLAM3 and is under the GNU General Public
//  License, version 3 or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira,
//  Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <cmath>
#include <string>
#include <vector>
#include <list>
#include <map>
#include <set>
#include <mutex>
#include <thread>
#include <atomic>
#include <chrono>
#include <fstream>
#include <sstream>
#include <iostream>
#include <algorithm>
#include <functional>
#include <memory>
#include <unistd.h>
#include <sys/wait.h>
#include <sys/mman.h>
#include <malloc/malloc.h>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <opencv2/core/core.hpp>
#include <opencv2/features2d/features2d.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <sophus/se3.hpp>
#include <sophus/sim3.hpp>
#include <boost/serialization/access.hpp>
#include <boost/serialization/array.hpp>
#include <boost/serialization/assume_abstract.hpp>
#include <boost/serialization/base_object.hpp>
#include <boost/serialization/export.hpp>
#include <boost/serialization/list.hpp>
#include <boost/serialization/map.hpp>
#include <boost/serialization/serialization.hpp>
#include <boost/serialization/vector.hpp>
#include <boost/algorithm/string.hpp>
#include "Thirdparty/g2o/g2o/core/base_binary_edge.h"
#include "Thirdparty/g2o/g2o/core/base_multi_edge.h"
#include "Thirdparty/g2o/g2o/core/base_unary_edge.h"
#include "Thirdparty/g2o/g2o/core/base_vertex.h"
#include "Thirdparty/g2o/g2o/core/block_solver.h"
#include "Thirdparty/g2o/g2o/core/optimization_algorithm_gauss_newton.h"
#include "Thirdparty/g2o/g2o/core/optimization_algorithm_levenberg.h"
#include "Thirdparty/g2o/g2o/core/robust_kernel_impl.h"
#include "Thirdparty/g2o/g2o/core/sparse_block_matrix.h"
#include "Thirdparty/g2o/g2o/solvers/linear_solver_dense.h"
#include "Thirdparty/g2o/g2o/solvers/linear_solver_eigen.h"
#include "Thirdparty/g2o/g2o/types/types_sba.h"
#include "Thirdparty/g2o/g2o/types/types_seven_dof_expmap.h"
#include "Thirdparty/g2o/g2o/types/types_six_dof_expmap.h"
#include "Thirdparty/DBoW2/DBoW2/BowVector.h"
#include "Thirdparty/DBoW2/DBoW2/FeatureVector.h"
#include <ImageIO/ImageIO.h>
#include <CoreGraphics/CoreGraphics.h>
#include "SerializationUtils.h"
#include "GeometricTools.h"
#include "Converter.h"

// Private members (System::mpTracker, Preintegrated::bu / db / mvMeasurements, KeyFrame::mTcw ...) are
// read directly; the access specifiers do not change the class layout.
#define private public
#define protected public
#include "System.h"
#include "Tracking.h"
#include "LocalMapping.h"
#include "LoopClosing.h"
#include "Atlas.h"
#include "Map.h"
#include "KeyFrame.h"
#include "MapPoint.h"
#include "Frame.h"
#include "ImuTypes.h"
#include "G2oTypes.h"
#include "Optimizer.h"
#include "CameraModels/GeometricCamera.h"
#include "CameraModels/Pinhole.h"
#undef private
#undef protected

using namespace std;
using namespace ORB_SLAM3;

// MARK: - allocation in id order
//
// std::set<KeyFrame*>, std::map<KeyFrame*, ...>, std::set<MapPoint*>, std::map<MapPoint*, int> iterate in
// address order, the port in mnId order (PORTING.md §4). macOS's malloc reuses freed blocks, so in a
// live run the two orders differ (measured: 2 of 5 keyframes, 754 of 2361 observations out of order),
// and with them the fixed keyframes of LocalInertialBA, the covisible keyframes of MergeInertialBA, the
// edge order and the reference keyframe chosen in EraseObservation. KeyFrame and MapPoint are allocated
// with Eigen's aligned operator new, which calls malloc (macOS: malloc is already 16-byte aligned). This
// executable therefore defines malloc / free itself: blocks of exactly sizeof(KeyFrame) or
// sizeof(MapPoint) come from a bump arena that never reuses memory, so the address order is the
// allocation order, which is the id order (ids are given in the constructors). Everything else goes to
// the system allocator. Only code linked into this executable (the static library included) sees these
// definitions; the system libraries keep their own malloc. order.txt reports the orders of each moment.
static char* gArena = nullptr;
static const size_t ARENA_SIZE = size_t(8) << 30;
static std::atomic<size_t> gArenaOff{0};
static size_t gSizeKF = 0, gSizeMP = 0;
extern "C" void* malloc(size_t n) {
    if (gArena && n != 0 && (n == gSizeKF || n == gSizeMP)) {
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
    void* a = mmap(nullptr, ARENA_SIZE, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANON, -1, 0);
    if (a == MAP_FAILED) { perror("mmap"); exit(2); }
    gArena = (char*)a;
}

// MARK: - binary output

static const long long MAGIC = 0x314e4f4956494f4fLL;  // "OOIVION1"
enum : long long { MARK_MAP = 1001, MARK_KF = 1002, MARK_MP = 1003, MARK_FR = 1004, MARK_PI = 1005, MARK_END = 1999 };

struct Out {
    FILE* f = nullptr;
    explicit Out(const string& path) { f = fopen(path.c_str(), "wb"); if (!f) { perror(path.c_str()); _exit(3); } }
    ~Out() { if (f) fclose(f); }
    void i(long long v) { int64_t x = v; fwrite(&x, 8, 1, f); }
    void s(float v) { fwrite(&v, 4, 1, f); }
    void d(double v) { fwrite(&v, 8, 1, f); }
    void str(const string& t) { i((long long)t.size()); fwrite(t.data(), 1, t.size(), f); }
    void v3f(const Eigen::Vector3f& v) { s(v.x()); s(v.y()); s(v.z()); }
    void v3d(const Eigen::Vector3d& v) { d(v.x()); d(v.y()); d(v.z()); }
    void m3f(const Eigen::Matrix3f& m) { for (int c = 0; c < 3; ++c) for (int r = 0; r < 3; ++r) s(m(r, c)); }
    void m3d(const Eigen::Matrix3d& m) { for (int c = 0; c < 3; ++c) for (int r = 0; r < 3; ++r) d(m(r, c)); }
    // SE3f as Sophus stores it: unit quaternion (x, y, z, w) and translation
    void se3f(const Sophus::SE3f& T) {
        const Eigen::Quaternionf& q = T.unit_quaternion();
        s(q.x()); s(q.y()); s(q.z()); s(q.w());
        v3f(T.translation());
    }
    void bias(const IMU::Bias& b) { s(b.bax); s(b.bay); s(b.baz); s(b.bwx); s(b.bwy); s(b.bwz); }
    void calib(const IMU::Calib& c) {
        se3f(c.mTcb); se3f(c.mTbc);
        for (int k = 0; k < 6; ++k) s(c.Cov.diagonal()(k));
        for (int k = 0; k < 6; ++k) s(c.CovWalk.diagonal()(k));
        i(c.mbIsSet ? 1 : 0);
    }
    void preint(IMU::Preintegrated* p) {
        i(MARK_PI);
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
    void camera(GeometricCamera* cam) {
        if (!cam) { i(-1); return; }
        i(cam->GetId()); i(cam->GetType());
        i((long long)cam->mvParameters.size());
        for (float v : cam->mvParameters) s(v);
    }
    void scales(int nLevels, float sf, float lsf, const vector<float>& f, const vector<float>& s2, const vector<float>& is2) {
        i(nLevels); s(sf); s(lsf);
        for (int k = 0; k < nLevels; ++k) { s(f[k]); s(s2[k]); s(is2[k]); }
    }
};

static long long idOf(KeyFrame* p) { return p ? (long long)p->mnId : -1; }
static long long idOf(MapPoint* p) { return p ? (long long)p->mnId : -1; }

static void writeKF(Out& o, KeyFrame* k, Map* pMap) {
    o.i(MARK_KF);
    o.i(k->mnId); o.i(k->mnFrameId); o.d(k->mTimeStamp);
    o.i(k->bImu ? 1 : 0); o.i(k->mbBad ? 1 : 0); o.i(k->mbHasVelocity ? 1 : 0);
    o.se3f(k->mTcw); o.v3f(k->mVw); o.bias(k->mImuBias); o.calib(k->mImuCalib);
    o.i(idOf(k->mPrevKF)); o.i(idOf(k->mNextKF));
    o.preint(k->mpImuPreintegrated);
    o.i(k->mnBALocalForKF); o.i(k->mnBAFixedForKF); o.i(k->mnBAGlobalForKF);
    o.se3f(k->mTcwGBA); o.v3f(k->mVwbGBA); o.bias(k->mBiasGBA);
    o.camera(k->mpCamera); o.s(k->mbf); o.s(k->mThDepth);
    o.i(k->N);
    for (int n = 0; n < k->N; ++n) {
        const cv::KeyPoint& kp = k->mvKeysUn[n];
        o.s(kp.pt.x); o.s(kp.pt.y); o.i(kp.octave); o.s(k->mvuRight[n]); o.i(idOf(k->mvpMapPoints[n]));
    }
    o.scales(k->mnScaleLevels, k->mfScaleFactor, k->mfLogScaleFactor, k->mvScaleFactors, k->mvLevelSigma2, k->mvInvLevelSigma2);
    o.i(k->mpMap == pMap ? 1 : 0);
}

static void writeMP(Out& o, MapPoint* p) {
    o.i(MARK_MP);
    o.i(p->mnId); o.i(p->mbBad ? 1 : 0);
    o.v3f(p->mWorldPos); o.s(p->mTrackDepth); o.i(idOf(p->mpRefKF)); o.i(p->nObs);
    o.i((long long)p->mObservations.size());
    for (auto& ob : p->mObservations) { o.i(idOf(ob.first)); o.i(get<0>(ob.second)); o.i(get<1>(ob.second)); }
    o.i(p->mnBALocalForKF); o.i(p->mnBAGlobalForKF); o.v3f(p->mPosGBA);
    o.v3f(p->mNormalVector); o.s(p->mfMinDistance); o.s(p->mfMaxDistance); o.i(p->mnFirstKFid);
}

static void writeMap(Out& o, Map* pMap) {
    o.i(MARK_MAP);
    o.i(pMap->GetId()); o.i(pMap->GetMaxKFid()); o.i(pMap->GetInitKFid());
    o.i(pMap->isImuInitialized() ? 1 : 0); o.i(pMap->GetIniertialBA1() ? 1 : 0); o.i(pMap->GetIniertialBA2() ? 1 : 0);
    vector<KeyFrame*> kfs = pMap->GetAllKeyFrames();
    o.i((long long)kfs.size());
    for (KeyFrame* k : kfs) writeKF(o, k, pMap);
    vector<MapPoint*> mps = pMap->GetAllMapPoints();
    o.i((long long)mps.size());
    for (MapPoint* p : mps) writeMP(o, p);
    // Keyframes outside the map that the map still refers to: a keyframe set bad (culled) stays in the
    // observations of a map point that its mvpMapPoints no longer listed, and as a reference keyframe.
    // The optimisers read their mnId / isBad and set their marks, so they are part of the input.
    // Map points outside the map that its keyframes still list (erased from the map but not from every
    // keyframe's mvpMapPoints): the optimisers read them (isBad), so they are part of the input. They are
    // collected first, so that their reference keyframes and observing keyframes (often culled ones) are
    // dumped with the other keyframes outside the map (gate of layer 2, 4 Dec 2026: before, the reader rebuilt
    // such a point's mpRefKF as nil and the self-compare of the input failed on some threaded dumps).
    set<MapPoint*> mpInMap(mps.begin(), mps.end());
    map<unsigned long, MapPoint*> extraMP;
    for (KeyFrame* k : kfs) for (MapPoint* p : k->mvpMapPoints) if (p && !mpInMap.count(p)) extraMP[p->mnId] = p;
    set<KeyFrame*> inMap(kfs.begin(), kfs.end());
    map<unsigned long, KeyFrame*> extra;
    auto add = [&](KeyFrame* k) { if (k && !inMap.count(k)) extra[k->mnId] = k; };
    for (KeyFrame* k : kfs) { add(k->mPrevKF); add(k->mNextKF); }
    for (MapPoint* p : mps) { add(p->mpRefKF); for (auto& ob : p->mObservations) add(ob.first); }
    for (auto& e : extraMP) { MapPoint* p = e.second; add(p->mpRefKF); for (auto& ob : p->mObservations) add(ob.first); }
    o.i((long long)extra.size());
    for (auto& e : extra) writeKF(o, e.second, pMap);
    o.i((long long)extraMP.size());
    for (auto& e : extraMP) writeMP(o, e.second);
}

static void writeCPI(Out& o, ConstraintPoseImu* c) {
    if (!c) { o.i(0); return; }
    o.i(1);
    o.m3d(c->Rwb); o.v3d(c->twb); o.v3d(c->vwb); o.v3d(c->bg); o.v3d(c->ba);
    for (int cc = 0; cc < 15; ++cc) for (int r = 0; r < 15; ++r) o.d(c->H(r, cc));
}

// A frame; the map points it sees that are not in pMap are written with it.
static void writeFrame(Out& o, Frame* F, Map* pMap) {
    o.i(MARK_FR);
    o.i(F->mnId); o.d(F->mTimeStamp);
    o.se3f(F->mTcw); o.i(F->mbHasPose ? 1 : 0); o.v3f(F->mVw); o.i(F->mbHasVelocity ? 1 : 0);
    o.bias(F->mImuBias); o.calib(F->mImuCalib); o.camera(F->mpCamera); o.s(F->mbf);
    o.i(F->N);
    for (int n = 0; n < F->N; ++n) {
        const cv::KeyPoint& kp = F->mvKeysUn[n];
        o.s(kp.pt.x); o.s(kp.pt.y); o.i(kp.octave); o.s(F->mvuRight[n]);
        o.i(idOf(F->mvpMapPoints[n])); o.i(F->mvbOutlier[n] ? 1 : 0);
    }
    o.scales(F->mnScaleLevels, F->mfScaleFactor, F->mfLogScaleFactor, F->mvScaleFactors, F->mvLevelSigma2, F->mvInvLevelSigma2);
    o.preint(F->mpImuPreintegrated);
    o.preint(F->mpImuPreintegratedFrame);
    writeCPI(o, F->mpcpi);
    o.i(idOf(F->mpLastKeyFrame));
    // map points outside the map
    set<MapPoint*> inMap;
    { vector<MapPoint*> v = pMap->GetAllMapPoints(); inMap.insert(v.begin(), v.end()); }
    vector<MapPoint*> extra;
    for (int n = 0; n < F->N; ++n) {
        MapPoint* p = F->mvpMapPoints[n];
        if (p && !inMap.count(p) && find(extra.begin(), extra.end(), p) == extra.end()) extra.push_back(p);
    }
    o.i((long long)extra.size());
    for (MapPoint* p : extra) writeMP(o, p);
}

static void header(Out& o, const string& test, const vector<double>& params) {
    o.i(MAGIC); o.str(test);
    o.i((long long)params.size());
    for (double v : params) o.d(v);
}

static void m3dParams(vector<double>& p, const Eigen::Matrix3d& m) { for (int c = 0; c < 3; ++c) for (int r = 0; r < 3; ++r) p.push_back(m(r, c)); }
static void v3dParams(vector<double>& p, const Eigen::Vector3d& v) { p.push_back(v.x()); p.push_back(v.y()); p.push_back(v.z()); }

static string gOutDir;
static vector<string> gTests;
static FILE* gOrder = nullptr;

// MARK: - helpers on the live map

static KeyFrame* newestKF(Map* pMap) {
    KeyFrame* best = nullptr;
    for (KeyFrame* k : pMap->GetAllKeyFrames()) if (!k->isBad() && (!best || k->mnId > best->mnId)) best = k;
    return best;
}

// Deterministic perturbation of a pose and a velocity (the same values go to the .in dump).
static Sophus::SE3f perturbPose(const Sophus::SE3f& T, long long seed, float rot, float trans) {
    Sophus::Vector6f d;
    double a = (double)seed;
    d << trans * (float)sin(a * 1.3 + 0.1), trans * (float)cos(a * 0.7 + 0.2), trans * (float)sin(a * 0.4 + 0.3),
         rot * (float)cos(a * 1.1 + 0.4), rot * (float)sin(a * 0.9 + 0.5), rot * (float)cos(a * 0.3 + 0.6);
    return Sophus::SE3f::exp(d) * T;
}
static Eigen::Vector3f perturbVel(const Eigen::Vector3f& v, long long seed, float dv) {
    double a = (double)seed;
    return v + Eigen::Vector3f(dv * (float)sin(a * 0.5 + 1.0), dv * (float)cos(a * 0.6 + 2.0), dv * (float)sin(a * 0.8 + 3.0));
}

static void checkOrder(Map* pMap, const string& moment) {
    // std::set<KeyFrame*> / std::set<MapPoint*> / map<KeyFrame*, ...> in address order vs mnId order
    int kfBad = 0, mpBad = 0, obsBad = 0, obsTotal = 0;
    vector<KeyFrame*> kfs = pMap->GetAllKeyFrames();
    for (size_t i = 1; i < kfs.size(); ++i) if (kfs[i]->mnId < kfs[i - 1]->mnId) kfBad++;
    vector<MapPoint*> mps = pMap->GetAllMapPoints();
    for (size_t i = 1; i < mps.size(); ++i) if (mps[i]->mnId < mps[i - 1]->mnId) mpBad++;
    for (MapPoint* p : mps) {
        long long last = -1;
        for (auto& ob : p->mObservations) { obsTotal++; if ((long long)ob.first->mnId < last) obsBad++; last = ob.first->mnId; }
    }
    fprintf(gOrder, "%s: keyframes %zu (out of id order %d), map points %zu (out of id order %d), observations %d (out of id order %d)\n",
            moment.c_str(), kfs.size(), kfBad, mps.size(), mpBad, obsTotal, obsBad);
    fflush(gOrder);
}

// One test in a forked child: body writes <name>.in / <name>.out itself.
static void runChild(const string& label, const vector<string>& names, const function<void()>& body) {
    fflush(stdout); fflush(stderr);
    pid_t pid = fork();
    if (pid == 0) {
        body();
        fflush(stdout); fflush(stderr);
        _exit(0);
    }
    int st = 0;
    waitpid(pid, &st, 0);
    if (WIFEXITED(st) && WEXITSTATUS(st) == 0) {
        for (auto& n : names) gTests.push_back(n);
        printf("[oracle] %s done\n", label.c_str());
    } else {
        printf("[oracle] %s FAILED in the child (status %d)\n", label.c_str(), st);
    }
}

// Sensitivity of the C++ itself (diagnostic, written as <name>.sens, same layout as .out): in a further
// forked child, the newest keyframe's velocity x is moved by one float ulp, then the same call is made.
// main.swift prints how far the C++ result moves (not part of the verdict).
static void sensChild(Map* pMap, const string& n, const function<void()>& call) {
    fflush(stdout); fflush(stderr);
    pid_t pid = fork();
    if (pid == 0) {
        KeyFrame* cur = newestKF(pMap);
        Eigen::Vector3f v = cur->GetVelocity();
        v.x() = nextafterf(v.x(), INFINITY);
        cur->SetVelocity(v);
        call();
        { Out o(n + ".sens"); header(o, "fiba", {}); writeMap(o, pMap); o.i(0); o.i(MARK_END); }
        fflush(stdout); fflush(stderr);
        _exit(0);
    }
    int st = 0;
    waitpid(pid, &st, 0);
}

static void writeTestsList() {
    FILE* f = fopen((gOutDir + "/tests.txt").c_str(), "w");
    for (auto& n : gTests) fprintf(f, "%s\n", n.c_str());
    fclose(f);
}

// MARK: - the tests

// io_init + fiba_init (S1): the prelude of LocalMapping::InitializeIMU, then its two calls.
static void testInit(Map* pMap, const string& tag) {
    runChild("io_init/fiba_init" + tag, {"io_init" + tag, "fiba_init" + tag}, [=]() {
        KeyFrame* cur = newestKF(pMap);
        list<KeyFrame*> lpKF;
        KeyFrame* pKF = cur;
        while (pKF->mPrevKF) { lpKF.push_front(pKF); pKF = pKF->mPrevKF; }
        lpKF.push_front(pKF);
        vector<KeyFrame*> vpKF(lpKF.begin(), lpKF.end());
        // LocalMapping::InitializeIMU, !isImuInitialized() branch
        Eigen::Matrix3f Rwg;
        Eigen::Vector3f dirG; dirG.setZero();
        for (auto itKF = vpKF.begin(); itKF != vpKF.end(); itKF++) {
            if (!(*itKF)->mpImuPreintegrated) continue;
            if (!(*itKF)->mPrevKF) continue;
            dirG -= (*itKF)->mPrevKF->GetImuRotation() * (*itKF)->mpImuPreintegrated->GetUpdatedDeltaVelocity();
            Eigen::Vector3f _vel = ((*itKF)->GetImuPosition() - (*itKF)->mPrevKF->GetImuPosition()) / (*itKF)->mpImuPreintegrated->dT;
            (*itKF)->SetVelocity(_vel);
            (*itKF)->mPrevKF->SetVelocity(_vel);
        }
        dirG = dirG / dirG.norm();
        Eigen::Vector3f gI(0.0f, 0.0f, -1.0f);
        Eigen::Vector3f v = gI.cross(dirG);
        const float nv = v.norm();
        const float cosg = gI.dot(dirG);
        const float ang = acos(cosg);
        Eigen::Vector3f vzg = v * ang / nv;
        Rwg = Sophus::SO3f::exp(vzg).matrix();
        Eigen::Matrix3d mRwg = Rwg.cast<double>();
        double mScale = 1.0;
        Eigen::Vector3d mbg = Eigen::Vector3d::Zero(), mba = Eigen::Vector3d::Zero();
        const float priorG = 1e2, priorA = 1e10;

        vector<double> params; m3dParams(params, mRwg); params.push_back(mScale); v3dParams(params, mbg); v3dParams(params, mba);
        params.push_back(1); params.push_back(0); params.push_back(0); params.push_back(priorG); params.push_back(priorA);
        string n1 = gOutDir + "/io_init" + tag;
        { Out o(n1 + ".in"); header(o, "io_init", params); writeMap(o, pMap); o.i(0); o.i(MARK_END); }
        Eigen::MatrixXd infoInertial;
        Optimizer::InertialOptimization(pMap, mRwg, mScale, mbg, mba, true, infoInertial, false, false, priorG, priorA);
        {
            vector<double> res; m3dParams(res, mRwg); res.push_back(mScale); v3dParams(res, mbg); v3dParams(res, mba);
            Out o(n1 + ".out"); header(o, "io_init", res); writeMap(o, pMap); o.i(0); o.i(MARK_END);
        }
        if (mScale < 1e-1) { printf("[oracle] scale too small, fiba_init not made\n"); _exit(4); }
        // ApplyScaledRotation, bImu (as InitializeIMU)
        if ((fabs(mScale - 1.f) > 0.00001) || false) {
            Sophus::SE3f Twg(mRwg.cast<float>().transpose(), Eigen::Vector3f::Zero());
            pMap->ApplyScaledRotation(Twg, mScale, true);
        }
        for (KeyFrame* k : vpKF) k->bImu = true;
        pMap->SetImuInitialized();
        cur->bImu = true;
        vector<double> p2; p2.push_back(100); p2.push_back(0); p2.push_back((double)cur->mnId); p2.push_back(1);
        p2.push_back(priorG); p2.push_back(priorA);
        string n2 = gOutDir + "/fiba_init" + tag;
        { Out o(n2 + ".in"); header(o, "fiba", p2); writeMap(o, pMap); o.i(0); o.i(MARK_END); }
        sensChild(pMap, n2, [=]() { Optimizer::FullInertialBA(pMap, 100, false, cur->mnId, NULL, true, priorG, priorA); });
        Optimizer::FullInertialBA(pMap, 100, false, cur->mnId, NULL, true, priorG, priorA);
        { Out o(n2 + ".out"); header(o, "fiba", {}); writeMap(o, pMap); o.i(0); o.i(MARK_END); }
    });
}

static void testLIBA(Map* pMap, const string& name, bool bLarge, bool bRecInit, bool pert) {
    runChild(name, {name}, [=]() {
        KeyFrame* cur = newestKF(pMap);
        if (pert) {
            for (KeyFrame* k : pMap->GetAllKeyFrames()) {
                if (k->isBad()) continue;
                k->SetPose(perturbPose(k->GetPose(), (long long)k->mnId, 0.002f, 0.01f));
                if (k->bImu) k->SetVelocity(perturbVel(k->GetVelocity(), (long long)k->mnId, 0.02f));
            }
        }
        vector<double> params = {(double)cur->mnId, bLarge ? 1.0 : 0.0, bRecInit ? 1.0 : 0.0};
        string n = gOutDir + "/" + name;
        { Out o(n + ".in"); header(o, "liba", params); writeMap(o, pMap); o.i(0); o.i(MARK_END); }
        int a = 0, b = 0, c = 0, d = 0;
        Optimizer::LocalInertialBA(cur, NULL, pMap, a, b, c, d, bLarge, bRecInit);
        { Out o(n + ".out"); header(o, "liba", {}); writeMap(o, pMap); o.i(0); o.i(MARK_END); }
    });
}

static void testFIBA(Map* pMap, const string& name, int its, bool bFixLocal, bool loop, bool bInit, float priorG, float priorA,
                     int markLocal) {
    runChild(name, {name}, [=]() {
        KeyFrame* cur = newestKF(pMap);
        unsigned long maxKFid = pMap->GetMaxKFid();
        if (markLocal > 0) {
            // the newest keyframes as if a local BA of the newest had just included them
            int n = 0;
            for (KeyFrame* k = cur; k && n < markLocal; k = k->mPrevKF, ++n) k->mnBALocalForKF = maxKFid;
        }
        unsigned long nLoop = loop ? cur->mnId : 0;
        vector<double> params = {(double)its, bFixLocal ? 1.0 : 0.0, (double)nLoop, bInit ? 1.0 : 0.0, priorG, priorA};
        string n = gOutDir + "/" + name;
        { Out o(n + ".in"); header(o, "fiba", params); writeMap(o, pMap); o.i(0); o.i(MARK_END); }
        sensChild(pMap, n, [=]() { Optimizer::FullInertialBA(pMap, its, bFixLocal, nLoop, NULL, bInit, priorG, priorA); });
        Optimizer::FullInertialBA(pMap, its, bFixLocal, nLoop, NULL, bInit, priorG, priorA);
        { Out o(n + ".out"); header(o, "fiba", {}); writeMap(o, pMap); o.i(0); o.i(MARK_END); }
    });
}

// InertialOptimization as InitializeIMU calls it on an initialised map (VIBA 1 / 2), then its FullInertialBA.
static void testVIBA(Map* pMap, const string& tag, float priorG, float priorA) {
    string ioName = (priorG != 0.f ? "io_viba1" : "io_viba2") + tag, fbName = (priorG != 0.f ? "fiba_viba1" : "fiba_viba2") + tag;
    runChild(ioName + "/" + fbName, {ioName, fbName}, [=]() {
        KeyFrame* cur = newestKF(pMap);
        Eigen::Matrix3d mRwg = Eigen::Matrix3d::Identity();
        Eigen::Vector3d mbg = cur->GetGyroBias().cast<double>();
        Eigen::Vector3d mba = cur->GetAccBias().cast<double>();
        double mScale = 1.0;
        vector<double> params; m3dParams(params, mRwg); params.push_back(mScale); v3dParams(params, mbg); v3dParams(params, mba);
        params.push_back(1); params.push_back(0); params.push_back(0); params.push_back(priorG); params.push_back(priorA);
        string n1 = gOutDir + "/" + ioName;
        { Out o(n1 + ".in"); header(o, "io_init", params); writeMap(o, pMap); o.i(0); o.i(MARK_END); }
        Eigen::MatrixXd infoInertial;
        Optimizer::InertialOptimization(pMap, mRwg, mScale, mbg, mba, true, infoInertial, false, false, priorG, priorA);
        {
            vector<double> res; m3dParams(res, mRwg); res.push_back(mScale); v3dParams(res, mbg); v3dParams(res, mba);
            Out o(n1 + ".out"); header(o, "io_init", res); writeMap(o, pMap); o.i(0); o.i(MARK_END);
        }
        if (mScale < 1e-1) _exit(4);
        if (fabs(mScale - 1.f) > 0.00001) {
            Sophus::SE3f Twg(mRwg.cast<float>().transpose(), Eigen::Vector3f::Zero());
            pMap->ApplyScaledRotation(Twg, mScale, true);
        }
        bool bInit = priorA != 0.f;
        vector<double> p2 = {100, 0, (double)cur->mnId, bInit ? 1.0 : 0.0, bInit ? priorG : 1e2, bInit ? priorA : 1e6};
        string n2 = gOutDir + "/" + fbName;
        { Out o(n2 + ".in"); header(o, "fiba", p2); writeMap(o, pMap); o.i(0); o.i(MARK_END); }
        sensChild(pMap, n2, [=]() {
            if (bInit) Optimizer::FullInertialBA(pMap, 100, false, cur->mnId, NULL, true, priorG, priorA);
            else Optimizer::FullInertialBA(pMap, 100, false, cur->mnId, NULL, false);
        });
        if (bInit) Optimizer::FullInertialBA(pMap, 100, false, cur->mnId, NULL, true, priorG, priorA);
        else Optimizer::FullInertialBA(pMap, 100, false, cur->mnId, NULL, false);
        { Out o(n2 + ".out"); header(o, "fiba", {}); writeMap(o, pMap); o.i(0); o.i(MARK_END); }
    });
}

static void testIOBgBa(Map* pMap, const string& name) {
    runChild(name, {name}, [=]() {
        Eigen::Vector3d bg = Eigen::Vector3d::Zero(), ba = Eigen::Vector3d::Zero();
        string n = gOutDir + "/" + name;
        { Out o(n + ".in"); header(o, "io_bgba", {1e2, 1e6}); writeMap(o, pMap); o.i(0); o.i(MARK_END); }
        Optimizer::InertialOptimization(pMap, bg, ba);
        vector<double> res; v3dParams(res, bg); v3dParams(res, ba);
        { Out o(n + ".out"); header(o, "io_bgba", res); writeMap(o, pMap); o.i(0); o.i(MARK_END); }
    });
}

static void testIOScale(Map* pMap, const string& name) {
    runChild(name, {name}, [=]() {
        Eigen::Matrix3d Rwg = Eigen::Matrix3d::Identity();
        double scale = 1.0;
        vector<double> params; m3dParams(params, Rwg); params.push_back(scale);
        string n = gOutDir + "/" + name;
        { Out o(n + ".in"); header(o, "io_scale", params); writeMap(o, pMap); o.i(0); o.i(MARK_END); }
        Optimizer::InertialOptimization(pMap, Rwg, scale);
        vector<double> res; m3dParams(res, Rwg); res.push_back(scale);
        { Out o(n + ".out"); header(o, "io_scale", res); writeMap(o, pMap); o.i(0); o.i(MARK_END); }
    });
}

static void testMIBA(Map* pMap, const string& name) {
    runChild(name, {name}, [=]() {
        KeyFrame* cur = newestKF(pMap);
        KeyFrame* merge = cur;
        for (int k = 0; k < 8 && merge->mPrevKF; ++k) merge = merge->mPrevKF;
        vector<double> params = {(double)cur->mnId, (double)merge->mnId};
        string n = gOutDir + "/" + name;
        { Out o(n + ".in"); header(o, "miba", params); writeMap(o, pMap); o.i(0); o.i(MARK_END); }
        LoopClosing::KeyFrameAndPose corrPoses;
        Optimizer::MergeInertialBA(cur, merge, NULL, pMap, corrPoses);
        {
            Out o(n + ".out"); header(o, "miba", {}); writeMap(o, pMap); o.i(0);
            o.i((long long)corrPoses.size());
            for (auto& kv : corrPoses) {
                o.i(idOf(kv.first));
                const g2o::Sim3& S = kv.second;
                o.d(S.rotation().x()); o.d(S.rotation().y()); o.d(S.rotation().z()); o.d(S.rotation().w());
                o.v3d(S.translation()); o.d(S.scale());
            }
            o.i(MARK_END);
        }
    });
}

// The frame tests: cur = the frame the tracker just tracked, prev = its predecessor as it was then.
static void testPIO(Map* pMap, Frame* trackerCur, Frame* prevSnap, const string& name, bool lastFrame, bool pert, bool bRecInit) {
    runChild(name, {name}, [=]() {
        Frame* F = new Frame(*trackerCur);
        Frame* P = new Frame(*prevSnap);
        if (P->mpcpi) P->mpcpi = new ConstraintPoseImu(*P->mpcpi);
        F->mpPrevFrame = P;
        if (pert) {
            F->SetPose(perturbPose(F->GetPose(), (long long)F->mnId, 0.003f, 0.02f));
            F->SetVelocity(perturbVel(F->GetVelocity(), (long long)F->mnId, 0.05f));
        }
        vector<double> params = {lastFrame ? 1.0 : 0.0, bRecInit ? 1.0 : 0.0};
        string n = gOutDir + "/" + name;
        { Out o(n + ".in"); header(o, "pio", params); writeMap(o, pMap); o.i(2); writeFrame(o, F, pMap); writeFrame(o, P, pMap); o.i(MARK_END); }
        int r = lastFrame ? Optimizer::PoseInertialOptimizationLastFrame(F, bRecInit)
                          : Optimizer::PoseInertialOptimizationLastKeyFrame(F, bRecInit);
        { Out o(n + ".out"); header(o, "pio", {(double)r}); writeMap(o, pMap); o.i(2); writeFrame(o, F, pMap); writeFrame(o, P, pMap); o.i(MARK_END); }
    });
}

// MARK: - run

static cv::Mat readGray(const string& path) {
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

static void quiesce(System* S) {
    LocalMapping* lm = S->mpLocalMapper;
    LoopClosing* lc = S->mpLoopCloser;
    lm->RequestStop();
    auto t0 = chrono::steady_clock::now();
    while (!lm->isStopped()) {
        usleep(1000);
        if (chrono::duration<double>(chrono::steady_clock::now() - t0).count() > 60) { fprintf(stderr, "mapper does not stop\n"); _exit(5); }
    }
    while (lc->CheckNewKeyFrames() || lc->isRunningGBA()) usleep(1000);
    usleep(150000);
}

static int run(const string& voc, const string& yaml, const string& root) {
    vector<long long> stamps;
    { ifstream f(root + "/timestamps.txt"); long long t; while (f >> t) stamps.push_back(t); }
    vector<vector<double>> imu;
    {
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
    }
    if (stamps.empty() || imu.empty()) { fprintf(stderr, "no frames or IMU\n"); return 1; }

    System* S = new System(voc, yaml, System::IMU_MONOCULAR, false);
    Tracking* tr = S->mpTracker;
    gOrder = fopen((gOutDir + "/order.txt").c_str(), "w");

    size_t next = 0;
    while (next < imu.size() && imu[next][0] <= stamps[0] * 1e-9) ++next;
    if (next > 0) --next;
    vector<IMU::Point> held;
    bool started = false;
    bool doneS1 = false, doneS2a = false, doneS2b = false;
    double initSeen = -1;
    Frame* prevSnap = nullptr;
    int framesTested = 0;
    long long lastFrameTest = -100;
    for (size_t k = 0; k < stamps.size(); ++k) {
        auto a = chrono::steady_clock::now();
        cv::Mat im = readGray(root + "/mav0/cam0/data/" + to_string(stamps[k]) + ".png");
        if (im.empty()) { fprintf(stderr, "cannot read image\n"); return 1; }
        double t = stamps[k] * 1e-9;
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
        if (started && held.size() < 2) continue;
        samples.swap(held); held.clear(); started = true;
        S->TrackMonocular(im, t, samples);
        int state = S->GetTrackingState();
        Map* pMap = S->mpAtlas->GetCurrentMap();
        bool frameTested = false;

        if (pMap && state == Tracking::OK) {
            vector<KeyFrame*> kfs = pMap->GetAllKeyFrames();
            double firstT = 1e300;
            for (KeyFrame* kf : kfs) firstT = min(firstT, kf->mTimeStamp);
            bool imuInit = pMap->isImuInitialized();
            if (imuInit && initSeen < 0) initSeen = t;
            if (!doneS1 && !imuInit && kfs.size() >= 5 && t - firstT >= 1.7 && t - firstT < 1.95) {
                quiesce(S);
                if (!pMap->isImuInitialized()) {
                    printf("[oracle] S1 at frame %zu (t - first KF = %.3f s, %zu keyframes)\n", k, t - firstT, pMap->GetAllKeyFrames().size());
                    checkOrder(pMap, "S1");
                    testInit(pMap, "");
                    doneS1 = true;
                }
                S->mpLocalMapper->Release();
            }
            auto moment = [&](const string& tag) {
                quiesce(S);
                printf("[oracle] S2%s at frame %zu (%zu keyframes, BA1 %d BA2 %d)\n", tag.c_str(), k, pMap->GetAllKeyFrames().size(),
                       pMap->GetIniertialBA1(), pMap->GetIniertialBA2());
                checkOrder(pMap, "S2" + tag);
                bool ba2 = pMap->GetIniertialBA2();
                testLIBA(pMap, "liba_" + tag, false, !ba2, false);
                testLIBA(pMap, "liba_large_" + tag, true, !ba2, false);
                testLIBA(pMap, "liba_recinit_" + tag, false, ba2, false);
                testLIBA(pMap, "liba_pert_" + tag, false, !ba2, true);
                testFIBA(pMap, "fiba_gba_" + tag, 7, false, true, false, 1e2, 1e6, 0);
                testFIBA(pMap, "fiba_fixlocal_" + tag, 10, true, false, false, 1e2, 1e6, 3);
                testVIBA(pMap, "_" + tag, 1.f, 1e5);
                testVIBA(pMap, "_" + tag, 0.f, 0.f);
                testIOBgBa(pMap, "io_bgba_" + tag);
                testIOScale(pMap, "io_scale_" + tag);
                testMIBA(pMap, "miba_" + tag);
                S->mpLocalMapper->Release();
            };
            if (imuInit && !doneS2a && t - initSeen >= 1.0 && kfs.size() >= 12) { moment("a"); doneS2a = true; }
            else if (imuInit && doneS2a && !doneS2b && t - initSeen >= 9.0) { moment("b"); doneS2b = true; }
            else if (imuInit && doneS2a && framesTested < 16 && (long long)k - lastFrameTest >= 6 && prevSnap &&
                     tr->mCurrentFrame.mpLastKeyFrame && tr->mCurrentFrame.mpImuPreintegrated) {
                quiesce(S);
                string tag = to_string(tr->mCurrentFrame.mnId);
                printf("[oracle] F at frame %zu (frame id %s, prev cpi %d)\n", k, tag.c_str(), prevSnap->mpcpi ? 1 : 0);
                testPIO(pMap, &tr->mCurrentFrame, prevSnap, "pio_lkf_" + tag, false, false, false);
                testPIO(pMap, &tr->mCurrentFrame, prevSnap, "pio_lkf_pert_" + tag, false, true, false);
                if (prevSnap->mpcpi && tr->mCurrentFrame.mpImuPreintegratedFrame) {
                    testPIO(pMap, &tr->mCurrentFrame, prevSnap, "pio_lf_" + tag, true, false, false);
                    testPIO(pMap, &tr->mCurrentFrame, prevSnap, "pio_lf_pert_" + tag, true, true, false);
                    if (framesTested % 4 == 0) testPIO(pMap, &tr->mCurrentFrame, prevSnap, "pio_lf_recinit_" + tag, true, true, true);
                }
                S->mpLocalMapper->Release();
                framesTested++;
                lastFrameTest = k;
                frameTested = true;
            }
        }
        (void)frameTested;
        // snapshot of this frame for the next one (its ConstraintPoseImu is deleted when the next is tracked)
        if (prevSnap) { delete prevSnap; prevSnap = nullptr; }
        if (state == Tracking::OK && pMap && pMap->isImuInitialized()) {
            prevSnap = new Frame(tr->mCurrentFrame);
            if (prevSnap->mpcpi) prevSnap->mpcpi = new ConstraintPoseImu(*prevSnap->mpcpi);
        }
        writeTestsList();
        if (doneS2b && framesTested >= 16) break;
        double took = chrono::duration<double>(chrono::steady_clock::now() - a).count();
        if (k + 1 < stamps.size()) {
            double wait = (stamps[k + 1] - stamps[k]) * 1e-9 - took;
            if (wait > 0) this_thread::sleep_for(chrono::duration<double>(wait));
        }
    }
    writeTestsList();
    fclose(gOrder);
    printf("[oracle] %zu tests written\n", gTests.size());
    fflush(stdout);
    _exit(0);  // the threads of the System are not shut down
}

// MARK: - Marginalize

static unsigned long long gSeed = 88172645463325252ULL;
static double urand() {  // xorshift64, uniform in [-1, 1)
    gSeed ^= gSeed << 13; gSeed ^= gSeed >> 7; gSeed ^= gSeed << 17;
    return (double)(gSeed >> 11) / 4503599627370496.0 - 1.0;
}

static int marg() {
    Out o(gOutDir + "/marg.bin");
    o.i(MAGIC);
    struct Case { int n, start, end, rank; double scale; };
    vector<Case> cases;
    for (int r = 0; r < 40; ++r) cases.push_back({30, 0, 14, 30, 1.0});          // as PoseInertialOptimizationLastFrame
    for (int r = 0; r < 10; ++r) cases.push_back({30, 0, 14, 30, 1e6});
    for (int r = 0; r < 10; ++r) cases.push_back({30, 15, 29, 30, 1.0});
    for (int r = 0; r < 10; ++r) cases.push_back({30, 5, 20, 30, 1.0});
    for (int r = 0; r < 5; ++r) cases.push_back({30, 0, 29, 30, 1.0});
    for (int r = 0; r < 5; ++r) cases.push_back({24, 6, 14, 24, 1.0});
    for (int r = 0; r < 10; ++r) cases.push_back({30, 0, 14, 10, 1.0});          // rank deficient: tiny singular values
    for (int r = 0; r < 10; ++r) cases.push_back({30, 0, 14, 25, 1e-3});
    o.i((long long)cases.size());
    for (auto& c : cases) {
        Eigen::MatrixXd A(c.rank, c.n);
        for (int i = 0; i < c.rank; ++i) for (int j = 0; j < c.n; ++j) A(i, j) = urand() * c.scale;
        Eigen::MatrixXd H = A.transpose() * A;
        if (c.rank == c.n) for (int i = 0; i < c.n; ++i) H(i, i) += 1e-3 * c.scale * c.scale;
        Eigen::MatrixXd R = Optimizer::Marginalize(H, c.start, c.end);
        o.i(c.n); o.i(c.start); o.i(c.end);
        for (int j = 0; j < c.n; ++j) for (int i = 0; i < c.n; ++i) o.d(H(i, j));
        for (int j = 0; j < c.n; ++j) for (int i = 0; i < c.n; ++i) o.d(R(i, j));
    }
    o.i(MARK_END);
    printf("[oracle] %zu Marginalize cases written\n", cases.size());
    return 0;
}

int main(int argc, char** argv) {
    initArena();
    if (argc == 6 && string(argv[1]) == "run") { gOutDir = argv[5]; return run(argv[2], argv[3], argv[4]); }
    if (argc == 3 && string(argv[1]) == "marg") { gOutDir = argv[2]; return marg(); }
    fprintf(stderr, "usage: oracle run <ORBvoc.bin> <orbslam3.yaml> <euroc folder> <outdir>\n       oracle marg <outdir>\n");
    return 1;
}
