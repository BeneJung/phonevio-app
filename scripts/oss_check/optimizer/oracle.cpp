//
//  oracle.cpp (scripts/oss_check/optimizer)
//  phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), unit "optimizer" of the second
//  workflow: the stereo, RGB-D and two-camera (fisheye) branches of Optimizer.swift, OptimizerInertial.swift
//  (and, through regression, OptimizerGraph.swift).
//
//  The C++ side of a dump-and-replay check, in the shape of scripts/oss_check/optimizer-inertial. It runs the
//  ORIGINAL ORB-SLAM3 of the C++ ORB-SLAM3 static library (~/.orbslam3-upstream/build/macos/liborbslam3.a, not rebuilt)
//  through ORB_SLAM3::System in one of the sensor modes the first workflow did not cover, on a public dataset,
//  read and prepared as the upstream example programs do (cv::imread, CLAHE for TUM-VI, the IMU loaders):
//    stereo_euroc            STEREO      EuRoC (Examples/Stereo/EuRoC.yaml, rectified by System::TrackStereo)
//    stereo_inertial_euroc   IMU_STEREO  EuRoC (Examples/Stereo-Inertial/EuRoC.yaml)
//    stereo_tum_vi           STEREO      TUM-VI room1 512, two KannalaBrandt8 cameras (scripts/oss_check/reference/settings/Stereo_TUM-VI.yaml)
//    stereo_inertial_tum_vi  IMU_STEREO  TUM-VI, two KannalaBrandt8 cameras (Examples/Stereo-Inertial/TUM-VI.yaml)
//    rgbd_tum                RGBD        TUM RGB-D (Examples/RGB-D/TUM1.yaml / TUM3.yaml)
//  After every frame the oracle waits until the local mapper and the loop closer are idle (no real-time
//  pacing): map points are then never created by two threads at once, so with the allocator below their
//  addresses grow with their ids. At chosen moments it stops the local mapper and fork()s one child per test.
//  The child has the whole live C++ state; it writes the complete input of one Optimizer call to <name>.in
//  (the map with every keyframe / map point it reaches, the frames), makes the call on the ORIGINAL objects
//  and writes the complete state afterwards and the returned values to <name>.out. main.swift rebuilds the
//  same objects with OrbSlamSwift from <name>.in, makes the same call and compares with <name>.out.
//
//  Tests (names in <outdir>/tests.txt; <tag> = moment or frame id):
//    pose_<f>, pose_pert_<f>     PoseOptimization(frame): the frame the tracker just tracked (stereo / RGB-D
//                                points, right-camera points of a two-camera frame), as tracked and with its
//                                pose perturbed and wrong matches injected (also to points it did not see)
//    lba_<tag>, lba_old_<tag>, lba_stop_<tag>   LocalBundleAdjustment(KF, pbStopFlag, map, ...) of the newest
//                                keyframe, of one 6 back, with *pbStopFlag = true
//    gba_<tag>, gba_nonrobust_<tag>, gba_loop_<tag>   GlobalBundleAdjustemnt(map, 10 / 5, NULL, nLoopKF, bRobust):
//                                nLoopKF = origin (SetPose path) and != origin (mTcwGBA path)
//    merge_<tag>, merge_dup_<tag>, merge_stop_<tag>   LocalBundleAdjustment(pMainKF, vpAdjustKF, vpFixedKF, &stop)
//    sim3_<tag>_<k>              OptimizeSim3(KF1, KF2, matches, S12, 10, bFixScale, H, bAllPoints) on covisible
//                                pairs, matches = the shared map points plus wrong ones, S12 perturbed
//    inertial modes, as scripts/oss_check/optimizer-inertial (with the stereo values: bMono false, priors 1e2 / 1e5):
//    io_init / fiba_init (before the IMU initialisation), liba[_large|_recinit|_pert]_<tag>, fiba_gba_<tag>,
//    fiba_fixlocal_<tag>, io_viba1 / fiba_viba1, io_viba2 / fiba_viba2, io_bgba_<tag>, io_scale_<tag>,
//    miba_<tag>, pio_lkf[_pert]_<f>, pio_lf[_pert|_recinit]_<f>
//  order.txt: per moment, whether std::set<KeyFrame*> / std::set<MapPoint*> / the observation maps iterate in
//  mnId order (the port's order, PORTING.md section 4); the replay is bit-comparable only where they do.
//
//  Binary format: int64, float32, float64 little endian, as written by struct Out; main.swift reads it in the
//  same order.
//
//  Usage: oracle <mode> <ORBvoc.bin> <settings.yaml> <data> <outdir> <max frames> [<moments>]
//    <data>: EuRoC sequence folder + ":" + timestamps file (euroc), TUM-VI sequence folder + ":" + timestamps file
//            + ":" + IMU file (tum_vi), TUM RGB-D folder + ":" + associations file (rgbd)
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
#include <opencv2/imgcodecs.hpp>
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
#include "SerializationUtils.h"
#include "GeometricTools.h"
#include "Converter.h"

// Private members (System::mpTracker, Preintegrated::bu / db / mvMeasurements, KeyFrame::mTcw, the camera's
// precision ...) are read directly; the access specifiers do not change the class layout.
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
#include "CameraModels/KannalaBrandt8.h"
#undef private
#undef protected

using namespace std;
using namespace ORB_SLAM3;

// MARK: - allocation in id order
//
// As in scripts/oss_check/optimizer-inertial: blocks of exactly sizeof(KeyFrame) or sizeof(MapPoint) come
// from a bump arena that never reuses memory, so the address order (std::set<KeyFrame*> ..., the C++ order)
// is the allocation order. Keyframes are created by the tracking thread only; map points by the tracker
// (stereo / RGB-D) and the local mapper, which the oracle never lets run at the same time (it waits for the
// mapper after every frame). Allocation order is then id order, the port's order. order.txt reports it.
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

static const long long MAGIC = 0x32534f5450494f4fLL;  // "OOIPTOS2"
enum : long long { MARK_MAP = 2001, MARK_KF = 2002, MARK_MP = 2003, MARK_FR = 2004, MARK_PI = 2005, MARK_END = 2999 };

struct Out {
    FILE* f = nullptr;
    // IMU::Preintegrated objects are shared: Tracking gives the same object to a keyframe and to the frames
    // (and the first keyframe of a stereo-inertial map shares it with the second). Each one gets an id (order
    // of first appearance in the file) so that main.swift rebuilds the sharing.
    map<IMU::Preintegrated*, long long> piIds;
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
    void fv(const vector<float>& v) { i((long long)v.size()); for (float x : v) s(x); }
    void kps(const vector<cv::KeyPoint>& v) {
        i((long long)v.size());
        for (const cv::KeyPoint& k : v) { s(k.pt.x); s(k.pt.y); s(k.angle); s(k.size); s(k.response); i(k.octave); }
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
        auto it = piIds.find(p);
        long long id = it != piIds.end() ? it->second : (long long)piIds.size();
        if (it == piIds.end()) piIds[p] = id;
        i(id);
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
        KannalaBrandt8* kb = dynamic_cast<KannalaBrandt8*>(cam);
        s(kb ? kb->precision : 0.f);
    }
    void scales(int nLevels, float sf, float lsf, const vector<float>& f, const vector<float>& s2, const vector<float>& is2) {
        i(nLevels); s(sf); s(lsf);
        for (int k = 0; k < nLevels; ++k) { s(f[k]); s(s2[k]); s(is2[k]); }
    }
};

static long long idOf(KeyFrame* p) { return p ? (long long)p->mnId : -1; }
static long long idOf(MapPoint* p) { return p ? (long long)p->mnId : -1; }

// The closure of a map: every keyframe and map point the optimisers can reach from the map (through map
// point matches, observations, covisibility, mPrevKF / mNextKF, reference keyframes), each with whether it is
// in the map's sets and whether its mpMap is the map.
struct Closure {
    vector<KeyFrame*> kfs;   // sorted by mnId
    vector<MapPoint*> mps;   // sorted by mnId
    set<KeyFrame*> kfInMap;
    set<MapPoint*> mpInMap;
};

static Closure closure(Map* pMap, const vector<Frame*>& frames) {
    Closure c;
    set<KeyFrame*> kfs; set<MapPoint*> mps;
    vector<KeyFrame*> qk; vector<MapPoint*> qm;
    auto addK = [&](KeyFrame* k) { if (k && kfs.insert(k).second) qk.push_back(k); };
    auto addM = [&](MapPoint* p) { if (p && mps.insert(p).second) qm.push_back(p); };
    for (KeyFrame* k : pMap->GetAllKeyFrames()) { c.kfInMap.insert(k); addK(k); }
    for (MapPoint* p : pMap->GetAllMapPoints()) { c.mpInMap.insert(p); addM(p); }
    for (Frame* F : frames) {
        for (MapPoint* p : F->mvpMapPoints) addM(p);
        addK(F->mpLastKeyFrame); addK(F->mpReferenceKF);
    }
    while (!qk.empty() || !qm.empty()) {
        if (!qk.empty()) {
            KeyFrame* k = qk.back(); qk.pop_back();
            for (MapPoint* p : k->mvpMapPoints) addM(p);
            for (KeyFrame* o : k->mvpOrderedConnectedKeyFrames) addK(o);
            for (auto& w : k->mConnectedKeyFrameWeights) addK(w.first);
            addK(k->mPrevKF); addK(k->mNextKF);
        } else {
            MapPoint* p = qm.back(); qm.pop_back();
            for (auto& o : p->mObservations) addK(o.first);
            addK(p->mpRefKF);
        }
    }
    c.kfs.assign(kfs.begin(), kfs.end());
    c.mps.assign(mps.begin(), mps.end());
    sort(c.kfs.begin(), c.kfs.end(), [](KeyFrame* a, KeyFrame* b) { return a->mnId < b->mnId; });
    sort(c.mps.begin(), c.mps.end(), [](MapPoint* a, MapPoint* b) { return a->mnId < b->mnId; });
    for (size_t i = 1; i < c.kfs.size(); ++i) if (c.kfs[i]->mnId == c.kfs[i - 1]->mnId) { fprintf(stderr, "duplicate KF id\n"); _exit(6); }
    for (size_t i = 1; i < c.mps.size(); ++i) if (c.mps[i]->mnId == c.mps[i - 1]->mnId) { fprintf(stderr, "duplicate MP id %lu\n", c.mps[i]->mnId); _exit(6); }
    return c;
}

static void writeKF(Out& o, KeyFrame* k, Map* pMap, const Closure& c) {
    o.i(MARK_KF);
    o.i(k->mnId); o.i(k->mnFrameId); o.d(k->mTimeStamp);
    o.i(k->bImu ? 1 : 0); o.i(k->mbBad ? 1 : 0); o.i(k->mbHasVelocity ? 1 : 0);
    o.se3f(k->mTcw); o.v3f(k->mVw); o.bias(k->mImuBias); o.calib(k->mImuCalib);
    o.i(idOf(k->mPrevKF)); o.i(idOf(k->mNextKF));
    o.preint(k->mpImuPreintegrated);
    o.i(k->mnBALocalForKF); o.i(k->mnBAFixedForKF); o.i(k->mnBAGlobalForKF); o.i(k->mnBALocalForMerge);
    o.se3f(k->mTcwGBA); o.v3f(k->mVwbGBA); o.bias(k->mBiasGBA);
    o.camera(k->mpCamera); o.camera(k->mpCamera2);
    o.s(k->mbf); o.s(k->mb); o.s(k->mThDepth);
    o.s(k->fx); o.s(k->fy); o.s(k->cx); o.s(k->cy); o.s(k->invfx); o.s(k->invfy);
    o.i(k->N); o.i(k->NLeft); o.i(k->NRight);
    o.kps(k->mvKeys); o.kps(k->mvKeysUn); o.kps(k->mvKeysRight);
    o.fv(k->mvuRight); o.fv(k->mvDepth);
    o.se3f(k->mTlr); o.se3f(k->mTrl);
    o.i((long long)k->mvpMapPoints.size());
    for (MapPoint* p : k->mvpMapPoints) o.i(idOf(p));
    o.i((long long)k->mvpOrderedConnectedKeyFrames.size());
    for (size_t j = 0; j < k->mvpOrderedConnectedKeyFrames.size(); ++j) { o.i(idOf(k->mvpOrderedConnectedKeyFrames[j])); o.i(k->mvOrderedWeights[j]); }
    vector<pair<long long, int>> conn;
    for (auto& w : k->mConnectedKeyFrameWeights) conn.push_back({idOf(w.first), w.second});
    sort(conn.begin(), conn.end());
    o.i((long long)conn.size());
    for (auto& w : conn) { o.i(w.first); o.i(w.second); }
    o.scales(k->mnScaleLevels, k->mfScaleFactor, k->mfLogScaleFactor, k->mvScaleFactors, k->mvLevelSigma2, k->mvInvLevelSigma2);
    o.i(c.kfInMap.count(k) ? 1 : 0); o.i(k->mpMap == pMap ? 1 : 0);
}

static void writeMP(Out& o, MapPoint* p, Map* pMap, const Closure& c) {
    o.i(MARK_MP);
    o.i(p->mnId); o.i(p->mbBad ? 1 : 0);
    o.v3f(p->mWorldPos); o.s(p->mTrackDepth); o.i(idOf(p->mpRefKF)); o.i(p->nObs);
    o.i((long long)p->mObservations.size());
    for (auto& ob : p->mObservations) { o.i(idOf(ob.first)); o.i(get<0>(ob.second)); o.i(get<1>(ob.second)); }
    o.i(p->mnBALocalForKF); o.i(p->mnBAGlobalForKF); o.i(p->mnBALocalForMerge); o.v3f(p->mPosGBA);
    o.v3f(p->mNormalVector); o.s(p->mfMinDistance); o.s(p->mfMaxDistance); o.i(p->mnFirstKFid);
    o.i(c.mpInMap.count(p) ? 1 : 0); o.i(p->mpMap == pMap ? 1 : 0);
}

static void writeMap(Out& o, Map* pMap, const vector<Frame*>& frames) {
    Closure c = closure(pMap, frames);
    o.i(MARK_MAP);
    o.s(Frame::fx); o.s(Frame::fy); o.s(Frame::cx); o.s(Frame::cy); o.s(Frame::invfx); o.s(Frame::invfy);
    o.i(pMap->GetId()); o.i(pMap->mnMaxKFid); o.i(pMap->mnInitKFid);
    o.i(pMap->mbImuInitialized ? 1 : 0); o.i(pMap->mbIMU_BA1 ? 1 : 0); o.i(pMap->mbIMU_BA2 ? 1 : 0); o.i(pMap->mbIsInertial ? 1 : 0);
    o.i(idOf(pMap->mpKFinitial)); o.i(idOf(pMap->mpKFlowerID));
    o.i((long long)pMap->mvpKeyFrameOrigins.size()); for (KeyFrame* k : pMap->mvpKeyFrameOrigins) o.i(idOf(k));
    o.i(pMap->mnMapChange);
    o.i((long long)pMap->msOptKFs.size()); for (auto v : pMap->msOptKFs) o.i((long long)v);
    o.i((long long)pMap->msFixedKFs.size()); for (auto v : pMap->msFixedKFs) o.i((long long)v);
    o.i((long long)c.kfs.size());
    for (KeyFrame* k : c.kfs) writeKF(o, k, pMap, c);
    o.i((long long)c.mps.size());
    for (MapPoint* p : c.mps) writeMP(o, p, pMap, c);
}

static void writeCPI(Out& o, ConstraintPoseImu* c) {
    if (!c) { o.i(0); return; }
    o.i(1);
    o.m3d(c->Rwb); o.v3d(c->twb); o.v3d(c->vwb); o.v3d(c->bg); o.v3d(c->ba);
    for (int cc = 0; cc < 15; ++cc) for (int r = 0; r < 15; ++r) o.d(c->H(r, cc));
}

static void writeFrame(Out& o, Frame* F) {
    o.i(MARK_FR);
    o.i(F->mnId); o.d(F->mTimeStamp);
    o.se3f(F->mTcw); o.i(F->mbHasPose ? 1 : 0); o.v3f(F->mVw); o.i(F->mbHasVelocity ? 1 : 0);
    o.bias(F->mImuBias); o.calib(F->mImuCalib); o.camera(F->mpCamera); o.camera(F->mpCamera2);
    o.s(F->mbf); o.s(F->mb); o.s(F->mThDepth);
    o.i(F->N); o.i(F->Nleft); o.i(F->Nright);
    o.kps(F->mvKeys); o.kps(F->mvKeysUn); o.kps(F->mvKeysRight);
    o.fv(F->mvuRight); o.fv(F->mvDepth);
    o.i((long long)F->mvpMapPoints.size()); for (MapPoint* p : F->mvpMapPoints) o.i(idOf(p));
    o.i((long long)F->mvbOutlier.size()); for (bool b : F->mvbOutlier) o.i(b ? 1 : 0);
    o.se3f(F->mTlr); o.se3f(F->mTrl);
    o.scales(F->mnScaleLevels, F->mfScaleFactor, F->mfLogScaleFactor, F->mvScaleFactors, F->mvLevelSigma2, F->mvInvLevelSigma2);
    o.preint(F->mpImuPreintegrated);
    o.preint(F->mpImuPreintegratedFrame);
    writeCPI(o, F->mpcpi);
    o.i(idOf(F->mpLastKeyFrame));
}

static void header(Out& o, const string& test, const vector<double>& params) {
    o.i(MAGIC); o.str(test);
    o.i((long long)params.size());
    for (double v : params) o.d(v);
}

// state = map (closure incl. the frames' points) + frames
static void writeState(Out& o, Map* pMap, const vector<Frame*>& frames) {
    writeMap(o, pMap, frames);
    o.i((long long)frames.size());
    for (Frame* F : frames) writeFrame(o, F);
}
static void dumpIn(const string& n, const string& test, const vector<double>& params, Map* pMap, const vector<Frame*>& frames = {}) {
    Out o(n + ".in"); header(o, test, params); writeState(o, pMap, frames); o.i(0); o.i(MARK_END);
}
static void dumpOut(const string& n, const string& test, const vector<double>& results, Map* pMap, const vector<Frame*>& frames = {},
                    const function<void(Out&)>& extra = nullptr) {
    Out o(n + ".out"); header(o, test, results); writeState(o, pMap, frames);
    if (extra) extra(o); else o.i(0);
    o.i(MARK_END);
}

static void m3dParams(vector<double>& p, const Eigen::Matrix3d& m) { for (int c = 0; c < 3; ++c) for (int r = 0; r < 3; ++r) p.push_back(m(r, c)); }
static void v3dParams(vector<double>& p, const Eigen::Vector3d& v) { p.push_back(v.x()); p.push_back(v.y()); p.push_back(v.z()); }

static string gOutDir;
static vector<string> gTests;
static FILE* gOrder = nullptr;
static bool gMono = false;   // never: all modes here are stereo / RGB-D (InitializeIMU's mbMonocular)

// MARK: - helpers on the live map

static KeyFrame* newestKF(Map* pMap) {
    KeyFrame* best = nullptr;
    for (KeyFrame* k : pMap->GetAllKeyFrames()) if (!k->isBad() && (!best || k->mnId > best->mnId)) best = k;
    return best;
}
static vector<KeyFrame*> goodKFs(Map* pMap) {
    vector<KeyFrame*> v;
    for (KeyFrame* k : pMap->GetAllKeyFrames()) if (!k->isBad()) v.push_back(k);
    sort(v.begin(), v.end(), [](KeyFrame* a, KeyFrame* b) { return a->mnId < b->mnId; });
    return v;
}

// Deterministic perturbations (the perturbed values go to the .in dump).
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

struct LCG {
    uint64_t s;
    explicit LCG(uint64_t seed) : s(seed) {}
    uint32_t next() { s = s * 6364136223846793005ULL + 1442695040888963407ULL; return (uint32_t)(s >> 33); }
    int below(int n) { return n <= 0 ? 0 : (int)(next() % (uint32_t)n); }
};

static void checkOrder(Map* pMap, const string& moment) {
    int kfBad = 0, mpBad = 0, obsBad = 0, obsTotal = 0;
    vector<KeyFrame*> kfs = pMap->GetAllKeyFrames();
    for (size_t i = 1; i < kfs.size(); ++i) if (kfs[i]->mnId < kfs[i - 1]->mnId) kfBad++;
    vector<MapPoint*> mps = pMap->GetAllMapPoints();
    for (size_t i = 1; i < mps.size(); ++i) if (mps[i]->mnId < mps[i - 1]->mnId) mpBad++;
    for (MapPoint* p : mps) {
        long long last = -1;
        for (auto& ob : p->mObservations) { obsTotal++; if ((long long)ob.first->mnId < last) obsBad++; last = ob.first->mnId; }
    }
    int connBad = 0;
    for (KeyFrame* k : kfs) {
        long long last = -1;
        for (auto& w : k->mConnectedKeyFrameWeights) { if ((long long)w.first->mnId < last) connBad++; last = w.first->mnId; }
    }
    fprintf(gOrder, "%s: keyframes %zu (out of id order %d), map points %zu (out of id order %d), observations %d (out of id order %d), connections out of id order %d\n",
            moment.c_str(), kfs.size(), kfBad, mps.size(), mpBad, obsTotal, obsBad, connBad);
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

// Sensitivity of the C++ itself (diagnostic, <name>.sens, same layout as .out): the same call after moving
// one input value (the newest keyframe's pose translation x, or its velocity x in an inertial map) by one
// float ulp. main.swift prints how far the C++ result moves; not part of the verdict.
static void sensChild(Map* pMap, const string& n, const string& test, const function<void()>& call) {
    fflush(stdout); fflush(stderr);
    pid_t pid = fork();
    if (pid == 0) {
        KeyFrame* cur = newestKF(pMap);
        if (pMap->isImuInitialized()) {
            Eigen::Vector3f v = cur->GetVelocity();
            v.x() = nextafterf(v.x(), INFINITY);
            cur->SetVelocity(v);
        } else {
            Sophus::SE3f T = cur->GetPose();
            Eigen::Vector3f t = T.translation();
            t.x() = nextafterf(t.x(), INFINITY);
            cur->SetPose(Sophus::SE3f(T.so3(), t));
        }
        call();
        dumpOut(n + "_sens_tmp", test, {}, pMap);
        rename((n + "_sens_tmp.out").c_str(), (n + ".sens").c_str());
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

// The local BAs mark keyframes / map points with the id of the keyframe they ran for (mnBALocalForKF,
// mnBAFixedForKF, mnBALocalForMerge) and skip what is already marked; the live mapper has just run the local BA
// of the newest keyframe, so a test of that keyframe would find everything marked and optimise nothing. The
// marks are reset first (the reset values are part of the .in dump).
static void resetBAMarks(Map* pMap) {
    Closure c = closure(pMap, {});
    for (KeyFrame* k : c.kfs) { k->mnBALocalForKF = 0; k->mnBAFixedForKF = 0; k->mnBALocalForMerge = 0; }
    for (MapPoint* p : c.mps) { p->mnBALocalForKF = 0; p->mnBALocalForMerge = 0; }
}

// MARK: - visual tests

static void testPose(Map* pMap, Frame* trackerCur, const string& name, bool pert) {
    runChild(name, {name}, [=]() {
        Frame* F = new Frame(*trackerCur);
        if (pert) {
            LCG rng(1000 + F->mnId);
            F->SetPose(perturbPose(F->GetPose(), (long long)F->mnId, 0.01f, 0.05f));
            vector<int> withMP;
            for (int i = 0; i < F->N; ++i) if (F->mvpMapPoints[i]) withMP.push_back(i);
            vector<MapPoint*> all = pMap->GetAllMapPoints();
            // every 7th matched keypoint gets the map point of another matched keypoint
            for (size_t j = 3; j < withMP.size(); j += 7) F->mvpMapPoints[withMP[j]] = F->mvpMapPoints[withMP[rng.below((int)withMP.size())]];
            // keypoints without a match get a random map point of the map (left, right camera, stereo ones)
            for (int i = 0, n = 0; i < F->N && n < 25 && !all.empty(); ++i)
                if (!F->mvpMapPoints[i] && rng.below(8) == 0) { F->mvpMapPoints[i] = all[rng.below((int)all.size())]; ++n; }
        }
        string n = gOutDir + "/" + name;
        dumpIn(n, "pose", {}, pMap, {F});
        int nIn = Optimizer::PoseOptimization(F);
        dumpOut(n, "pose", {(double)nIn}, pMap, {F});
    });
}

static void testLBA(Map* pMap, const string& name, KeyFrame* pKF, bool stop) {
    runChild(name, {name}, [=]() {
        resetBAMarks(pMap);
        string n = gOutDir + "/" + name;
        dumpIn(n, "lba", {(double)pKF->mnId, stop ? 1.0 : 0.0}, pMap);
        bool bStop = stop;
        int nf = -7, no = -7, nm = -7, ne = -7;
        Optimizer::LocalBundleAdjustment(pKF, stop ? &bStop : NULL, pMap, nf, no, nm, ne);
        dumpOut(n, "lba", {(double)nf, (double)no, (double)nm, (double)ne}, pMap);
    });
}

static void testGBA(Map* pMap, const string& name, int its, long long nLoopKF, bool robust) {
    runChild(name, {name}, [=]() {
        string n = gOutDir + "/" + name;
        dumpIn(n, "gba", {(double)its, (double)nLoopKF, robust ? 1.0 : 0.0}, pMap);
        sensChild(pMap, n, "gba", [=]() { Optimizer::GlobalBundleAdjustemnt(pMap, its, NULL, (unsigned long)nLoopKF, robust); });
        Optimizer::GlobalBundleAdjustemnt(pMap, its, NULL, (unsigned long)nLoopKF, robust);
        dumpOut(n, "gba", {}, pMap);
    });
}

// Two-camera maps, merge LocalBundleAdjustment: for an observation by the right camera only (left index -1) the C++
// tests !pKF->GetMapPoint(get<0>(...)), i.e. reads mvpMapPoints[(size_t)-1], the word before the vector's buffer
// (undefined behaviour; another heap block's data). The port skips such an observation (Optimizer.swift). Here the
// child moves every keyframe's mvpMapPoints to a buffer whose preceding word is NULL (same contents, same vector):
// the C++ then reads NULL and skips the observation as well, with no other change, so the test is comparable.
static void pinLeadingNullMapPoints(Map* pMap) {
    static_assert(sizeof(vector<MapPoint*>) == 3 * sizeof(void*), "libc++ vector layout");
    for (KeyFrame* k : pMap->GetAllKeyFrames()) {
        if (k->NLeft == -1) continue;
        vector<MapPoint*>& v = k->mvpMapPoints;
        const size_t n = v.size();
        MapPoint** buf = (MapPoint**)calloc(n + 1, sizeof(MapPoint*));   // never freed: the child _exit()s
        if (n) memcpy(buf + 1, v.data(), n * sizeof(MapPoint*));
        MapPoint*** raw = reinterpret_cast<MapPoint***>(&v);
        raw[0] = buf + 1; raw[1] = buf + 1 + n; raw[2] = buf + 1 + n;
    }
}

// Two-camera maps, MergeInertialBA: it reads mvKeysUn[get<0>(...)] / mvuRight[get<0>(...)] with left index -1 for an
// observation by the right camera only (undefined behaviour, no NULL test before it: a garbage measurement); the
// port skips it. Not comparable, so the child first erases every right-camera-only observation with ORB-SLAM3's own
// KeyFrame::EraseMapPointMatch / MapPoint::EraseObservation (which may set a map point bad, as in the real system);
// the input dump is taken after that, so both sides start from the same map.
static int dropRightOnlyObservations(Map* pMap) {
    int n = 0;
    for (MapPoint* pMP : pMap->GetAllMapPoints()) {
        if (!pMP || pMP->isBad()) continue;
        const map<KeyFrame*, tuple<int, int>> obs = pMP->GetObservations();
        for (auto& kv : obs) {
            if (get<0>(kv.second) != -1 || pMP->isBad()) continue;
            KeyFrame* pKF = kv.first;
            const int r = get<1>(kv.second);
            if (r >= 0) pKF->EraseMapPointMatch(r);
            pMP->EraseObservation(pKF);
            ++n;
        }
    }
    return n;
}

static void testMerge(Map* pMap, const string& name, KeyFrame* pMain, const vector<KeyFrame*>& adj, const vector<KeyFrame*>& fix, bool stop) {
    runChild(name, {name}, [=]() {
        pinLeadingNullMapPoints(pMap);
        resetBAMarks(pMap);
        string n = gOutDir + "/" + name;
        vector<double> p = {(double)pMain->mnId, stop ? 1.0 : 0.0, (double)adj.size()};
        for (KeyFrame* k : adj) p.push_back((double)k->mnId);
        p.push_back((double)fix.size());
        for (KeyFrame* k : fix) p.push_back((double)k->mnId);
        dumpIn(n, "merge", p, pMap);
        bool bStop = stop;
        Optimizer::LocalBundleAdjustment(pMain, adj, fix, &bStop);
        dumpOut(n, "merge", {}, pMap);
    });
}

static void testSim3(Map* pMap, const string& name, KeyFrame* pKF1, KeyFrame* pKF2, bool fixScale, bool allPoints, long long seed) {
    runChild(name, {name}, [=]() {
        LCG rng(seed);
        vector<MapPoint*> mp1 = pKF1->GetMapPointMatches();
        vector<MapPoint*> all = pMap->GetAllMapPoints();
        vector<MapPoint*> matches(mp1.size(), nullptr);
        // Only indices of KF1's mvKeysUn: for a two-camera keyframe mvKeysUn holds the NLeft left keypoints while
        // the match vector has N = NLeft + NRight entries, and OptimizeSim3 reads mvKeysUn[i] past its end for a
        // right-camera match (undefined; it crashed the oracle with SIGBUS). The port leaves such a match out
        // (Optimizer.swift); that path is not comparable with the C++ and is not generated here.
        const size_t nUn = pKF1->mvKeysUn.size();
        for (size_t i = 0; i < mp1.size() && i < nUn; ++i) {
            MapPoint* p = mp1[i];
            if (p && !p->isBad() && p->IsInKeyFrame(pKF2)) {
                matches[i] = rng.below(12) == 0 && !all.empty() ? all[rng.below((int)all.size())] : p;
            } else if (p && !p->isBad() && rng.below(6) == 0) {
                matches[i] = p;                      // not seen in KF2 (i2 < 0: bAllPoints decides)
            } else if (!p && rng.below(40) == 0 && !all.empty()) {
                matches[i] = all[rng.below((int)all.size())];   // no KF1 map point
            }
        }
        Sophus::SE3d T12 = pKF1->GetPose().cast<double>() * pKF2->GetPose().cast<double>().inverse();
        Eigen::Quaterniond dq(Sophus::SO3d::exp(Eigen::Vector3d(0.01, -0.008, 0.012)).unit_quaternion());
        Eigen::Quaterniond q = (dq * T12.unit_quaternion()).normalized();
        Eigen::Vector3d t = T12.translation() + Eigen::Vector3d(0.02, -0.015, 0.025);
        double s = fixScale ? 1.0 : 1.04;
        vector<double> p = {(double)pKF1->mnId, (double)pKF2->mnId, q.x(), q.y(), q.z(), q.w(), t.x(), t.y(), t.z(), s, 10.0,
                            fixScale ? 1.0 : 0.0, allPoints ? 1.0 : 0.0, (double)matches.size()};
        for (MapPoint* m : matches) p.push_back((double)idOf(m));
        string n = gOutDir + "/" + name;
        dumpIn(n, "sim3", p, pMap);
        g2o::Sim3 S12(q, t, s);
        Eigen::Matrix<double, 7, 7> H;
        H.setConstant(42.0);   // OptimizeSim3 writes it only when it gets past its 10-inlier check
        int nIn = Optimizer::OptimizeSim3(pKF1, pKF2, matches, S12, 10.f, fixScale, H, allPoints);
        vector<double> r = {(double)nIn, S12.rotation().x(), S12.rotation().y(), S12.rotation().z(), S12.rotation().w(),
                            S12.translation().x(), S12.translation().y(), S12.translation().z(), S12.scale(), (double)matches.size()};
        for (MapPoint* m : matches) r.push_back((double)idOf(m));
        for (int c = 0; c < 7; ++c) for (int rr = 0; rr < 7; ++rr) r.push_back(H(rr, c));
        dumpOut(n, "sim3", r, pMap);
    });
}

// MARK: - inertial tests (as scripts/oss_check/optimizer-inertial, stereo values)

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
        const float priorG = 1e2, priorA = 1e5;   // InitializeIMU(1e2, 1e5, true) of a stereo system
        vector<double> params; m3dParams(params, mRwg); params.push_back(mScale); v3dParams(params, mbg); v3dParams(params, mba);
        params.push_back(gMono ? 1 : 0); params.push_back(0); params.push_back(0); params.push_back(priorG); params.push_back(priorA);
        string n1 = gOutDir + "/io_init" + tag;
        dumpIn(n1, "io_init", params, pMap);
        Eigen::MatrixXd infoInertial;
        Optimizer::InertialOptimization(pMap, mRwg, mScale, mbg, mba, gMono, infoInertial, false, false, priorG, priorA);
        {
            vector<double> res; m3dParams(res, mRwg); res.push_back(mScale); v3dParams(res, mbg); v3dParams(res, mba);
            dumpOut(n1, "io_init", res, pMap);
        }
        if (mScale < 1e-1) { printf("[oracle] scale too small, fiba_init not made\n"); _exit(4); }
        if ((fabs(mScale - 1.f) > 0.00001) || !gMono) {
            Sophus::SE3f Twg(mRwg.cast<float>().transpose(), Eigen::Vector3f::Zero());
            pMap->ApplyScaledRotation(Twg, mScale, true);
        }
        for (KeyFrame* k : vpKF) k->bImu = true;
        pMap->SetImuInitialized();
        cur->bImu = true;
        vector<double> p2 = {100, 0, (double)cur->mnId, 1, priorG, priorA};
        string n2 = gOutDir + "/fiba_init" + tag;
        dumpIn(n2, "fiba", p2, pMap);
        sensChild(pMap, n2, "fiba", [=]() { Optimizer::FullInertialBA(pMap, 100, false, cur->mnId, NULL, true, priorG, priorA); });
        Optimizer::FullInertialBA(pMap, 100, false, cur->mnId, NULL, true, priorG, priorA);
        dumpOut(n2, "fiba", {}, pMap);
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
        resetBAMarks(pMap);
        string n = gOutDir + "/" + name;
        dumpIn(n, "liba", {(double)cur->mnId, bLarge ? 1.0 : 0.0, bRecInit ? 1.0 : 0.0}, pMap);
        int a = -7, b = -7, c = -7, d = -7;
        Optimizer::LocalInertialBA(cur, NULL, pMap, a, b, c, d, bLarge, bRecInit);
        dumpOut(n, "liba", {(double)a, (double)b, (double)c, (double)d}, pMap);
    });
}

static void testFIBA(Map* pMap, const string& name, int its, bool bFixLocal, bool loop, bool bInit, float priorG, float priorA, int markLocal) {
    runChild(name, {name}, [=]() {
        KeyFrame* cur = newestKF(pMap);
        unsigned long maxKFid = pMap->GetMaxKFid();
        if (markLocal > 0) {
            int n = 0;
            for (KeyFrame* k = cur; k && n < markLocal; k = k->mPrevKF, ++n) k->mnBALocalForKF = maxKFid;
        }
        unsigned long nLoop = loop ? cur->mnId : 0;
        vector<double> params = {(double)its, bFixLocal ? 1.0 : 0.0, (double)nLoop, bInit ? 1.0 : 0.0, priorG, priorA};
        string n = gOutDir + "/" + name;
        dumpIn(n, "fiba", params, pMap);
        sensChild(pMap, n, "fiba", [=]() { Optimizer::FullInertialBA(pMap, its, bFixLocal, nLoop, NULL, bInit, priorG, priorA); });
        Optimizer::FullInertialBA(pMap, its, bFixLocal, nLoop, NULL, bInit, priorG, priorA);
        dumpOut(n, "fiba", {}, pMap);
    });
}

static void testVIBA(Map* pMap, const string& tag, float priorG, float priorA) {
    string ioName = (priorG != 0.f ? "io_viba1" : "io_viba2") + tag, fbName = (priorG != 0.f ? "fiba_viba1" : "fiba_viba2") + tag;
    runChild(ioName + "/" + fbName, {ioName, fbName}, [=]() {
        KeyFrame* cur = newestKF(pMap);
        Eigen::Matrix3d mRwg = Eigen::Matrix3d::Identity();
        Eigen::Vector3d mbg = cur->GetGyroBias().cast<double>();
        Eigen::Vector3d mba = cur->GetAccBias().cast<double>();
        double mScale = 1.0;
        vector<double> params; m3dParams(params, mRwg); params.push_back(mScale); v3dParams(params, mbg); v3dParams(params, mba);
        params.push_back(gMono ? 1 : 0); params.push_back(0); params.push_back(0); params.push_back(priorG); params.push_back(priorA);
        string n1 = gOutDir + "/" + ioName;
        dumpIn(n1, "io_init", params, pMap);
        Eigen::MatrixXd infoInertial;
        Optimizer::InertialOptimization(pMap, mRwg, mScale, mbg, mba, gMono, infoInertial, false, false, priorG, priorA);
        {
            vector<double> res; m3dParams(res, mRwg); res.push_back(mScale); v3dParams(res, mbg); v3dParams(res, mba);
            dumpOut(n1, "io_init", res, pMap);
        }
        if (mScale < 1e-1) _exit(4);
        if ((fabs(mScale - 1.f) > 0.00001) || !gMono) {
            Sophus::SE3f Twg(mRwg.cast<float>().transpose(), Eigen::Vector3f::Zero());
            pMap->ApplyScaledRotation(Twg, mScale, true);
        }
        bool bInit = priorA != 0.f;
        vector<double> p2 = {100, 0, (double)cur->mnId, bInit ? 1.0 : 0.0, bInit ? priorG : 1e2, bInit ? priorA : 1e6};
        string n2 = gOutDir + "/" + fbName;
        dumpIn(n2, "fiba", p2, pMap);
        sensChild(pMap, n2, "fiba", [=]() {
            if (bInit) Optimizer::FullInertialBA(pMap, 100, false, cur->mnId, NULL, true, priorG, priorA);
            else Optimizer::FullInertialBA(pMap, 100, false, cur->mnId, NULL, false);
        });
        if (bInit) Optimizer::FullInertialBA(pMap, 100, false, cur->mnId, NULL, true, priorG, priorA);
        else Optimizer::FullInertialBA(pMap, 100, false, cur->mnId, NULL, false);
        dumpOut(n2, "fiba", {}, pMap);
    });
}

static void testIOBgBa(Map* pMap, const string& name) {
    runChild(name, {name}, [=]() {
        Eigen::Vector3d bg = Eigen::Vector3d::Zero(), ba = Eigen::Vector3d::Zero();
        string n = gOutDir + "/" + name;
        dumpIn(n, "io_bgba", {1e2, 1e6}, pMap);
        Optimizer::InertialOptimization(pMap, bg, ba);
        vector<double> res; v3dParams(res, bg); v3dParams(res, ba);
        dumpOut(n, "io_bgba", res, pMap);
    });
}

static void testIOScale(Map* pMap, const string& name) {
    runChild(name, {name}, [=]() {
        Eigen::Matrix3d Rwg = Eigen::Matrix3d::Identity();
        double scale = 1.0;
        vector<double> params; m3dParams(params, Rwg); params.push_back(scale);
        string n = gOutDir + "/" + name;
        dumpIn(n, "io_scale", params, pMap);
        Optimizer::InertialOptimization(pMap, Rwg, scale);
        vector<double> res; m3dParams(res, Rwg); res.push_back(scale);
        dumpOut(n, "io_scale", res, pMap);
    });
}

static void testMIBA(Map* pMap, const string& name) {
    runChild(name, {name}, [=]() {
        KeyFrame* cur = newestKF(pMap);
        KeyFrame* merge = cur;
        for (int k = 0; k < 8 && merge->mPrevKF; ++k) merge = merge->mPrevKF;
        const int nDropped = dropRightOnlyObservations(pMap);
        if (nDropped) printf("[oracle] %s: %d right-camera-only observations erased before the call\n", name.c_str(), nDropped);
        resetBAMarks(pMap);
        string n = gOutDir + "/" + name;
        dumpIn(n, "miba", {(double)cur->mnId, (double)merge->mnId}, pMap);
        LoopClosing::KeyFrameAndPose corrPoses;
        Optimizer::MergeInertialBA(cur, merge, NULL, pMap, corrPoses);
        dumpOut(n, "miba", {}, pMap, {}, [&](Out& o) {
            o.i((long long)corrPoses.size());
            for (auto& kv : corrPoses) {
                o.i(idOf(kv.first));
                const g2o::Sim3& S = kv.second;
                o.d(S.rotation().x()); o.d(S.rotation().y()); o.d(S.rotation().z()); o.d(S.rotation().w());
                o.v3d(S.translation()); o.d(S.scale());
            }
        });
    });
}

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
        string n = gOutDir + "/" + name;
        dumpIn(n, "pio", {lastFrame ? 1.0 : 0.0, bRecInit ? 1.0 : 0.0}, pMap, {F, P});
        int r = lastFrame ? Optimizer::PoseInertialOptimizationLastFrame(F, bRecInit)
                          : Optimizer::PoseInertialOptimizationLastKeyFrame(F, bRecInit);
        dumpOut(n, "pio", {(double)r}, pMap, {F, P});
    });
}

// MARK: - a map moment

static void visualMoment(Map* pMap, const string& tag) {
    vector<KeyFrame*> kfs = goodKFs(pMap);
    if (kfs.size() < 4) return;
    KeyFrame* cur = kfs.back();
    KeyFrame* old = kfs[kfs.size() >= 7 ? kfs.size() - 7 : 0];
    testLBA(pMap, "lba_" + tag, cur, false);
    testLBA(pMap, "lba_old_" + tag, old, false);
    testLBA(pMap, "lba_stop_" + tag, cur, true);
    long long origin = idOf(pMap->GetOriginKF());
    testGBA(pMap, "gba_" + tag, 10, origin, true);
    testGBA(pMap, "gba_nonrobust_" + tag, 5, origin, false);
    testGBA(pMap, "gba_loop_" + tag, 10, (long long)cur->mnId, true);
    // merge windows: the newest keyframe and its covisibles (adjustable), more covisibles fixed
    for (int w = 0; w < 2; ++w) {
        KeyFrame* main = w == 0 ? cur : kfs[kfs.size() / 2];
        vector<KeyFrame*> adj = {main}, fix;
        for (KeyFrame* c : main->GetVectorCovisibleKeyFrames()) {
            if (c->isBad()) continue;
            if (adj.size() < 6) adj.push_back(c); else if (fix.size() < 6) fix.push_back(c);
        }
        if (fix.empty() && adj.size() > 2) { fix.push_back(adj.back()); adj.pop_back(); }
        if (fix.empty()) continue;
        testMerge(pMap, "merge_" + to_string(w) + "_" + tag, main, adj, fix, false);
        if (w == 0) {
            vector<KeyFrame*> dup = adj; dup.push_back(fix[0]);
            testMerge(pMap, "merge_dup_" + tag, main, dup, fix, false);
            testMerge(pMap, "merge_stop_" + tag, main, adj, fix, true);
        }
    }
    // Sim3 between covisible keyframes
    int k = 0;
    for (size_t j = 1; j < kfs.size() && k < 3; j += max<size_t>(1, kfs.size() / 3)) {
        KeyFrame* k1 = kfs[j];
        vector<KeyFrame*> cov = k1->GetVectorCovisibleKeyFrames();
        if (cov.size() < 2) continue;
        KeyFrame* k2 = cov[1];
        if (k2->isBad()) continue;
        testSim3(pMap, "sim3_" + tag + "_" + to_string(k) + "_fix", k1, k2, true, false, 77 + k);
        testSim3(pMap, "sim3_" + tag + "_" + to_string(k) + "_free_all", k1, k2, false, true, 177 + k);
        ++k;
    }
}

static void inertialMoment(Map* pMap, const string& tag) {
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
}

// MARK: - run

static void quiesce(System* S) {
    LocalMapping* lm = S->mpLocalMapper;
    LoopClosing* lc = S->mpLoopCloser;
    lm->RequestStop();
    auto t0 = chrono::steady_clock::now();
    while (!lm->isStopped()) {
        usleep(500);
        if (chrono::duration<double>(chrono::steady_clock::now() - t0).count() > 60) { fprintf(stderr, "mapper does not stop\n"); _exit(5); }
    }
    while (lc->CheckNewKeyFrames() || lc->isRunningGBA()) usleep(1000);
    usleep(50000);
}

// The mapper has nothing queued and is between two passes; the loop closer has nothing queued.
static void waitIdle(System* S) {
    LocalMapping* lm = S->mpLocalMapper;
    LoopClosing* lc = S->mpLoopCloser;
    auto t0 = chrono::steady_clock::now();
    for (;;) {
        if (lm->KeyframesInQueue() == 0 && lm->AcceptKeyFrames() && !lc->CheckNewKeyFrames() && !lc->isRunningGBA()) {
            usleep(300);
            if (lm->KeyframesInQueue() == 0 && lm->AcceptKeyFrames() && !lc->CheckNewKeyFrames() && !lc->isRunningGBA()) return;
        }
        usleep(200);
        if (chrono::duration<double>(chrono::steady_clock::now() - t0).count() > 120) { fprintf(stderr, "mapper does not get idle\n"); _exit(5); }
    }
}

struct Input { double t; string a, b; };

static vector<string> split(const string& s, char c) {
    vector<string> v; string cur;
    for (char ch : s) { if (ch == c) { v.push_back(cur); cur.clear(); } else cur += ch; }
    v.push_back(cur);
    return v;
}

static int run(const string& mode, const string& voc, const string& yaml, const string& data, int maxFrames, int momentKFs1, int momentKFs2) {
    bool euroc = mode.find("euroc") != string::npos, tumvi = mode.find("tum_vi") != string::npos, rgbd = mode == "rgbd_tum";
    bool inertial = mode.find("inertial") != string::npos;
    vector<string> parts = split(data, ':');
    vector<Input> in;
    vector<IMU::Point> imu;
    if (euroc || tumvi) {
        string seq = parts[0];
        ifstream f(parts[1]); string s;
        while (getline(f, s)) {
            if (s.empty() || s[0] == '#') continue;
            string item = s.substr(0, s.find(' '));
            in.push_back({stod(item) / 1e9, seq + "/mav0/cam0/data/" + item + ".png", seq + "/mav0/cam1/data/" + item + ".png"});
        }
        if (inertial) {
            string imuPath = euroc ? seq + "/mav0/imu0/data.csv" : parts[2];
            ifstream g(imuPath);
            while (getline(g, s)) {
                if (s.empty() || s[0] == '#') continue;
                vector<string> v = split(s, ',');
                if (v.size() < 7) continue;
                double d[7]; for (int k = 0; k < 7; ++k) d[k] = stod(v[k]);
                imu.push_back(IMU::Point(cv::Point3f(d[4], d[5], d[6]), cv::Point3f(d[1], d[2], d[3]), d[0] / 1e9));
            }
        }
    } else if (rgbd) {
        ifstream f(parts[1]); string s;
        while (getline(f, s)) {
            if (s.empty() || s[0] == '#') continue;
            stringstream ss(s); string t, rgb, td, dep;
            ss >> t >> rgb >> td >> dep;
            in.push_back({stod(t), parts[0] + "/" + rgb, parts[0] + "/" + dep});
        }
    } else { fprintf(stderr, "unknown mode %s\n", mode.c_str()); return 2; }
    if (in.empty() || (inertial && imu.empty())) { fprintf(stderr, "no frames or IMU\n"); return 1; }

    System::eSensor sensor = rgbd ? System::RGBD : (inertial ? System::IMU_STEREO : System::STEREO);
    System* S = new System(voc, yaml, sensor, false);
    Tracking* tr = S->mpTracker;
    gOrder = fopen((gOutDir + "/order.txt").c_str(), "w");
    cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(3.0, cv::Size(8, 8));

    size_t firstImu = 0;
    if (inertial) {
        while (firstImu < imu.size() && imu[firstImu].t <= in[0].t) ++firstImu;
        if (firstImu > 0) --firstImu;
    }
    bool doneS1 = !inertial, doneM1 = false, doneM2 = false;
    Frame* prevSnap = nullptr;
    int framesTested = 0;
    long long lastFrameTest = -100;
    int nFrames = min<int>(maxFrames > 0 ? maxFrames : (int)in.size(), (int)in.size());
    for (int k = 0; k < nFrames; ++k) {
        cv::Mat A, B;
        if (rgbd) { A = cv::imread(in[k].a, cv::IMREAD_UNCHANGED); B = cv::imread(in[k].b, cv::IMREAD_UNCHANGED); }
        else if (tumvi) { A = cv::imread(in[k].a, cv::IMREAD_GRAYSCALE); B = cv::imread(in[k].b, cv::IMREAD_GRAYSCALE); clahe->apply(A, A); clahe->apply(B, B); }
        else { A = cv::imread(in[k].a, cv::IMREAD_UNCHANGED); B = cv::imread(in[k].b, cv::IMREAD_UNCHANGED); }
        if (A.empty() || B.empty()) { fprintf(stderr, "cannot read frame %d (%s)\n", k, in[k].a.c_str()); return 1; }
        vector<IMU::Point> meas;
        if (inertial && k > 0) while (firstImu < imu.size() && imu[firstImu].t <= in[k].t) meas.push_back(imu[firstImu++]);
        if (rgbd) S->TrackRGBD(A, B, in[k].t);
        else S->TrackStereo(A, B, in[k].t, meas);
        waitIdle(S);
        int state = S->GetTrackingState();
        Map* pMap = S->mpAtlas->GetCurrentMap();
        if (!pMap || state != Tracking::OK) { if (prevSnap) { delete prevSnap; prevSnap = nullptr; } continue; }
        vector<KeyFrame*> kfs = pMap->GetAllKeyFrames();
        bool imuInit = pMap->isImuInitialized();

        if (!doneS1 && !imuInit && kfs.size() >= 6) {
            quiesce(S);
            if (!pMap->isImuInitialized()) {
                printf("[oracle] S1 at frame %d (%zu keyframes)\n", k, pMap->GetAllKeyFrames().size());
                checkOrder(pMap, "S1");
                testInit(pMap, "");
                doneS1 = true;
            }
            S->mpLocalMapper->Release();
        }
        bool readyForMaps = !inertial || (imuInit && pMap->GetIniertialBA1());
        auto moment = [&](const string& tag) {
            quiesce(S);
            printf("[oracle] M%s at frame %d (%zu keyframes, %zu map points, IMU %d BA1 %d BA2 %d)\n", tag.c_str(), k, pMap->GetAllKeyFrames().size(),
                   pMap->GetAllMapPoints().size(), pMap->isImuInitialized(), pMap->GetIniertialBA1(), pMap->GetIniertialBA2());
            checkOrder(pMap, "M" + tag);
            visualMoment(pMap, tag);
            if (inertial && pMap->isImuInitialized()) inertialMoment(pMap, tag);
            S->mpLocalMapper->Release();
        };
        if (!doneM1 && readyForMaps && (int)kfs.size() >= momentKFs1) { moment("1"); doneM1 = true; }
        else if (doneM1 && !doneM2 && ((int)kfs.size() >= momentKFs2 || k == nFrames - 1)) { moment("2"); doneM2 = true; }
        else if ((int)kfs.size() >= 5 && framesTested < 12 && (long long)k - lastFrameTest >= 9) {
            quiesce(S);
            Frame* cur = &tr->mCurrentFrame;
            string tag = to_string(cur->mnId);
            printf("[oracle] F at frame %d (frame id %s, N %d, Nleft %d)\n", k, tag.c_str(), cur->N, cur->Nleft);
            testPose(pMap, cur, "pose_" + tag, false);
            testPose(pMap, cur, "pose_pert_" + tag, true);
            if (inertial && imuInit && prevSnap && cur->mpLastKeyFrame && cur->mpImuPreintegrated) {
                testPIO(pMap, cur, prevSnap, "pio_lkf_" + tag, false, false, false);
                testPIO(pMap, cur, prevSnap, "pio_lkf_pert_" + tag, false, true, false);
                if (prevSnap->mpcpi && cur->mpImuPreintegratedFrame) {
                    testPIO(pMap, cur, prevSnap, "pio_lf_" + tag, true, false, false);
                    testPIO(pMap, cur, prevSnap, "pio_lf_pert_" + tag, true, true, false);
                    if (framesTested % 3 == 0) testPIO(pMap, cur, prevSnap, "pio_lf_recinit_" + tag, true, true, true);
                }
            }
            S->mpLocalMapper->Release();
            framesTested++;
            lastFrameTest = k;
        }
        if (prevSnap) { delete prevSnap; prevSnap = nullptr; }
        if (inertial && pMap->isImuInitialized()) {
            prevSnap = new Frame(tr->mCurrentFrame);
            if (prevSnap->mpcpi) prevSnap->mpcpi = new ConstraintPoseImu(*prevSnap->mpcpi);
        }
        writeTestsList();
        if (doneM2 && framesTested >= 12) break;
    }
    writeTestsList();
    fclose(gOrder);
    printf("[oracle] %zu tests written\n", gTests.size());
    fflush(stdout);
    _exit(0);  // the threads of the System are not shut down
}

int main(int argc, char** argv) {
    initArena();
    if (argc < 7) {
        fprintf(stderr, "usage: oracle <mode> <ORBvoc.bin> <settings.yaml> <data> <outdir> <max frames> [<KFs moment 1> <KFs moment 2>]\n");
        return 2;
    }
    gOutDir = argv[5];
    int m1 = argc > 7 ? atoi(argv[7]) : 15, m2 = argc > 8 ? atoi(argv[8]) : 45;
    return run(argv[1], argv[2], argv[3], argv[4], atoi(argv[6]), m1, m2);
}
