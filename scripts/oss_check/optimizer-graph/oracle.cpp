//
//  oracle.cpp  (scripts/oss_check/optimizer-graph: C++ oracle of the "optimizer-graph" unit check)
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift), verification
//
//  Runs the ORIGINAL ORB-SLAM3 (the C++ ORB-SLAM3 Mac library ~/.orbslam3-upstream/build/macos/liborbslam3.a,
//  through its C interface orbslam3_create / orbslam3_track exactly like tools/mono_inertial.cpp)
//  on a real recording (EuRoC layout, real images, real IMU), then, on every map of the resulting
//  Atlas with enough keyframes, builds essential-graph problems from the REAL map (real keyframes,
//  covisibility graph, spanning tree, map points and observations; inertial runs: real IMU
//  calibration, mPrevKF chain, bImu) and calls the three functions of the unit:
//    loop   Optimizer::OptimizeEssentialGraph(pMap, pLoopKF, pCurKF, NonCorrectedSim3, CorrectedSim3,
//           LoopConnections, bFixScale)   (bFixScale false and true)
//    loop4  Optimizer::OptimizeEssentialGraph4DoF(...)             (maps with the IMU initialised)
//    merge  Optimizer::OptimizeEssentialGraph(pCurKF, vpFixedKFs, vpFixedCorrectedKFs, vpNonFixedKFs,
//           vpNonCorrectedMPs)               (two partitions: a large and a small non-fixed part; a third,
//           "mergehang", also passes the points with a bad reference keyframe for which the C++ loop
//           `while(pRefKF->isBad()) EraseObservation(pRefKF)` ends (ogRefChainEnds), so that the C++
//           erases observations and sets points bad: the state is restored completely between calls)
//  No loop or merge is detected by the C++ on the test recordings (21 runs of 8 recordings, mono and
//  inertial, paced and fast), so the loop / merge inputs are made the way LoopClosing::CorrectLoop /
//  MergeLocal make them: CorrectLoop's pose and map point correction of the current keyframe's
//  covisible group with a drift Sim3, UpdateConnections, new links (AddConnection, weights 150 / 100 /
//  99 / 40 around the minFeat = 100 threshold) to the loop keyframe and its neighbours as
//  LoopConnections, an older loop edge pair (AddLoopEdge); for the merge a fixed old part, a corrected
//  window around the current keyframe (mTcwBefMerge / mTwcBefMerge set, pose moved by a Sim3), a
//  non-fixed rest (with one window keyframe repeated, as MergeLocal's vectors overlap), all map points.
//
//  Each problem ("case") writes into <outdir>:
//    <case>.in        the complete input state, bit patterns (hex) of every float / double:
//                     keyframes (pose, IMU calibration, parent, children, loop edges, prev / next,
//                     covisibility map and ordered list, N, before-merge poses), map points (position,
//                     reference keyframe, mnCorrectedByKF / Reference, observations with the octave of
//                     the keypoint), the C++ container orders, and the call arguments
//    <case>.ptr       result of a copy of the C++ function (oeg_copy.inc, compiled like the library)
//                     iterating in the C++ order: must equal <case>.lib bit for bit (the copy is faithful)
//    <case>.ptr.est   its vertex estimates after optimize(20) (and the final chi2)
//    <case>.noise2..5, <case>.noise<k>.est  the copy iterating in reverse mnId order (2) and in three
//                     seeded shuffles of it (3-5; the merge's input vectors too): the same problem with
//                     other summation orders; how far these land from <case>.id measures how much the
//                     C++ result itself moves under rounding changes (the noise floor of the comparison)
//    <case>.id.graph  that copy iterating in mnId order (as OrbSlamSwift): every vertex (id, fixed,
//                     estimate), the initial chi2 and every active edge (internal id, vertices,
//                     measurement, information) after initializeOptimization
//    <case>.id.est    the final chi2 and the vertex estimates after optimize(20)
//    <case>.id        result of the mnId-order copy
//    <case>.lib       result of the ORIGINAL library function (Optimizer::OptimizeEssentialGraph...)
//    <case>.refdiff   map points (mnId, library ref KF, mnId-order ref KF) whose new reference keyframe
//                     after EraseObservation (merge) differs between the library and the mnId-order copy
//  Results: every keyframe's pose (and before-merge poses), every map point's position, normal,
//  mfMinDistance / mfMaxDistance. Between the calls the state is restored (keyframe poses,
//  before-merge poses, map point positions, normals, distances, observations, reference keyframes, bad
//  flags, keyframe map point matches, the map's point set).
//
//  Usage: optimizer_graph_oracle <ORBvoc.bin> <settings.yaml> <euroc folder> <outdir> <tag> [mono] [fast]
//  (build.sh builds it; main.swift reads the files). Prints the list of cases.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  g2o: BSD licence, Copyright (C) 2011 Rainer Kuemmerle, Giorgio Grisetti, Hauke Strasdat,
//  Kurt Konolige, and Wolfram Burgard. Sophus: MIT licence.
//

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>
#include <random>

#include <CoreGraphics/CoreGraphics.h>
#include <ImageIO/ImageIO.h>
#include <opencv2/core.hpp>

#include "System.h"
#include "Optimizer.h"
#include "LoopClosing.h"
#include <complex>
#include <Eigen/StdVector>
#include <Eigen/Dense>
#include "Thirdparty/g2o/g2o/core/sparse_block_matrix.h"
#include "Thirdparty/g2o/g2o/core/block_solver.h"
#include "Thirdparty/g2o/g2o/core/optimization_algorithm_levenberg.h"
#include "Thirdparty/g2o/g2o/core/optimization_algorithm_gauss_newton.h"
#include "Thirdparty/g2o/g2o/solvers/linear_solver_eigen.h"
#include "Thirdparty/g2o/g2o/types/types_six_dof_expmap.h"
#include "Thirdparty/g2o/g2o/types/types_seven_dof_expmap.h"
#include "Thirdparty/g2o/g2o/core/robust_kernel_impl.h"
#include "Thirdparty/g2o/g2o/solvers/linear_solver_dense.h"
#include "G2oTypes.h"
#include "Converter.h"
#include <mutex>
#include "OptimizableTypes.h"

#include "orbslam3_c.h"

using namespace std;

// ---------------------------------------------------------------------------------------------
// bit patterns

static string hf(float f) { uint32_t u; memcpy(&u, &f, 4); char b[16]; snprintf(b, sizeof b, "%08x", u); return b; }
static string hd(double d) { uint64_t u; memcpy(&u, &d, 8); char b[24]; snprintf(b, sizeof b, "%016llx", (unsigned long long)u); return b; }
static string hq(const Eigen::Quaternionf& q) { return hf(q.x()) + " " + hf(q.y()) + " " + hf(q.z()) + " " + hf(q.w()); }
static string hv(const Eigen::Vector3f& v) { return hf(v.x()) + " " + hf(v.y()) + " " + hf(v.z()); }
static string hqd(const Eigen::Quaterniond& q) { return hd(q.x()) + " " + hd(q.y()) + " " + hd(q.z()) + " " + hd(q.w()); }
static string hvd(const Eigen::Vector3d& v) { return hd(v.x()) + " " + hd(v.y()) + " " + hd(v.z()); }
static string hm3(const Eigen::Matrix3d& m) {  // row major
    string s;
    for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) { if (!s.empty()) s += " "; s += hd(m(r, c)); }
    return s;
}
static string hse3(const Sophus::SE3f& T) { return hq(T.unit_quaternion()) + " " + hv(T.translation()); }
static string hsim3(const g2o::Sim3& S) { return hqd(S.rotation()) + " " + hvd(S.translation()) + " " + hd(S.scale()); }
static long kid(ORB_SLAM3::KeyFrame* p) { return p ? (long)p->mnId : -1L; }

namespace ORB_SLAM3 {

// ---------------------------------------------------------------------------------------------
// hooks called by the copies in oeg_copy.inc

static FILE* gGraphFile = nullptr;   // dump the graph after initializeOptimization
static FILE* gEstFile = nullptr;     // dump the estimates after optimize

static string vertexState(g2o::OptimizableGraph::Vertex* v) {
    if (auto* s = dynamic_cast<g2o::VertexSim3Expmap*>(v))
        return "S " + string(s->fixed() ? "1" : "0") + " " + (s->_fix_scale ? "1" : "0") + " " + hsim3(s->estimate());
    if (auto* p = dynamic_cast<VertexPose4DoF*>(v)) {
        const ImuCamPose& e = p->estimate();
        return "P " + string(p->fixed() ? "1" : "0") + " 0 " + hm3(e.Rcw[0]) + " " + hvd(e.tcw[0]) + " " + hm3(e.Rwb) + " " +
               hvd(e.twb) + " " + hm3(e.Rwb0) + " " + hm3(e.DR) + " " + to_string(e.its) + " " + hm3(e.Rcb[0]) + " " +
               hvd(e.tcb[0]) + " " + hm3(e.Rbc[0]) + " " + hvd(e.tbc[0]) + " " + hd(e.bf);
    }
    return "?";
}

static vector<g2o::OptimizableGraph::Vertex*> sortedVertices(g2o::SparseOptimizer& optimizer) {
    vector<g2o::OptimizableGraph::Vertex*> vs;
    for (auto& kv : optimizer.vertices()) vs.push_back(static_cast<g2o::OptimizableGraph::Vertex*>(kv.second));
    sort(vs.begin(), vs.end(), [](g2o::OptimizableGraph::Vertex* a, g2o::OptimizableGraph::Vertex* b) { return a->id() < b->id(); });
    return vs;
}

void ogGraphHook(g2o::SparseOptimizer& optimizer) {
    if (!gGraphFile) return;
    vector<g2o::OptimizableGraph::Vertex*> vs = sortedVertices(optimizer);
    fprintf(gGraphFile, "COUNTS %zu %zu %zu %zu\n", vs.size(), optimizer.edges().size(), optimizer.activeVertices().size(),
            optimizer.activeEdges().size());
    for (auto* v : vs) fprintf(gGraphFile, "V %d %s\n", v->id(), vertexState(v).c_str());
    optimizer.computeActiveErrors();   // the optimisation recomputes the errors first, so this changes nothing
    fprintf(gGraphFile, "CHI2 %s\n", hd(optimizer.activeChi2()).c_str());
    for (auto* e : optimizer.activeEdges()) {
        string s = "E " + to_string(e->internalId()) + " " + to_string(e->vertex(0)->id()) + " " + to_string(e->vertex(1)->id());
        if (auto* es = dynamic_cast<g2o::EdgeSim3*>(e)) {
            s += " S " + hsim3(es->measurement());
            for (int r = 0; r < 7; ++r) for (int c = 0; c < 7; ++c) s += " " + hd(es->information()(r, c));
        } else if (auto* e4 = dynamic_cast<Edge4DoF*>(e)) {
            // dTij's last row is left uninitialised by the C++ (only the 3x4 block is set); it is not used.
            s += " P " + hm3(e4->dRij) + " " + hvd(e4->dtij);
            for (int r = 0; r < 6; ++r) for (int c = 0; c < 6; ++c) s += " " + hd(e4->information()(r, c));
        } else s += " ?";
        fprintf(gGraphFile, "%s\n", s.c_str());
    }
}

void ogEstHook(g2o::SparseOptimizer& optimizer) {
    if (!gEstFile) return;
    optimizer.computeActiveErrors();   // the errors are not read after optimize (the loop variant recomputes them)
    fprintf(gEstFile, "CHI2 %s\n", hd(optimizer.activeChi2()).c_str());
    for (auto* v : sortedVertices(optimizer)) fprintf(gEstFile, "V %d %s\n", v->id(), vertexState(v).c_str());
}

// ORD 0: as given (C++ pointer order); 1: mnId order; 2: reverse mnId order; 3 and more: mnId order
// shuffled with a seeded generator (std::mt19937, reseeded per call: deterministic).
static std::mt19937 gShuffle;
static unsigned long ogIdOf(KeyFrame* k) { return k->mnId; }
template<class V> static unsigned long ogIdOf(const pair<KeyFrame*, V>& p) { return p.first->mnId; }
template<int ORD, class T> void ogArrange(vector<T>& o) {
    auto id = [](const T& x) { return ogIdOf(x); };
    if (ORD >= 1) sort(o.begin(), o.end(), [&](const T& a, const T& b) { return id(a) < id(b); });
    if (ORD == 2) reverse(o.begin(), o.end());
    if (ORD >= 3) shuffle(o.begin(), o.end(), gShuffle);
}
template<int ORD> vector<KeyFrame*> ogOrder(const vector<KeyFrame*>& v) {
    vector<KeyFrame*> o(v);
    ogArrange<ORD>(o);
    return o;
}
template<int ORD> vector<KeyFrame*> ogOrder(const set<KeyFrame*>& s) { return ogOrder<ORD>(vector<KeyFrame*>(s.begin(), s.end())); }
template<int ORD> vector<pair<KeyFrame*, vector<KeyFrame*> > > ogOrderConn(const map<KeyFrame*, set<KeyFrame*> >& m) {
    vector<pair<KeyFrame*, vector<KeyFrame*> > > o;
    for (auto& kv : m) o.push_back(make_pair(kv.first, ogOrder<ORD>(kv.second)));
    ogArrange<ORD>(o);
    return o;
}

// MapPoint::mfMinDistance / mfMaxDistance are protected; they are read through the standard
// explicit-instantiation access rule (no change to the class), so that the dump holds them exactly and
// ogUpdateNormalAndDepth can set them.
template<typename Tag, typename Tag::type M> struct OgRob { friend typename Tag::type ogGet(Tag) { return M; } };
struct OgMinDist { typedef float MapPoint::*type; friend type ogGet(OgMinDist); };
struct OgMaxDist { typedef float MapPoint::*type; friend type ogGet(OgMaxDist); };
template struct OgRob<OgMinDist, &MapPoint::mfMinDistance>;
template struct OgRob<OgMaxDist, &MapPoint::mfMaxDistance>;
struct OgObs { typedef std::map<KeyFrame*, std::tuple<int, int> > MapPoint::*type; friend type ogGet(OgObs); };
struct OgRef { typedef KeyFrame* MapPoint::*type; friend type ogGet(OgRef); };
struct OgBad { typedef bool MapPoint::*type; friend type ogGet(OgBad); };
struct OgNormal { typedef Eigen::Vector3f MapPoint::*type; friend type ogGet(OgNormal); };
template struct OgRob<OgObs, &MapPoint::mObservations>;
template struct OgRob<OgRef, &MapPoint::mpRefKF>;
template struct OgRob<OgBad, &MapPoint::mbBad>;
template struct OgRob<OgNormal, &MapPoint::mNormalVector>;
static float mpMinDist(MapPoint* p) { return p->*ogGet(OgMinDist()); }
static float mpMaxDist(MapPoint* p) { return p->*ogGet(OgMaxDist()); }

// MapPoint::EraseObservation (MapPoint.cc): ORD = 0 calls it; ORD >= 1 is a copy that takes as new
// reference keyframe the observer with the smallest mnId (OrbSlamSwift's RefMap order) instead of
// mObservations.begin() (the smallest address). A discrete choice, not a rounding difference: the
// noise runs (ORD >= 2) choose as ORD = 1 does.
template<int ORD> void ogEraseObservation(MapPoint* p, KeyFrame* pKF) {
    if (ORD == 0) { p->EraseObservation(pKF); return; }
    bool bBad = false;
    map<KeyFrame*, tuple<int, int> >& obs = p->*ogGet(OgObs());
    if (obs.count(pKF)) {
        tuple<int, int> indexes = obs[pKF];
        int leftIndex = get<0>(indexes), rightIndex = get<1>(indexes);
        if (leftIndex != -1) {
            if (!pKF->mpCamera2 && pKF->mvuRight[leftIndex] >= 0) p->nObs -= 2; else p->nObs--;
        }
        if (rightIndex != -1) p->nObs--;
        obs.erase(pKF);
        if (p->*ogGet(OgRef()) == pKF) {
            KeyFrame* first = obs.empty() ? nullptr : obs.begin()->first;
            for (auto& kv : obs) if (kv.first->mnId < first->mnId) first = kv.first;
            p->*ogGet(OgRef()) = first;
        }
        if (p->nObs <= 2) bBad = true;
    }
    if (bBad) p->SetBadFlag();
}

// MapPoint::UpdateNormalAndDepth (MapPoint.cc), copied; ORD = 1 sums the observers' viewing
// directions in mnId order (OrbSlamSwift's RefMap order) instead of the std::map pointer order (0),
// ORD >= 2 in another order (noise runs).
// The monocular branch (NLeft == -1, no right index) as in the C++.
template<int ORD> void ogUpdateNormalAndDepth(MapPoint* p) {
    if (p->isBad()) return;
    map<KeyFrame*, tuple<int, int> > observations = p->GetObservations();
    KeyFrame* pRefKF = p->GetReferenceKeyFrame();
    Eigen::Vector3f Pos = p->GetWorldPos();
    if (observations.empty()) return;
    vector<pair<KeyFrame*, tuple<int, int> > > obs(observations.begin(), observations.end());
    ogArrange<ORD>(obs);
    Eigen::Vector3f normal;
    normal.setZero();
    int n = 0;
    for (auto mit = obs.begin(), mend = obs.end(); mit != mend; mit++) {
        KeyFrame* pKF = mit->first;
        tuple<int, int> indexes = mit->second;
        int leftIndex = get<0>(indexes), rightIndex = get<1>(indexes);
        if (leftIndex != -1) {
            Eigen::Vector3f Owi = pKF->GetCameraCenter();
            Eigen::Vector3f normali = Pos - Owi;
            normal = normal + normali / normali.norm();
            n++;
        }
        if (rightIndex != -1) { fprintf(stderr, "right index in a monocular map\n"); exit(2); }
    }
    Eigen::Vector3f PC = Pos - pRefKF->GetCameraCenter();
    const float dist = PC.norm();
    tuple<int, int> indexes = observations[pRefKF];
    int leftIndex = get<0>(indexes);
    if (pRefKF->NLeft != -1) { fprintf(stderr, "NLeft != -1\n"); exit(2); }
    int level = pRefKF->mvKeysUn[leftIndex].octave;
    const float levelScaleFactor = pRefKF->mvScaleFactors[level];
    const int nLevels = pRefKF->mnScaleLevels;
    float& mfMaxDistance = p->*ogGet(OgMaxDist());
    float& mfMinDistance = p->*ogGet(OgMinDist());
    mfMaxDistance = dist * levelScaleFactor;
    mfMinDistance = mfMaxDistance / pRefKF->mvScaleFactors[nLevels - 1];
    p->SetNormalVector(normal / n);
}

#include "oeg_copy.inc"

}  // namespace ORB_SLAM3

using namespace ORB_SLAM3;


// ---------------------------------------------------------------------------------------------
// state: snapshot / restore, dumps

// Everything the three functions change: keyframe poses and before-merge poses; map point position,
// normal, distances; and what the merge's EraseObservation / SetBadFlag change (observations, nObs,
// reference keyframe, bad flag, the keyframes' map point matches, the map's point set).
struct KFState { Sophus::SE3f Tcw, bef, befInv; vector<MapPoint*> matches; };
struct MPState {
    Eigen::Vector3f pos, normal; float minD, maxD; map<KeyFrame*, tuple<int, int> > obs; int nObs; KeyFrame* ref; bool bad; bool inMap;
};
struct State { map<KeyFrame*, KFState> kfs; map<MapPoint*, MPState> mps; };

static State snapshot(const vector<KeyFrame*>& kfs, const vector<MapPoint*>& mps) {
    State s;
    for (KeyFrame* k : kfs) s.kfs[k] = KFState{k->GetPose(), k->mTcwBefMerge, k->mTwcBefMerge, k->GetMapPointMatches()};
    for (MapPoint* p : mps) {
        set<MapPoint*> inMap;
        s.mps[p] = MPState{p->GetWorldPos(), p->*ogGet(OgNormal()), mpMinDist(p), mpMaxDist(p), p->*ogGet(OgObs()), p->nObs,
                           p->*ogGet(OgRef()), p->*ogGet(OgBad()), false};
    }
    for (auto& kv : s.mps) {
        vector<MapPoint*> all = kv.first->GetMap()->GetAllMapPoints();
        kv.second.inMap = find(all.begin(), all.end(), kv.first) != all.end();
    }
    return s;
}
static void restore(const State& s) {
    for (auto& kv : s.kfs) {
        KeyFrame* k = kv.first;
        k->SetPose(kv.second.Tcw); k->mTcwBefMerge = kv.second.bef; k->mTwcBefMerge = kv.second.befInv;
        vector<MapPoint*> now = k->GetMapPointMatches();
        for (size_t i = 0; i < now.size(); ++i)
            if (now[i] != kv.second.matches[i]) {
                if (kv.second.matches[i]) k->AddMapPoint(kv.second.matches[i], i); else k->EraseMapPointMatch((int)i);
            }
    }
    for (auto& kv : s.mps) {
        MapPoint* p = kv.first;
        const MPState& m = kv.second;
        p->SetWorldPos(m.pos);
        p->*ogGet(OgNormal()) = m.normal; p->*ogGet(OgMinDist()) = m.minD; p->*ogGet(OgMaxDist()) = m.maxD;
        p->*ogGet(OgObs()) = m.obs; p->nObs = m.nObs; p->*ogGet(OgRef()) = m.ref; p->*ogGet(OgBad()) = m.bad;
        if (m.inMap) p->GetMap()->AddMapPoint(p);
    }
}

static vector<KeyFrame*> byId(vector<KeyFrame*> v) {
    sort(v.begin(), v.end(), [](KeyFrame* a, KeyFrame* b) { return a->mnId < b->mnId; });
    return v;
}
static vector<MapPoint*> byIdMP(vector<MapPoint*> v) {
    sort(v.begin(), v.end(), [](MapPoint* a, MapPoint* b) { return a->mnId < b->mnId; });
    return v;
}
template<class T> static bool idOrdered(const vector<T*>& v) {
    for (size_t i = 1; i < v.size(); ++i) if (v[i - 1]->mnId > v[i]->mnId) return false;
    return true;
}

static void writeResult(const string& path, const vector<KeyFrame*>& kfs, const vector<MapPoint*>& mps) {
    FILE* f = fopen(path.c_str(), "w");
    for (KeyFrame* k : byId(kfs))
        fprintf(f, "K %lu %s %s %s\n", k->mnId, hse3(k->GetPose()).c_str(), hse3(k->mTcwBefMerge).c_str(), hse3(k->mTwcBefMerge).c_str());
    for (MapPoint* p : byIdMP(mps))
        fprintf(f, "P %lu %d %s %s %s %s\n", p->mnId, p->isBad() ? 1 : 0, hv(p->GetWorldPos()).c_str(), hv(p->GetNormal()).c_str(),
                hf(mpMinDist(p)).c_str(), hf(mpMaxDist(p)).c_str());
    fclose(f);
}

// Every keyframe the dump must contain: the map's, plus any keyframe they refer to.
static vector<KeyFrame*> closure(Map* pMap, const vector<MapPoint*>& mps) {
    set<KeyFrame*> s;
    vector<KeyFrame*> todo = pMap->GetAllKeyFrames();
    for (MapPoint* p : mps) { if (p->GetReferenceKeyFrame()) todo.push_back(p->GetReferenceKeyFrame()); for (auto& o : p->GetObservations()) todo.push_back(o.first); }
    while (!todo.empty()) {
        KeyFrame* k = todo.back(); todo.pop_back();
        if (!k || s.count(k)) continue;
        s.insert(k);
        todo.push_back(k->GetParent()); todo.push_back(k->mPrevKF); todo.push_back(k->mNextKF);
        for (KeyFrame* c : k->GetChilds()) todo.push_back(c);
        for (KeyFrame* c : k->GetLoopEdges()) todo.push_back(c);
        for (KeyFrame* c : k->GetConnectedKeyFrames()) todo.push_back(c);
        for (KeyFrame* c : k->GetVectorCovisibleKeyFrames()) todo.push_back(c);
    }
    return byId(vector<KeyFrame*>(s.begin(), s.end()));
}

struct CaseArgs {
    string kind;  // loop, loop4, merge
    KeyFrame* pLoopKF = nullptr; KeyFrame* pCurKF = nullptr; bool bFixScale = false;
    LoopClosing::KeyFrameAndPose NonCorrectedSim3, CorrectedSim3;
    map<KeyFrame*, set<KeyFrame*> > LoopConnections;
    vector<KeyFrame*> vpFixedKFs, vpFixedCorrectedKFs, vpNonFixedKFs;
    vector<MapPoint*> vpNonCorrectedMPs;
    vector<MapPoint*> vpHangMPs;  // merge: points with a bad reference keyframe (not passed to the C++)
};

static int gOrderDiffs = 0;

static void writeInput(const string& path, Map* pMap, const CaseArgs& a, const vector<KeyFrame*>& allKFs, const vector<MapPoint*>& mps) {
    FILE* f = fopen(path.c_str(), "w");
    fprintf(f, "CASE %s %ld %ld %d\n", a.kind.c_str(), kid(a.pLoopKF), kid(a.pCurKF), a.bFixScale ? 1 : 0);
    fprintf(f, "MAP %lu %lu %d\n", pMap->GetInitKFid(), pMap->GetMaxKFid(), pMap->isImuInitialized() ? 1 : 0);
    {
        KeyFrame* k0 = allKFs.front();
        string s = "SCALES " + to_string(k0->mnScaleLevels);
        for (float v : k0->mvScaleFactors) s += " " + hf(v);
        fprintf(f, "%s\n", s.c_str());
    }
    set<KeyFrame*> inMap;
    for (KeyFrame* k : pMap->GetAllKeyFrames()) inMap.insert(k);
    int order = 0;
    for (KeyFrame* k : allKFs) {
        if (k->mvScaleFactors != allKFs.front()->mvScaleFactors) { fprintf(stderr, "scale factors differ between keyframes\n"); exit(2); }
        fprintf(f, "KF %lu %d %d %d %s %d %s %s %s %ld %ld %ld %s %s %d\n", k->mnId, inMap.count(k) ? 1 : 0, k->isBad() ? 1 : 0,
                k->bImu ? 1 : 0, hf(k->mbf).c_str(), k->mImuCalib.mbIsSet ? 1 : 0, hse3(k->GetPose()).c_str(),
                hse3(k->mImuCalib.mTcb).c_str(), hse3(k->mImuCalib.mTbc).c_str(), kid(k->GetParent()), kid(k->mPrevKF),
                kid(k->mNextKF), hse3(k->mTcwBefMerge).c_str(), hse3(k->mTwcBefMerge).c_str(), k->N);
        // input check: the derived values the Swift KeyFrame recomputes in SetPose
        fprintf(f, "KFD %lu %s %s\n", k->mnId, hv(k->GetImuPosition()).c_str(), hv(k->GetCameraCenter()).c_str());
        string s;
        set<KeyFrame*> sch = k->GetChilds(); vector<KeyFrame*> ch(sch.begin(), sch.end());
        s = "KFC " + to_string(k->mnId) + " " + to_string(ch.size()); for (KeyFrame* c : ch) s += " " + to_string(c->mnId);
        fprintf(f, "%s\n", s.c_str());
        if (!idOrdered(ch)) order |= 1;
        set<KeyFrame*> sle = k->GetLoopEdges(); vector<KeyFrame*> le(sle.begin(), sle.end());
        s = "KFL " + to_string(k->mnId) + " " + to_string(le.size()); for (KeyFrame* c : le) s += " " + to_string(c->mnId);
        fprintf(f, "%s\n", s.c_str());
        if (!idOrdered(le)) order |= 2;
        set<KeyFrame*> con = k->GetConnectedKeyFrames();
        s = "KFW " + to_string(k->mnId) + " " + to_string(con.size()); for (KeyFrame* c : con) s += " " + to_string(c->mnId) + " " + to_string(k->GetWeight(c));
        fprintf(f, "%s\n", s.c_str());
        vector<KeyFrame*> ord = k->GetVectorCovisibleKeyFrames();
        vector<KeyFrame*> byW = k->GetCovisiblesByWeight(0);
        if (byW != ord) { fprintf(stderr, "ordered weights inconsistent for KF %lu\n", k->mnId); exit(2); }
        s = "KFO " + to_string(k->mnId) + " " + to_string(ord.size()); for (KeyFrame* c : ord) s += " " + to_string(c->mnId) + " " + to_string(k->GetWeight(c));
        fprintf(f, "%s\n", s.c_str());
    }
    int mpObsOrder = 0;
    for (MapPoint* p : mps) {
        map<KeyFrame*, tuple<int, int> > obs = p->GetObservations();
        string s = "MP " + to_string(p->mnId) + " " + (p->isBad() ? "1" : "0") + " " + hv(p->GetWorldPos()) + " " +
                   to_string(kid(p->GetReferenceKeyFrame())) + " " + to_string(p->mnCorrectedByKF) + " " + to_string(p->mnCorrectedReference) +
                   " " + hv(p->GetNormal()) + " " + hf(mpMinDist(p)) + " " + hf(mpMaxDist(p)) +
                   " " + to_string(obs.size());
        vector<KeyFrame*> ok;
        for (auto& o : obs) {
            int i0 = get<0>(o.second), i1 = get<1>(o.second);
            int oct = i0 >= 0 ? o.first->mvKeysUn[i0].octave : -1;
            s += " " + to_string(o.first->mnId) + " " + to_string(i0) + " " + to_string(i1) + " " + to_string(oct);
            ok.push_back(o.first);
        }
        // reference keyframe that does not observe the point: UpdateNormalAndDepth reads its keypoint 0
        KeyFrame* r = p->GetReferenceKeyFrame();
        s += " " + to_string(r && r->N > 0 ? r->mvKeysUn[0].octave : -1);
        bool oo = idOrdered(ok);
        s += string(" ") + (oo ? "1" : "0");
        if (!oo) mpObsOrder++;
        fprintf(f, "%s\n", s.c_str());
    }
    vector<KeyFrame*> vk = pMap->GetAllKeyFrames();
    string s = "VPKFS " + to_string(vk.size()); for (KeyFrame* k : vk) s += " " + to_string(k->mnId);
    fprintf(f, "%s\n", s.c_str());
    if (!idOrdered(vk)) order |= 4;
    for (auto& kv : a.CorrectedSim3) fprintf(f, "CORR %lu %s\n", kv.first->mnId, hsim3(kv.second).c_str());
    for (auto& kv : a.NonCorrectedSim3) fprintf(f, "NONCORR %lu %s\n", kv.first->mnId, hsim3(kv.second).c_str());
    {
        vector<KeyFrame*> keys;
        for (auto& kv : a.LoopConnections) {
            keys.push_back(kv.first);
            vector<KeyFrame*> v(kv.second.begin(), kv.second.end());
            string t = "LCONN " + to_string(kv.first->mnId) + " " + to_string(v.size()); for (KeyFrame* c : v) t += " " + to_string(c->mnId);
            fprintf(f, "%s\n", t.c_str());
            if (!idOrdered(v)) order |= 8;
        }
        if (!idOrdered(keys)) order |= 16;
    }
    auto vec = [&](const char* name, const vector<KeyFrame*>& v) {
        string t = string("MERGEV ") + name + " " + to_string(v.size()); for (KeyFrame* c : v) t += " " + to_string(c->mnId);
        fprintf(f, "%s\n", t.c_str());
    };
    if (a.kind == "merge") {
        vec("fixed", a.vpFixedKFs); vec("fixedcorrected", a.vpFixedCorrectedKFs); vec("nonfixed", a.vpNonFixedKFs);
        string t = "MERGEMP " + to_string(a.vpNonCorrectedMPs.size()); for (MapPoint* p : a.vpNonCorrectedMPs) t += " " + to_string(p->mnId);
        fprintf(f, "%s\n", t.c_str());
        t = "MERGEHANG " + to_string(a.vpHangMPs.size());
        for (MapPoint* p : a.vpHangMPs) t += " " + to_string(p->mnId) + " " + (p->GetObservations().count(p->GetReferenceKeyFrame()) ? "1" : "0");
        fprintf(f, "%s\n", t.c_str());
    }
    // C++ container orders that differ from the mnId order (bit mask: 1 children, 2 loop edges,
    // 4 GetAllKeyFrames, 8 LoopConnections sets, 16 LoopConnections keys); map points whose
    // observations (std::map<KeyFrame*,...>) are not in mnId order
    fprintf(f, "ORDER %d %d\n", order, mpObsOrder);
    fprintf(f, "END\n");
    fclose(f);
    if (order || mpObsOrder) gOrderDiffs++;
}

template<int ORD> static void callCopy(const CaseArgs& a, Map* pMap) {
    CaseArgs b = a;  // the merge overload takes non-const references
    gShuffle.seed(7919u * ORD);
    if (ORD >= 2 && a.kind == "merge") {  // the merge iterates its input vectors: rearrange them too
        ogArrange<ORD>(b.vpFixedKFs); ogArrange<ORD>(b.vpFixedCorrectedKFs); ogArrange<ORD>(b.vpNonFixedKFs);
    }
    if (a.kind == "loop")
        ogCopy_OptimizeEssentialGraph<ORD>(pMap, b.pLoopKF, b.pCurKF, b.NonCorrectedSim3, b.CorrectedSim3, b.LoopConnections, b.bFixScale);
    else if (a.kind == "loop4")
        ogCopy_OptimizeEssentialGraph4DoF<ORD>(pMap, b.pLoopKF, b.pCurKF, b.NonCorrectedSim3, b.CorrectedSim3, b.LoopConnections);
    else
        ogCopy_OptimizeEssentialGraph<ORD>(b.pCurKF, b.vpFixedKFs, b.vpFixedCorrectedKFs, b.vpNonFixedKFs, b.vpNonCorrectedMPs);
}
static void callLibrary(const CaseArgs& a, Map* pMap) {
    CaseArgs b = a;
    if (a.kind == "loop") Optimizer::OptimizeEssentialGraph(pMap, b.pLoopKF, b.pCurKF, b.NonCorrectedSim3, b.CorrectedSim3, b.LoopConnections, b.bFixScale);
    else if (a.kind == "loop4") Optimizer::OptimizeEssentialGraph4DoF(pMap, b.pLoopKF, b.pCurKF, b.NonCorrectedSim3, b.CorrectedSim3, b.LoopConnections);
    else Optimizer::OptimizeEssentialGraph(b.pCurKF, b.vpFixedKFs, b.vpFixedCorrectedKFs, b.vpNonFixedKFs, b.vpNonCorrectedMPs);
}

static vector<string> gCases;

// Simulates the merge's `while(pRefKF->isBad()) { EraseObservation(pRefKF); pRefKF = GetReferenceKeyFrame(); }`
// for one point without changing it (new reference: first observer by address, or by mnId with
// byId). False when it would not end: the bad reference keyframe does not observe the point (no
// change), the point became bad (SetBadFlag cleared the observations) and the new reference is bad
// too, or the last observation is erased (mObservations.begin() of an empty map: undefined).
static bool ogRefChainEnds(MapPoint* p, bool byId) {
    map<KeyFrame*, tuple<int, int> > obs = p->GetObservations();
    int nObs = p->Observations();
    KeyFrame* ref = p->GetReferenceKeyFrame();
    bool bad = false;
    while (ref->isBad()) {
        if (bad || !obs.count(ref)) return false;
        int left = get<0>(obs[ref]), right = get<1>(obs[ref]);
        if (left != -1) nObs -= (!ref->mpCamera2 && ref->mvuRight[left] >= 0) ? 2 : 1;
        if (right != -1) nObs--;
        obs.erase(ref);
        if (obs.empty()) return false;
        ref = obs.begin()->first;
        if (byId) for (auto& kv : obs) if (kv.first->mnId < ref->mnId) ref = kv.first;
        if (nObs <= 2) { bad = true; obs.clear(); }
    }
    return true;
}

static void runCase(const string& outdir, const string& name, Map* pMap, const CaseArgs& a) {
    vector<MapPoint*> mps = pMap->GetAllMapPoints();
    for (MapPoint* p : a.vpNonCorrectedMPs) if (find(mps.begin(), mps.end(), p) == mps.end()) mps.push_back(p);
    vector<KeyFrame*> kfs = closure(pMap, mps);
    if (a.kind == "merge")
        for (MapPoint* p : a.vpNonCorrectedMPs)
            if (!p->isBad() && p->GetReferenceKeyFrame() && p->GetReferenceKeyFrame()->isBad() &&
                !(ogRefChainEnds(p, false) && ogRefChainEnds(p, true))) {
                fprintf(stderr, "case %s: map point %lu: the C++ reference keyframe loop would not end\n", name.c_str(), p->mnId);
                exit(2);
            }
    string base = outdir + "/" + name;
    writeInput(base + ".in", pMap, a, kfs, byIdMP(mps));
    State s0 = snapshot(kfs, mps);
    gEstFile = fopen((base + ".ptr.est").c_str(), "w");
    callCopy<0>(a, pMap);
    fclose(gEstFile); gEstFile = nullptr;
    writeResult(base + ".ptr", kfs, mps);
    restore(s0);
    auto noise = [&](int k, void (*f)(const CaseArgs&, Map*)) {
        gEstFile = fopen((base + ".noise" + to_string(k) + ".est").c_str(), "w");
        f(a, pMap);
        fclose(gEstFile); gEstFile = nullptr;
        writeResult(base + ".noise" + to_string(k), kfs, mps);
        restore(s0);
    };
    noise(2, callCopy<2>); noise(3, callCopy<3>); noise(4, callCopy<4>); noise(5, callCopy<5>);
    gGraphFile = fopen((base + ".id.graph").c_str(), "w");
    gEstFile = fopen((base + ".id.est").c_str(), "w");
    callCopy<1>(a, pMap);
    fclose(gGraphFile); fclose(gEstFile); gGraphFile = gEstFile = nullptr;
    writeResult(base + ".id", kfs, mps);
    map<MapPoint*, KeyFrame*> refId;
    for (MapPoint* p : mps) refId[p] = p->GetReferenceKeyFrame();
    restore(s0);
    callLibrary(a, pMap);
    writeResult(base + ".lib", kfs, mps);
    // points whose new reference keyframe (MapPoint::EraseObservation in the merge) the library chose
    // by address and the mnId-order copy by mnId: a discrete order difference (see ogEraseObservation)
    FILE* f = fopen((base + ".refdiff").c_str(), "w");
    for (MapPoint* p : byIdMP(mps))
        if (p->GetReferenceKeyFrame() != refId[p])
            fprintf(f, "%lu %lu %lu\n", p->mnId, p->GetReferenceKeyFrame() ? p->GetReferenceKeyFrame()->mnId : 0ul, refId[p] ? refId[p]->mnId : 0ul);
    fclose(f);
    restore(s0);
    gCases.push_back(name);
    printf("CASE %s: %s, %zu keyframes, %zu map points\n", name.c_str(), a.kind.c_str(), kfs.size(), mps.size());
}

// ---------------------------------------------------------------------------------------------
// case construction on a real map

static g2o::Sim3 driftSim3(double angleDeg, const Eigen::Vector3d& axis, const Eigen::Vector3d& t, double s) {
    Eigen::Matrix3d R = Eigen::AngleAxisd(angleDeg * M_PI / 180.0, axis.normalized()).toRotationMatrix();
    return g2o::Sim3(R, t, s);
}

static double sceneScale(const vector<KeyFrame*>& kfs) {
    Eigen::Vector3f a = kfs.front()->GetCameraCenter(), b = kfs.back()->GetCameraCenter();
    double d = (a - b).norm();
    return d > 1e-3 ? d : 1.0;
}

// LoopClosing::CorrectLoop's preparation (poses, map points, UpdateConnections) plus new links.
static bool makeLoop(Map* pMap, CaseArgs& a, const string& kind, bool fixScale, int variant) {
    vector<KeyFrame*> kfs;
    for (KeyFrame* k : byId(pMap->GetAllKeyFrames())) if (!k->isBad()) kfs.push_back(k);
    const int N = (int)kfs.size();
    if (N < 5) return false;
    a = CaseArgs(); a.kind = kind; a.bFixScale = fixScale;
    KeyFrame* pCur = kfs[N - 1 - (variant % 2) * (N / 7)];
    vector<KeyFrame*> group = pCur->GetVectorCovisibleKeyFrames();
    // small maps: every keyframe sees the current one; keep the best third so that a loop side remains
    if ((int)group.size() > N / 2) group = pCur->GetBestCovisibilityKeyFrames(max(2, N / 3));
    group.push_back(pCur);
    set<KeyFrame*> sGroup(group.begin(), group.end());
    KeyFrame* pLoop = nullptr;
    for (int i = N / 10 + 1 + variant; i < N && !pLoop; ++i) if (!sGroup.count(kfs[i]) && kfs[i]->mnId != pMap->GetInitKFid()) pLoop = kfs[i];
    for (int i = 0; i < N && !pLoop; ++i) if (!sGroup.count(kfs[i])) pLoop = kfs[i];
    if (!pLoop) return false;
    a.pCurKF = pCur; a.pLoopKF = pLoop;

    const double sc = sceneScale(kfs);
    g2o::Sim3 delta = kind == "loop4" ? driftSim3(4.0 + variant, Eigen::Vector3d(0, 0, 1), Eigen::Vector3d(0.04, -0.03, 0.02) * sc, 1.0)
                                      : driftSim3(3.0 + variant, Eigen::Vector3d(0.3, 1.0, -0.2), Eigen::Vector3d(0.05, -0.02, 0.03) * sc,
                                                  fixScale ? 1.0 : 1.04);
    Sophus::SE3f Tcw = pCur->GetPose();
    g2o::Sim3 g2oScw(Tcw.unit_quaternion().cast<double>(), Tcw.translation().cast<double>(), 1.0);
    g2o::Sim3 mg2oLoopScw = g2oScw * delta;

    // --- as in LoopClosing::CorrectLoop
    a.CorrectedSim3[pCur] = mg2oLoopScw;
    Sophus::SE3f Twc = pCur->GetPoseInverse();
    a.NonCorrectedSim3[pCur] = g2oScw;
    Sophus::SE3d correctedTcw(mg2oLoopScw.rotation(), mg2oLoopScw.translation() / mg2oLoopScw.scale());
    pCur->SetPose(correctedTcw.cast<float>());
    for (KeyFrame* pKFi : group) {
        if (pKFi == pCur) continue;
        Sophus::SE3f Tiw = pKFi->GetPose();
        Sophus::SE3d Tic = (Tiw * Twc).cast<double>();
        g2o::Sim3 g2oSic(Tic.unit_quaternion(), Tic.translation(), 1.0);
        g2o::Sim3 g2oCorrectedSiw = g2oSic * mg2oLoopScw;
        a.CorrectedSim3[pKFi] = g2oCorrectedSiw;
        Sophus::SE3d correctedTiw(g2oCorrectedSiw.rotation(), g2oCorrectedSiw.translation() / g2oCorrectedSiw.scale());
        pKFi->SetPose(correctedTiw.cast<float>());
        g2o::Sim3 g2oSiw(Tiw.unit_quaternion().cast<double>(), Tiw.translation().cast<double>(), 1.0);
        a.NonCorrectedSim3[pKFi] = g2oSiw;
    }
    for (auto& kv : a.CorrectedSim3) {
        KeyFrame* pKFi = kv.first;
        g2o::Sim3 g2oCorrectedSwi = kv.second.inverse();
        g2o::Sim3 g2oSiw = a.NonCorrectedSim3[pKFi];
        for (MapPoint* pMPi : pKFi->GetMapPointMatches()) {
            if (!pMPi || pMPi->isBad() || pMPi->mnCorrectedByKF == pCur->mnId) continue;
            Eigen::Vector3d P3Dw = pMPi->GetWorldPos().cast<double>();
            Eigen::Vector3d eigCorrectedP3Dw = g2oCorrectedSwi.map(g2oSiw.map(P3Dw));
            pMPi->SetWorldPos(eigCorrectedP3Dw.cast<float>());
            pMPi->mnCorrectedByKF = pCur->mnId;
            pMPi->mnCorrectedReference = pKFi->mnId;
            pMPi->UpdateNormalAndDepth();
        }
        pKFi->UpdateConnections();
    }
    // --- new links to the loop side (what the fusion would create), and LoopConnections
    vector<KeyFrame*> side; side.push_back(pLoop);
    for (KeyFrame* k : pLoop->GetVectorCovisibleKeyFrames()) { if (side.size() >= 4) break; if (!sGroup.count(k)) side.push_back(k); }
    const int weights[4] = {150, 99, 100, 40};
    for (size_t i = 0; i < group.size(); ++i) {
        for (size_t j = 0; j < side.size(); ++j) {
            if ((i + j) % 3 == 2 && !(group[i] == pCur && side[j] == pLoop)) continue;  // not every pair is linked
            int w = weights[(i + j + variant) % 4];
            if (group[i] == pCur && side[j] == pLoop) w = 30;  // the loop pair itself is kept whatever its weight
            group[i]->AddConnection(side[j], w);
            side[j]->AddConnection(group[i], w);
            a.LoopConnections[group[i]].insert(side[j]);
        }
    }
    // an older loop edge pair (from a previous loop closure)
    if (N >= 10) {
        KeyFrame* x = kfs[N / 3]; KeyFrame* y = kfs[N / 5 + variant];
        if (x != y && !sGroup.count(x) && !sGroup.count(y)) { x->AddLoopEdge(y); y->AddLoopEdge(x); }
    }
    return true;
}

// LoopClosing::MergeLocal's three keyframe vectors and its map points.
static bool makeMerge(Map* pMap, CaseArgs& a, int variant) {
    vector<KeyFrame*> kfs;
    for (KeyFrame* k : byId(pMap->GetAllKeyFrames())) if (!k->isBad()) kfs.push_back(k);
    const int N = (int)kfs.size();
    if (N < 6) return false;
    a = CaseArgs(); a.kind = "merge";
    KeyFrame* pCur = kfs[N - 1];
    a.pCurKF = pCur;
    const int nFixed = variant == 0 ? (N * 2) / 5 : max(1, N - 18);

    set<KeyFrame*> window;
    window.insert(pCur);
    for (KeyFrame* k : pCur->GetVectorCovisibleKeyFrames()) {
        if ((int)window.size() >= (variant == 0 ? 8 : 3)) break;
        if (find(kfs.begin(), kfs.begin() + nFixed, k) == kfs.begin() + nFixed) window.insert(k);
    }
    for (int i = 0; i < nFixed; ++i) a.vpFixedKFs.push_back(kfs[i]);
    for (KeyFrame* k : byId(vector<KeyFrame*>(window.begin(), window.end()))) a.vpFixedCorrectedKFs.push_back(k);
    for (int i = nFixed; i < N; ++i) if (!window.count(kfs[i])) a.vpNonFixedKFs.push_back(kfs[i]);
    // MergeLocal's vectors overlap: a window keyframe that is also in vpNonFixedKFs is skipped there
    a.vpNonFixedKFs.insert(a.vpNonFixedKFs.begin() + a.vpNonFixedKFs.size() / 2, a.vpFixedCorrectedKFs.front());
    // the window is moved to the merged map: corrected poses, the old ones in mTcwBefMerge
    const double sc = sceneScale(kfs);
    g2o::Sim3 delta = driftSim3(5.0 + variant, Eigen::Vector3d(-0.4, 1.0, 0.1), Eigen::Vector3d(-0.03, 0.05, 0.02) * sc, 1.0);
    for (KeyFrame* k : a.vpFixedCorrectedKFs) {
        Sophus::SE3f Tcw = k->GetPose();
        k->mTcwBefMerge = Tcw;
        k->mTwcBefMerge = k->GetPoseInverse();
        g2o::Sim3 S(Tcw.unit_quaternion().cast<double>(), Tcw.translation().cast<double>(), 1.0);
        g2o::Sim3 C = S * delta;
        Sophus::SE3d T(C.rotation(), C.translation() / C.scale());
        k->SetPose(T.cast<float>());
    }
    // Points whose reference keyframe is bad: the C++ loop `while(pRefKF->isBad())
    // EraseObservation(pRefKF)` erases observations (possibly SetBadFlag; restored between the calls)
    // or never ends (ogRefChainEnds). Variants 0 and 1 leave them all out, variant 2 passes those
    // for which the loop ends; the others are listed in MERGEHANG for a Swift-only check.
    for (MapPoint* p : pMap->GetAllMapPoints()) {
        KeyFrame* r = p->GetReferenceKeyFrame();
        if (!p->isBad() && r && r->isBad()) {
            if (variant == 2 && ogRefChainEnds(p, false) && ogRefChainEnds(p, true)) { a.vpNonCorrectedMPs.push_back(p); continue; }
            a.vpHangMPs.push_back(p);
            continue;
        }
        a.vpNonCorrectedMPs.push_back(p);
    }
    return true;
}

// ---------------------------------------------------------------------------------------------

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

int main(int argc, char** argv) {
    setvbuf(stdout, nullptr, _IOLBF, 0);
    if (argc < 6) { fprintf(stderr, "usage: optimizer_graph_oracle <voc> <settings.yaml> <euroc folder> <outdir> <tag> [mono] [fast]\n"); return 1; }
    string root = argv[3], outdir = argv[4], tag = argv[5];
    bool mono = false, fast = false;
    for (int i = 6; i < argc; ++i) { if (string(argv[i]) == "mono") mono = true; if (string(argv[i]) == "fast") fast = true; }

    // --- the run, as tools/mono_inertial.cpp
    vector<long long> stamps;
    { ifstream f(root + "/timestamps.txt"); long long t; while (f >> t) stamps.push_back(t); }
    vector<vector<double> > imu;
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
    if (stamps.empty() || imu.empty()) { fprintf(stderr, "no frames or no IMU in %s\n", root.c_str()); return 1; }
    orbslam3_system* slam = orbslam3_create(argv[1], argv[2], mono ? ORBSLAM3_MONOCULAR : ORBSLAM3_IMU_MONOCULAR);
    if (!slam) { fprintf(stderr, "vocabulary or settings not readable\n"); return 1; }
    size_t next = 0;
    while (next < imu.size() && imu[next][0] <= stamps[0] * 1e-9) ++next;
    if (next > 0) --next;
    for (size_t k = 0; k < stamps.size(); ++k) {
        cv::Mat im = readGray(root + "/mav0/cam0/data/" + to_string(stamps[k]) + ".png");
        if (im.empty()) { fprintf(stderr, "cannot read image %lld\n", stamps[k]); return 1; }
        double t = stamps[k] * 1e-9;
        vector<double> samples;
        if (k > 0) while (next < imu.size() && imu[next][0] <= t) { samples.insert(samples.end(), imu[next].begin(), imu[next].end()); ++next; }
        auto a0 = chrono::steady_clock::now();
        float pose[7];
        orbslam3_track(slam, im.data, im.cols, im.rows, int(im.step), t, samples.data(), int(samples.size() / 7), pose);
        double took = chrono::duration<double>(chrono::steady_clock::now() - a0).count();
        if (!fast && k + 1 < stamps.size()) {
            double wait = (stamps[k + 1] - stamps[k]) * 1e-9 - took;
            if (wait > 0) this_thread::sleep_for(chrono::duration<double>(wait));
        }
    }
    orbslam3_shutdown(slam);
    // orbslam3_system's first member is the ORB_SLAM3::System* (src/api/orbslam3_c.cpp)
    System* sys = *reinterpret_cast<System**>(slam);
    Atlas* atlas = sys->GetAtlas();

    // --- the cases, on every map with enough keyframes (ordered by map id)
    vector<Map*> maps = atlas->GetAllMaps();
    sort(maps.begin(), maps.end(), [](Map* a, Map* b) { return a->GetId() < b->GetId(); });
    int mi = 0;
    for (Map* pMap : maps) {
        string mname = tag + "_m" + to_string(mi++);
        CaseArgs a;
        if (makeLoop(pMap, a, "loop", false, 0)) runCase(outdir, mname + "_loop", pMap, a);
        if (makeLoop(pMap, a, "loop", true, 1)) runCase(outdir, mname + "_loopfix", pMap, a);
        if (pMap->isImuInitialized()) {
            if (makeLoop(pMap, a, "loop4", false, 0)) runCase(outdir, mname + "_loop4", pMap, a);
            if (makeLoop(pMap, a, "loop4", false, 1)) runCase(outdir, mname + "_loop4b", pMap, a);
        }
        if (makeMerge(pMap, a, 0)) runCase(outdir, mname + "_merge", pMap, a);
        if (makeMerge(pMap, a, 1)) runCase(outdir, mname + "_mergesmall", pMap, a);
        if (makeMerge(pMap, a, 2)) runCase(outdir, mname + "_mergehang", pMap, a);
    }
    printf("ORACLE DONE %s: %zu cases, %d with C++ container order != mnId order\n", tag.c_str(), gCases.size(), gOrderDiffs);
    return 0;
}
