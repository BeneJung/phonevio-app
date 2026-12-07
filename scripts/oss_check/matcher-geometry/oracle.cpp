//
//  oracle.cpp  (scripts/oss_check/matcher-geometry)
//  phonevio: C++ oracle for the verification of OrbSlamSwift unit "matcher-geometry" (ORBmatcher.swift,
//  MLPnPsolver.swift, Sim3Solver.swift) on the sensor modes of the extensions (OrbSlamSwift/README.md E1-E5):
//  stereo pinhole (EuRoC, rectified), RGB-D (TUM RGB-D) and two fisheye cameras (TUM-VI, KannalaBrandt8).
//
//  It calls the ORIGINAL classes of the C++ ORB-SLAM3 build (~/.orbslam3-upstream/src/ORB_SLAM3, linked
//  from liborbslam3.a): Settings (cameras, rectification maps, bf, thDepth, Tlr), ORBextractor, the
//  stereo / RGB-D / two-camera Frame constructors, KeyFrame, MapPoint, Map, ORBVocabulary, every public
//  function of ORBmatcher, MLPnPsolver and Sim3Solver (DUtils::Random seeded explicitly), and, only to
//  build the scene, Optimizer::PoseOptimization, Frame::UnprojectStereo / mvStereo3Dpoints,
//  GeometricTools::Triangulate and Frame::isInFrustum.
//
//  Usage:  mg_oracle <ORBvoc.bin> <workdir> stereo|rgbd|fisheye <sequence> <i0> <g> <Stereo_TUM-VI.yaml>
//    Frames i0, i0+g, i0+2g of the sequence (EuRoC MH_01_easy / V1_01_easy, TUM-VI dataset-room1_512_16,
//    TUM RGB-D rgbd_dataset_freiburg1_desk / rgbd_dataset_freiburg3_long_office_household).
//  Writes into <workdir>:
//    img_<k>_L.raw, img_<k>_R.raw   int32 w, int32 h, w*h grey bytes: the images as the C++ Frame gets
//                                    them (EuRoC: imread + remap with Settings' maps; TUM-VI: imread
//                                    GRAYSCALE + CLAHE(3, 8x8); TUM RGB-D: cvtColor as GrabImageRGBD)
//    depth_<k>.raw                   int32 w, int32 h, w*h float32: the depth after GrabImageRGBD's convertTo
//    scene.txt                       parameters, and values made by C++ code of OTHER units (poses from
//                                    PoseOptimization and their outliers, stereo / fisheye 3D points,
//                                    triangulated points, isInFrustum track data); main.swift uses them as given
//    cpp_log.txt                     every result of the unit under test (counts, match vectors by map point /
//                                    keyframe id, index pairs, map states after Fuse, MLPnP and Sim3 RANSAC
//                                    states with float / double bits)
//  KeyFrames and MapPoints live in arenas at ascending addresses (pointer order of the C++ sets and maps
//  = id order of the port's RefSet / RefMap, PORTING.md section 4). Frames are constructed in zeroed
//  storage whose mb already holds bf / fx (the stereo constructor reads mb before it sets it; the port
//  passes mbf / fx). Floats are written as the 8 hex digits of their bits, doubles as 16.
//
//  Scenario (the same in main.swift):
//    B  F0: StereoInitialization (pose identity, KF0, a map point per stereo / depth measurement; for two
//       cameras one per left-right match, observed in both images)
//    C  F1: SearchByBoW(KF0, F1) x2 (TrackReferenceKeyFrame), PoseOptimization (C++ only), the last-frame
//       search SearchByProjection(F1, F0, th, bMono) under five poses (identity, optimised, moved
//       forward / backward beyond mb so that bForward / bBackward hold), the local-map search
//       SearchByProjection(F1, points, th, far) x5, relocalisation SearchByProjection(F1, KF0, set) x3,
//       MLPnPsolver on the BoW and on the local-map matches (iterate(5) until found or no more)
//    D  KF1: SearchForTriangulation x5 (bOnlyStereo, bCoarse, both directions), new points (triangulated
//       in C++), Fuse(KF, points, th, bRight) on both keyframes (bRight for two cameras), map states
//    E  F2 / KF2: SearchByProjection(F2, F1) (C++ PoseOptimization), SearchByBoW(KF, KF) x3,
//       SearchBySim3 x3, SearchByProjection(KF, Sim3) x3 and with keyframes, Sim3Solver (fixed scale and
//       not, with a keyframe vector, find()), Fuse(KF, Sim3) x2, map states
//
//  This program uses ORB-SLAM3 and is therefore under the GNU General Public License, version 3
//  or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez
//  Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  DBoW2: BSD licence, Copyright (c) 2015 Dorian Galvez-Lopez. OpenCV: Apache 2 licence.
//
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <cmath>
#include <string>
#include <vector>
#include <fstream>
#include <sstream>
#include <mutex>
#include <thread>
#include <list>
#include <set>
#include <map>
#include <algorithm>
#include <opencv2/opencv.hpp>
#include <opencv2/core/core.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/features2d/features2d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <Eigen/Geometry>
#include <sophus/se3.hpp>
#include <sophus/sim3.hpp>
#include <boost/serialization/access.hpp>
#include <boost/serialization/array.hpp>
#include <boost/serialization/assume_abstract.hpp>
#include <boost/serialization/base_object.hpp>
#include <boost/serialization/export.hpp>
#include <boost/serialization/map.hpp>
#include <boost/serialization/serialization.hpp>
#include <boost/serialization/vector.hpp>
#include <pangolin/pangolin.h>
#include "Thirdparty/DBoW2/DUtils/Random.h"
#include "ORBVocabulary.h"
#include "ORBextractor.h"
#include "GeometricTools.h"
// Read access to private members (MLPnPsolver / Sim3Solver RANSAC state; KeyFrame::mvuRight).
#define private public
#define protected public
#include "ImuTypes.h"
#include "CameraModels/GeometricCamera.h"
#include "CameraModels/Pinhole.h"
#include "CameraModels/KannalaBrandt8.h"
#include "Frame.h"
#include "KeyFrame.h"
#include "MapPoint.h"
#include "Map.h"
#include "Settings.h"
#include "System.h"
#include "Optimizer.h"
#include "ORBmatcher.h"
#include "MLPnPsolver.h"
#include "Sim3Solver.h"
#undef private
#undef protected

using namespace std;
using namespace ORB_SLAM3;

static FILE* gLog = nullptr;
static FILE* gScene = nullptr;
static string gDir;

static string hf(float f) { uint32_t u; memcpy(&u, &f, 4); char b[16]; snprintf(b, sizeof b, "%08x", u); return b; }
static string hd(double d) { uint64_t u; memcpy(&u, &d, 8); char b[24]; snprintf(b, sizeof b, "%016llx", (unsigned long long)u); return b; }
static long mpid(MapPoint* p) { return p ? (long)p->mnId : -1L; }
static long kfid(KeyFrame* p) { return p ? (long)p->mnId : -1L; }

// ---- log helpers (main.swift has the same, character for character) ----
static void logMPs(const string& tag, int n, const vector<MapPoint*>& v) {
    fprintf(gLog, "%s n=%d", tag.c_str(), n);
    for (MapPoint* p : v) fprintf(gLog, " %ld", mpid(p));
    fprintf(gLog, "\n");
}
static void logKFs(const string& tag, const vector<KeyFrame*>& v) {
    fprintf(gLog, "%s", tag.c_str());
    for (KeyFrame* p : v) fprintf(gLog, " %ld", kfid(p));
    fprintf(gLog, "\n");
}
static void logPairs(const string& tag, int n, const vector<pair<size_t, size_t>>& v) {
    fprintf(gLog, "%s n=%d", tag.c_str(), n);
    for (auto& p : v) fprintf(gLog, " %zu:%zu", p.first, p.second);
    fprintf(gLog, "\n");
}
static string descHex(const cv::Mat& d) {
    string s; char b[4];
    for (int i = 0; i < d.cols; i++) { snprintf(b, sizeof b, "%02x", d.at<uint8_t>(0, i)); s += b; }
    return s;
}
static string m4hex(const Eigen::Matrix4f& T) {
    string s;
    for (int r = 0; r < 4; r++) for (int c = 0; c < 4; c++) { s += (r || c) ? "," : ""; s += hf(T(r, c)); }
    return s;
}
// Full state: every keyframe's match vector, every map point's state (observations sorted by KF id,
// with the left and the right index).
static void logState(const string& tag, const vector<KeyFrame*>& kfs, const vector<MapPoint*>& mps) {
    for (KeyFrame* kf : kfs) logMPs(tag + " KF" + to_string(kf->mnId), 0, kf->GetMapPointMatches());
    for (MapPoint* mp : mps) {
        map<KeyFrame*, tuple<int, int>> obs = mp->GetObservations();
        vector<tuple<long, int, int>> o;
        for (auto& e : obs) o.push_back(make_tuple((long)e.first->mnId, get<0>(e.second), get<1>(e.second)));
        sort(o.begin(), o.end());
        fprintf(gLog, "%s MP%lu bad=%d nobs=%d rep=%ld obs", tag.c_str(), mp->mnId, (int)mp->isBad(), mp->Observations(),
                mpid(mp->GetReplaced()));
        for (auto& e : o) fprintf(gLog, " %ld:%d/%d", get<0>(e), get<1>(e), get<2>(e));
        Eigen::Vector3f n = mp->GetNormal(), w = mp->GetWorldPos();
        fprintf(gLog, " d=%s n=%s,%s,%s min=%s max=%s w=%s,%s,%s\n", descHex(mp->GetDescriptor()).c_str(),
                hf(n(0)).c_str(), hf(n(1)).c_str(), hf(n(2)).c_str(), hf(mp->GetMinDistanceInvariance()).c_str(),
                hf(mp->GetMaxDistanceInvariance()).c_str(), hf(w(0)).c_str(), hf(w(1)).c_str(), hf(w(2)).c_str());
    }
}

// ---- scene helpers ----
static Sophus::SE3f canon(const Sophus::SE3f& T, const char* tag) {
    Eigen::Quaternionf q = T.unit_quaternion();
    Eigen::Vector3f t = T.translation();
    fprintf(gScene, "%s %s %s %s %s %s %s %s\n", tag, hf(q.x()).c_str(), hf(q.y()).c_str(), hf(q.z()).c_str(),
            hf(q.w()).c_str(), hf(t(0)).c_str(), hf(t(1)).c_str(), hf(t(2)).c_str());
    return Sophus::SE3f(Eigen::Quaternionf(q.w(), q.x(), q.y(), q.z()), t);
}
// Sim3 with scale s from a pose: quaternion * sqrt(s), translation * s (both in float), raw.
static Sophus::Sim3f sim3(const Sophus::SE3f& T, float s, const char* tag) {
    Eigen::Quaternionf q = T.unit_quaternion();
    float r = std::sqrt(s);
    Eigen::Quaternionf qs(q.w() * r, q.x() * r, q.y() * r, q.z() * r);
    Eigen::Vector3f t = T.translation() * s;
    fprintf(gScene, "%s %s %s %s %s %s %s %s\n", tag, hf(qs.x()).c_str(), hf(qs.y()).c_str(), hf(qs.z()).c_str(),
            hf(qs.w()).c_str(), hf(t(0)).c_str(), hf(t(1)).c_str(), hf(t(2)).c_str());
    return Sophus::Sim3f(qs, t);
}

template <class T> struct Arena {
    char* base = nullptr; size_t cap = 0, used = 0;
    explicit Arena(size_t n) : cap(n) {
        size_t stride = (sizeof(T) + 63) & ~size_t(63);
        base = static_cast<char*>(aligned_alloc(64, stride * n));
        memset(base, 0, stride * n);
    }
    void* next() {
        size_t stride = (sizeof(T) + 63) & ~size_t(63);
        if (used == cap) { fprintf(stderr, "oracle: arena full\n"); exit(5); }
        return base + stride * used++;
    }
};
static Arena<KeyFrame>* gKFArena = nullptr;
static Arena<MapPoint>* gMPArena = nullptr;
#define NEW_KF new (gKFArena->next()) KeyFrame
#define NEW_MP new (gMPArena->next()) MapPoint

// ---- data ----
static string W = getenv("ORBSLAM3_UPSTREAM_WORK") ? getenv("ORBSLAM3_UPSTREAM_WORK") : string(getenv("HOME")) + "/.orbslam3-upstream";
static string DS = W + "/datasets";
static string EX = W + "/upstream/ORB_SLAM3/Examples";
static vector<string> readLines(const string& p) {
    vector<string> v; ifstream f(p); string l;
    while (getline(f, l)) { if (!l.empty() && l.back() == '\r') l.pop_back(); if (!l.empty() && l[0] != '#') v.push_back(l); }
    return v;
}
static void writeImage8(const string& path, const cv::Mat& im) {
    FILE* f = fopen(path.c_str(), "wb");
    int32_t w = im.cols, h = im.rows; fwrite(&w, 4, 1, f); fwrite(&h, 4, 1, f);
    for (int r = 0; r < im.rows; r++) fwrite(im.ptr<uint8_t>(r), 1, im.cols, f);
    fclose(f);
}
static void writeImage32(const string& path, const cv::Mat& im) {
    FILE* f = fopen(path.c_str(), "wb");
    int32_t w = im.cols, h = im.rows; fwrite(&w, 4, 1, f); fwrite(&h, 4, 1, f);
    for (int r = 0; r < im.rows; r++) fwrite(im.ptr<float>(r), 4, im.cols, f);
    fclose(f);
}

static string gKind;
static Settings* gS = nullptr;
static GeometricCamera* gC1 = nullptr;
static GeometricCamera* gC2 = nullptr;
static cv::Mat gK, gD;
static float gBf = 0, gThDepth = 0, gDepthFactor = 1;
static Sophus::SE3f gTlr;
static ORBextractor *gEL = nullptr, *gER = nullptr;
static ORBVocabulary* gVoc = nullptr;
static vector<string> gNames;   // per frame index: the image names (or association line)
static string gBase;

// The images of frame k as the C++ System / Tracking hands them to the Frame constructor; written raw.
static void loadImages(int k, int idx, cv::Mat& L, cv::Mat& R, cv::Mat& D32) {
    if (gKind == "stereo") {
        cv::Mat imL = cv::imread(gBase + "cam0/data/" + gNames[idx] + ".png", cv::IMREAD_UNCHANGED);
        cv::Mat imR = cv::imread(gBase + "cam1/data/" + gNames[idx] + ".png", cv::IMREAD_UNCHANGED);
        if (imL.empty() || imR.empty()) { fprintf(stderr, "oracle: missing image %s\n", gNames[idx].c_str()); exit(4); }
        cv::remap(imL, L, gS->M1l(), gS->M2l(), cv::INTER_LINEAR);
        cv::remap(imR, R, gS->M1r(), gS->M2r(), cv::INTER_LINEAR);
    } else if (gKind == "fisheye") {
        L = cv::imread(gBase + "cam0/data/" + gNames[idx] + ".png", cv::IMREAD_GRAYSCALE);
        R = cv::imread(gBase + "cam1/data/" + gNames[idx] + ".png", cv::IMREAD_GRAYSCALE);
        if (L.empty() || R.empty()) { fprintf(stderr, "oracle: missing image %s\n", gNames[idx].c_str()); exit(4); }
        cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(3.0, cv::Size(8, 8));
        clahe->apply(L, L); clahe->apply(R, R);
    } else {
        istringstream ss(gNames[idx]); string t1, rgbF, t2, dF; ss >> t1 >> rgbF >> t2 >> dF;
        cv::Mat im = cv::imread(gBase + rgbF, cv::IMREAD_UNCHANGED);
        cv::Mat d = cv::imread(gBase + dF, cv::IMREAD_UNCHANGED);
        if (im.empty() || d.empty()) { fprintf(stderr, "oracle: missing image %s\n", gNames[idx].c_str()); exit(4); }
        L = im;
        if (L.channels() == 3) cv::cvtColor(L, L, gS->rgb() ? cv::COLOR_RGB2GRAY : cv::COLOR_BGR2GRAY);
        else if (L.channels() == 4) cv::cvtColor(L, L, gS->rgb() ? cv::COLOR_RGBA2GRAY : cv::COLOR_BGRA2GRAY);
        D32 = d;
        if ((fabs(gDepthFactor - 1.0f) > 1e-5) || D32.type() != CV_32F) D32.convertTo(D32, CV_32F, gDepthFactor);
        writeImage32(gDir + "/depth_" + to_string(k) + ".raw", D32);
    }
    writeImage8(gDir + "/img_" + to_string(k) + "_L.raw", L);
    if (!R.empty()) writeImage8(gDir + "/img_" + to_string(k) + "_R.raw", R);
}

static Frame* makeFrame(int k, int idx, double t, Frame* prev) {
    cv::Mat L, R, D32;
    loadImages(k, idx, L, R, D32);
    size_t sz = (sizeof(Frame) + 63) & ~size_t(63);
    void* mem = aligned_alloc(64, sz);
    memset(mem, 0, sz);
    // (5 Dec 2026) 0 instead while Frame::mbInitialComputations is true, i.e. for the first Frame of the process: what the
    // C++ reads there in practice (zero-filled memory) and what the port passes (Frame.swift); bf / fx after that.
    const float mbPre = Frame::mbInitialComputations ? 0.f : gBf / gK.at<float>(0, 0);
    memcpy(static_cast<char*>(mem) + offsetof(Frame, mb), &mbPre, sizeof mbPre);
    IMU::Calib calib;
    Frame* F;
    if (gKind == "stereo") F = new (mem) Frame(L, R, t, gEL, gER, gVoc, gK, gD, gBf, gThDepth, gC1, prev, calib);
    else if (gKind == "fisheye") F = new (mem) Frame(L, R, t, gEL, gER, gVoc, gK, gD, gBf, gThDepth, gC1, gC2, gTlr, prev, calib);
    else F = new (mem) Frame(L, D32, t, gEL, gVoc, gK, gD, gBf, gThDepth, gC1, prev, calib);
    int nDepth = 0, nStereo = 0;
    for (float d : F->mvDepth) nDepth += d > 0;
    for (int v : F->mvLeftToRightMatch) nStereo += v >= 0;
    fprintf(gLog, "FRAME%d N=%d Nleft=%d Nright=%d depth=%d stereo=%d mb=%s\n", k, F->N, F->Nleft, F->Nright, nDepth, nStereo,
            hf(F->mb).c_str());
    return F;
}

// Remove PoseOptimization outliers as Tracking does; the indices go to the scene.
static void dropOutliers(Frame& F, const char* tag) {
    fprintf(gScene, "%s", tag);
    for (int i = 0; i < F.N; i++) {
        if (F.mvpMapPoints[i] && F.mvbOutlier[i]) { F.mvpMapPoints[i] = nullptr; fprintf(gScene, " %d", i); }
        F.mvbOutlier[i] = false;
    }
    fprintf(gScene, "\n");
}

// Tracking::SearchLocalPoints (visibility part) on all map points; the track data go to the scene.
static void markLocal(Frame& F, const vector<MapPoint*>& allMPs, const char* tag) {
    for (MapPoint* pMP : F.mvpMapPoints) {
        if (pMP && !pMP->isBad()) { pMP->mnLastFrameSeen = F.mnId; pMP->mbTrackInView = false; pMP->mbTrackInViewR = false; }
    }
    for (MapPoint* pMP : allMPs) {
        if (pMP->mnLastFrameSeen == F.mnId) continue;
        if (pMP->isBad()) continue;
        F.isInFrustum(pMP, 0.5);
    }
    for (MapPoint* p : allMPs) {
        fprintf(gScene, "%s %lu %d %d %s %s %s %s %s %s %d %d %s %s\n", tag, p->mnId, (int)p->mbTrackInView, (int)p->mbTrackInViewR,
                hf(p->mTrackProjX).c_str(), hf(p->mTrackProjY).c_str(), hf(p->mTrackProjXR).c_str(), hf(p->mTrackProjYR).c_str(),
                hf(p->mTrackDepth).c_str(), hf(p->mTrackDepthR).c_str(), p->mnTrackScaleLevel, p->mnTrackScaleLevelR,
                hf(p->mTrackViewCos).c_str(), hf(p->mTrackViewCosR).c_str());
    }
}

// LocalMapping::ProcessNewKeyFrame (map point part).
static void processNewKF(KeyFrame* pKF) {
    const vector<MapPoint*> v = pKF->GetMapPointMatches();
    for (size_t i = 0; i < v.size(); i++) {
        MapPoint* pMP = v[i];
        if (pMP && !pMP->isBad() && !pMP->IsInKeyFrame(pKF)) {
            pMP->AddObservation(pKF, i);
            pMP->UpdateNormalAndDepth();
            pMP->ComputeDistinctiveDescriptors();
        }
    }
}

// The right-image reads of Fuse(pKF, points, th, bRight = true): ORBmatcher.cc reads pKF->mvuRight[idx]
// with the right image's own index, and mvuRight has Nleft entries in a two-camera keyframe, so an index
// >= Nleft reads past the vector. To make that read deterministic, the vector's storage is extended
// with -1 (its size stays Nleft): the read then gives "no stereo measurement", which is what the port
// implements (ORBmatcher.swift: idx < mvuRight.count && mvuRight[idx] >= 0). Counted in the log.
static void pinRightReads(KeyFrame* pKF) {
    if (pKF->NLeft == -1) return;
    vector<float>& v = const_cast<vector<float>&>(pKF->mvuRight);
    size_t n = v.size();
    v.reserve(pKF->N + 16);
    v.resize(pKF->N + 16, -1.0f);
    v.resize(n);
}
// SearchByProjection(CurrentFrame, pKF, sAlreadyFound, th, ORBdist) (relocalisation) reads
// pKF->mvKeysUn[i].angle for every map point index i of the keyframe, past the end (NLeft entries) for
// a right-image index of two cameras. Pinned to the right keypoint the index names, by placing
// mvKeysRight behind mvKeysUn in the vector's storage (the size stays NLeft); ORBmatcher.swift reads
// mvKeysRight[i - NLeft] there.
static int pinKeysUnReads(KeyFrame* pKF) {
    if (pKF->NLeft == -1) return 0;
    vector<cv::KeyPoint>& v = const_cast<vector<cv::KeyPoint>&>(pKF->mvKeysUn);
    size_t n = v.size();
    v.reserve(n + pKF->mvKeysRight.size() + 16);
    v.insert(v.end(), pKF->mvKeysRight.begin(), pKF->mvKeysRight.end());
    v.resize(n);
    int c = 0;
    vector<MapPoint*> vp = pKF->GetMapPointMatches();
    for (size_t i = n; i < vp.size(); i++) if (vp[i]) c++;
    return c;
}
static int overReads(KeyFrame* pKF) {
    if (pKF->NLeft == -1) return 0;
    int c = 0;
    for (int i = (int)pKF->mvuRight.size(); i < pKF->NRight; i++) c++;
    return c;
}

// ---- MLPnPsolver as Tracking::Relocalization runs it ----
static void runMLPnP(const string& tag, Frame& F, const vector<MapPoint*>& matches, int seed, double prob, int minInl,
                     int maxIts, int minSet, float eps, float th2) {
    DUtils::Random::SeedRand(seed);
    // ~MLPnPsolver is declared but not defined in ORB-SLAM3 (Tracking never deletes it either)
    MLPnPsolver* s = new MLPnPsolver(F, matches);
    s->SetRansacParameters(prob, minInl, maxIts, minSet, eps, th2);
    if (getenv("MG_DEBUG_MLPNP")) {
        // step-by-step replay of iterate's loop body (debugging aid), on a copy of the solver
        DUtils::Random::SeedRand(seed);
        MLPnPsolver* d = new MLPnPsolver(F, matches);
        d->SetRansacParameters(prob, minInl, maxIts, minSet, eps, th2);
        FILE* dbg = fopen((gDir + "/dbg_" + tag + "_cpp.txt").c_str(), "w");
        for (int it = 0; it < 12; it++) {
            vector<size_t> av = d->mvAllIndices;
            MLPnPsolver::bearingVectors_t bv(d->mRansacMinSet); MLPnPsolver::points_t p3(d->mRansacMinSet); vector<int> ind(d->mRansacMinSet);
            fprintf(dbg, "it%d sample", it);
            for (short i = 0; i < d->mRansacMinSet; ++i) {
                int randi = DUtils::Random::RandomInt(0, av.size() - 1);
                int idx = av[randi];
                bv[i] = d->mvBearingVecs[idx]; p3[i] = d->mvP3Dw[idx]; ind[i] = i;
                fprintf(dbg, " %d", idx);
                av[randi] = av.back(); av.pop_back();
            }
            for (int i = 0; i < d->mRansacMinSet; i++) fprintf(dbg, " p=%s,%s,%s", hd(p3[i](0)).c_str(), hd(p3[i](1)).c_str(), hd(p3[i](2)).c_str());
            MLPnPsolver::cov3_mats_t covs(1); MLPnPsolver::transformation_t result;
            d->computePose(bv, p3, covs, ind, result);
            for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) d->mRi[r][c] = result(r, c);
            for (int r = 0; r < 3; r++) d->mti[r] = result(r, 3);
            d->CheckInliers();
            fprintf(dbg, " inl=%d res", d->mnInliersi);
            for (int r = 0; r < 3; r++) for (int c = 0; c < 4; c++) fprintf(dbg, " %s", hd(result(r, c)).c_str());
            fprintf(dbg, "\n");
        }
        fclose(dbg);
        DUtils::Random::SeedRand(seed);
    }
    fprintf(gLog, "%s ctor N=%d minInl=%d maxIts=%d eps=%s idx", tag.c_str(), s->N, s->mRansacMinInliers, s->mRansacMaxIts,
            hf(s->mRansacEpsilon).c_str());
    for (size_t k : s->mvKeyPointIndices) fprintf(gLog, " %zu", k);
    fprintf(gLog, "\n%s bv", tag.c_str());
    for (auto& b : s->mvBearingVecs) fprintf(gLog, " %s,%s,%s", hd(b(0)).c_str(), hd(b(1)).c_str(), hd(b(2)).c_str());
    fprintf(gLog, "\n%s maxErr", tag.c_str());
    for (float e : s->mvMaxError) fprintf(gLog, " %s", hf(e).c_str());
    fprintf(gLog, "\n");
    for (int call = 0; call < 200; call++) {
        bool bNoMore = false; vector<bool> vbInliers; int nInliers = 0; Eigen::Matrix4f Tout;
        bool r = s->iterate(5, bNoMore, vbInliers, nInliers, Tout);
        fprintf(gLog, "%s it%d r=%d nomore=%d n=%d its=%d best=%d T=%s inl", tag.c_str(), call, (int)r, (int)bNoMore, nInliers,
                s->mnIterations, s->mnBestInliers, m4hex(Tout).c_str());
        for (size_t i = 0; i < vbInliers.size(); i++) if (vbInliers[i]) fprintf(gLog, " %zu", i);
        fprintf(gLog, "\n");
        if (r || bNoMore) break;
    }
}

// ---- Sim3Solver as LoopClosing::DetectCommonRegionsFromBoW runs it ----
static void logSim3Ctor(const string& tag, Sim3Solver& s) {
    fprintf(gLog, "%s ctor N=%d its=%d", tag.c_str(), s.N, s.mRansacMaxIts);
    for (int i = 0; i < s.N; i++)
        fprintf(gLog, " %zu:%s,%s:%s,%s:%zu:%zu", s.mvnIndices1[i], hf(s.mvP1im1[i](0)).c_str(), hf(s.mvP1im1[i](1)).c_str(),
                hf(s.mvP2im2[i](0)).c_str(), hf(s.mvP2im2[i](1)).c_str(), s.mvnMaxError1[i], s.mvnMaxError2[i]);
    fprintf(gLog, "\n");
}
// Uninitialised values of Sim3Solver (C++ undefined behaviour, never used by ORB-SLAM3): mBestT12 /
// mBestRotation / mBestTranslation / mBestScale before the first RANSAC iteration, and the local
// bestSim3 that the bConverge overload of iterate returns when no iteration of the call reached
// mnBestInliers (Sim3Solver.swift: identity there). They are logged as "undef"; a returned bestSim3
// that is defined equals mBestT12 ("T=B").
static string sim3T(Sim3Solver& s, const Eigen::Matrix4f& T, bool bConverge) {
    if (bConverge || s.N < s.mRansacMinInliers) return m4hex(T);
    if (s.mnIterations > 0 && m4hex(T) == m4hex(s.GetEstimatedTransformation())) return "B";
    return "undef";
}
static void logSim3Final(const string& tag, Sim3Solver& s) {
    if (s.mnIterations == 0) { fprintf(gLog, "%s final undef\n", tag.c_str()); return; }
    Eigen::Matrix3f R = s.GetEstimatedRotation(); Eigen::Vector3f t = s.GetEstimatedTranslation();
    fprintf(gLog, "%s final R=", tag.c_str());
    for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) fprintf(gLog, "%s%s", (r || c) ? "," : "", hf(R(r, c)).c_str());
    fprintf(gLog, " t=%s,%s,%s s=%s\n", hf(t(0)).c_str(), hf(t(1)).c_str(), hf(t(2)).c_str(), hf(s.GetEstimatedScale()).c_str());
}
static void runSim3(const string& tag, KeyFrame* pKF1, KeyFrame* pKF2, const vector<MapPoint*>& matches, bool bFixScale,
                    const vector<KeyFrame*>& vKFs, int seed, int minInliers, int nIt) {
    DUtils::Random::SeedRand(seed);
    Sim3Solver s(pKF1, pKF2, matches, bFixScale, vKFs);
    s.SetRansacParameters(0.99, minInliers, 300);
    logSim3Ctor(tag, s);
    bool bNoMore = false, bConverge = false;
    for (int call = 0; call < 200 && !bConverge && !bNoMore; call++) {
        vector<bool> vbInliers; int nInliers = 0;
        Eigen::Matrix4f T = s.iterate(nIt, bNoMore, vbInliers, nInliers, bConverge);
        fprintf(gLog, "%s it%d nomore=%d conv=%d n=%d its=%d best=%d T=%s B=%s inl", tag.c_str(), call, (int)bNoMore, (int)bConverge,
                nInliers, s.mnIterations, s.mnBestInliers, sim3T(s, T, bConverge).c_str(),
                s.mnIterations > 0 ? m4hex(s.GetEstimatedTransformation()).c_str() : "undef");
        for (size_t i = 0; i < vbInliers.size(); i++) if (vbInliers[i]) fprintf(gLog, " %zu", i);
        fprintf(gLog, "\n");
    }
    logSim3Final(tag, s);
}

int main(int argc, char** argv) {
    if (argc != 8) { fprintf(stderr, "usage: mg_oracle <voc.bin> <workdir> stereo|rgbd|fisheye <seq> <i0> <g> <Stereo_TUM-VI.yaml>\n"); return 1; }
    string vocPath = argv[1]; gDir = argv[2]; gKind = argv[3]; string seq = argv[4];
    int i0 = atoi(argv[5]), g = atoi(argv[6]); string tumvi = argv[7];
    // The generator seeds itself with 1 at its first draw (linux_rand.h, as glibc's rand()), which
    // would undo a SeedRand that comes before it: draw once, as main.swift does at its start.
    DUtils::Random::RandomInt(0, 1);
    gLog = fopen((gDir + "/cpp_log.txt").c_str(), "w");
    gScene = fopen((gDir + "/scene.txt").c_str(), "w");
    if (!gLog || !gScene) { fprintf(stderr, "oracle: cannot write into %s\n", gDir.c_str()); return 2; }

    // Settings and the parameters as Tracking::newParameterLoader takes them
    if (gKind == "stereo") {
        gS = new Settings(EX + "/Stereo/EuRoC.yaml", System::STEREO);
        gNames = readLines(EX + "/Stereo/EuRoC_TimeStamps/" + string(seq == "MH_01_easy" ? "MH01.txt" : "V101.txt"));
        gBase = DS + "/euroc/" + seq + "/mav0/";
    } else if (gKind == "fisheye") {
        gS = new Settings(tumvi, System::STEREO);
        gNames = readLines(EX + "/Stereo/TUM_TimeStamps/dataset-room1_512.txt");
        gBase = DS + "/tum-vi/" + seq + "/mav0/";
    } else if (gKind == "rgbd") {
        bool fr1 = seq == "rgbd_dataset_freiburg1_desk";
        gS = new Settings(EX + "/RGB-D/" + string(fr1 ? "TUM1.yaml" : "TUM3.yaml"), System::RGBD);
        gNames = readLines(EX + "/RGB-D/associations/" + string(fr1 ? "fr1_desk.txt" : "fr3_office.txt"));
        gBase = DS + "/tum-rgbd/" + seq + "/";
        gDepthFactor = gS->depthMapFactor();
        if (fabs(gDepthFactor) < 1e-5) gDepthFactor = 1; else gDepthFactor = 1.0f / gDepthFactor;
    } else { fprintf(stderr, "oracle: unknown kind %s\n", gKind.c_str()); return 1; }
    if (i0 + 2 * g >= (int)gNames.size()) { fprintf(stderr, "oracle: frames out of range\n"); return 1; }
    gC1 = gS->camera1();
    gC2 = gKind == "fisheye" ? gS->camera2() : nullptr;
    gD = gS->needToUndistort() ? gS->camera1DistortionCoef() : cv::Mat::zeros(4, 1, CV_32F);
    gK = cv::Mat::eye(3, 3, CV_32F);
    gK.at<float>(0, 0) = gC1->getParameter(0); gK.at<float>(1, 1) = gC1->getParameter(1);
    gK.at<float>(0, 2) = gC1->getParameter(2); gK.at<float>(1, 2) = gC1->getParameter(3);
    gBf = gS->bf(); gThDepth = gS->b() * gS->thDepth();
    fprintf(gScene, "PARAMS %s %d %s %d %d %d %s %s %s\n", gKind.c_str(), gS->nFeatures(), hf(gS->scaleFactor()).c_str(), gS->nLevels(),
            (int)gS->initThFAST(), (int)gS->minThFAST(), hf(gBf).c_str(), hf(gThDepth).c_str(), hf(gDepthFactor).c_str());
    fprintf(gScene, "K %s %s %s %s\n", hf(gK.at<float>(0, 0)).c_str(), hf(gK.at<float>(1, 1)).c_str(), hf(gK.at<float>(0, 2)).c_str(),
            hf(gK.at<float>(1, 2)).c_str());
    fprintf(gScene, "DIST");
    for (int i = 0; i < gD.rows * gD.cols; i++) fprintf(gScene, " %s", hf(gD.at<float>(i)).c_str());
    fprintf(gScene, "\n");
    fprintf(gScene, "CAM1"); for (size_t i = 0; i < gC1->size(); i++) fprintf(gScene, " %s", hf(gC1->getParameter(i)).c_str());
    fprintf(gScene, "\n");
    if (gC2) {
        fprintf(gScene, "CAM2"); for (size_t i = 0; i < gC2->size(); i++) fprintf(gScene, " %s", hf(gC2->getParameter(i)).c_str());
        fprintf(gScene, "\n");
        auto& l1 = static_cast<KannalaBrandt8*>(gC1)->mvLappingArea; auto& l2 = static_cast<KannalaBrandt8*>(gC2)->mvLappingArea;
        fprintf(gScene, "LAP %d %d %d %d\n", l1[0], l1[1], l2[0], l2[1]);
        gTlr = canon(gS->Tlr(), "TLR");
    }
    // as Tracking::newParameterLoader: the float thresholds of Settings converted to the int parameters
    gEL = new ORBextractor(gS->nFeatures(), gS->scaleFactor(), gS->nLevels(), (int)gS->initThFAST(), (int)gS->minThFAST());
    gER = new ORBextractor(gS->nFeatures(), gS->scaleFactor(), gS->nLevels(), (int)gS->initThFAST(), (int)gS->minThFAST());

    gKFArena = new Arena<KeyFrame>(8);
    gMPArena = new Arena<MapPoint>(40000);
    gVoc = new ORBVocabulary();
    if (!gVoc->loadFromBinaryFile(vocPath)) { fprintf(stderr, "oracle: cannot load %s\n", vocPath.c_str()); return 2; }
    const bool two = gKind == "fisheye";
    Frame::mbInitialComputations = true;

    // ---- B: F0, StereoInitialization ----
    Frame& F0 = *makeFrame(0, i0, 0.0, nullptr);
    F0.ComputeBoW();
    Sophus::SE3f Tc0w = canon(Sophus::SE3f(), "POSE0");
    F0.SetPose(Tc0w);
    Map* pMap = new Map();
    KeyFrame* KF0 = NEW_KF(F0, pMap, nullptr);
    KF0->ComputeBoW();
    pMap->AddKeyFrame(KF0);
    vector<KeyFrame*> allKFs = {KF0};
    vector<MapPoint*> allMPs;
    if (!two) {
        for (int i = 0; i < F0.N; i++) {
            if (F0.mvDepth[i] > 0) {
                Eigen::Vector3f x3D;
                F0.UnprojectStereo(i, x3D);
                fprintf(gScene, "MP0 %d -1 %s %s %s\n", i, hf(x3D(0)).c_str(), hf(x3D(1)).c_str(), hf(x3D(2)).c_str());
                MapPoint* pMP = NEW_MP(x3D, KF0, pMap);
                pMP->AddObservation(KF0, i);
                KF0->AddMapPoint(pMP, i);
                pMP->ComputeDistinctiveDescriptors();
                pMP->UpdateNormalAndDepth();
                pMap->AddMapPoint(pMP);
                F0.mvpMapPoints[i] = pMP;
                allMPs.push_back(pMP);
            }
        }
    } else {
        for (int i = 0; i < F0.Nleft; i++) {
            int r = F0.mvLeftToRightMatch[i];
            if (r != -1) {
                Eigen::Vector3f x3D = F0.mvStereo3Dpoints[i];
                fprintf(gScene, "MP0 %d %d %s %s %s\n", i, r, hf(x3D(0)).c_str(), hf(x3D(1)).c_str(), hf(x3D(2)).c_str());
                MapPoint* pMP = NEW_MP(x3D, KF0, pMap);
                pMP->AddObservation(KF0, i);
                pMP->AddObservation(KF0, r + F0.Nleft);
                KF0->AddMapPoint(pMP, i);
                KF0->AddMapPoint(pMP, r + F0.Nleft);
                pMP->ComputeDistinctiveDescriptors();
                pMP->UpdateNormalAndDepth();
                pMap->AddMapPoint(pMP);
                F0.mvpMapPoints[i] = pMP;
                F0.mvpMapPoints[r + F0.Nleft] = pMP;
                allMPs.push_back(pMP);
            }
        }
    }
    logState("B", allKFs, allMPs);

    // ---- C: F1 ----
    Frame& F1 = *makeFrame(1, i0 + g, 0.05 * g, &F0);
    F1.ComputeBoW();
    vector<MapPoint*> empty1(F1.N, static_cast<MapPoint*>(nullptr));
    vector<MapPoint*> vBoW;
    {
        ORBmatcher matcher(0.7, true);
        int n = matcher.SearchByBoW(KF0, F1, vBoW);
        logMPs("C2", n, vBoW);
        vector<MapPoint*> v2;
        ORBmatcher m2(0.75, false);
        n = m2.SearchByBoW(KF0, F1, v2);
        logMPs("C2b", n, v2);
    }
    // TrackReferenceKeyFrame: pose of the last frame, BoW matches, PoseOptimization (C++ only)
    F1.SetPose(Tc0w);
    F1.mvpMapPoints = vBoW;
    Optimizer::PoseOptimization(&F1);
    Sophus::SE3f Tc1w = canon(F1.GetPose(), "POSE1");
    F1.SetPose(Tc1w);
    dropOutliers(F1, "OUT1");
    vector<MapPoint*> F1bow = F1.mvpMapPoints;
    // last-frame search under five poses
    {
        const float mb = F1.mb;
        Sophus::SE3f Tf = canon(Sophus::SE3f(Eigen::Matrix3f::Identity(), Eigen::Vector3f(0, 0, -3.f * mb)) * Tc1w, "POSE1F");
        Sophus::SE3f Tb = canon(Sophus::SE3f(Eigen::Matrix3f::Identity(), Eigen::Vector3f(0, 0, 3.f * mb)) * Tc1w, "POSE1B");
        ORBmatcher matcher(0.9, true);
        ORBmatcher m2(0.9, false);
        struct Run { const char* tag; Sophus::SE3f T; float th; bool mono; ORBmatcher* m; };
        Run runs[] = {{"C1id", Tc0w, 7, false, &matcher}, {"C1a", Tc1w, 7, false, &matcher}, {"C1b", Tc1w, 15, false, &matcher},
                      {"C1m", Tc1w, 15, true, &matcher}, {"C1f", Tf, 7, false, &matcher}, {"C1g", Tb, 7, false, &matcher},
                      {"C1n", Tc1w, 15, false, &m2}};
        for (auto& r : runs) {
            F1.SetPose(r.T);
            F1.mvpMapPoints = empty1;
            int n = r.m->SearchByProjection(F1, F0, r.th, r.mono);
            Eigen::Vector3f twc = r.T.inverse().translation();
            Eigen::Vector3f tlc = F0.GetPose() * twc;
            fprintf(gLog, "%s fwd=%d bwd=%d\n", r.tag, (int)(tlc(2) > F1.mb && !r.mono), (int)(-tlc(2) > F1.mb && !r.mono));
            logMPs(r.tag, n, F1.mvpMapPoints);
        }
        F1.SetPose(Tc1w);
    }
    // local map search
    F1.mvpMapPoints = F1bow;
    markLocal(F1, allMPs, "TRK1");
    {
        float farTh = 0.f;
        {
            vector<float> d;
            for (MapPoint* p : allMPs) if (p->mbTrackInView) d.push_back(p->mTrackDepth);
            if (!d.empty()) { sort(d.begin(), d.end()); farTh = d[d.size() / 2]; }
        }
        fprintf(gScene, "FARTH %s\n", hf(farTh).c_str());
        ORBmatcher matcher(0.8, true);
        const int ths[3] = {1, 3, 10};
        for (int k = 0; k < 3; k++) {
            F1.mvpMapPoints = F1bow;
            int n = matcher.SearchByProjection(F1, allMPs, (float)ths[k], false, 50.0f);
            logMPs("C3th" + to_string(ths[k]), n, F1.mvpMapPoints);
        }
        F1.mvpMapPoints = F1bow;
        int n = matcher.SearchByProjection(F1, allMPs, 5.0f, true, farTh);
        logMPs("C3far", n, F1.mvpMapPoints);
        ORBmatcher m6(0.6, true);
        F1.mvpMapPoints = F1bow;
        n = m6.SearchByProjection(F1, allMPs, 3.0f, false, 50.0f);
        logMPs("C3r6", n, F1.mvpMapPoints);
        F1.mvpMapPoints = F1bow;
        n = matcher.SearchByProjection(F1, allMPs, 3.0f, false, 50.0f);
        logMPs("C3", n, F1.mvpMapPoints);
    }
    vector<MapPoint*> F1local = F1.mvpMapPoints;
    // relocalisation
    fprintf(gLog, "KEYSUN KF0=%d\n", pinKeysUnReads(KF0));
    {
        F1.mvpMapPoints = vBoW;
        set<MapPoint*> sFound;
        for (MapPoint* p : vBoW) if (p) sFound.insert(p);
        ORBmatcher matcher(0.9, true);
        int n = matcher.SearchByProjection(F1, KF0, sFound, 10, 100);
        logMPs("C4a", n, F1.mvpMapPoints);
        sFound.clear();
        for (MapPoint* p : F1.mvpMapPoints) if (p) sFound.insert(p);
        n = matcher.SearchByProjection(F1, KF0, sFound, 3, 64);
        logMPs("C4b", n, F1.mvpMapPoints);
        ORBmatcher m2(0.9, false);
        F1.mvpMapPoints = empty1;
        sFound.clear();
        n = m2.SearchByProjection(F1, KF0, sFound, 10, 50);
        logMPs("C4c", n, F1.mvpMapPoints);
    }
    // MLPnP (Tracking::Relocalization's parameters; and the geometry check's 0.99 variant)
    runMLPnP("M1", F1, vBoW, 11, 0.9, 10, 300, 6, 0.5f, 5.991f);
    runMLPnP("M2", F1, F1local, 12, 0.99, 10, 300, 6, 0.5f, 5.991f);
    runMLPnP("M3", F1, F1local, 13, 0.9, 50, 300, 6, 0.5f, 5.991f);
    F1.mvpMapPoints = F1local;

    // ---- D: KF1, SearchForTriangulation, new points, Fuse ----
    KeyFrame* KF1 = NEW_KF(F1, pMap, nullptr);
    KF1->ComputeBoW();
    pMap->AddKeyFrame(KF1); allKFs.push_back(KF1);
    processNewKF(KF1);
    logState("D0", allKFs, allMPs);
    vector<pair<size_t, size_t>> pA;
    {
        ORBmatcher matcher(0.6, false);
        int n = matcher.SearchForTriangulation(KF1, KF0, pA, false, false); logPairs("D1a", n, pA);
        vector<pair<size_t, size_t>> p;
        n = matcher.SearchForTriangulation(KF1, KF0, p, true, false); logPairs("D1b", n, p);
        n = matcher.SearchForTriangulation(KF1, KF0, p, false, true); logPairs("D1c", n, p);
        ORBmatcher m2(0.9, true);
        n = m2.SearchForTriangulation(KF0, KF1, p, false, false); logPairs("D1d", n, p);
        n = m2.SearchForTriangulation(KF0, KF1, p, true, true); logPairs("D1e", n, p);
    }
    // new map points from D1a: triangulated in C++ (each side's camera and pose), positive depth
    {
        auto ray = [&](KeyFrame* pKF, size_t i, Eigen::Vector3f& xn, Eigen::Matrix<float, 3, 4>& T, Sophus::SE3f& Tcw) {
            if (pKF->NLeft != -1 && (int)i >= pKF->NLeft) {
                xn = pKF->mpCamera2->unprojectEig(pKF->mvKeysRight[i - pKF->NLeft].pt);
                Tcw = pKF->GetRightPose();
            } else {
                const cv::KeyPoint& kp = pKF->NLeft == -1 ? pKF->mvKeysUn[i] : pKF->mvKeys[i];
                xn = pKF->mpCamera->unprojectEig(kp.pt);
                Tcw = pKF->GetPose();
            }
            T = Tcw.matrix3x4();
        };
        for (auto& pr : pA) {
            size_t i1 = pr.first, i0b = pr.second;
            if (KF1->GetMapPoint(i1) || KF0->GetMapPoint(i0b)) continue;
            Eigen::Vector3f xn1, xn0, x3D; Eigen::Matrix<float, 3, 4> T1, T0; Sophus::SE3f S1, S0;
            ray(KF1, i1, xn1, T1, S1); ray(KF0, i0b, xn0, T0, S0);
            if (!GeometricTools::Triangulate(xn1, xn0, T1, T0, x3D)) continue;
            if ((S1 * x3D)(2) <= 0 || (S0 * x3D)(2) <= 0) continue;
            fprintf(gScene, "NMP %zu %lu %zu %s %s %s\n", i1, KF0->mnId, i0b, hf(x3D(0)).c_str(), hf(x3D(1)).c_str(), hf(x3D(2)).c_str());
            MapPoint* pMP = NEW_MP(x3D, KF1, pMap);
            pMP->AddObservation(KF1, i1); pMP->AddObservation(KF0, i0b);
            KF1->AddMapPoint(pMP, i1); KF0->AddMapPoint(pMP, i0b);
            pMP->ComputeDistinctiveDescriptors(); pMP->UpdateNormalAndDepth();
            pMap->AddMapPoint(pMP); allMPs.push_back(pMP);
        }
    }
    logState("D2", allKFs, allMPs);
    pinRightReads(KF0); pinRightReads(KF1);
    fprintf(gLog, "OVERREAD KF0=%d KF1=%d\n", overReads(KF0), overReads(KF1));
    {
        // LocalMapping::SearchInNeighbors
        ORBmatcher matcher;
        vector<MapPoint*> v1 = KF1->GetMapPointMatches();
        int n = matcher.Fuse(KF0, v1);
        fprintf(gLog, "D3a n=%d\n", n); logState("D3a", allKFs, allMPs);
        if (two) {
            n = matcher.Fuse(KF0, v1, 3, true);
            fprintf(gLog, "D3aR n=%d\n", n); logState("D3aR", allKFs, allMPs);
        }
        vector<MapPoint*> cand;
        for (MapPoint* pMP : KF0->GetMapPointMatches()) {
            if (!pMP || pMP->isBad() || pMP->mnFuseCandidateForKF == KF1->mnId) continue;
            pMP->mnFuseCandidateForKF = KF1->mnId;
            cand.push_back(pMP);
        }
        logMPs("D3cand", (int)cand.size(), cand);
        n = matcher.Fuse(KF1, cand, 5.0);
        fprintf(gLog, "D3b n=%d\n", n); logState("D3b", allKFs, allMPs);
        if (two) {
            n = matcher.Fuse(KF1, cand, 3, true);
            fprintf(gLog, "D3bR n=%d\n", n); logState("D3bR", allKFs, allMPs);
        }
    }

    // ---- E: F2 / KF2 ----
    Frame& F2 = *makeFrame(2, i0 + 2 * g, 0.1 * g, &F1);
    F2.ComputeBoW();
    Sophus::SE3f Tc2wP = canon(Tc1w * Tc0w.inverse() * Tc1w, "POSE2P");
    F2.SetPose(Tc2wP);
    {
        for (int i = 0; i < F1.N; i++) {
            MapPoint* p = F1.mvpMapPoints[i];
            if (p && p->GetReplaced()) F1.mvpMapPoints[i] = p->GetReplaced();
        }
        ORBmatcher matcher(0.9, true);
        int n = matcher.SearchByProjection(F2, F1, two ? 15 : 7, false);
        logMPs("E0", n, F2.mvpMapPoints);
    }
    Optimizer::PoseOptimization(&F2);
    Sophus::SE3f Tc2w = canon(F2.GetPose(), "POSE2");
    F2.SetPose(Tc2w);
    dropOutliers(F2, "OUT2");
    KeyFrame* KF2 = NEW_KF(F2, pMap, nullptr);
    KF2->ComputeBoW();
    pMap->AddKeyFrame(KF2); allKFs.push_back(KF2);
    processNewKF(KF2);
    logState("E0", allKFs, allMPs);
    vector<MapPoint*> vE1a, vE1b;
    {
        ORBmatcher matcher(0.75, true);
        int n = matcher.SearchByBoW(KF2, KF0, vE1a); logMPs("E1a", n, vE1a);
        n = matcher.SearchByBoW(KF2, KF1, vE1b); logMPs("E1b", n, vE1b);
        vector<MapPoint*> v;
        ORBmatcher m2(0.9, false);
        n = m2.SearchByBoW(KF0, KF2, v); logMPs("E1c", n, v);
    }
    {
        Sophus::SE3f T20 = KF2->GetPose() * KF0->GetPoseInverse();
        Sophus::Sim3f S20 = sim3(T20, 1.0f, "S20");
        Sophus::Sim3f S20s = sim3(T20, 1.3f, "S20s");
        ORBmatcher matcher(0.75, true);
        vector<MapPoint*> v = vE1a;
        int n = matcher.SearchBySim3(KF2, KF0, v, S20, 7.5f); logMPs("E2a", n, v);
        v = vE1a;
        n = matcher.SearchBySim3(KF2, KF0, v, S20s, 7.5f); logMPs("E2b", n, v);
        v.assign(KF2->GetMapPointMatches().size(), static_cast<MapPoint*>(nullptr));
        n = matcher.SearchBySim3(KF2, KF0, v, S20, 15.0f); logMPs("E2c", n, v);
    }
    {
        Sophus::Sim3f Scw2 = sim3(KF2->GetPose(), 1.0f, "SCW2");
        Sophus::Sim3f Scw2s = sim3(KF2->GetPose(), 0.7f, "SCW2s");
        ORBmatcher matcher(0.75, true);
        const size_t N2 = KF2->GetMapPointMatches().size();
        vector<MapPoint*> v = vE1a;
        int n = matcher.SearchByProjection(KF2, Scw2, allMPs, v, 10, 0.5f); logMPs("E3a", n, v);
        v.assign(N2, static_cast<MapPoint*>(nullptr));
        n = matcher.SearchByProjection(KF2, Scw2, allMPs, v, 5, 1.0f); logMPs("E3b", n, v);
        v.assign(N2, static_cast<MapPoint*>(nullptr));
        n = matcher.SearchByProjection(KF2, Scw2s, allMPs, v, 10, 1.0f); logMPs("E3c", n, v);
        vector<KeyFrame*> vKFs;
        for (MapPoint* p : allMPs) vKFs.push_back(p->GetReferenceKeyFrame());
        v = vE1a;
        vector<KeyFrame*> vK(N2, static_cast<KeyFrame*>(nullptr));
        n = matcher.SearchByProjection(KF2, Scw2, allMPs, vKFs, v, vK, 8, 0.9f);
        logMPs("E4", n, v); logKFs("E4kf", vK);
    }
    // Sim3Solver (LoopClosing::DetectCommonRegionsFromBoW: SetRansacParameters(0.99, 15, 300), iterate(20))
    {
        vector<KeyFrame*> none;
        runSim3("S1", KF2, KF0, vE1a, true, none, 21, 15, 20);
        runSim3("S2", KF2, KF0, vE1a, false, none, 22, 15, 20);
        runSim3("S3", KF2, KF1, vE1b, true, none, 23, 6, 5);
        vector<KeyFrame*> vk(vE1a.size(), KF1);
        runSim3("S4", KF2, KF0, vE1a, false, vk, 24, 10, 5);
        vector<MapPoint*> vrev;
        ORBmatcher m3(0.75, true);
        int n = m3.SearchByBoW(KF0, KF2, vrev); logMPs("S5bow", n, vrev);
        DUtils::Random::SeedRand(25);
        Sim3Solver s5(KF0, KF2, vrev, false);
        logSim3Ctor("S5", s5);
        vector<bool> vb; int nInl = 0;
        Eigen::Matrix4f T = s5.find(vb, nInl);
        fprintf(gLog, "S5 find n=%d its=%d T=%s inl", nInl, s5.mnIterations, m4hex(T).c_str());
        for (size_t i = 0; i < vb.size(); i++) if (vb[i]) fprintf(gLog, " %zu", i);
        fprintf(gLog, "\n");
        logSim3Final("S5", s5);
    }
    {
        ORBmatcher matcher(0.75, true);
        Sophus::Sim3f Scw1 = sim3(KF1->GetPose(), 1.0f, "SCW1");
        vector<MapPoint*> vRep(allMPs.size(), static_cast<MapPoint*>(nullptr));
        vector<MapPoint*> pts = allMPs;
        int n = matcher.Fuse(KF1, Scw1, pts, 4, vRep);
        logMPs("E5a", n, vRep); logState("E5a", allKFs, allMPs);
        Sophus::Sim3f Scw2 = sim3(KF2->GetPose(), 1.2f, "SCW2f");
        vRep.assign(allMPs.size(), static_cast<MapPoint*>(nullptr));
        n = matcher.Fuse(KF2, Scw2, pts, 4, vRep);
        logMPs("E5b", n, vRep); logState("E5b", allKFs, allMPs);
    }
    if (two) {
        pinRightReads(KF2);
        fprintf(gLog, "OVERREAD KF2=%d\n", overReads(KF2));
        ORBmatcher matcher;
        vector<MapPoint*> v0 = KF0->GetMapPointMatches();
        int n = matcher.Fuse(KF2, v0, 3, true);
        fprintf(gLog, "E6R n=%d\n", n); logState("E6R", allKFs, allMPs);
        n = matcher.Fuse(KF2, v0, 3, false);
        fprintf(gLog, "E6 n=%d\n", n); logState("E6", allKFs, allMPs);
    }
    fprintf(gLog, "END\n");
    fclose(gLog); fclose(gScene);
    {
        int kfInv = 0, mpInv = 0;
        for (size_t i = 1; i < allKFs.size(); i++) kfInv += allKFs[i] < allKFs[i - 1];
        for (size_t i = 1; i < allMPs.size(); i++) mpInv += allMPs[i] < allMPs[i - 1];
        printf("oracle done: %zu KFs, %zu MPs; pointer-order inversions: KF %d, MP %d\n", allKFs.size(), allMPs.size(), kfInv, mpInv);
    }
    return 0;
}
