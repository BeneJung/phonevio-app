//
//  oracle.cpp  (scripts/oss_check/orbmatcher)
//  phonevio: C++ oracle for the verification of OrbSlamSwift unit "orbmatcher" (ORBmatcher.swift).
//
//  It calls the ORIGINAL classes of the C++ ORB-SLAM3 build (~/.orbslam3-upstream/src/ORB_SLAM3, linked
//  from liborbslam3.a): Frame (monocular constructor, ComputeBoW, isInFrustum), KeyFrame, MapPoint,
//  Map, Pinhole, ORBextractor, ORBVocabulary (binary loader) and every public function of ORBmatcher.
//  It plays one deterministic scenario on real images of a recording and writes two text files into
//  the work folder; main.swift (the Swift check, which drives this program) replays the same scenario
//  with the Swift port and compares its own log with cpp_log.txt line by line.
//
//  Usage:  orbmatcher_oracle <ORBvoc.bin> <orbslam3.yaml> <workdir> init|seq|full
//    <workdir>/img_<k>.raw   int32 width, int32 height, width*height grey bytes (k = 0,1 for "init",
//                            k = 0..3 for "full", k = 0.. as many as exist for "seq"; written by
//                            main.swift from the PNGs)
//    <workdir>/scene.txt     what the Swift side cannot compute with the unit under test: the yaml
//                            parameters, and the results of C++ code of OTHER units (TwoViewReconstruction,
//                            Optimizer::PoseOptimization, GeometricTools::Triangulate, isInFrustum). Swift
//                            reads these values and uses them as given, so the matcher is isolated.
//    <workdir>/cpp_log.txt   every matcher result (counts, match vectors by map point / keyframe id,
//                            feature index pairs, updated points as float bits) and full map states
//                            after the Fuse calls (keyframe match vectors, map point observations,
//                            bad flags, replacements, descriptors, normals, distances).
//  KeyFrames and MapPoints are placement-constructed in arenas at ascending addresses, so that the C++
//  pointer order of its sets / maps equals the id order of the port's RefSet / RefMap (PORTING.md
//  section 4: the documented deviation is thereby removed from the comparison).
//  Float values are written as the 8 hex digits of their bit pattern. Poses and Sim3 are passed as the
//  raw quaternion (x y z w) and translation, from which both sides build the same object
//  (SE3f(Quaternionf, t) normalises on both sides; Sim3f(Quaternionf, t) keeps the quaternion).
//
//  Scenario "init": frames F0, F1 (ORBextractor with 5*nFeatures as Tracking's initialisation
//  extractor) -> SearchForInitialization with three settings.
//  Scenario "seq": Tracking::MonocularInitialization: F0 stays, F1, F2, ... are each matched against it
//  with SearchForInitialization(0.9, checkOri, window 100), the points updated from call to call.
//  Scenario "full": as "init", then
//    B  TwoViewReconstruction (C++ only) -> KF0, KF1 and the initial map (as CreateInitialMapMonocular)
//    C  F2 (nFeatures): SearchByProjection(Frame, LastFrame) mono/stereo-flag/2*th; PoseOptimization
//       (C++ only); SearchByBoW(KF, Frame) x2; local-map SearchByProjection(Frame, vector) with
//       th 1/3/10 and the far-points switch; relocalisation SearchByProjection(Frame, KF, set) x2
//    D  KF2 (as ProcessNewKeyFrame); SearchForTriangulation x5; new map points (triangulated in C++);
//       Fuse(KF, vector) x3 as SearchInNeighbors, with the map state after each call
//    E  F3 / KF3 tracked as in C; SearchByBoW(KF, KF) x3; SearchBySim3 x3; SearchByProjection(KF, Sim3)
//       x3; SearchByProjection(KF, Sim3, KFs) x1; Fuse(KF, Sim3) x2 with map states.
//
//  Build: see build.sh in this folder. Run through main.swift (orbmatcher_check), not by hand.
//
//  This program uses ORB-SLAM3 and is therefore under the GNU General Public License, version 3
//  or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez
//  Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  DBoW2: BSD licence, Copyright (c) 2015 Dorian Galvez-Lopez.
//
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <string>
#include <vector>
#include <set>
#include <algorithm>
#include <opencv2/core/core.hpp>
#include "ORBVocabulary.h"
#include "ORBextractor.h"
#include "ORBmatcher.h"
#include "Frame.h"
#include "KeyFrame.h"
#include "MapPoint.h"
#include "Map.h"
#include "Optimizer.h"
#include "GeometricTools.h"
#include "CameraModels/Pinhole.h"

using namespace std;
using namespace ORB_SLAM3;

static FILE* gLog = nullptr;
static FILE* gScene = nullptr;

static string hf(float f) { uint32_t u; memcpy(&u, &f, 4); char b[16]; snprintf(b, sizeof b, "%08x", u); return b; }
static long mpid(MapPoint* p) { return p ? (long)p->mnId : -1L; }
static long kfid(KeyFrame* p) { return p ? (long)p->mnId : -1L; }

static bool readAll(const string& p, vector<uint8_t>& out) {
    FILE* f = fopen(p.c_str(), "rb");
    if (!f) return false;
    fseek(f, 0, SEEK_END); long n = ftell(f); fseek(f, 0, SEEK_SET);
    out.resize(n);
    size_t r = fread(out.data(), 1, n, f); fclose(f);
    return (long)r == n;
}
static int32_t r32(const vector<uint8_t>& d, size_t o) { int32_t v; memcpy(&v, d.data() + o, 4); return v; }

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
static void logInts(const string& tag, int n, const vector<int>& v) {
    fprintf(gLog, "%s n=%d", tag.c_str(), n);
    for (int x : v) fprintf(gLog, " %d", x);
    fprintf(gLog, "\n");
}
static void logPairs(const string& tag, int n, const vector<pair<size_t, size_t>>& v) {
    fprintf(gLog, "%s n=%d", tag.c_str(), n);
    for (auto& p : v) fprintf(gLog, " %zu:%zu", p.first, p.second);
    fprintf(gLog, "\n");
}
static void logPts(const string& tag, const vector<cv::Point2f>& v) {
    fprintf(gLog, "%s", tag.c_str());
    for (auto& p : v) fprintf(gLog, " %s,%s", hf(p.x).c_str(), hf(p.y).c_str());
    fprintf(gLog, "\n");
}
static string descHex(const cv::Mat& d) {
    string s; char b[4];
    for (int i = 0; i < d.cols; i++) { snprintf(b, sizeof b, "%02x", d.at<uint8_t>(0, i)); s += b; }
    return s;
}
// Full state: every keyframe's match vector, every map point's state (observations sorted by KF id).
static void logState(const string& tag, const vector<KeyFrame*>& kfs, const vector<MapPoint*>& mps) {
    for (KeyFrame* kf : kfs) logMPs(tag + " KF" + to_string(kf->mnId), 0, kf->GetMapPointMatches());
    for (MapPoint* mp : mps) {
        map<KeyFrame*, tuple<int, int>> obs = mp->GetObservations();
        vector<pair<long, int>> o;
        for (auto& e : obs) o.push_back(make_pair((long)e.first->mnId, get<0>(e.second)));
        sort(o.begin(), o.end());
        fprintf(gLog, "%s MP%lu bad=%d nobs=%d rep=%ld obs", tag.c_str(), mp->mnId, (int)mp->isBad(), mp->Observations(),
                mpid(mp->GetReplaced()));
        for (auto& e : o) fprintf(gLog, " %ld:%d", e.first, e.second);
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

static ORBVocabulary* gVoc = nullptr;

// Arenas: KeyFrames and MapPoints are constructed (placement new) at ascending addresses, so that the
// C++ pointer order of std::set<KeyFrame*> / std::map<KeyFrame*,...> / std::set<MapPoint*> equals the id
// (creation) order, which is the order of the port's RefSet / RefMap (PORTING.md section 4). With
// plain new, macOS malloc sometimes hands out a lower address to a later keyframe; then
// MapPoint::UpdateNormalAndDepth sums the normals in another order and ComputeDistinctiveDescriptors
// picks another descriptor in a tie, i.e. the C++ result itself depends on the heap layout.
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

static cv::Mat loadImage(const string& dir, int k) {
    vector<uint8_t> raw;
    if (!readAll(dir + "/img_" + to_string(k) + ".raw", raw)) { fprintf(stderr, "oracle: missing image %d\n", k); exit(4); }
    int w = r32(raw, 0), h = r32(raw, 4);
    cv::Mat im(h, w, CV_8U);
    memcpy(im.data, raw.data() + 8, (size_t)w * h);
    return im;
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
    for (MapPoint* pMP : allMPs) {
        fprintf(gScene, "%s %lu %d %d %s %s %s %s %d %s\n", tag, pMP->mnId, (int)pMP->mbTrackInView, (int)pMP->mbTrackInViewR,
                hf(pMP->mTrackProjX).c_str(), hf(pMP->mTrackProjY).c_str(), hf(pMP->mTrackProjXR).c_str(),
                hf(pMP->mTrackDepth).c_str(), pMP->mnTrackScaleLevel, hf(pMP->mTrackViewCos).c_str());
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

int main(int argc, char** argv) {
    if (argc != 5) { fprintf(stderr, "usage: oracle <voc.bin> <yaml> <workdir> init|seq|full\n"); return 1; }
    string vocPath = argv[1], yaml = argv[2], dir = argv[3], mode = argv[4];
    gLog = fopen((dir + "/cpp_log.txt").c_str(), "w");
    gScene = fopen((dir + "/scene.txt").c_str(), "w");
    if (!gLog || !gScene) { fprintf(stderr, "oracle: cannot write into %s\n", dir.c_str()); return 2; }

    cv::FileStorage fs(yaml, cv::FileStorage::READ);
    if (!fs.isOpened()) { fprintf(stderr, "oracle: cannot read %s\n", yaml.c_str()); return 2; }
    float fx = (float)fs["Camera1.fx"].real(), fy = (float)fs["Camera1.fy"].real();
    float cx = (float)fs["Camera1.cx"].real(), cy = (float)fs["Camera1.cy"].real();
    int nFeatures = (int)fs["ORBextractor.nFeatures"];
    float scaleFactor = (float)fs["ORBextractor.scaleFactor"].real();
    int nLevels = (int)fs["ORBextractor.nLevels"];
    int iniTh = (int)fs["ORBextractor.iniThFAST"], minTh = (int)fs["ORBextractor.minThFAST"];
    fprintf(gScene, "PARAMS %s %s %s %s %d %s %d %d %d\n", hf(fx).c_str(), hf(fy).c_str(), hf(cx).c_str(), hf(cy).c_str(),
            nFeatures, hf(scaleFactor).c_str(), nLevels, iniTh, minTh);

    gKFArena = new Arena<KeyFrame>(16);
    gMPArena = new Arena<MapPoint>(40000);
    gVoc = new ORBVocabulary();
    if (!gVoc->loadFromBinaryFile(vocPath)) { fprintf(stderr, "oracle: cannot load %s\n", vocPath.c_str()); return 2; }

    vector<float> camParams = {fx, fy, cx, cy};
    GeometricCamera* pCam = new Pinhole(camParams);
    cv::Mat dist = cv::Mat::zeros(4, 1, CV_32F);
    ORBextractor* iniExt = new ORBextractor(5 * nFeatures, scaleFactor, nLevels, iniTh, minTh);
    ORBextractor* ext = new ORBextractor(nFeatures, scaleFactor, nLevels, iniTh, minTh);
    IMU::Calib calib;

    if (mode == "seq") {
        // Tracking::MonocularInitialization: the initial frame stays, every following frame is matched
        // with window 100 against the points updated by the previous call (mvbPrevMatched).
        cv::Mat im0 = loadImage(dir, 0);
        Frame* Fini = new Frame(im0, 0.0, iniExt, gVoc, pCam, dist, 0.f, 0.f, nullptr, calib);
        vector<cv::Point2f> prev(Fini->mvKeysUn.size());
        for (size_t i = 0; i < Fini->mvKeysUn.size(); i++) prev[i] = Fini->mvKeysUn[i].pt;
        ORBmatcher matcher(0.9, true);
        Frame* Fprev = Fini;
        for (int k = 1; ; k++) {
            FILE* t = fopen((dir + "/img_" + to_string(k) + ".raw").c_str(), "rb");
            if (!t) break;
            fclose(t);
            cv::Mat im = loadImage(dir, k);
            Frame* Fk = new Frame(im, 0.1 * k, iniExt, gVoc, pCam, dist, 0.f, 0.f, Fprev, calib);
            vector<int> m;
            int n = matcher.SearchForInitialization(*Fini, *Fk, prev, m, 100);
            fprintf(gLog, "SEQ%d N=%d\n", k, Fk->N);
            logInts("S" + to_string(k), n, m); logPts("S" + to_string(k) + "prev", prev);
            Fprev = Fk;
        }
        fclose(gLog); fclose(gScene); printf("oracle seq done\n"); return 0;
    }
    cv::Mat im0 = loadImage(dir, 0), im1 = loadImage(dir, 1);
    Frame F0(im0, 0.0, iniExt, gVoc, pCam, dist, 0.f, 0.f, nullptr, calib);
    Frame F1(im1, 0.1, iniExt, gVoc, pCam, dist, 0.f, 0.f, &F0, calib);
    fprintf(gLog, "FRAMES N0=%d N1=%d\n", F0.N, F1.N);

    // ---- A: SearchForInitialization ----
    vector<cv::Point2f> prev(F0.mvKeysUn.size());
    for (size_t i = 0; i < F0.mvKeysUn.size(); i++) prev[i] = F0.mvKeysUn[i].pt;
    vector<int> m12;
    int nA1;
    {
        ORBmatcher matcher(0.9, true);
        nA1 = matcher.SearchForInitialization(F0, F1, prev, m12, 100);
        logInts("A1", nA1, m12); logPts("A1prev", prev);
    }
    {
        vector<cv::Point2f> prev2 = prev; vector<int> m;
        ORBmatcher matcher(0.6, false);
        int n = matcher.SearchForInitialization(F0, F1, prev2, m, 10);
        logInts("A2", n, m); logPts("A2prev", prev2);
    }
    {
        vector<cv::Point2f> prev3(F1.mvKeysUn.size());
        for (size_t i = 0; i < F1.mvKeysUn.size(); i++) prev3[i] = F1.mvKeysUn[i].pt;
        vector<int> m;
        ORBmatcher matcher(0.9, true);
        int n = matcher.SearchForInitialization(F1, F0, prev3, m, 50);
        logInts("A3", n, m); logPts("A3prev", prev3);
    }
    if (mode != "full") { fclose(gLog); fclose(gScene); printf("oracle init done\n"); return 0; }

    // ---- B: initial map (TwoViewReconstruction in C++ only) ----
    Sophus::SE3f Tc1w_raw; vector<cv::Point3f> vP3D; vector<bool> vbTri;
    bool ok = nA1 >= 100 && pCam->ReconstructWithTwoViews(F0.mvKeysUn, F1.mvKeysUn, m12, Tc1w_raw, vP3D, vbTri);
    if (!ok) { fprintf(gScene, "B fail\n"); fprintf(gLog, "B fail\n"); fclose(gLog); fclose(gScene); printf("oracle B failed\n"); return 0; }
    fprintf(gScene, "B ok\n"); fprintf(gLog, "B ok\n");
    Sophus::SE3f Tc0w = canon(Sophus::SE3f(), "POSE0");
    Sophus::SE3f Tc1w = canon(Tc1w_raw, "POSE1");
    F0.SetPose(Tc0w); F1.SetPose(Tc1w);
    F0.ComputeBoW(); F1.ComputeBoW();
    Map* pMap = new Map();
    KeyFrame* KF0 = NEW_KF(F0, pMap, nullptr);
    KeyFrame* KF1 = NEW_KF(F1, pMap, nullptr);
    KF0->ComputeBoW(); KF1->ComputeBoW();
    pMap->AddKeyFrame(KF0); pMap->AddKeyFrame(KF1);
    vector<KeyFrame*> allKFs = {KF0, KF1};
    vector<MapPoint*> allMPs;
    for (size_t i = 0; i < m12.size(); i++) {
        if (m12[i] < 0 || !vbTri[i]) continue;
        Eigen::Vector3f w(vP3D[i].x, vP3D[i].y, vP3D[i].z);
        fprintf(gScene, "MP0 %zu %d %s %s %s\n", i, m12[i], hf(w(0)).c_str(), hf(w(1)).c_str(), hf(w(2)).c_str());
        MapPoint* pMP = NEW_MP(w, KF1, pMap);
        KF0->AddMapPoint(pMP, i); KF1->AddMapPoint(pMP, m12[i]);
        pMP->AddObservation(KF0, i); pMP->AddObservation(KF1, m12[i]);
        pMP->ComputeDistinctiveDescriptors(); pMP->UpdateNormalAndDepth();
        F1.mvpMapPoints[m12[i]] = pMP; F1.mvbOutlier[m12[i]] = false;
        pMap->AddMapPoint(pMP);
        allMPs.push_back(pMP);
    }
    logState("B", allKFs, allMPs);
    // Pointer order vs id order (the C++ sets/maps are pointer ordered, the port's are id ordered).
    {
        int kfInv = 0, mpInv = 0;
        for (size_t i = 1; i < allKFs.size(); i++) kfInv += allKFs[i] < allKFs[i - 1];
        for (size_t i = 1; i < allMPs.size(); i++) mpInv += allMPs[i] < allMPs[i - 1];
        printf("oracle B: %zu map points; pointer-order inversions: KF %d, MP %d\n", allMPs.size(), kfInv, mpInv);
    }

    // ---- C: frame F2 ----
    cv::Mat im2 = loadImage(dir, 2);
    Frame F2(im2, 0.2, ext, gVoc, pCam, dist, 0.f, 0.f, &F1, calib);
    F2.ComputeBoW();
    fprintf(gLog, "FRAME2 N=%d\n", F2.N);
    Sophus::SE3f Tc2wP = canon(Tc1w * Tc0w.inverse() * Tc1w, "POSE2P");
    F2.SetPose(Tc2wP);
    vector<MapPoint*> empty2(F2.N, static_cast<MapPoint*>(nullptr));
    {
        ORBmatcher matcher(0.9, true);
        F2.mvpMapPoints = empty2;
        int n = matcher.SearchByProjection(F2, F1, 15, false);
        logMPs("C1b", n, F2.mvpMapPoints);
        F2.mvpMapPoints = empty2;
        n = matcher.SearchByProjection(F2, F1, 30, true);
        logMPs("C1c", n, F2.mvpMapPoints);
        F2.mvpMapPoints = empty2;
        n = matcher.SearchByProjection(F2, F1, 15, true);
        logMPs("C1", n, F2.mvpMapPoints);
    }
    Optimizer::PoseOptimization(&F2);
    Sophus::SE3f Tc2w = canon(F2.GetPose(), "POSE2");
    F2.SetPose(Tc2w);
    dropOutliers(F2, "OUT2");
    vector<MapPoint*> F2base = F2.mvpMapPoints;
    vector<MapPoint*> vBoW;
    {
        ORBmatcher matcher(0.7, true);
        int n = matcher.SearchByBoW(KF1, F2, vBoW);
        logMPs("C2", n, vBoW);
        vector<MapPoint*> v2;
        ORBmatcher m2(0.75, false);
        n = m2.SearchByBoW(KF0, F2, v2);
        logMPs("C2b", n, v2);
    }
    // local map search
    markLocal(F2, allMPs, "TRK2");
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
            F2.mvpMapPoints = F2base;
            int n = matcher.SearchByProjection(F2, allMPs, (float)ths[k], false, 50.0f);
            logMPs("C3th" + to_string(ths[k]), n, F2.mvpMapPoints);
        }
        F2.mvpMapPoints = F2base;
        int n = matcher.SearchByProjection(F2, allMPs, 5.0f, true, farTh);
        logMPs("C3far", n, F2.mvpMapPoints);
        F2.mvpMapPoints = F2base;
        n = matcher.SearchByProjection(F2, allMPs, 1.0f, false, 50.0f);
        logMPs("C3", n, F2.mvpMapPoints);
    }
    vector<MapPoint*> F2local = F2.mvpMapPoints;
    // relocalisation
    {
        F2.mvpMapPoints = vBoW;
        set<MapPoint*> sFound;
        for (MapPoint* p : vBoW) if (p) sFound.insert(p);
        ORBmatcher matcher(0.9, true);
        int n = matcher.SearchByProjection(F2, KF0, sFound, 10, 100);
        logMPs("C4a", n, F2.mvpMapPoints);
        sFound.clear();
        for (MapPoint* p : F2.mvpMapPoints) if (p) sFound.insert(p);
        n = matcher.SearchByProjection(F2, KF1, sFound, 3, 64);
        logMPs("C4b", n, F2.mvpMapPoints);
        ORBmatcher m2(0.9, false);
        F2.mvpMapPoints = empty2;
        sFound.clear();
        n = m2.SearchByProjection(F2, KF1, sFound, 10, 50);
        logMPs("C4c", n, F2.mvpMapPoints);
    }
    F2.mvpMapPoints = F2local;

    // ---- D: KF2, SearchForTriangulation, new points, Fuse ----
    KeyFrame* KF2 = NEW_KF(F2, pMap, nullptr);
    KF2->ComputeBoW();
    pMap->AddKeyFrame(KF2); allKFs.push_back(KF2);
    processNewKF(KF2);
    logState("D0", allKFs, allMPs);
    vector<pair<size_t, size_t>> pA, pB;
    {
        ORBmatcher matcher(0.6, false);
        int n = matcher.SearchForTriangulation(KF2, KF1, pA, false, false); logPairs("D1a", n, pA);
        n = matcher.SearchForTriangulation(KF2, KF0, pB, false, false); logPairs("D1b", n, pB);
        vector<pair<size_t, size_t>> p;
        n = matcher.SearchForTriangulation(KF2, KF1, p, false, true); logPairs("D1c", n, p);
        ORBmatcher m2(0.9, true);
        n = m2.SearchForTriangulation(KF1, KF2, p, false, false); logPairs("D1d", n, p);
        n = m2.SearchForTriangulation(KF0, KF2, p, true, false); logPairs("D1e", n, p);
    }
    // new map points: triangulated in C++ (GeometricTools::Triangulate), positive depth in both views
    {
        Eigen::Matrix<float, 3, 4> T2 = KF2->GetPose().matrix3x4();
        auto addPairs = [&](KeyFrame* pKFo, const vector<pair<size_t, size_t>>& pairs) {
            Eigen::Matrix<float, 3, 4> To = pKFo->GetPose().matrix3x4();
            for (auto& pr : pairs) {
                size_t i2 = pr.first, io = pr.second;
                if (KF2->GetMapPoint(i2) || pKFo->GetMapPoint(io)) continue;
                Eigen::Vector3f xn2 = pCam->unprojectEig(KF2->mvKeysUn[i2].pt);
                Eigen::Vector3f xno = pCam->unprojectEig(pKFo->mvKeysUn[io].pt);
                Eigen::Vector3f x3D;
                if (!GeometricTools::Triangulate(xn2, xno, T2, To, x3D)) continue;
                if ((KF2->GetPose() * x3D)(2) <= 0 || (pKFo->GetPose() * x3D)(2) <= 0) continue;
                fprintf(gScene, "NMP %zu %lu %zu %s %s %s\n", i2, pKFo->mnId, io, hf(x3D(0)).c_str(), hf(x3D(1)).c_str(), hf(x3D(2)).c_str());
                MapPoint* pMP = NEW_MP(x3D, KF2, pMap);
                pMP->AddObservation(KF2, i2); pMP->AddObservation(pKFo, io);
                KF2->AddMapPoint(pMP, i2); pKFo->AddMapPoint(pMP, io);
                pMP->ComputeDistinctiveDescriptors(); pMP->UpdateNormalAndDepth();
                pMap->AddMapPoint(pMP); allMPs.push_back(pMP);
            }
        };
        addPairs(KF1, pA);
        addPairs(KF0, pB);
    }
    logState("D2", allKFs, allMPs);
    {
        ORBmatcher matcher;
        vector<MapPoint*> v2 = KF2->GetMapPointMatches();
        int n = matcher.Fuse(KF0, v2);
        fprintf(gLog, "D3a n=%d\n", n); logState("D3a", allKFs, allMPs);
        v2 = KF2->GetMapPointMatches();
        n = matcher.Fuse(KF1, v2, 3.0);
        fprintf(gLog, "D3b n=%d\n", n); logState("D3b", allKFs, allMPs);
        vector<MapPoint*> cand;
        for (KeyFrame* pKFi : {KF0, KF1}) {
            for (MapPoint* pMP : pKFi->GetMapPointMatches()) {
                if (!pMP || pMP->isBad() || pMP->mnFuseCandidateForKF == KF2->mnId) continue;
                pMP->mnFuseCandidateForKF = KF2->mnId;
                cand.push_back(pMP);
            }
        }
        logMPs("D3cand", (int)cand.size(), cand);
        n = matcher.Fuse(KF2, cand);
        fprintf(gLog, "D3c n=%d\n", n); logState("D3c", allKFs, allMPs);
    }

    // ---- E: F3 / KF3, loop-closing functions ----
    cv::Mat im3 = loadImage(dir, 3);
    Frame F3(im3, 0.3, ext, gVoc, pCam, dist, 0.f, 0.f, &F2, calib);
    F3.ComputeBoW();
    fprintf(gLog, "FRAME3 N=%d\n", F3.N);
    Sophus::SE3f Tc3wP = canon(Tc2w * Tc1w.inverse() * Tc2w, "POSE3P");
    F3.SetPose(Tc3wP);
    {
        // F2 as last frame: its points after D (bad ones replaced as Tracking::CheckReplacedInLastFrame)
        for (int i = 0; i < F2.N; i++) {
            MapPoint* p = F2.mvpMapPoints[i];
            if (p && p->GetReplaced()) F2.mvpMapPoints[i] = p->GetReplaced();
        }
        ORBmatcher matcher(0.9, true);
        int n = matcher.SearchByProjection(F3, F2, 15, true);
        logMPs("E0", n, F3.mvpMapPoints);
    }
    Optimizer::PoseOptimization(&F3);
    Sophus::SE3f Tc3w = canon(F3.GetPose(), "POSE3");
    F3.SetPose(Tc3w);
    dropOutliers(F3, "OUT3");
    KeyFrame* KF3 = NEW_KF(F3, pMap, nullptr);
    KF3->ComputeBoW();
    pMap->AddKeyFrame(KF3); allKFs.push_back(KF3);
    processNewKF(KF3);
    logState("E0", allKFs, allMPs);
    vector<MapPoint*> vE1a;
    {
        ORBmatcher matcher(0.75, true);
        int n = matcher.SearchByBoW(KF3, KF0, vE1a); logMPs("E1a", n, vE1a);
        vector<MapPoint*> v;
        n = matcher.SearchByBoW(KF3, KF1, v); logMPs("E1b", n, v);
        ORBmatcher m2(0.9, false);
        n = m2.SearchByBoW(KF0, KF3, v); logMPs("E1c", n, v);
    }
    {
        Sophus::SE3f T30 = KF3->GetPose() * KF0->GetPoseInverse();
        Sophus::Sim3f S30 = sim3(T30, 1.0f, "S30");
        Sophus::Sim3f S30s = sim3(T30, 1.3f, "S30s");
        ORBmatcher matcher(0.75, true);
        vector<MapPoint*> v = vE1a;
        int n = matcher.SearchBySim3(KF3, KF0, v, S30, 7.5f); logMPs("E2a", n, v);
        v = vE1a;
        n = matcher.SearchBySim3(KF3, KF0, v, S30s, 7.5f); logMPs("E2b", n, v);
        v.assign(KF3->GetMapPointMatches().size(), static_cast<MapPoint*>(nullptr));
        n = matcher.SearchBySim3(KF3, KF0, v, S30, 15.0f); logMPs("E2c", n, v);
    }
    {
        Sophus::Sim3f Scw3 = sim3(KF3->GetPose(), 1.0f, "SCW3");
        Sophus::Sim3f Scw3s = sim3(KF3->GetPose(), 0.7f, "SCW3s");
        ORBmatcher matcher(0.75, true);
        const size_t N3 = KF3->GetMapPointMatches().size();
        vector<MapPoint*> v = vE1a;
        int n = matcher.SearchByProjection(KF3, Scw3, allMPs, v, 10, 0.5f); logMPs("E3a", n, v);
        v.assign(N3, static_cast<MapPoint*>(nullptr));
        n = matcher.SearchByProjection(KF3, Scw3, allMPs, v, 5, 1.0f); logMPs("E3b", n, v);
        v.assign(N3, static_cast<MapPoint*>(nullptr));
        n = matcher.SearchByProjection(KF3, Scw3s, allMPs, v, 10, 1.0f); logMPs("E3c", n, v);
        vector<KeyFrame*> vKFs;
        for (MapPoint* p : allMPs) vKFs.push_back(p->GetReferenceKeyFrame());
        v = vE1a;
        vector<KeyFrame*> vK(N3, static_cast<KeyFrame*>(nullptr));
        n = matcher.SearchByProjection(KF3, Scw3, allMPs, vKFs, v, vK, 8, 0.9f);
        logMPs("E4", n, v); logKFs("E4kf", vK);
    }
    {
        ORBmatcher matcher(0.75, true);
        Sophus::Sim3f Scw1 = sim3(KF1->GetPose(), 1.0f, "SCW1");
        vector<MapPoint*> vRep(allMPs.size(), static_cast<MapPoint*>(nullptr));
        vector<MapPoint*> pts = allMPs;
        int n = matcher.Fuse(KF1, Scw1, pts, 4, vRep);
        logMPs("E5a", n, vRep); logState("E5a", allKFs, allMPs);
        Sophus::Sim3f Scw3 = sim3(KF3->GetPose(), 1.2f, "SCW3f");
        vRep.assign(allMPs.size(), static_cast<MapPoint*>(nullptr));
        n = matcher.Fuse(KF3, Scw3, pts, 4, vRep);
        logMPs("E5b", n, vRep); logState("E5b", allKFs, allMPs);
    }
    fprintf(gLog, "END\n");
    fclose(gLog); fclose(gScene);
    {
        int kfInv = 0, mpInv = 0;
        for (size_t i = 1; i < allKFs.size(); i++) kfInv += allKFs[i] < allKFs[i - 1];
        for (size_t i = 1; i < allMPs.size(); i++) mpInv += allMPs[i] < allMPs[i - 1];
        printf("oracle full done: %zu KFs, %zu MPs; pointer-order inversions: KF %d, MP %d\n", allKFs.size(), allMPs.size(), kfInv, mpInv);
    }
    return 0;
}
