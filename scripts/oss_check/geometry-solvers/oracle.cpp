//
//  oracle.cpp  (scripts/oss_check/geometry-solvers)
//  phonevio: C++ oracle for the verification of OrbSlamSwift unit "geometry-solvers"
//  (TwoViewReconstruction.swift, MLPnPsolver.swift, Sim3Solver.swift).
//
//  It calls the ORIGINAL classes of the C++ ORB-SLAM3 build (~/.orbslam3-upstream/src/ORB_SLAM3, linked
//  from liborbslam3.a): ORBextractor, Frame, KeyFrame, MapPoint, Map, Pinhole, ORBmatcher
//  (SearchForInitialization), TwoViewReconstruction, MLPnPsolver, Sim3Solver and DUtils::Random. The
//  private members and functions of the three solvers are reached with `#define private public`
//  (every other header is included before it), so their internal steps can be compared as well.
//  Everything the Swift side needs (keypoints, matches, camera, poses, map points, the C++ results)
//  is written to little-endian binary files that main.swift (gs_check) reads in the same order.
//
//    oracle <frames.txt> <outdir>   -> <outdir>/twoview.bin, mlpnp.bin, sim3.bin
//
//  twoview: for every frame of frames.txt and the frames 5, 10 and 20 later in its recording
//    (code/runs/<rec>/euroc/mav0/cam0/data, settings <rec>/orbslam3.yaml): two monocular Frames with
//    the initialisation extractor (5 x nFeatures, as Tracking), SearchForInitialization(F1, F2, ..., 100)
//    with ORBmatcher(0.9, true), then SeedRand(0) and TwoViewReconstruction(K).Reconstruct (what
//    Pinhole::ReconstructWithTwoViews runs). Written: K, keypoints, matches, the result (flag, T21, vP3D,
//    vbTriangulated), the RANSAC sets, FindHomography / FindFundamental (score, matrix, inliers), the
//    score and normalised hypothesis of every RANSAC iteration, Normalize, CheckHomography /
//    CheckFundamental of the best hypotheses, DecomposeE, CheckRT for the four (R, t), ReconstructF
//    and ReconstructH of the best hypotheses.
//  mlpnp: for every frame, three synthetic scenes (general, planar Z = 0, 50 % outliers): map points
//    at the back-projections of real keypoints (0.5 px noise) or random outliers, a few bad map points;
//    MLPnPsolver(F, matches), SetRansacParameters(0.99,10,300,6,0.5,5.991) and iterate(5) until it
//    returns true or bNoMore (as Tracking::Relocalization), after SeedRand(1000 + case). Also
//    computePose on fixed index sets (all, inliers, 10 random 6-sets).
//  sim3: pairs of real frames (KeyFrames with poses), map points of KF1 at back-projected keypoints,
//    their matches in KF2 related by a known Sim3 (with noise) plus outliers, a null, a bad and an
//    unobserved match; Sim3Solver with bFixScale true / false: SetRansacParameters(0.99, 15, 300) and
//    iterate(20, ..., bConverge) until bConverge or bNoMore (as LoopClosing::DetectCommonRegionsFromBoW),
//    find() on a second solver, and ComputeCentroid / ComputeSim3 / CheckInliers on fixed samples.
//
//  Build: build.sh in this folder. Run through run.sh, not by hand.
//
//  This program uses ORB-SLAM3 and is therefore under the GNU General Public License, version 3
//  or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez
//  Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  MLPnP: Copyright (C) 2016 Steffen Urban, BSD licence (as included in ORB-SLAM3).
//
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <string>
#include <vector>
#include <list>
#include <set>
#include <map>
#include <mutex>
#include <thread>
#include <fstream>
#include <algorithm>
#include <unordered_set>
#include <dirent.h>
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
#include <ImageIO/ImageIO.h>
#include <CoreGraphics/CoreGraphics.h>
#include "Thirdparty/g2o/g2o/types/types_six_dof_expmap.h"
#include "Thirdparty/g2o/g2o/types/types_seven_dof_expmap.h"
#include "Thirdparty/DBoW2/DBoW2/BowVector.h"
#include "Thirdparty/DBoW2/DBoW2/FeatureVector.h"
#include "Thirdparty/DBoW2/DUtils/Random.h"
#include "SerializationUtils.h"
#include "Converter.h"
#include "GeometricTools.h"
#include "ORBVocabulary.h"
#include "ORBextractor.h"

#define private public
#define protected public
#include "ImuTypes.h"
#include "CameraModels/GeometricCamera.h"
#include "CameraModels/Pinhole.h"
#include "Frame.h"
#include "KeyFrame.h"
#include "MapPoint.h"
#include "Map.h"
#include "TwoViewReconstruction.h"
#include "MLPnPsolver.h"
#include "Sim3Solver.h"
#include "ORBmatcher.h"
#undef private
#undef protected

using namespace std;
using namespace ORB_SLAM3;

// MARK: - binary output

static FILE* gOut = nullptr;
static void wi(int64_t v) { int32_t x = (int32_t)v; fwrite(&x, 4, 1, gOut); }
static void wf(float v) { fwrite(&v, 4, 1, gOut); }
static void wd(double v) { fwrite(&v, 8, 1, gOut); }
static void wb(bool v) { uint8_t x = v ? 1 : 0; fwrite(&x, 1, 1, gOut); }
static void wtag(const char* t) { int32_t n = (int32_t)strlen(t); fwrite(&n, 4, 1, gOut); fwrite(t, 1, n, gOut); }
static void wM3f(const Eigen::Matrix3f& M) { for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) wf(M(r, c)); }
static void wM4f(const Eigen::Matrix4f& M) { for (int r = 0; r < 4; r++) for (int c = 0; c < 4; c++) wf(M(r, c)); }
static void wV3f(const Eigen::Vector3f& v) { for (int i = 0; i < 3; i++) wf(v(i)); }
static void wBools(const vector<bool>& v) { wi(v.size()); for (bool b : v) wb(b); }
static void wSE3(const Sophus::SE3f& T) {
    // exact representation: unit quaternion (x, y, z, w) and translation
    const Eigen::Quaternionf& q = T.unit_quaternion();
    wf(q.x()); wf(q.y()); wf(q.z()); wf(q.w());
    wV3f(T.translation());
}
static void wKeys(const vector<cv::KeyPoint>& k) {
    wi(k.size());
    for (const auto& kp : k) { wf(kp.pt.x); wf(kp.pt.y); wf(kp.angle); wi(kp.octave); wf(kp.response); wf(kp.size); }
}
static void wFloats(const vector<float>& v) { wi(v.size()); for (float x : v) wf(x); }

// MARK: - seeded generator for the synthetic inputs (they are written to the file)

static uint64_t gRng = 0x9E3779B97F4A7C15ULL;
static double urand() {  // xorshift64*, [0, 1)
    gRng ^= gRng >> 12; gRng ^= gRng << 25; gRng ^= gRng >> 27;
    return (double)((gRng * 2685821657736338717ULL) >> 11) * (1.0 / 9007199254740992.0);
}
static double urange(double a, double b) { return a + (b - a) * urand(); }
static double gauss() { double u1 = urand(), u2 = urand(); if (u1 < 1e-300) u1 = 1e-300; return sqrt(-2 * log(u1)) * cos(2 * M_PI * u2); }
static int irand(int n) { return (int)(urand() * n) % n; }
static Eigen::Matrix3f randRot(double maxAngle) {
    Eigen::Vector3d ax(gauss(), gauss(), gauss()); ax.normalize();
    return Eigen::AngleAxisd(urange(-maxAngle, maxAngle), ax).toRotationMatrix().cast<float>();
}
static vector<int> shuffled(int n) {
    vector<int> v(n); for (int i = 0; i < n; i++) v[i] = i;
    for (int i = n - 1; i > 0; i--) { int j = irand(i + 1); swap(v[i], v[j]); }
    return v;
}

// MARK: - images, recordings, settings (real data)

static bool readGray(const string& path, cv::Mat& im) {
    CFURLRef url = CFURLCreateFromFileSystemRepresentation(NULL, (const UInt8*)path.c_str(), path.size(), false);
    CGImageSourceRef src = CGImageSourceCreateWithURL(url, NULL);
    CFRelease(url);
    if (!src) return false;
    CGImageRef img = CGImageSourceCreateImageAtIndex(src, 0, NULL);
    CFRelease(src);
    if (!img) return false;
    size_t w = CGImageGetWidth(img), h = CGImageGetHeight(img);
    im = cv::Mat((int)h, (int)w, CV_8U);
    CGColorSpaceRef gray = CGColorSpaceCreateDeviceGray();
    CGContextRef ctx = CGBitmapContextCreate(im.data, w, h, 8, im.step, gray, kCGImageAlphaNone);
    CGContextDrawImage(ctx, CGRectMake(0, 0, w, h), img);
    CGContextRelease(ctx);
    CGColorSpaceRelease(gray);
    CGImageRelease(img);
    return true;
}

static string dirOf(const string& p) { return p.substr(0, p.find_last_of('/')); }
static string baseOf(const string& p) { return p.substr(p.find_last_of('/') + 1); }

// the sorted (by timestamp) frame list of a cam0/data folder
static vector<string> listFrames(const string& dir) {
    vector<pair<unsigned long long, string>> v;
    DIR* d = opendir(dir.c_str());
    if (!d) return {};
    while (dirent* e = readdir(d)) {
        string n = e->d_name;
        if (n.size() > 4 && n.substr(n.size() - 4) == ".png") v.push_back({stoull(n.substr(0, n.size() - 4)), dir + "/" + n});
    }
    closedir(d);
    sort(v.begin(), v.end());
    vector<string> r; for (auto& x : v) r.push_back(x.second);
    return r;
}

struct RecSettings { string rec; float fx, fy, cx, cy; int nFeatures, nLevels, iniTh, minTh; float scale; };
static RecSettings readSettings(const string& framePath) {
    // <runs>/<rec>/euroc/mav0/cam0/data/<ts>.png
    string recDir = dirOf(dirOf(dirOf(dirOf(dirOf(framePath)))));
    RecSettings s; s.rec = baseOf(recDir);
    cv::FileStorage fs(recDir + "/orbslam3.yaml", cv::FileStorage::READ);
    if (!fs.isOpened()) { fprintf(stderr, "oracle: cannot read %s/orbslam3.yaml\n", recDir.c_str()); exit(2); }
    s.fx = (float)(double)fs["Camera1.fx"]; s.fy = (float)(double)fs["Camera1.fy"];
    s.cx = (float)(double)fs["Camera1.cx"]; s.cy = (float)(double)fs["Camera1.cy"];
    s.nFeatures = (int)fs["ORBextractor.nFeatures"]; s.scale = (float)(double)fs["ORBextractor.scaleFactor"];
    s.nLevels = (int)fs["ORBextractor.nLevels"]; s.iniTh = (int)fs["ORBextractor.iniThFAST"]; s.minTh = (int)fs["ORBextractor.minThFAST"];
    return s;
}

static vector<string> readLines(const string& path) {
    vector<string> v; ifstream f(path); string l;
    while (getline(f, l)) if (!l.empty()) v.push_back(l);
    return v;
}

static Frame makeFrame(const string& path, ORBextractor* ex, Pinhole* cam, double ts) {
    cv::Mat im;
    if (!readGray(path, im)) { fprintf(stderr, "oracle: cannot read %s\n", path.c_str()); exit(2); }
    cv::Mat distCoef = cv::Mat::zeros(4, 1, CV_32F);
    return Frame(im, ts, ex, nullptr, cam, distCoef, 0.f, 0.f);
}

// the per-frame data the Swift side needs to rebuild a Frame without the image
static void wFrame(Frame& F) {
    wKeys(F.mvKeysUn);
    wFloats(F.mvLevelSigma2);
    wFloats(F.mvScaleFactors);
    wi(F.mnScaleLevels);
}

// MARK: - TwoViewReconstruction

static void twoviewCase(TwoViewReconstruction& tvr, const Eigen::Matrix3f& K, Frame& F1, Frame& F2, const vector<int>& vMatches12) {
    // --- the C++ run (Pinhole::ReconstructWithTwoViews -> Reconstruct)
    DUtils::Random::SeedRand(0);
    Sophus::SE3f T21;
    vector<cv::Point3f> vP3D;
    vector<bool> vbTriangulated;
    bool ok = tvr.Reconstruct(F1.mvKeysUn, F2.mvKeysUn, vMatches12, T21, vP3D, vbTriangulated);
    wtag("result");
    wb(ok); wSE3(T21);
    wi(vP3D.size()); for (auto& p : vP3D) { wf(p.x); wf(p.y); wf(p.z); }
    wBools(vbTriangulated);

    // --- internals: RANSAC sets
    wtag("sets");
    wi(tvr.mvSets.size());
    for (auto& s : tvr.mvSets) for (size_t j = 0; j < 8; j++) wi(s[j]);

    // FindHomography / FindFundamental again on the same sets (no random numbers involved)
    vector<bool> vbH, vbF; float SH = 0, SF = 0; Eigen::Matrix3f H, F;
    tvr.FindHomography(vbH, SH, H);
    tvr.FindFundamental(vbF, SF, F);
    wtag("findHF");
    wf(SH); wM3f(H); wBools(vbH);
    wf(SF); wM3f(F); wBools(vbF);

    // Normalize
    vector<cv::Point2f> vPn1, vPn2; Eigen::Matrix3f T1, T2;
    tvr.Normalize(tvr.mvKeys1, vPn1, T1);
    tvr.Normalize(tvr.mvKeys2, vPn2, T2);
    wtag("normalize");
    wi(vPn1.size()); for (auto& p : vPn1) { wf(p.x); wf(p.y); } wM3f(T1);
    wi(vPn2.size()); for (auto& p : vPn2) { wf(p.x); wf(p.y); } wM3f(T2);

    // every RANSAC iteration: normalised hypothesis and score (same expressions as Find*)
    wtag("iterations");
    Eigen::Matrix3f T2inv = T2.inverse();
    Eigen::Matrix3f T2t = T2.transpose();
    vector<cv::Point2f> vPn1i(8), vPn2i(8);
    vector<bool> vbCur;
    for (int it = 0; it < tvr.mMaxIterations; it++) {
        for (size_t j = 0; j < 8; j++) {
            int idx = tvr.mvSets[it][j];
            vPn1i[j] = vPn1[tvr.mvMatches12[idx].first];
            vPn2i[j] = vPn2[tvr.mvMatches12[idx].second];
        }
        Eigen::Matrix3f Hn = tvr.ComputeH21(vPn1i, vPn2i);
        Eigen::Matrix3f H21i = T2inv * Hn * T1;
        Eigen::Matrix3f H12i = H21i.inverse();
        float sh = tvr.CheckHomography(H21i, H12i, vbCur, tvr.mSigma);
        int nh = 0; for (bool b : vbCur) nh += b;
        Eigen::Matrix3f Fn = tvr.ComputeF21(vPn1i, vPn2i);
        Eigen::Matrix3f F21i = T2t * Fn * T1;
        float sf = tvr.CheckFundamental(F21i, vbCur, tvr.mSigma);
        int nf = 0; for (bool b : vbCur) nf += b;
        wM3f(Hn); wf(sh); wi(nh); wM3f(Fn); wf(sf); wi(nf);
    }

    // CheckHomography / CheckFundamental of the best hypotheses (pure arithmetic)
    wtag("check");
    Eigen::Matrix3f Hinv = H.inverse();
    wM3f(Hinv);
    vector<bool> vbc;
    float sc = tvr.CheckHomography(H, Hinv, vbc, tvr.mSigma); wf(sc); wBools(vbc);
    sc = tvr.CheckFundamental(F, vbc, tvr.mSigma); wf(sc); wBools(vbc);

    // DecomposeE and CheckRT for the four (R, t) combinations
    wtag("decompose");
    Eigen::Matrix3f Kc = K;
    Eigen::Matrix3f E21 = Kc.transpose() * F * Kc;
    Eigen::Matrix3f R1, R2; Eigen::Vector3f t;
    tvr.DecomposeE(E21, R1, R2, t);
    wM3f(E21); wM3f(R1); wM3f(R2); wV3f(t);
    for (int k = 0; k < 4; k++) {
        Eigen::Matrix3f R = (k % 2 == 0) ? R1 : R2;
        Eigen::Vector3f tt = (k < 2) ? Eigen::Vector3f(t) : Eigen::Vector3f(-t);
        vector<cv::Point3f> P; vector<bool> good; float parallax = -1;
        int n = tvr.CheckRT(R, tt, tvr.mvKeys1, tvr.mvKeys2, tvr.mvMatches12, vbF, Kc, P, 4.0 * tvr.mSigma2, good, parallax);
        wi(n); wf(parallax); wi(P.size()); for (auto& p : P) { wf(p.x); wf(p.y); wf(p.z); } wBools(good);
    }

    // ReconstructF / ReconstructH of the best hypotheses
    wtag("reconstructFH");
    {
        Sophus::SE3f T; vector<cv::Point3f> P; vector<bool> tri; vector<bool> vb = vbF;
        bool r = tvr.ReconstructF(vb, F, Kc, T, P, tri, 1.0, 50);
        wb(r); wSE3(T); wi(P.size()); for (auto& p : P) { wf(p.x); wf(p.y); wf(p.z); } wBools(tri);
    }
    {
        Sophus::SE3f T; vector<cv::Point3f> P; vector<bool> tri; vector<bool> vb = vbH;
        bool r = tvr.ReconstructH(vb, H, Kc, T, P, tri, 1.0, 50);
        wb(r); wSE3(T); wBools(tri);
    }
}

static void runTwoView(const vector<string>& frames, const string& outPath) {
    gOut = fopen(outPath.c_str(), "wb");
    const int gaps[3] = {5, 10, 20};
    int nCases = 0;
    vector<pair<string, string>> pairs;
    for (const string& f : frames) {
        vector<string> list = listFrames(dirOf(f));
        auto itf = find(list.begin(), list.end(), f);
        if (itf == list.end()) { fprintf(stderr, "oracle: %s not in its folder listing\n", f.c_str()); exit(2); }
        size_t i = itf - list.begin();
        for (int g : gaps) if (i + g < list.size()) pairs.push_back({f, list[i + g]});
    }
    wi(pairs.size());
    for (auto& pr : pairs) {
        RecSettings s = readSettings(pr.first);
        Pinhole cam({s.fx, s.fy, s.cx, s.cy});
        ORBextractor ini(5 * s.nFeatures, s.scale, s.nLevels, s.iniTh, s.minTh);
        Frame::mbInitialComputations = true;
        Frame F1 = makeFrame(pr.first, &ini, &cam, 0.0);
        Frame F2 = makeFrame(pr.second, &ini, &cam, 0.1);
        // Tracking::MonocularInitialization
        vector<cv::Point2f> vbPrevMatched(F1.mvKeysUn.size());
        for (size_t i = 0; i < F1.mvKeysUn.size(); i++) vbPrevMatched[i] = F1.mvKeysUn[i].pt;
        vector<int> vMatches12;
        ORBmatcher matcher(0.9, true);
        int nmatches = matcher.SearchForInitialization(F1, F2, vbPrevMatched, vMatches12, 100);
        Eigen::Matrix3f K = cam.toK_();
        wtag("case");
        string name = s.rec + " " + baseOf(pr.first) + " -> " + baseOf(pr.second);
        wtag(name.c_str());
        wM3f(K);
        wKeys(F1.mvKeysUn); wKeys(F2.mvKeysUn);
        wi(vMatches12.size()); for (int m : vMatches12) wi(m);
        wi(nmatches);
        bool run = nmatches >= 8;   // fewer: the C++ indexes an empty vector
        wb(run);
        if (run) {
            TwoViewReconstruction tvr(K);
            twoviewCase(tvr, K, F1, F2, vMatches12);
        }
        nCases++;
        fprintf(stderr, "twoview %d/%zu %s: %d matches\n", nCases, pairs.size(), name.c_str(), nmatches);
    }
    fclose(gOut);
}

// MARK: - MLPnPsolver

static void runMLPnP(const vector<string>& frames, const string& outPath) {
    gOut = fopen(outPath.c_str(), "wb");
    wi(frames.size() * 3);
    int caseNo = 0;
    for (size_t fi = 0; fi < frames.size(); fi++) {
        RecSettings s = readSettings(frames[fi]);
        Pinhole cam({s.fx, s.fy, s.cx, s.cy});
        ORBextractor ex(s.nFeatures, s.scale, s.nLevels, s.iniTh, s.minTh);
        Frame::mbInitialComputations = true;
        Frame F = makeFrame(frames[fi], &ex, &cam, 0.0);
        for (int scene = 0; scene < 3; scene++, caseNo++) {
            gRng = 0x1234567ULL + 7919ULL * caseNo;
            // ground-truth pose: planar scene looks at the plane Z = 0 from about 3 m
            Eigen::Matrix3f Rcw = randRot(scene == 1 ? 0.3 : M_PI);
            Eigen::Vector3f Ow = scene == 1 ? Eigen::Vector3f(urange(-0.5, 0.5), urange(-0.5, 0.5), urange(-3.5, -2.5))
                                            : Eigen::Vector3f(urange(-2, 2), urange(-2, 2), urange(-2, 2));
            if (scene == 1) Rcw = randRot(0.3);  // camera z axis close to world +z
            Eigen::Vector3f tcw = -Rcw * Ow;
            Sophus::SE3f Tcw(Rcw, tcw);
            F.SetPose(Tcw);
            Eigen::Matrix3f Rwc = Rcw.transpose();
            Map* pMap = new Map();
            int nMatches = scene == 0 ? 80 : (scene == 1 ? 50 : 40);
            double outlierRatio = scene == 0 ? 0.25 : (scene == 1 ? 0.2 : 0.5);
            vector<int> idx = shuffled(F.N);
            vector<MapPoint*> vpMatches(F.N, static_cast<MapPoint*>(NULL));
            vector<bool> gtInlier(F.N, false);
            int used = 0;
            for (int k = 0; k < (int)idx.size() && used < nMatches + 3; k++) {
                int i = idx[k];
                const cv::KeyPoint& kp = F.mvKeysUn[i];
                Eigen::Vector3f Xw;
                bool inl = urand() >= outlierRatio;
                if (inl) {
                    cv::Point2f pn(kp.pt.x + 0.5f * (float)gauss(), kp.pt.y + 0.5f * (float)gauss());
                    Eigen::Vector3f ray = Rwc * cam.unprojectEig(pn);
                    if (scene == 1) {
                        if (ray(2) <= 1e-3f) continue;
                        float lambda = -Ow(2) / ray(2);
                        Xw = Ow + lambda * ray; Xw(2) = 0.f;
                    } else {
                        Xw = Ow + (float)urange(1.0, 6.0) * ray;
                    }
                } else {
                    Eigen::Vector3f Xc((float)urange(-2, 2), (float)urange(-1.5, 1.5), (float)urange(1, 6));
                    Xw = Rwc * Xc + Ow;
                    if (scene == 1) Xw(2) = 0.f;
                }
                MapPoint* pMP = new MapPoint(Xw, pMap, &F, i);
                vpMatches[i] = pMP;
                gtInlier[i] = inl;
                if (used >= nMatches) { pMP->SetBadFlag(); gtInlier[i] = false; }   // three bad map points
                used++;
            }
            wtag("case");
            string name = s.rec + " " + baseOf(frames[fi]) + (scene == 0 ? " general" : scene == 1 ? " planar" : " outliers50");
            wtag(name.c_str());
            wf(s.fx); wf(s.fy); wf(s.cx); wf(s.cy);
            wFrame(F);
            wSE3(Tcw);
            int nMP = 0; for (auto p : vpMatches) nMP += p != nullptr;
            wi(nMP);
            for (int i = 0; i < F.N; i++) if (vpMatches[i]) { wi(i); wV3f(vpMatches[i]->GetWorldPos()); wb(vpMatches[i]->isBad()); }

            // --- Tracking::Relocalization
            DUtils::Random::SeedRand(1000 + caseNo);
            // ~MLPnPsolver is declared but not defined in ORB-SLAM3 (Tracking never deletes it either)
            MLPnPsolver& solver = *new MLPnPsolver(F, vpMatches);
            solver.SetRansacParameters(0.99, 10, 300, 6, 0.5, 5.991);
            wtag("params");
            wi(solver.N); wi(solver.mRansacMinInliers); wi(solver.mRansacMaxIts); wf(solver.mRansacEpsilon); wFloats(solver.mvMaxError);
            wi(solver.mvBearingVecs.size());
            for (auto& b : solver.mvBearingVecs) { wd(b(0)); wd(b(1)); wd(b(2)); }
            wtag("iterate");
            vector<int> calls;
            for (int call = 0; call < 200; call++) {
                bool bNoMore = false; vector<bool> vbInliers; int nInliers = 0; Eigen::Matrix4f Tout;
                bool r = solver.iterate(5, bNoMore, vbInliers, nInliers, Tout);
                wi(1); wb(r); wb(bNoMore); wi(nInliers); wBools(vbInliers); wM4f(Tout); wi(solver.mnIterations); wi(solver.mnBestInliers);
                if (r || bNoMore) break;
            }
            wi(0);
            // --- computePose on fixed index sets
            wtag("computePose");
            vector<vector<int>> sets;
            vector<int> all; for (int i = 0; i < solver.N; i++) all.push_back(i);
            sets.push_back(all);
            vector<int> inl; for (int i = 0; i < solver.N; i++) if (gtInlier[solver.mvKeyPointIndices[i]]) inl.push_back(i);
            if (inl.size() >= 6) sets.push_back(inl);
            for (int k = 0; k < 10; k++) { vector<int> sh = shuffled(solver.N); sets.push_back(vector<int>(sh.begin(), sh.begin() + 6)); }
            wi(sets.size());
            for (auto& st : sets) {
                MLPnPsolver::bearingVectors_t bv; MLPnPsolver::points_t pts; vector<int> ind;
                for (size_t k = 0; k < st.size(); k++) { bv.push_back(solver.mvBearingVecs[st[k]]); pts.push_back(solver.mvP3Dw[st[k]]); ind.push_back(k); }
                MLPnPsolver::cov3_mats_t covs(1);
                MLPnPsolver::transformation_t result;
                solver.computePose(bv, pts, covs, ind, result);
                wi(st.size()); for (int v : st) wi(v);
                for (int r = 0; r < 3; r++) for (int c = 0; c < 4; c++) wd(result(r, c));
                Eigen::Matrix3d R = result.block<3, 3>(0, 0);
                Eigen::Vector3d w = solver.rot2rodrigues(R);
                Eigen::Matrix3d R2 = solver.rodrigues2rot(w);
                wd(w(0)); wd(w(1)); wd(w(2));
                for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) wd(R2(r, c));
            }
            fprintf(stderr, "mlpnp %d %s\n", caseNo, name.c_str());
        }
    }
    fclose(gOut);
}

// MARK: - Sim3Solver

static void runSim3(const vector<string>& frames, const string& outPath) {
    gOut = fopen(outPath.c_str(), "wb");
    vector<pair<int, int>> pairs;
    for (size_t i = 0; i + 1 < frames.size(); i += 2) {
        if (readSettings(frames[i]).rec == readSettings(frames[i + 1]).rec) pairs.push_back({(int)i, (int)i + 1});
    }
    wi(pairs.size() * 3);
    int caseNo = 0;
    for (auto& pr : pairs) {
        RecSettings s = readSettings(frames[pr.first]);
        Pinhole cam({s.fx, s.fy, s.cx, s.cy});
        ORBextractor ex(s.nFeatures, s.scale, s.nLevels, s.iniTh, s.minTh);
        Frame::mbInitialComputations = true;
        Frame F1 = makeFrame(frames[pr.first], &ex, &cam, 0.0);
        Frame F2 = makeFrame(frames[pr.second], &ex, &cam, 1.0);
        for (int variant = 0; variant < 3; variant++, caseNo++) {
            gRng = 0xABCDEF01ULL + 104729ULL * caseNo;
            bool bFixScale = variant == 0;
            double outlierRatio = variant == 2 ? 0.45 : 0.25;
            // world-to-world similarity X2w = s R X1w + t
            float sS = bFixScale ? 1.f : (float)urange(0.3, 3.0);
            Eigen::Matrix3f RS = randRot(M_PI);
            Eigen::Vector3f tS((float)urange(-3, 3), (float)urange(-3, 3), (float)urange(-3, 3));
            // KF1 pose, KF2 pose = small motion of KF1 expressed in world 2
            Eigen::Matrix3f R1 = randRot(M_PI);
            Eigen::Vector3f t1((float)urange(-2, 2), (float)urange(-2, 2), (float)urange(-2, 2));
            Eigen::Matrix3f Rd = randRot(0.15);
            Eigen::Vector3f td((float)urange(-0.1, 0.1), (float)urange(-0.1, 0.1), (float)urange(-0.1, 0.1));
            Eigen::Matrix3f R2 = Rd * R1 * RS.transpose();
            Eigen::Vector3f t2 = sS * (Rd * t1) - R2 * tS + sS * td;
            Sophus::SE3f T1w(R1, t1), T2w(R2, t2);
            // re-orthonormalised by the quaternion; positions below use the stored poses
            F1.SetPose(T1w); F2.SetPose(T2w);
            Map* pMap = new Map();
            KeyFrame* pKF1 = new KeyFrame(F1, pMap, nullptr);
            KeyFrame* pKF2 = new KeyFrame(F2, pMap, nullptr);
            Sophus::SE3f Tw1 = pKF1->GetPoseInverse();
            const int M = 60;
            vector<int> idx1 = shuffled(pKF1->N), idx2 = shuffled(pKF2->N);
            vector<MapPoint*> vpMatched12(pKF1->N, static_cast<MapPoint*>(NULL));
            int nMade = 0;
            for (int k = 0; k < M + 3 && k < (int)idx1.size() && k < (int)idx2.size(); k++) {
                int i1 = idx1[k], i2 = idx2[k];
                const cv::KeyPoint& kp = pKF1->mvKeysUn[i1];
                Eigen::Vector3f Xc1 = (float)urange(1.0, 6.0) * cam.unprojectEig(kp.pt);
                Eigen::Vector3f X1w = Tw1 * Xc1;
                Eigen::Vector3f X2w;
                if (urand() >= outlierRatio) {
                    X2w = sS * (RS * X1w) + tS;
                    X2w += Eigen::Vector3f((float)gauss(), (float)gauss(), (float)gauss()) * (0.002f * sS * Xc1(2));
                } else {
                    // a random point in front of KF2
                    Eigen::Vector3f Xc2((float)urange(-2, 2), (float)urange(-1.5, 1.5), (float)urange(1, 6));
                    X2w = pKF2->GetPoseInverse() * (sS * Xc2);
                }
                if (k == M) continue;                       // KF1 has no map point here: skipped
                MapPoint* pMP1 = new MapPoint(X1w, pKF1, pMap);
                pMP1->AddObservation(pKF1, i1); pKF1->AddMapPoint(pMP1, i1);
                MapPoint* pMP2 = new MapPoint(X2w, pKF2, pMap);
                if (k != M + 1) { pMP2->AddObservation(pKF2, i2); pKF2->AddMapPoint(pMP2, i2); }  // M+1: not observed in KF2
                if (k == M + 2) pMP2->SetBadFlag();       // bad
                vpMatched12[i1] = pMP2;
                nMade++;
            }
            // k == M: a match without a map point of KF1
            if (M < (int)idx1.size() && M < (int)idx2.size()) {
                MapPoint* pMP2 = new MapPoint(Eigen::Vector3f(0, 0, 1), pKF2, pMap);
                pMP2->AddObservation(pKF2, idx2[M]); pKF2->AddMapPoint(pMP2, idx2[M]);
                vpMatched12[idx1[M]] = pMP2;
            }

            wtag("case");
            string name = s.rec + " " + baseOf(frames[pr.first]) + " / " + baseOf(frames[pr.second]) + (variant == 0 ? " fixscale" : variant == 1 ? " scale" : " scale-outliers45");
            wtag(name.c_str());
            wf(s.fx); wf(s.fy); wf(s.cx); wf(s.cy);
            wFrame(F1); wSE3(pKF1->GetPose());
            wFrame(F2); wSE3(pKF2->GetPose());
            wb(bFixScale);
            // map points: per KF1 index: KF1 point, its match (position, observed index in KF2, bad)
            int nEntries = 0; for (int i = 0; i < pKF1->N; i++) if (vpMatched12[i] || pKF1->GetMapPoint(i)) nEntries++;
            wi(nEntries);
            for (int i = 0; i < pKF1->N; i++) {
                MapPoint* p1 = pKF1->GetMapPoint(i); MapPoint* p2 = vpMatched12[i];
                if (!p1 && !p2) continue;
                wi(i);
                wb(p1 != nullptr); if (p1) wV3f(p1->GetWorldPos());
                wb(p2 != nullptr);
                if (p2) {
                    wV3f(p2->GetWorldPos());
                    int i2 = -1;
                    for (int j = 0; j < pKF2->N; j++) if (pKF2->GetMapPoint(j) == p2) i2 = j;
                    wi(i2); wb(p2->isBad());
                    wi(get<0>(p2->GetIndexInKeyFrame(pKF2)));
                }
            }

            // --- LoopClosing::DetectCommonRegionsFromBoW
            DUtils::Random::SeedRand(2000 + caseNo);
            Sim3Solver solver(pKF1, pKF2, vpMatched12, bFixScale);
            solver.SetRansacParameters(0.99, 15, 300);
            wtag("ctor");
            wi(solver.N); wi(solver.mRansacMaxIts);
            for (int i = 0; i < solver.N; i++) {
                wi(solver.mvnIndices1[i]); wV3f(solver.mvX3Dc1[i]); wV3f(solver.mvX3Dc2[i]);
                wf(solver.mvP1im1[i](0)); wf(solver.mvP1im1[i](1)); wf(solver.mvP2im2[i](0)); wf(solver.mvP2im2[i](1));
                wi((int64_t)solver.mvnMaxError1[i]); wi((int64_t)solver.mvnMaxError2[i]);
            }
            wtag("iterate");
            bool bNoMore = false, bConverge = false;
            for (int call = 0; call < 200 && !bConverge && !bNoMore; call++) {
                vector<bool> vbInliers; int nInliers = 0;
                Eigen::Matrix4f mTcm = solver.iterate(20, bNoMore, vbInliers, nInliers, bConverge);
                wi(1); wb(bNoMore); wb(bConverge); wi(nInliers); wBools(vbInliers);
                wM4f(mTcm); wi(solver.mnIterations); wi(solver.mnBestInliers); wM4f(solver.GetEstimatedTransformation());
            }
            wi(0);
            wM3f(solver.GetEstimatedRotation()); wV3f(solver.GetEstimatedTranslation()); wf(solver.GetEstimatedScale());

            // --- find() on a second solver
            wtag("find");
            DUtils::Random::SeedRand(3000 + caseNo);
            Sim3Solver solver2(pKF1, pKF2, vpMatched12, bFixScale);
            {
                vector<bool> vb; int n = 0;
                Eigen::Matrix4f T = solver2.find(vb, n);
                wM4f(T); wi(n); wBools(vb); wi(solver2.mnIterations);
                wM3f(solver2.GetEstimatedRotation()); wV3f(solver2.GetEstimatedTranslation()); wf(solver2.GetEstimatedScale());
            }

            // --- ComputeCentroid / ComputeSim3 / CheckInliers on fixed samples (indices from the generator)
            wtag("samples");
            const int nSamples = 30;
            wi(solver.N >= 3 ? nSamples : 0);
            for (int k = 0; k < nSamples && solver.N >= 3; k++) {
                vector<int> sh = shuffled(solver.N);
                // the first sample: three true correspondences of the ground truth are not known here;
                // all samples are random triples of the solver's correspondences
                Eigen::Matrix3f P1, P2;
                for (int c = 0; c < 3; c++) { P1.col(c) = solver.mvX3Dc1[sh[c]]; P2.col(c) = solver.mvX3Dc2[sh[c]]; }
                wM3f(P1); wM3f(P2);
                Eigen::Matrix3f Pr1, Pr2; Eigen::Vector3f O1, O2;
                Eigen::Matrix3f P1c = P1, P2c = P2;
                solver.ComputeCentroid(P1c, Pr1, O1);
                solver.ComputeCentroid(P2c, Pr2, O2);
                wM3f(Pr1); wV3f(O1); wM3f(Pr2); wV3f(O2);
                solver.ComputeSim3(P1c, P2c);
                wM3f(solver.mR12i); wf(solver.ms12i); wV3f(solver.mt12i); wM4f(solver.mT12i); wM4f(solver.mT21i);
                solver.CheckInliers();
                wi(solver.mnInliersi); wBools(solver.mvbInliersi);
            }
            fprintf(stderr, "sim3 %d %s: %d correspondences\n", caseNo, name.c_str(), solver.N);
        }
    }
    fclose(gOut);
}

int main(int argc, char** argv) {
    if (argc < 3) { fprintf(stderr, "usage: oracle <frames.txt> <outdir> [twoview|mlpnp|sim3]\n"); return 2; }
    vector<string> frames = readLines(argv[1]);
    string out = argv[2];
    string only = argc > 3 ? argv[3] : "";
    // the first Reconstruct seeds the generator with SeedRandOnce(0); every case then reseeds itself
    DUtils::Random::SeedRandOnce(0);
    if (only.empty() || only == "twoview") runTwoView(frames, out + "/twoview.bin");
    if (only.empty() || only == "mlpnp") runMLPnP(frames, out + "/mlpnp.bin");
    if (only.empty() || only == "sim3") runSim3(frames, out + "/sim3.bin");
    return 0;
}
