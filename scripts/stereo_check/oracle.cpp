//
//  oracle.cpp  (scripts/stereo_check)
//  phonevio: C++ oracle for the check of OrbSlamSwift/FrameStereo.swift (OrbSlamSwift/README.md
//  E1-E5: per-frame stereo and depth association).
//
//  It runs the ORIGINAL ORB-SLAM3 classes (C++ ORB-SLAM3 build ~/.orbslam3-upstream/src/ORB_SLAM3, linked from
//  liborbslam3.a): ORB_SLAM3::Settings (including the stereo rectification maps), ORBextractor and
//  the three Frame constructors (stereo pinhole, stereo fisheye with KannalaBrandt8, RGB-D), then
//  UnprojectStereo / UnprojectStereoFishEye, GetFeaturesInArea, isInFrustum with
//  MapPoint(Pos, Map*, Frame*, idxF), on frames spread over EuRoC MH_01 / V1_01 (stereo),
//  TUM-VI room1 512 (fisheye stereo) and TUM RGB-D fr1_desk / fr3_long_office_household, plus a few
//  synthetic cases (left = right, left and right swapped, black images, empty / constant depth), and
//  the targeted cases of the adversarial review (end of the file; README.md lists them).
//  Images are prepared exactly as upstream's examples and System do it: EuRoC imread(UNCHANGED) +
//  cv::remap with Settings' rectification maps (System::TrackStereo); TUM-VI imread(GRAYSCALE) +
//  CLAHE(3, 8x8) (stereo_tum_vi.cc); TUM RGB-D imread(UNCHANGED), cvtColor as Tracking::GrabImageRGBD,
//  the 16-bit depth passed raw (the Swift side converts it).
//
//  Usage (run by run.sh):  stereo_oracle <workdir> <framesPerSequence> <Stereo_TUM-VI.yaml>
//  Writes <workdir>/case_<k>.bin and <workdir>/cases.txt (number of cases). A case file is a list
//  of sections: int32 name length, name, int32 kind (0 bytes, 1 float32, 2 int32), int32 payload
//  bytes, payload. "in.*" sections are the inputs of the Swift side, "out.*" the C++ results;
//  main.swift computes the same out.* sections with the port and compares them byte for byte.
//  Values the C++ leaves undefined (unmatched mvStereo3Dpoints) are not written.
//
//  This program uses ORB-SLAM3 and is therefore under the GNU General Public License, version 3
//  or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez
//  Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  OpenCV: Apache 2 licence, Copyright (C) 2000-2022 Intel Corporation and others, OpenCV Foundation.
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
#include <list>
#include <set>
#include <map>
#include <opencv2/opencv.hpp>
#include <opencv2/core/core.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/features2d/features2d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <sophus/se3.hpp>
#include <boost/serialization/access.hpp>
#include <boost/serialization/array.hpp>
#include <boost/serialization/assume_abstract.hpp>
#include <boost/serialization/base_object.hpp>
#include <boost/serialization/export.hpp>
#include <boost/serialization/map.hpp>
#include <boost/serialization/serialization.hpp>
#include <boost/serialization/vector.hpp>
#include <pangolin/pangolin.h>
// Read access to private members (mRcw, mtcw, mRwc, mOw of Frame; mfMaxDistance of MapPoint). The
// class layout does not depend on access specifiers.
#define private public
#define protected public
#include "Frame.h"
#include "MapPoint.h"
#include "Map.h"
#include "Settings.h"
#include "System.h"
#include "ORBextractor.h"
#include "CameraModels/Pinhole.h"
#include "CameraModels/KannalaBrandt8.h"
#undef private
#undef protected

using namespace std;
using namespace ORB_SLAM3;

// ---------------------------------------------------------------------------------------------
// output

struct Out {
    vector<uint8_t> all, cur;
    string name; int32_t kind = 0;
    void begin(const string& n, int32_t k) { name = n; kind = k; cur.clear(); }
    void raw(const void* p, size_t n) { const uint8_t* c = (const uint8_t*)p; cur.insert(cur.end(), c, c + n); }
    void i(int64_t v) { int32_t x = (int32_t)v; raw(&x, 4); }
    void f(float v) { raw(&v, 4); }
    void v3(const Eigen::Vector3f& v) { f(v(0)); f(v(1)); f(v(2)); }
    void m3(const Eigen::Matrix3f& m) { for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) f(m(r, c)); }
    void end() {
        int32_t n = (int32_t)name.size(); const uint8_t* p = (const uint8_t*)&n; all.insert(all.end(), p, p + 4);
        all.insert(all.end(), name.begin(), name.end());
        p = (const uint8_t*)&kind; all.insert(all.end(), p, p + 4);
        int32_t sz = (int32_t)cur.size(); p = (const uint8_t*)&sz; all.insert(all.end(), p, p + 4);
        all.insert(all.end(), cur.begin(), cur.end());
    }
    bool save(const string& path) {
        FILE* fp = fopen(path.c_str(), "wb"); if (!fp) return false;
        fwrite(all.data(), 1, all.size(), fp); fclose(fp); return true;
    }
};

static uint64_t fnv(uint64_t h, const void* p, size_t n) {
    const uint8_t* c = (const uint8_t*)p;
    for (size_t k = 0; k < n; k++) { h ^= c[k]; h *= 1099511628211ULL; }
    return h;
}

static void writeImage8(Out& o, const string& name, const cv::Mat& im) {
    o.begin(name, 0); o.i(im.cols); o.i(im.rows);
    for (int r = 0; r < im.rows; r++) o.raw(im.ptr<uint8_t>(r), im.cols);
    o.end();
}

static void writeKeys(Out& o, const string& name, const vector<cv::KeyPoint>& k) {
    o.begin(name, 0);
    for (auto& kp : k) { o.f(kp.pt.x); o.f(kp.pt.y); o.f(kp.angle); o.f(kp.response); o.f(kp.size); o.i(kp.octave); }
    o.end();
}

static void writeMatRows(Out& o, const string& name, const cv::Mat& d, int r0, int r1) {
    o.begin(name, 0);
    for (int r = r0; r < r1; r++) o.raw(d.ptr<uint8_t>(r), 32);
    o.end();
}

static void writePyramid(Out& o, const string& name, ORBextractor* e) {
    o.begin(name, 0);
    for (auto& m : e->mvImagePyramid) {
        uint64_t h = 1469598103934665603ULL;
        for (int r = 0; r < m.rows; r++) h = fnv(h, m.ptr<uint8_t>(r), m.cols);
        o.i(m.cols); o.i(m.rows); o.raw(&h, 8);
    }
    o.end();
}

static void writeGrid(Out& o, const string& name, std::vector<std::size_t> (&g)[FRAME_GRID_COLS][FRAME_GRID_ROWS]) {
    o.begin(name, 2);
    for (int i = 0; i < FRAME_GRID_COLS; i++)
        for (int j = 0; j < FRAME_GRID_ROWS; j++) { o.i(g[i][j].size()); for (auto v : g[i][j]) o.i(v); }
    o.end();
}

// pose input: mRcw, mtcw, mRwc, mOw of the frame after SetPose
static void writePose(Out& o, const string& name, Frame& F) {
    o.begin(name, 1); o.m3(F.mRcw); o.v3(F.mtcw); o.m3(F.mRwc); o.v3(F.mOw); o.end();
}

struct Lcg {
    uint64_t s;
    explicit Lcg(uint64_t seed) : s(seed * 6364136223846793005ULL + 1442695040888963407ULL) {}
    uint32_t next() { s = s * 6364136223846793005ULL + 1442695040888963407ULL; return (uint32_t)(s >> 33); }
    float uf(float a, float b) { return a + (b - a) * (float)(next() & 0xffffff) / 16777216.0f; }
    int ui(int n) { return (int)(next() % (uint32_t)n); }
};

static Sophus::SE3f poseFrom(float rx, float ry, float rz, float tx, float ty, float tz) {
    return Sophus::SE3f(Sophus::SO3f::exp(Eigen::Vector3f(rx, ry, rz)), Eigen::Vector3f(tx, ty, tz));
}

// GetFeaturesInArea queries (inputs) and results.
static void areaQueries(Out& o, Frame& F, int w, int h, Lcg& rng) {
    const int nq = 40;
    vector<float> qx, qy, qr; vector<int> qmin, qmax, qb;
    const float radii[] = {3.f, 10.f, 15.f, 40.f, 100.f};
    const int mins[] = {-1, 0, 1, 2}, maxs[] = {-1, 0, 2, 5};
    for (int k = 0; k < nq; k++) {
        float x, y;
        if (k % 2 == 0 && F.N > 0) {  // around an existing keypoint
            int idx = rng.ui(F.N);
            const cv::KeyPoint& kp = (F.Nleft == -1) ? F.mvKeysUn[idx] : (idx < F.Nleft ? F.mvKeys[idx] : F.mvKeysRight[idx - F.Nleft]);
            x = kp.pt.x + rng.uf(-3, 3); y = kp.pt.y + rng.uf(-3, 3);
        } else { x = rng.uf(-30, w + 30); y = rng.uf(-30, h + 30); }
        qx.push_back(x); qy.push_back(y); qr.push_back(radii[rng.ui(5)]);
        qmin.push_back(mins[rng.ui(4)]); qmax.push_back(maxs[rng.ui(4)]); qb.push_back(F.Nleft != -1 ? rng.ui(2) : (rng.ui(8) == 0));
    }
    // Border cases: |dx| == r (strict <), r = 0, the four early returns, minLevel > maxLevel,
    // all levels, level 0 only; each for both cameras when there are two.
    if (F.N > 0) {
        const cv::KeyPoint& kp = (F.Nleft == -1) ? F.mvKeysUn[0] : F.mvKeys[0];
        const float ex[][6] = {{kp.pt.x + 4.f, kp.pt.y, 4.f, -1, -1, 0}, {kp.pt.x, kp.pt.y - 8.f, 8.f, -1, -1, 0},
                               {kp.pt.x, kp.pt.y, 0.f, -1, -1, 0}, {-1000.f, h * 0.5f, 50.f, -1, -1, 0},
                               {w + 1000.f, h * 0.5f, 50.f, -1, -1, 0}, {w * 0.5f, -1000.f, 50.f, -1, -1, 0},
                               {w * 0.5f, h + 1000.f, 50.f, -1, -1, 0}, {w * 0.5f, h * 0.5f, 5000.f, 3, 1, 0},
                               {w * 0.5f, h * 0.5f, 5000.f, -1, -1, 0}, {w * 0.5f, h * 0.5f, 5000.f, 0, 0, 0},
                               {w * 0.5f, h * 0.5f, 5000.f, 2, -1, 0}, {0.f, 0.f, 30.f, -1, -1, 0},
                               {(float)w, (float)h, 30.f, -1, -1, 0}};
        for (auto& e : ex)
            for (int b = 0; b < (F.Nleft != -1 ? 2 : 1); b++) {
                qx.push_back(e[0]); qy.push_back(e[1]); qr.push_back(e[2]); qmin.push_back((int)e[3]); qmax.push_back((int)e[4]); qb.push_back(b);
            }
    }
    const int nqAll = (int)qx.size();
    o.begin("in.queries", 0);
    for (int k = 0; k < nqAll; k++) { o.f(qx[k]); o.f(qy[k]); o.f(qr[k]); o.i(qmin[k]); o.i(qmax[k]); o.i(qb[k]); }
    o.end();
    o.begin("out.area", 2);
    for (int k = 0; k < nqAll; k++) {
        vector<size_t> v = F.GetFeaturesInArea(qx[k], qy[k], qr[k], qmin[k], qmax[k], qb[k] != 0);
        o.i(v.size()); for (auto x : v) o.i(x);
    }
    o.end();
}

static Map* gMap = nullptr;

static int nCases = 0;
static string workdir;

static void saveCase(Out& o) {
    char b[64]; snprintf(b, sizeof b, "/case_%04d.bin", nCases++);
    if (!o.save(workdir + b)) { fprintf(stderr, "cannot write %s\n", b); exit(1); }
}

// Pose, unprojection, map points and frustum tests.
static void poseTests(Out& o, Frame& F, bool fisheye, Lcg& rng) {
    Sophus::SE3f T0 = poseFrom(0.1f, -0.2f, 0.05f, 0.3f, -0.1f, 0.2f);
    F.SetPose(T0);
    writePose(o, "in.pose0", F);

    vector<int> cands;
    o.begin("out.unproj", 0);
    if (!fisheye) {
        for (int i = 0; i < F.N; i++) {
            Eigen::Vector3f x3D(0, 0, 0);
            bool ok = F.UnprojectStereo(i, x3D);
            o.i(ok); o.v3(ok ? x3D : Eigen::Vector3f(0, 0, 0));
            if (ok) cands.push_back(i);
        }
    } else {
        for (int i = 0; i < F.Nleft; i++) if (F.mvLeftToRightMatch[i] >= 0) {
            Eigen::Vector3f x3D = F.UnprojectStereoFishEye(i);
            o.i(i); o.v3(x3D); cands.push_back(i);
        }
    }
    o.end();

    // map points made at pose 0
    vector<MapPoint*> mps;
    int step = std::max(1, (int)cands.size() / 60);
    for (size_t k = 0; k < cands.size(); k += step) {
        int i = cands[k];
        Eigen::Vector3f x3D;
        if (!fisheye) F.UnprojectStereo(i, x3D); else x3D = F.UnprojectStereoFishEye(i);
        mps.push_back(new MapPoint(x3D, gMap, &F, i));
    }
    // Variants so that every rejection of isInFrustum(Checks) is reached: reversed normal (viewing
    // angle), shrunk max distance (too far), grown min distance (too close).
    for (size_t k = 0; k < mps.size(); k++) {
        if (k % 5 == 3) mps[k]->mNormalVector = -mps[k]->mNormalVector;
        if (k % 5 == 4) mps[k]->mfMaxDistance *= 0.5f;
        if (k % 7 == 6) mps[k]->mfMinDistance *= 3.0f;
    }
    o.begin("in.mps", 1);
    for (auto* mp : mps) { o.v3(mp->mWorldPos); o.v3(mp->mNormalVector); o.f(mp->mfMaxDistance); o.f(mp->mfMinDistance); }
    o.end();

    // poses 3-5: turned around (points behind), turned 0.9 rad (out of the image), mixed.
    Sophus::SE3f poses[6] = {T0 * poseFrom(0.02f, 0.01f, -0.03f, 0.05f, 0.02f, -0.04f),
                             T0 * poseFrom(0.0f, 0.35f, 0.0f, 0.3f, 0.0f, 0.1f),
                             T0 * poseFrom(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.6f),
                             T0 * poseFrom(0.0f, 3.14159265f, 0.0f, 0.0f, 0.0f, 0.0f),
                             T0 * poseFrom(0.0f, 0.9f, 0.0f, 0.0f, 0.0f, 0.0f),
                             T0 * poseFrom(0.3f, -0.2f, 0.25f, 0.1f, 0.4f, -0.5f)};
    o.begin("out.frustum", 0);
    for (int p = 0; p < 6; p++) {
        F.SetPose(poses[p]);
        Out tmp; tmp.begin("", 1); tmp.m3(F.mRcw); tmp.v3(F.mtcw); tmp.m3(F.mRwc); tmp.v3(F.mOw);
        o.raw(tmp.cur.data(), tmp.cur.size());   // the pose (input) precedes its results
        for (auto* mp : mps) {
            mp->mTrackProjX = mp->mTrackProjY = mp->mTrackProjXR = mp->mTrackProjYR = -777.f;
            mp->mTrackDepth = mp->mTrackDepthR = mp->mTrackViewCos = mp->mTrackViewCosR = -777.f;
            mp->mnTrackScaleLevel = mp->mnTrackScaleLevelR = -777;
            mp->mbTrackInView = mp->mbTrackInViewR = true;
            bool r = F.isInFrustum(mp, 0.5f);
            o.i(r); o.i(mp->mbTrackInView); o.i(mp->mbTrackInViewR); o.i(mp->mnTrackScaleLevel); o.i(mp->mnTrackScaleLevelR);
            o.f(mp->mTrackProjX); o.f(mp->mTrackProjY); o.f(mp->mTrackProjXR); o.f(mp->mTrackProjYR);
            o.f(mp->mTrackViewCos); o.f(mp->mTrackViewCosR); o.f(mp->mTrackDepth); o.f(mp->mTrackDepthR);
        }
    }
    o.end();
    for (auto* mp : mps) delete mp;
}

static void writeStatics(Out& o, Frame& F) {
    o.begin("out.statics", 1);
    o.f(Frame::fx); o.f(Frame::fy); o.f(Frame::cx); o.f(Frame::cy); o.f(Frame::invfx); o.f(Frame::invfy);
    o.f(Frame::mnMinX); o.f(Frame::mnMaxX); o.f(Frame::mnMinY); o.f(Frame::mnMaxY);
    o.f(Frame::mfGridElementWidthInv); o.f(Frame::mfGridElementHeightInv); o.f(F.mb);
    o.end();
}

// Targeted cases may run other extractor parameters than Settings': nFeatures, nLevels, iniThFAST,
// minThFAST, scaleFactor.
static bool gOrbOverride = false;
static float gOrb[5];
static void writeOrb(Out& o, Settings* s) {
    o.begin("in.orb", 1);
    if (gOrbOverride) { for (float v : gOrb) o.f(v); }
    else { o.f((float)s->nFeatures()); o.f((float)s->nLevels()); o.f((float)s->initThFAST()); o.f((float)s->minThFAST()); o.f(s->scaleFactor()); }
    o.end();
}

static void writeCam(Out& o, const string& name, GeometricCamera* c, int n) {
    o.begin(name, 1); for (int k = 0; k < n; k++) o.f(c->getParameter(k)); o.end();
}

// ---------------------------------------------------------------------------------------------

static string W = getenv("ORBSLAM3_UPSTREAM_WORK") ? getenv("ORBSLAM3_UPSTREAM_WORK") : string(getenv("HOME")) + "/.orbslam3-upstream";
static string DS = W + "/datasets";
static string EX = W + "/upstream/ORB_SLAM3/Examples";

static vector<string> readLines(const string& p) {
    vector<string> v; ifstream f(p); string l;
    while (getline(f, l)) { if (!l.empty() && l.back() == '\r') l.pop_back(); if (!l.empty() && l[0] != '#') v.push_back(l); }
    return v;
}
static vector<int> spread(int n, int k) {
    vector<int> v; if (k >= n) { for (int i = 0; i < n; i++) v.push_back(i); return v; }
    for (int i = 0; i < k; i++) v.push_back((int)((long)i * (n - 1) / (k - 1)));
    return v;
}


static void caseHeader(Out& o, int mode, const string& name) {
    o.begin("in.mode", 2); o.i(mode); o.end();
    o.begin("in.name", 0); o.raw(name.data(), name.size()); o.end();
}

// ---- stereo pinhole (EuRoC) ----
static void stereoCase(const string& name, cv::Mat imL, cv::Mat imR, Settings* s, ORBextractor* eL, ORBextractor* eR,
                       cv::Mat& K, cv::Mat& D, float bf, float thDepth, GeometricCamera* cam, uint64_t seed) {
    Out o; caseHeader(o, 0, name); writeOrb(o, s);
    writeCam(o, "in.cam1", cam, 4);
    o.begin("in.K", 1); o.f(K.at<float>(0, 0)); o.f(K.at<float>(1, 1)); o.f(K.at<float>(0, 2)); o.f(K.at<float>(1, 2)); o.end();
    o.begin("in.bf", 1); o.f(bf); o.end();
    writeImage8(o, "in.left", imL); writeImage8(o, "in.right", imR);
    // The stereo constructor calls ComputeStereoMatches before it sets mb (maxD = mbf / mb reads an
    // uninitialised member). In Tracking the temporary Frame usually sits where the previous one was,
    // so mb holds the previous frame's mbf / fx. The oracle makes that explicit: the Frame is built
    // in storage whose mb already holds bf / fx; the port passes mb = mbf / fx.
    alignas(Frame) static unsigned char frameStorage[sizeof(Frame)];
    memset(frameStorage, 0, sizeof frameStorage);
    { const float mbPre = bf / K.at<float>(0, 0); memcpy(frameStorage + offsetof(Frame, mb), &mbPre, sizeof mbPre); }
    Frame* pF = nullptr;
    try { pF = new (frameStorage) Frame(imL, imR, 0.0, eL, eR, nullptr, K, D, bf, thDepth, cam); }
    catch (const std::exception& ex) { o.begin("in.threw", 0); o.raw(ex.what(), strlen(ex.what())); o.end(); saveCase(o); return; }
    Frame& F = *pF;
    o.begin("out.N", 2); o.i(F.N); o.end();
    writeKeys(o, "out.keysL", F.mvKeys); writeKeys(o, "out.keysR", F.mvKeysRight);
    writeMatRows(o, "out.descL", F.mDescriptors, 0, F.mDescriptors.rows);
    writeMatRows(o, "out.descR", F.mDescriptorsRight, 0, F.mDescriptorsRight.rows);
    writePyramid(o, "out.pyrL", eL); writePyramid(o, "out.pyrR", eR);
    if (F.N > 0) {
        o.begin("out.uRight", 1); for (float v : F.mvuRight) o.f(v); o.end();
        o.begin("out.depth", 1); for (float v : F.mvDepth) o.f(v); o.end();
        writeStatics(o, F);
        writeGrid(o, "out.grid", F.mGrid);
        Lcg rng(seed);
        areaQueries(o, F, imL.cols, imL.rows, rng);
        poseTests(o, F, false, rng);
    }
    saveCase(o);
    pF->~Frame();
}

static void runEuroc(const string& seq, const string& tsFile, int nPer) {
    Frame::mbInitialComputations = true;
    Settings* s = new Settings(EX + "/Stereo/EuRoC.yaml", System::STEREO);
    GeometricCamera* cam = s->camera1();
    cv::Mat D = s->needToUndistort() ? s->camera1DistortionCoef() : cv::Mat::zeros(4, 1, CV_32F);
    cv::Mat K = cv::Mat::eye(3, 3, CV_32F);
    K.at<float>(0, 0) = cam->getParameter(0); K.at<float>(1, 1) = cam->getParameter(1);
    K.at<float>(0, 2) = cam->getParameter(2); K.at<float>(1, 2) = cam->getParameter(3);
    float bf = s->bf(), thDepth = s->b() * s->thDepth();
    ORBextractor* eL = new ORBextractor(s->nFeatures(), s->scaleFactor(), s->nLevels(), s->initThFAST(), s->minThFAST());
    ORBextractor* eR = new ORBextractor(s->nFeatures(), s->scaleFactor(), s->nLevels(), s->initThFAST(), s->minThFAST());
    vector<string> ts = readLines(tsFile);
    string base = DS + "/euroc/" + seq + "/mav0/";
    cv::Mat firstL, firstR;
    for (int idx : spread((int)ts.size(), nPer)) {
        cv::Mat imL = cv::imread(base + "cam0/data/" + ts[idx] + ".png", cv::IMREAD_UNCHANGED);
        cv::Mat imR = cv::imread(base + "cam1/data/" + ts[idx] + ".png", cv::IMREAD_UNCHANGED);
        if (imL.empty() || imR.empty()) { fprintf(stderr, "missing image %s\n", ts[idx].c_str()); exit(1); }
        cv::Mat rL, rR;
        cv::remap(imL, rL, s->M1l(), s->M2l(), cv::INTER_LINEAR);
        cv::remap(imR, rR, s->M1r(), s->M2r(), cv::INTER_LINEAR);
        stereoCase("stereo " + seq + " " + ts[idx], rL, rR, s, eL, eR, K, D, bf, thDepth, cam, idx);
        if (firstL.empty()) { firstL = rL.clone(); firstR = rR.clone(); }
    }
    if (seq == "MH_01_easy") {
        stereoCase("stereo synthetic left=right", firstL, firstL.clone(), s, eL, eR, K, D, bf, thDepth, cam, 1);
        stereoCase("stereo synthetic swapped", firstR, firstL, s, eL, eR, K, D, bf, thDepth, cam, 2);
        cv::Mat shifted = cv::Mat::zeros(firstL.size(), CV_8U);
        firstL.colRange(0, firstL.cols - 3).copyTo(shifted.colRange(3, firstL.cols));
        stereoCase("stereo synthetic right=left shifted 3 px right", firstL, shifted, s, eL, eR, K, D, bf, thDepth, cam, 3);
        cv::Mat black = cv::Mat::zeros(firstL.size(), CV_8U);
        stereoCase("stereo synthetic black", black, black.clone(), s, eL, eR, K, D, bf, thDepth, cam, 4);
        // Random 4 px blocks, mirror symmetric about the columns 32 j + 16 (a 1 px column of its own
        // there) and different for every j. Right = left, plus noise of +-3 grey levels right of
        // column 200 in variant b. Keypoints on such a column have symmetric SAD profiles, so
        // deltaR = 0 and disparity 0: the `disparity <= 0` branch of ComputeStereoMatches. In variant
        // a every match has SAD 0, so the median is 0 and the final filter removes all of them; in
        // b the noisy matches make the median positive and the SAD-0 ones survive.
        for (int variant = 0; variant < 2; variant++) {
            const int bs = 4;
            cv::Mat mir(firstL.size(), CV_8U);
            Lcg rng(100);
            const int nj = firstL.cols / 32 + 1, nt = 16 / bs + 2;
            vector<uint8_t> blocks((size_t)(firstL.rows / bs + 1) * nj * nt);
            for (auto& v : blocks) v = (uint8_t)(16 + (rng.next() % 224));
            for (int y = 0; y < mir.rows; y++)
                for (int x = 0; x < mir.cols; x++) {
                    int j = x / 32, t = std::abs(x - (32 * j + 16));
                    mir.at<uint8_t>(y, x) = blocks[((size_t)(y / bs) * nj + j) * nt + (t == 0 ? 0 : 1 + (t - 1) / bs)];
                }
            cv::Mat right = mir.clone();
            if (variant == 1)
                for (int y = 0; y < right.rows; y++)
                    for (int x = 200; x < right.cols; x++) right.at<uint8_t>(y, x) += (uint8_t)(rng.ui(7) - 3);
            stereoCase(string("stereo synthetic mirrored blocks ") + (variant ? "b" : "a"), mir, right, s, eL, eR, K, D, bf, thDepth, cam, 5 + variant);
        }
    }
}

// ---- fisheye stereo (TUM-VI) ----
static void fisheyeCase(const string& name, cv::Mat imL, cv::Mat imR, Settings* s, ORBextractor* eL, ORBextractor* eR,
                        cv::Mat& K, cv::Mat& D, float bf, float thDepth, GeometricCamera* c1, GeometricCamera* c2,
                        Sophus::SE3f Tlr, const cv::Mat& TlrMat, uint64_t seed) {
    Out o; caseHeader(o, 1, name); writeOrb(o, s);
    writeCam(o, "in.cam1", c1, 8); writeCam(o, "in.cam2", c2, 8);
    o.begin("in.lap", 2);
    for (int v : static_cast<KannalaBrandt8*>(c1)->mvLappingArea) o.i(v);
    for (int v : static_cast<KannalaBrandt8*>(c2)->mvLappingArea) o.i(v);
    o.end();
    o.begin("in.TlrMat", 1); for (int r = 0; r < 4; r++) for (int c = 0; c < 4; c++) o.f(TlrMat.at<float>(r, c)); o.end();
    o.begin("in.K", 1); o.f(K.at<float>(0, 0)); o.f(K.at<float>(1, 1)); o.f(K.at<float>(0, 2)); o.f(K.at<float>(1, 2)); o.end();
    o.begin("in.bf", 1); o.f(bf); o.end();
    writeImage8(o, "in.left", imL); writeImage8(o, "in.right", imR);
    Frame* pF = nullptr;
    try { pF = new Frame(imL, imR, 0.0, eL, eR, nullptr, K, D, bf, thDepth, c1, c2, Tlr); }
    catch (const std::exception& ex) { o.begin("in.threw", 0); o.raw(ex.what(), strlen(ex.what())); o.end(); saveCase(o); return; }
    Frame& F = *pF;
    o.begin("out.N", 2); o.i(F.N); o.end();
    writeKeys(o, "out.keysL", F.mvKeys); writeKeys(o, "out.keysR", F.mvKeysRight);
    int nl = (int)F.mvKeys.size();
    // mDescriptors is the vconcat of left and right rows after the constructor.
    writeMatRows(o, "out.descL", F.mDescriptors, 0, std::min(nl, F.mDescriptors.rows));
    writeMatRows(o, "out.descR", F.mDescriptorsRight, 0, F.mDescriptorsRight.rows);
    writePyramid(o, "out.pyrL", eL); writePyramid(o, "out.pyrR", eR);
    if (F.N > 0) {
        writeMatRows(o, "out.descAll", F.mDescriptors, 0, F.mDescriptors.rows);
        o.begin("out.split", 2); o.i(F.Nleft); o.i(F.Nright); o.i(F.monoLeft); o.i(F.monoRight); o.i(F.mnCloseMPs);
        o.i(F.mvKeysUn.size()); o.end();
        o.begin("out.Tlr", 1);
        o.m3(F.GetRelativePoseTlr_rotation()); o.v3(F.GetRelativePoseTlr_translation());
        Sophus::SE3f Trl = F.GetRelativePoseTrl();
        o.m3(Trl.rotationMatrix()); o.v3(Trl.translation());
        o.end();
        o.begin("out.uRight", 1); for (float v : F.mvuRight) o.f(v); o.end();
        o.begin("out.depth", 1); for (float v : F.mvDepth) o.f(v); o.end();
        o.begin("out.l2r", 2); for (int v : F.mvLeftToRightMatch) o.i(v); o.end();
        o.begin("out.r2l", 2); for (int v : F.mvRightToLeftMatch) o.i(v); o.end();
        o.begin("out.st3d", 0);
        for (int i = 0; i < F.Nleft; i++) if (F.mvLeftToRightMatch[i] >= 0) { o.i(i); o.v3(F.mvStereo3Dpoints[i]); }
        o.end();
        writeStatics(o, F);
        writeGrid(o, "out.grid", F.mGrid);
        writeGrid(o, "out.gridR", F.mGridRight);
        Lcg rng(seed);
        areaQueries(o, F, imL.cols, imL.rows, rng);
        poseTests(o, F, true, rng);
    }
    saveCase(o);
    delete pF;
}

static void runTumVi(const string& settingsPath, int nPer) {
    Frame::mbInitialComputations = true;
    Settings* s = new Settings(settingsPath, System::STEREO);
    GeometricCamera* c1 = s->camera1();
    GeometricCamera* c2 = s->camera2();
    cv::Mat D = s->needToUndistort() ? s->camera1DistortionCoef() : cv::Mat::zeros(4, 1, CV_32F);
    cv::Mat K = cv::Mat::eye(3, 3, CV_32F);
    K.at<float>(0, 0) = c1->getParameter(0); K.at<float>(1, 1) = c1->getParameter(1);
    K.at<float>(0, 2) = c1->getParameter(2); K.at<float>(1, 2) = c1->getParameter(3);
    float bf = s->bf(), thDepth = s->b() * s->thDepth();
    Sophus::SE3f Tlr = s->Tlr();
    cv::FileStorage fs(settingsPath, cv::FileStorage::READ);
    cv::Mat TlrMat = fs["Stereo.T_c1_c2"].mat();
    if (TlrMat.type() != CV_32F) TlrMat.convertTo(TlrMat, CV_32F);
    ORBextractor* eL = new ORBextractor(s->nFeatures(), s->scaleFactor(), s->nLevels(), s->initThFAST(), s->minThFAST());
    ORBextractor* eR = new ORBextractor(s->nFeatures(), s->scaleFactor(), s->nLevels(), s->initThFAST(), s->minThFAST());
    vector<string> ts = readLines(EX + "/Stereo/TUM_TimeStamps/dataset-room1_512.txt");
    string base = DS + "/tum-vi/dataset-room1_512_16/mav0/";
    cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(3.0, cv::Size(8, 8));
    cv::Mat firstL, firstR;
    for (int idx : spread((int)ts.size(), nPer)) {
        cv::Mat imL = cv::imread(base + "cam0/data/" + ts[idx] + ".png", cv::IMREAD_GRAYSCALE);
        cv::Mat imR = cv::imread(base + "cam1/data/" + ts[idx] + ".png", cv::IMREAD_GRAYSCALE);
        if (imL.empty() || imR.empty()) { fprintf(stderr, "missing image %s\n", ts[idx].c_str()); exit(1); }
        clahe->apply(imL, imL);
        clahe->apply(imR, imR);
        fisheyeCase("fisheye room1 " + ts[idx], imL, imR, s, eL, eR, K, D, bf, thDepth, c1, c2, Tlr, TlrMat, idx);
        if (firstL.empty()) { firstL = imL.clone(); firstR = imR.clone(); }
    }
    fisheyeCase("fisheye synthetic left=right", firstL, firstL.clone(), s, eL, eR, K, D, bf, thDepth, c1, c2, Tlr, TlrMat, 11);
    fisheyeCase("fisheye synthetic swapped", firstR, firstL, s, eL, eR, K, D, bf, thDepth, c1, c2, Tlr, TlrMat, 12);
    cv::Mat black = cv::Mat::zeros(firstL.size(), CV_8U);
    fisheyeCase("fisheye synthetic black", black, black.clone(), s, eL, eR, K, D, bf, thDepth, c1, c2, Tlr, TlrMat, 13);
}

// ---- RGB-D (TUM) ----
static void rgbdCase(const string& name, cv::Mat gray, cv::Mat depth16, Settings* s, ORBextractor* e, cv::Mat& K, cv::Mat& D,
                     float bf, float thDepth, float depthMapFactor, GeometricCamera* cam, uint64_t seed) {
    Out o; caseHeader(o, 2, name); writeOrb(o, s);
    writeCam(o, "in.cam1", cam, 4);
    o.begin("in.K", 1); o.f(K.at<float>(0, 0)); o.f(K.at<float>(1, 1)); o.f(K.at<float>(0, 2)); o.f(K.at<float>(1, 2)); o.end();
    o.begin("in.bf", 1); o.f(bf); o.end();
    o.begin("in.depthFactor", 1); o.f(s->depthMapFactor()); o.end();
    writeImage8(o, "in.left", gray);
    o.begin("in.depth", 0); o.i(depth16.cols); o.i(depth16.rows);
    for (int r = 0; r < depth16.rows; r++) o.raw(depth16.ptr<uint16_t>(r), depth16.cols * 2);
    o.end();
    // Tracking::GrabImageRGBD
    cv::Mat imDepth = depth16;
    if ((fabs(depthMapFactor - 1.0f) > 1e-5) || imDepth.type() != CV_32F)
        imDepth.convertTo(imDepth, CV_32F, depthMapFactor);
    {
        uint64_t h = 1469598103934665603ULL;
        for (int r = 0; r < imDepth.rows; r++) h = fnv(h, imDepth.ptr<float>(r), imDepth.cols * 4);
        o.begin("out.depthHash", 0); o.raw(&h, 8); o.end();
        o.begin("out.depthFactor", 1); o.f(depthMapFactor); o.end();
    }
    Frame F(gray, imDepth, 0.0, e, nullptr, K, D, bf, thDepth, cam);
    o.begin("out.N", 2); o.i(F.N); o.end();
    writeKeys(o, "out.keysL", F.mvKeys);
    writeMatRows(o, "out.descL", F.mDescriptors, 0, F.mDescriptors.rows);
    writePyramid(o, "out.pyrL", e);
    if (F.N > 0) {
        writeKeys(o, "out.keysUn", F.mvKeysUn);
        o.begin("out.uRight", 1); for (float v : F.mvuRight) o.f(v); o.end();
        o.begin("out.depth", 1); for (float v : F.mvDepth) o.f(v); o.end();
        writeStatics(o, F);
        writeGrid(o, "out.grid", F.mGrid);
        Lcg rng(seed);
        areaQueries(o, F, gray.cols, gray.rows, rng);
        poseTests(o, F, false, rng);
    }
    saveCase(o);
}

static void runTumRgbd(const string& seq, const string& yaml, const string& assoc, int nPer) {
    Frame::mbInitialComputations = true;
    Settings* s = new Settings(EX + "/RGB-D/" + yaml, System::RGBD);
    GeometricCamera* cam = s->camera1();
    cv::Mat D = s->needToUndistort() ? s->camera1DistortionCoef() : cv::Mat::zeros(4, 1, CV_32F);
    cv::Mat K = cv::Mat::eye(3, 3, CV_32F);
    K.at<float>(0, 0) = cam->getParameter(0); K.at<float>(1, 1) = cam->getParameter(1);
    K.at<float>(0, 2) = cam->getParameter(2); K.at<float>(1, 2) = cam->getParameter(3);
    float bf = s->bf(), thDepth = s->b() * s->thDepth();
    float depthMapFactor = s->depthMapFactor();
    if (fabs(depthMapFactor) < 1e-5) depthMapFactor = 1; else depthMapFactor = 1.0f / depthMapFactor;
    bool rgb = s->rgb();
    ORBextractor* e = new ORBextractor(s->nFeatures(), s->scaleFactor(), s->nLevels(), s->initThFAST(), s->minThFAST());
    vector<string> lines = readLines(EX + "/RGB-D/associations/" + assoc);
    string base = DS + "/tum-rgbd/" + seq + "/";
    cv::Mat firstG, firstD;
    for (int idx : spread((int)lines.size(), nPer)) {
        istringstream ss(lines[idx]); string t1, rgbF, t2, dF; ss >> t1 >> rgbF >> t2 >> dF;
        cv::Mat im = cv::imread(base + rgbF, cv::IMREAD_UNCHANGED);
        cv::Mat d = cv::imread(base + dF, cv::IMREAD_UNCHANGED);
        if (im.empty() || d.empty() || d.type() != CV_16U) { fprintf(stderr, "bad image %s\n", lines[idx].c_str()); exit(1); }
        cv::Mat gray = im;
        if (gray.channels() == 3) cv::cvtColor(gray, gray, rgb ? cv::COLOR_RGB2GRAY : cv::COLOR_BGR2GRAY);
        else if (gray.channels() == 4) cv::cvtColor(gray, gray, rgb ? cv::COLOR_RGBA2GRAY : cv::COLOR_BGRA2GRAY);
        rgbdCase("rgbd " + seq + " " + t1, gray, d, s, e, K, D, bf, thDepth, depthMapFactor, cam, idx);
        if (firstG.empty()) { firstG = gray.clone(); firstD = d.clone(); }
    }
    if (seq == "rgbd_dataset_freiburg1_desk") {
        rgbdCase("rgbd synthetic zero depth", firstG, cv::Mat::zeros(firstD.size(), CV_16U), s, e, K, D, bf, thDepth, depthMapFactor, cam, 21);
        rgbdCase("rgbd synthetic constant depth", firstG, cv::Mat(firstD.size(), CV_16U, cv::Scalar(7777)), s, e, K, D, bf, thDepth, depthMapFactor, cam, 22);
        rgbdCase("rgbd synthetic black", cv::Mat::zeros(firstG.size(), CV_8U), firstD, s, e, K, D, bf, thDepth, depthMapFactor, cam, 23);
    }
}


// ---------------------------------------------------------------------------------------------
// Targeted cases (adversarial review): branches and borders the real sequences do not reach.

static cv::Mat shiftCols(const cv::Mat& im, int sh) {  // out(x) = im(x + sh), zero outside
    cv::Mat o = cv::Mat::zeros(im.size(), im.type());
    if (sh >= 0) { if (sh < im.cols) im.colRange(sh, im.cols).copyTo(o.colRange(0, im.cols - sh)); }
    else im.colRange(0, im.cols + sh).copyTo(o.colRange(-sh, im.cols));
    return o;
}
static cv::Mat warpShift(const cv::Mat& im, double tx, double ty) {  // content moved by (tx, ty), bilinear
    cv::Mat M = (cv::Mat_<double>(2, 3) << 1, 0, tx, 0, 1, ty), o;
    cv::warpAffine(im, o, M, im.size(), cv::INTER_LINEAR, cv::BORDER_REFLECT_101);
    return o;
}

static void runStereoAdversarial(int& nThrew) {
    Frame::mbInitialComputations = true;
    Settings* s = new Settings(EX + "/Stereo/EuRoC.yaml", System::STEREO);
    GeometricCamera* cam = s->camera1();
    cv::Mat D = s->needToUndistort() ? s->camera1DistortionCoef() : cv::Mat::zeros(4, 1, CV_32F);
    cv::Mat K = cv::Mat::eye(3, 3, CV_32F);
    K.at<float>(0, 0) = cam->getParameter(0); K.at<float>(1, 1) = cam->getParameter(1);
    K.at<float>(0, 2) = cam->getParameter(2); K.at<float>(1, 2) = cam->getParameter(3);
    float bf = s->bf(), thDepth = s->b() * s->thDepth();
    vector<cv::Mat> L, R;  // L[0], L[1]: the base frames; L[2..]: more frames for the large scale factors
    const char* seqs[2][2] = {{"MH_01_easy", "MH01.txt"}, {"V1_01_easy", "V101.txt"}};
    for (int pass = 0; pass < 7; pass++) for (auto& q : seqs) {
        vector<string> ts = readLines(EX + "/Stereo/EuRoC_TimeStamps/" + q[1]);
        string base = DS + "/euroc/" + q[0] + "/mav0/";
        int idx = pass == 0 ? (int)ts.size() / 3 : (int)((long)pass * ts.size() / 7) - 1;
        cv::Mat imL = cv::imread(base + "cam0/data/" + ts[idx] + ".png", cv::IMREAD_UNCHANGED);
        cv::Mat imR = cv::imread(base + "cam1/data/" + ts[idx] + ".png", cv::IMREAD_UNCHANGED);
        cv::Mat rL, rR;
        cv::remap(imL, rL, s->M1l(), s->M2l(), cv::INTER_LINEAR);
        cv::remap(imR, rR, s->M1r(), s->M2r(), cv::INTER_LINEAR);
        L.push_back(rL); R.push_back(rR);
    }
    // extractor variants: Settings', many weak corners, scale 1.5, and the large scale factors 2.0
    // and 2.5 where a right keypoint one level finer can lie within 11 px of the level's right
    // border (the `endu >= cols` exit) or, for 2.5, within 10 px of its left border (rowRange /
    // colRange throw in the C++, the port skips the keypoint). With 1.2 neither can happen.
    const float orbs[][5] = {{(float)s->nFeatures(), (float)s->nLevels(), (float)s->initThFAST(), (float)s->minThFAST(), s->scaleFactor()},
                             {4000, 8, 7, 3, 1.2f}, {1500, 6, 20, 7, 1.5f}, {3000, 4, 10, 5, 2.0f}, {3000, 3, 10, 5, 2.5f}};
    uint64_t seed = 300;
    for (int v = 0; v < 5; v++) {
        gOrbOverride = true; for (int k = 0; k < 5; k++) gOrb[k] = orbs[v][k];
        ORBextractor eL((int)orbs[v][0], orbs[v][4], (int)orbs[v][1], (int)orbs[v][2], (int)orbs[v][3]);
        ORBextractor eR((int)orbs[v][0], orbs[v][4], (int)orbs[v][1], (int)orbs[v][2], (int)orbs[v][3]);
        string tag = "stereo synthetic adv orb" + to_string(v) + " ";
        for (size_t f = 0; f < (v >= 3 ? L.size() : 2); f++) {
            string fn = tag + "frame" + to_string(f) + " ";
            stereoCase(fn + "real pair", L[f], R[f], s, &eL, &eR, K, D, bf, thDepth, cam, seed++);
            if ((v == 0 || v == 3) && f < 2) {
                // right black: no candidates anywhere, empty vDistIdx (the C++ reads its median out of range)
                stereoCase(fn + "right black", L[f], cv::Mat::zeros(L[f].size(), CV_8U), s, &eL, &eR, K, D, bf, thDepth, cam, seed++);
                // disparity near maxD = bf / b = fx (435 px): the minU window and `disparity < maxD`
                for (int sh : {150, 430, 433, 434, 435, 436, 438})
                    stereoCase(fn + "right = left shifted " + to_string(sh), L[f], shiftCols(L[f], sh), s, &eL, &eR, K, D, bf, thDepth, cam, seed++);
                // sub-pixel shifts around 0: negative disparities, `disparity <= 0`
                for (double tx : {-0.6, -0.25, 0.25, 0.5, 1.0})
                    stereoCase(fn + "right = left warped " + to_string(tx), L[f], warpShift(L[f], tx, 0.0), s, &eL, &eR, K, D, bf, thDepth, cam, seed++);
                // vertical offsets: the row band (2 * scale factor) and its edge
                for (double ty : {1.6, 2.4, 6.0})
                    stereoCase(fn + "right = left warped dy " + to_string(ty), L[f], warpShift(L[f], -12.0, ty), s, &eL, &eR, K, D, bf, thDepth, cam, seed++);
            }
        }
    }
    gOrbOverride = false;
    Frame::mbInitialComputations = true;
}

// ---- fisheye: lapping areas, empty sides ----
static void runFisheyeAdversarial(const string& settingsPath) {
    Frame::mbInitialComputations = true;
    Settings* s = new Settings(settingsPath, System::STEREO);
    KannalaBrandt8* c1 = static_cast<KannalaBrandt8*>(s->camera1());
    KannalaBrandt8* c2 = static_cast<KannalaBrandt8*>(s->camera2());
    cv::Mat D = s->needToUndistort() ? s->camera1DistortionCoef() : cv::Mat::zeros(4, 1, CV_32F);
    cv::Mat K = cv::Mat::eye(3, 3, CV_32F);
    K.at<float>(0, 0) = c1->getParameter(0); K.at<float>(1, 1) = c1->getParameter(1);
    K.at<float>(0, 2) = c1->getParameter(2); K.at<float>(1, 2) = c1->getParameter(3);
    float bf = s->bf(), thDepth = s->b() * s->thDepth();
    Sophus::SE3f Tlr = s->Tlr();
    cv::FileStorage fs(settingsPath, cv::FileStorage::READ);
    cv::Mat TlrMat = fs["Stereo.T_c1_c2"].mat();
    if (TlrMat.type() != CV_32F) TlrMat.convertTo(TlrMat, CV_32F);
    ORBextractor* eL = new ORBextractor(s->nFeatures(), s->scaleFactor(), s->nLevels(), s->initThFAST(), s->minThFAST());
    ORBextractor* eR = new ORBextractor(s->nFeatures(), s->scaleFactor(), s->nLevels(), s->initThFAST(), s->minThFAST());
    vector<string> ts = readLines(EX + "/Stereo/TUM_TimeStamps/dataset-room1_512.txt");
    string base = DS + "/tum-vi/dataset-room1_512_16/mav0/";
    cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(3.0, cv::Size(8, 8));
    const vector<int> lap1 = c1->mvLappingArea, lap2 = c2->mvLappingArea;
    auto setLap = [&](int a, int b, int c, int d) { c1->mvLappingArea = {a, b}; c2->mvLappingArea = {c, d}; };
    uint64_t seed = 500;
    for (int f = 0; f < 4; f++) {
        int idx = (int)((long)(f + 1) * ts.size() / 5);
        cv::Mat imL = cv::imread(base + "cam0/data/" + ts[idx] + ".png", cv::IMREAD_GRAYSCALE);
        cv::Mat imR = cv::imread(base + "cam1/data/" + ts[idx] + ".png", cv::IMREAD_GRAYSCALE);
        clahe->apply(imL, imL); clahe->apply(imR, imR);
        string fn = "fisheye synthetic adv frame" + to_string(f) + " ";
        // partial lapping areas: monoLeft, monoRight > 0, the index offsets of the matches
        setLap(150, 511, 0, 360);
        fisheyeCase(fn + "lap L[150,511] R[0,360]", imL, imR, s, eL, eR, K, D, bf, thDepth, c1, c2, Tlr, TlrMat, seed++);
        setLap(300, 420, 90, 210);
        fisheyeCase(fn + "lap L[300,420] R[90,210]", imL, imR, s, eL, eR, K, D, bf, thDepth, c1, c2, Tlr, TlrMat, seed++);
        // right lapping area with exactly 0, 1 and 2 keypoints (knnMatch with K = 0, 1, 2)
        vector<cv::KeyPoint> kr; cv::Mat dr; vector<int> lap0 = {0, 0};
        (*eR)(imR, cv::Mat(), kr, dr, lap0);
        vector<float> xs; for (auto& k : kr) xs.push_back(k.pt.x);
        sort(xs.begin(), xs.end());
        for (int want = 0; want <= 2 && (size_t)want < xs.size(); want++) {
            // smallest integer bound e with exactly `want` keypoints at x <= e
            int e = want == 0 ? (int)floor(xs[0]) - 1 : (int)ceil(xs[want - 1]);
            int cnt = 0; for (float x : xs) if (x <= e && x >= 0) cnt++;
            if (e < 0 || cnt != want) { fprintf(stderr, "fisheye adv: no bound for %d right keypoints\n", want); continue; }
            setLap(0, 511, 0, e);
            fisheyeCase(fn + "right lap [0," + to_string(e) + "] (" + to_string(want) + " kps)", imL, imR, s, eL, eR, K, D, bf, thDepth, c1, c2, Tlr, TlrMat, seed++);
        }
        // empty left lapping area: knnMatch with an empty query
        setLap(0, 3, 0, 511);
        fisheyeCase(fn + "left lap [0,3]", imL, imR, s, eL, eR, K, D, bf, thDepth, c1, c2, Tlr, TlrMat, seed++);
        setLap(lap1[0], lap1[1], lap2[0], lap2[1]);
        if (f == 0) {
            cv::Mat black = cv::Mat::zeros(imL.size(), CV_8U);
            fisheyeCase(fn + "right black", imL, black, s, eL, eR, K, D, bf, thDepth, c1, c2, Tlr, TlrMat, seed++);
            fisheyeCase(fn + "left black", black, imR, s, eL, eR, K, D, bf, thDepth, c1, c2, Tlr, TlrMat, seed++);
        }
    }
    setLap(lap1[0], lap1[1], lap2[0], lap2[1]);
    Frame::mbInitialComputations = true;
}

// ---- RGB-D: distorted keypoints (mvKeysUn != mvKeys, bounds from ComputeImageBounds), float depth ----
static void rgbdAdvCase(const string& name, cv::Mat gray, cv::Mat depth32, Settings* s, ORBextractor* e, cv::Mat& K,
                        cv::Mat& D, float bf, float thDepth, GeometricCamera* cam, uint64_t seed) {
    Frame::mbInitialComputations = true;
    Out o; caseHeader(o, 2, name); writeOrb(o, s);
    writeCam(o, "in.cam1", cam, 4);
    o.begin("in.K", 1); o.f(K.at<float>(0, 0)); o.f(K.at<float>(1, 1)); o.f(K.at<float>(0, 2)); o.f(K.at<float>(1, 2)); o.end();
    o.begin("in.bf", 1); o.f(bf); o.end();
    writeImage8(o, "in.left", gray);
    o.begin("in.depth32", 0); o.i(depth32.cols); o.i(depth32.rows);
    for (int r = 0; r < depth32.rows; r++) o.raw(depth32.ptr<float>(r), depth32.cols * 4);
    o.end();
    Frame F(gray, depth32, 0.0, e, nullptr, K, D, bf, thDepth, cam);
    o.begin("out.N", 2); o.i(F.N); o.end();
    writeKeys(o, "out.keysL", F.mvKeys);
    writeMatRows(o, "out.descL", F.mDescriptors, 0, F.mDescriptors.rows);
    writePyramid(o, "out.pyrL", e);
    if (F.N > 0) {
        // UndistortKeyPoints and ComputeImageBounds are not part of this block: their C++ results are inputs.
        writeKeys(o, "in.keysUn", F.mvKeysUn);
        o.begin("in.statics", 1);
        o.f(Frame::fx); o.f(Frame::fy); o.f(Frame::cx); o.f(Frame::cy); o.f(Frame::invfx); o.f(Frame::invfy);
        o.f(Frame::mnMinX); o.f(Frame::mnMaxX); o.f(Frame::mnMinY); o.f(Frame::mnMaxY);
        o.f(Frame::mfGridElementWidthInv); o.f(Frame::mfGridElementHeightInv); o.f(F.mb);
        o.end();
        o.begin("out.uRight", 1); for (float v : F.mvuRight) o.f(v); o.end();
        o.begin("out.depth", 1); for (float v : F.mvDepth) o.f(v); o.end();
        writeGrid(o, "out.grid", F.mGrid);
        Lcg rng(seed);
        areaQueries(o, F, gray.cols, gray.rows, rng);
        poseTests(o, F, false, rng);
    }
    saveCase(o);
    Frame::mbInitialComputations = true;
}

static void runRgbdAdversarial() {
    Settings* s = new Settings(EX + "/RGB-D/TUM1.yaml", System::RGBD);
    GeometricCamera* cam = s->camera1();
    // Settings gives no distortion for RGB-D; these cases pass TUM1's k1 k2 p1 p2 k3 as the old
    // parameter loader (Tracking::ParseCamParamFile) would, so that mvKeysUn differs from mvKeys.
    cv::FileStorage fs(EX + "/RGB-D/TUM1.yaml", cv::FileStorage::READ);
    cv::Mat D(5, 1, CV_32F);
    D.at<float>(0) = (float)fs["Camera1.k1"].real(); D.at<float>(1) = (float)fs["Camera1.k2"].real();
    D.at<float>(2) = (float)fs["Camera1.p1"].real(); D.at<float>(3) = (float)fs["Camera1.p2"].real();
    D.at<float>(4) = (float)fs["Camera1.k3"].real();
    cv::Mat K = cv::Mat::eye(3, 3, CV_32F);
    K.at<float>(0, 0) = cam->getParameter(0); K.at<float>(1, 1) = cam->getParameter(1);
    K.at<float>(0, 2) = cam->getParameter(2); K.at<float>(1, 2) = cam->getParameter(3);
    float bf = s->bf(), thDepth = s->b() * s->thDepth();
    float dmf = 1.0f / s->depthMapFactor();
    vector<string> lines = readLines(EX + "/RGB-D/associations/fr1_desk.txt");
    string base = DS + "/tum-rgbd/rgbd_dataset_freiburg1_desk/";
    uint64_t seed = 700;
    for (int f = 0; f < 4; f++) {
        int idx = (int)((long)(f * 2 + 1) * lines.size() / 9);
        istringstream ss(lines[idx]); string t1, rgbF, t2, dF; ss >> t1 >> rgbF >> t2 >> dF;
        cv::Mat im = cv::imread(base + rgbF, cv::IMREAD_UNCHANGED), d16 = cv::imread(base + dF, cv::IMREAD_UNCHANGED);
        cv::Mat gray; cv::cvtColor(im, gray, s->rgb() ? cv::COLOR_RGB2GRAY : cv::COLOR_BGR2GRAY);
        cv::Mat d32; d16.convertTo(d32, CV_32F, dmf);
        // many keypoints, also on the image border where undistortion leaves the grid
        for (int v = 0; v < 2; v++) {
            ORBextractor e(v == 0 ? s->nFeatures() : 4000, s->scaleFactor(), s->nLevels(), v == 0 ? s->initThFAST() : 7, v == 0 ? s->minThFAST() : 3);
            gOrbOverride = true;
            gOrb[0] = v == 0 ? (float)s->nFeatures() : 4000.f; gOrb[1] = (float)s->nLevels();
            gOrb[2] = v == 0 ? (float)s->initThFAST() : 7.f; gOrb[3] = v == 0 ? (float)s->minThFAST() : 3.f; gOrb[4] = s->scaleFactor();
            rgbdAdvCase("rgbd synthetic adv distorted frame" + to_string(f) + " orb" + to_string(v), gray, d32, s, &e, K, D, bf, thDepth, cam, seed++);
            if (f == 0) {
                // float depth as an app would pass it (CV_32F, factor 1, no conversion), with
                // special values: NaN, -1, -0, +inf, denormal, huge
                cv::Mat dz = d32.clone();
                const float sp[] = {std::numeric_limits<float>::quiet_NaN(), -1.f, -0.f, std::numeric_limits<float>::infinity(), 1e-42f, 1e30f, 1e-3f};
                Lcg r(9);
                for (int y = 0; y < dz.rows; y++) for (int x = 0; x < dz.cols; x++) if (r.ui(3) == 0) dz.at<float>(y, x) = sp[r.ui(7)];
                rgbdAdvCase("rgbd synthetic adv float depth special values orb" + to_string(v), gray, dz, s, &e, K, D, bf, thDepth, cam, seed++);
            }
            gOrbOverride = false;
        }
    }
    Frame::mbInitialComputations = true;
}


// ---- Frame::ComputeStereoMatches on hand-made keypoints, descriptors and pyramids ----
// Reaches what extractor keypoints with scale factor 1.2 cannot: the `endu >= cols` exit, keypoints
// a few px from the level borders, descriptor distances at TH_HIGH / thOrbDist, equal distances
// (first candidate wins), flat patches (equal SAD), disparities beyond maxD. Keypoints whose patch
// would leave the level (the C++ throws) are not generated.
static void runStereoUnit() {
    for (int id = 0; id < 48; id++) {
        Lcg rng(9000 + id);
        const float sf = id % 4 == 3 ? 2.0f : 1.2f;
        const int nLevels = sf > 1.5f ? 3 : 4 + (id % 3);  // every level at least 40 x 25 px
        ORBextractor eL(500, sf, nLevels, 20, 7), eR(500, sf, nLevels, 20, 7);
        const int W = 160 + rng.ui(80), H = 100 + rng.ui(40);
        // pyramids: smooth random texture (flat for some cases), right = left moved by d0 px plus noise
        const int d0 = rng.ui(12);
        const bool flat = id % 8 == 5;
        vector<float> scale(nLevels), inv(nLevels);
        scale[0] = 1.0f; for (int l = 1; l < nLevels; l++) scale[l] = scale[l - 1] * sf;
        for (int l = 0; l < nLevels; l++) inv[l] = 1.0f / scale[l];
        for (int l = 0; l < nLevels; l++) {
            int w = cvRound(W * inv[l]), h = cvRound(H * inv[l]);
            cv::Mat a(h, w + 16, CV_8U);
            for (int y = 0; y < h; y++) for (int x = 0; x < w + 16; x++) a.at<uint8_t>(y, x) = flat ? 90 : (uint8_t)rng.ui(256);
            if (!flat) cv::GaussianBlur(a, a, cv::Size(5, 5), 1.5);
            cv::Mat li = a.colRange(8, 8 + w).clone();
            int dl = std::min(8, (int)(d0 * inv[l]));
            cv::Mat ri = a.colRange(8 + dl, 8 + dl + w).clone();  // right(x) = left(x + d)
            if (!flat) for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) ri.at<uint8_t>(y, x) = cv::saturate_cast<uint8_t>(ri.at<uint8_t>(y, x) + rng.ui(5) - 2);
            eL.mvImagePyramid[l] = li; eR.mvImagePyramid[l] = ri;
        }
        auto lw = [&](int l) { return eL.mvImagePyramid[l].cols; };
        auto lh = [&](int l) { return eL.mvImagePyramid[l].rows; };
        // keypoints: left patches inside their level; right keypoints >= 10.5 px (at every level
        // they can be compared on) from the left border, anywhere up to the right border
        const int nL = 60 + rng.ui(200), nR = 60 + rng.ui(200);
        vector<cv::KeyPoint> kl, kr;
        cv::Mat dL(nL, 32, CV_8U), dR(nR, 32, CV_8U);
        for (int i = 0; i < nL; i++) {
            int l = rng.ui(nLevels);
            float x = rng.uf(5.5f, lw(l) - 6.5f), y = rng.uf(5.5f, lh(l) - 6.5f);
            if (rng.ui(4) == 0) x = std::floor(x) + (rng.ui(2) ? 0.5f : 0.0f);  // halves: rounding of scaleduL
            cv::KeyPoint k(x * scale[l], y * scale[l], 7.f, 0.f, 0.f, l);
            kl.push_back(k);
            for (int c = 0; c < 32; c++) dL.at<uint8_t>(i, c) = (uint8_t)rng.next();
        }
        // left keypoints sorted by x, to put some right keypoints next to the right-most ones
        vector<int> byX(nL); for (int i = 0; i < nL; i++) byX[i] = i;
        std::sort(byX.begin(), byX.end(), [&](int a, int b) { return kl[a].pt.x > kl[b].pt.x; });
        vector<int> srcOf(nR);
        for (int j = 0; j < nR; j++) {
            cv::KeyPoint k;
            float r2;
            const int tries = 50;
            for (int t = 0; t < tries; t++) {
                int l = rng.ui(nLevels);
                const bool border = rng.ui(5) == 0;
                srcOf[j] = border ? byX[rng.ui(std::min(nL, 6))] : rng.ui(nL);
                k = kl[srcOf[j]];  // near a left keypoint (same row band), with a disparity
                k.octave = std::max(0, std::min(nLevels - 1, k.octave + rng.ui(3) - 1));
                k.pt.x = k.pt.x - (float)d0 + rng.uf(-3.f, 3.f) * scale[k.octave];
                if (border) k.pt.x = kl[srcOf[j]].pt.x - rng.uf(0.f, 3.f);   // close to the right border
                k.pt.y = k.pt.y + rng.uf(-2.f, 2.f) * scale[k.octave];
                if (rng.ui(10) == 0) k.pt.y = k.pt.y + 2.f * scale[k.octave] + rng.uf(-1.f, 1.f);  // band edge
                r2 = 2.0f * scale[k.octave];
                bool ok = k.pt.y - r2 >= 0 && std::ceil(k.pt.y + r2) < H && k.pt.x < lw(0) - 0.5f;
                for (int ll = std::max(0, k.octave - 1); ll <= std::min(nLevels - 1, k.octave + 1); ll++)
                    if (std::round(k.pt.x * inv[ll]) < 10.f) ok = false;
                if (ok) break;
                if (t == tries - 1) { k.pt = cv::Point2f(lw(0) * 0.5f, H * 0.5f); k.octave = 0; }
                (void)l;
            }
            kr.push_back(k);
        }
        // right descriptors: a left descriptor with b flipped bits (b around TH_LOW..TH_HIGH), equal ones
        for (int j = 0; j < nR; j++) {
            int src = rng.ui(3) ? srcOf[j] : rng.ui(nL);
            int nb = rng.ui(5) == 0 ? rng.ui(120) : (int[]){0, 3, 74, 75, 76, 99, 100}[rng.ui(7)];
            for (int c = 0; c < 32; c++) dR.at<uint8_t>(j, c) = dL.at<uint8_t>(src, c);
            vector<int> bits(256); for (int b = 0; b < 256; b++) bits[b] = b;
            for (int b = 0; b < nb; b++) { int q = b + rng.ui(256 - b); std::swap(bits[b], bits[q]); dR.at<uint8_t>(j, bits[b] / 8) ^= (uint8_t)(1 << (bits[b] % 8)); }
            if (j > 0 && rng.ui(8) == 0) { dR.row(j - 1).copyTo(dR.row(j)); kr[j].pt.y = kr[j - 1].pt.y; kr[j].octave = kr[j - 1].octave; }  // equal distance, same row
        }
        Frame F;
        F.N = nL; F.mvKeys = kl; F.mvKeysRight = kr; F.mDescriptors = dL; F.mDescriptorsRight = dR;
        F.mpORBextractorLeft = &eL; F.mpORBextractorRight = &eR;
        F.mvScaleFactors = scale; F.mvInvScaleFactors = inv;
        F.mbf = 40.f; F.mb = id % 2 ? 0.5f : 0.2f;  // maxD = 80 or 200 px
        Out o; caseHeader(o, 4, "stereo unit " + to_string(id) + (flat ? " flat" : "") + " scale " + to_string(sf));
        o.begin("in.scales", 1); for (int l = 0; l < nLevels; l++) { o.f(scale[l]); o.f(inv[l]); } o.end();
        o.begin("in.mb", 1); o.f(F.mb); o.f(F.mbf); o.end();
        writeKeys(o, "in.keysL", kl); writeKeys(o, "in.keysR", kr);
        writeMatRows(o, "in.descL", dL, 0, nL); writeMatRows(o, "in.descR", dR, 0, nR);
        o.begin("in.pyr", 0);
        for (int l = 0; l < nLevels; l++) for (ORBextractor* e : {&eL, &eR}) {
            const cv::Mat& m = e->mvImagePyramid[l]; o.i(m.cols); o.i(m.rows);
            for (int y = 0; y < m.rows; y++) o.raw(m.ptr<uint8_t>(y), m.cols);
        }
        o.end();
        try {
            F.ComputeStereoMatches();
            o.begin("out.uRight", 1); for (float v : F.mvuRight) o.f(v); o.end();
            o.begin("out.depth", 1); for (float v : F.mvDepth) o.f(v); o.end();
        } catch (const std::exception& ex) { o.begin("in.threw", 0); o.raw(ex.what(), strlen(ex.what())); o.end(); }
        F.mpORBextractorLeft = F.mpORBextractorRight = nullptr;
        saveCase(o);
    }
}


// ---- Frame::AssignFeaturesToGrid / GetFeaturesInArea on hand-made keypoints ----
// Keypoints outside the bounds, on half-cell boundaries (std::round half away from zero, -0.4
// rounding to cell 0), with image bounds that do not start at 0 (distorted cameras), one camera or two.
static void runGridUnit() {
    const float saved[6] = {Frame::mnMinX, Frame::mnMaxX, Frame::mnMinY, Frame::mnMaxY, Frame::mfGridElementWidthInv, Frame::mfGridElementHeightInv};
    for (int id = 0; id < 16; id++) {
        Lcg rng(12000 + id);
        Frame::mnMinX = id % 2 ? -7.3f : 0.f; Frame::mnMaxX = id % 2 ? 650.2f : 640.f;
        Frame::mnMinY = id % 2 ? -3.1f : 0.f; Frame::mnMaxY = id % 2 ? 489.6f : 480.f;
        Frame::mfGridElementWidthInv = static_cast<float>(FRAME_GRID_COLS) / (Frame::mnMaxX - Frame::mnMinX);
        Frame::mfGridElementHeightInv = static_cast<float>(FRAME_GRID_ROWS) / (Frame::mnMaxY - Frame::mnMinY);
        const bool two = id >= 8;
        auto gen = [&](int n) {
            vector<cv::KeyPoint> v;
            for (int i = 0; i < n; i++) {
                float x = rng.uf(Frame::mnMinX - 25.f, Frame::mnMaxX + 25.f), y = rng.uf(Frame::mnMinY - 25.f, Frame::mnMaxY + 25.f);
                int m = rng.ui(6);
                if (m == 0) x = Frame::mnMinX + ((float)rng.ui(FRAME_GRID_COLS + 2) - 1.5f) / Frame::mfGridElementWidthInv;   // half cells
                if (m == 1) y = Frame::mnMinY + ((float)rng.ui(FRAME_GRID_ROWS + 2) - 1.5f) / Frame::mfGridElementHeightInv;
                if (m == 2) x = Frame::mnMinX - rng.uf(0.f, 0.6f) / Frame::mfGridElementWidthInv;                          // -0.6 .. 0 cells
                v.push_back(cv::KeyPoint(x, y, 7.f, 0.f, 0.f, rng.ui(8)));
            }
            return v;
        };
        Frame F;
        int nl = 300 + rng.ui(300), nr = two ? 200 + rng.ui(300) : 0;
        vector<cv::KeyPoint> kl = gen(nl), kr = gen(nr), ku = gen(nl);
        F.mvKeys = kl; F.mvKeysRight = kr; F.mvKeysUn = two ? kl : ku;
        F.Nleft = two ? nl : -1; F.Nright = two ? nr : -1; F.N = nl + nr;
        F.AssignFeaturesToGrid();
        Out o; caseHeader(o, 5, "grid unit " + to_string(id) + (two ? " two cameras" : " one camera"));
        o.begin("in.statics", 1);
        o.f(Frame::mnMinX); o.f(Frame::mnMaxX); o.f(Frame::mnMinY); o.f(Frame::mnMaxY); o.f(Frame::mfGridElementWidthInv); o.f(Frame::mfGridElementHeightInv);
        o.end();
        o.begin("in.split", 2); o.i(F.N); o.i(F.Nleft); o.end();
        writeKeys(o, "in.keysL", kl); writeKeys(o, "in.keysR", kr); writeKeys(o, "in.keysUn", F.mvKeysUn);
        writeGrid(o, "out.grid", F.mGrid);
        if (two) writeGrid(o, "out.gridR", F.mGridRight);
        areaQueries(o, F, 640, 480, rng);
        saveCase(o);
    }
    Frame::mnMinX = saved[0]; Frame::mnMaxX = saved[1]; Frame::mnMinY = saved[2]; Frame::mnMaxY = saved[3];
    Frame::mfGridElementWidthInv = saved[4]; Frame::mfGridElementHeightInv = saved[5];
}

// ---- cv::BFMatcher(NORM_HAMMING).knnMatch ----
static void runKnnUnit() {
    int id = 0;
    for (int nq : {0, 1, 7, 60})
        for (int nt : {0, 1, 2, 3, 60})
            for (int k : {1, 2, 3})
                for (int lowEntropy = 0; lowEntropy < 2; lowEntropy++) {
                    Lcg rng(4000 + id);
                    cv::Mat q(nq, 32, CV_8U), t(nt, 32, CV_8U);
                    const uint8_t few[] = {0x00, 0x01, 0x03, 0x80};  // few distinct bytes: many equal distances
                    for (int r = 0; r < nq; r++) for (int c = 0; c < 32; c++) q.at<uint8_t>(r, c) = lowEntropy ? few[rng.ui(4)] : (uint8_t)rng.next();
                    for (int r = 0; r < nt; r++) for (int c = 0; c < 32; c++) t.at<uint8_t>(r, c) = lowEntropy ? few[rng.ui(4)] : (uint8_t)rng.next();
                    // nt == 0 as a 0 x 32 Mat (rowRange of non-empty descriptors) and, for lowEntropy, as
                    // the 0 x 0 Mat ORBextractor leaves when an image has no keypoints
                    if (nt == 0 && lowEntropy) t = cv::Mat();
                    Out o;
                    caseHeader(o, 3, "knn nq " + to_string(nq) + " nt " + to_string(nt) + (nt == 0 && lowEntropy ? " (0x0)" : "") + " k " + to_string(k) + (lowEntropy ? " ties" : ""));
                    o.begin("in.q", 0); for (int r = 0; r < nq; r++) o.raw(q.ptr<uint8_t>(r), 32); o.end();
                    o.begin("in.t", 0); for (int r = 0; r < nt; r++) o.raw(t.ptr<uint8_t>(r), 32); o.end();
                    o.begin("in.k", 2); o.i(k); o.end();
                    o.begin("in.tcols", 2); o.i(t.cols); o.end();
                    cv::BFMatcher bfm(cv::NORM_HAMMING);
                    vector<vector<cv::DMatch>> m;
                    try {
                        bfm.knnMatch(q, t, m, k);
                        o.begin("out.knn", 0);
                        o.i(m.size());
                        for (auto& v : m) { o.i(v.size()); for (auto& d : v) { o.i(d.queryIdx); o.i(d.trainIdx); o.i(d.imgIdx); o.f(d.distance); } }
                        o.end();
                    } catch (const std::exception& ex) { o.begin("in.threw", 0); o.raw(ex.what(), strlen(ex.what())); o.end(); }
                    saveCase(o);
                    id++;
                }
}

int main(int argc, char** argv) {
    if (argc < 4) { fprintf(stderr, "usage: stereo_oracle <workdir> <framesPerSequence> <Stereo_TUM-VI.yaml>\n"); return 1; }
    workdir = argv[1];
    int nPer = atoi(argv[2]);
    string tumvi = argv[3];
    cv::setNumThreads(1);
    gMap = new Map();
    runEuroc("MH_01_easy", EX + "/Stereo/EuRoC_TimeStamps/MH01.txt", nPer);
    runEuroc("V1_01_easy", EX + "/Stereo/EuRoC_TimeStamps/V101.txt", nPer);
    runTumVi(tumvi, nPer);
    runTumRgbd("rgbd_dataset_freiburg1_desk", "TUM1.yaml", "fr1_desk.txt", nPer);
    runTumRgbd("rgbd_dataset_freiburg3_long_office_household", "TUM3.yaml", "fr3_office.txt", nPer);
    int nThrew = 0;
    runStereoAdversarial(nThrew);
    runFisheyeAdversarial(tumvi);
    runRgbdAdversarial();
    runKnnUnit();
    runStereoUnit();
    runGridUnit();
    ofstream(workdir + "/cases.txt") << nCases << "\n";
    fprintf(stderr, "oracle: %d cases written to %s\n", nCases, workdir.c_str());
    return 0;
}
