//
//  stereo_oracle.cpp  (scripts/oss_check/frame)
//  phonevio: C++ oracle of the frame check's stereo part (OrbSlamSwift Frame.swift: the stereo,
//  RGB-D and two-camera constructors, OrbSlamSwift/README.md E1-E5), second stage after scripts/stereo_check's
//  oracle.
//
//  It reads the case files that scripts/stereo_check/oracle.cpp wrote (images as the C++ System
//  prepares them: EuRoC rectified with Settings' maps, TUM-VI with CLAHE, TUM RGB-D grey + depth;
//  extractor settings, cameras, K, bf, lapping areas, Tlr) and runs the ORIGINAL classes of the
//  C++ ORB-SLAM3 build (liborbslam3.a) on them, as Tracking uses a Frame over its life:
//    A = Frame(...)                 first frame (mbInitialComputations = true, pPrevF = NULL),
//                                   every member dumped, ComputeBoW
//    A.SetPose, A.SetVelocity, then the static calibration members perturbed (not fx: see below)
//    B = Frame(..., pPrevF = &A)    statics kept (mbInitialComputations = false), velocity taken
//                                   over; every member dumped; GetFeaturesInArea (random queries,
//                                   both cameras), SetPose, UnprojectStereo / UnprojectStereoFishEye
//    B.ComputeBoW, some outliers / viewer entries set, C = Frame(B) (copy constructor): every
//                                   member dumped, BoW, GetFeaturesInArea (both cameras)
//    random map points MapPoint(Pos, Map*, &C, idxF) (left and, for fisheye, right indices),
//                                   with reversed / random normals and shrunk distances, and
//                                   C.isInFrustum under four random poses (C.SetPose).
//  The random inputs (poses, velocity, queries, map points) are generated here and written as
//  "in.*" sections; main.swift (stereo/main.swift) reads them, runs the port's Frame the same way
//  and compares every "out.*" section byte for byte.
//  The stereo constructor calls ComputeStereoMatches before it sets mb (it reads an uninitialised
//  member, maxD = mbf / mb). As scripts/stereo_check does, A and B are built in storage whose mb
//  already holds bf / K(0,0), the value a reused Frame slot holds in Tracking; the port passes
//  mb = mbf / K(0,0) (FrameStereo.swift). That is why fx is not among the perturbed statics.
//  Values the C++ leaves uninitialised are not written: for N == 0 everything after the early
//  return (mb, Nleft / Nright of stereo and RGB-D, ...); mnCloseMPs of stereo / RGB-D frames;
//  mRlr / mtlr of frames with one camera; mbIsSet of a fisheye frame before SetPose; mVw without a
//  velocity (except the zero the stereo / RGB-D constructors set without pPrevF); mpLastKeyFrame,
//  mnDataset; unmatched mvStereo3Dpoints.
//
//  Usage (run by build.sh stereo):  frame_stereo_oracle <ORBvoc.bin> <workdir> <TUM1.yaml>
//  reads <workdir>/cases.txt and case_<k>.bin, writes <workdir>/ext_<k>.bin (no file for the
//  targeted unit cases of stereo_check, modes >= 3, and for cases where its C++ threw).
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
#include <cstdlib>
#include <cmath>
#include <string>
#include <vector>
#include <map>
#include <mutex>
#include <opencv2/core/core.hpp>
#include <Eigen/Core>
#include <sophus/se3.hpp>
// Read access to private members (pose matrices, mTlr ...). The class layout does not depend on
// access specifiers.
#define private public
#define protected public
#include "Frame.h"
#include "MapPoint.h"
#include "Map.h"
#include "ORBVocabulary.h"
#include "ORBextractor.h"
#include "Converter.h"
#include "CameraModels/Pinhole.h"
#include "CameraModels/KannalaBrandt8.h"
#undef private
#undef protected

using namespace std;
using namespace ORB_SLAM3;

// ---------------------------------------------------------------------------------------------
// IO

static bool readAll(const string& p, vector<uint8_t>& out) {
    FILE* f = fopen(p.c_str(), "rb");
    if (!f) return false;
    fseek(f, 0, SEEK_END); long n = ftell(f); fseek(f, 0, SEEK_SET);
    out.resize(n);
    size_t r = n > 0 ? fread(out.data(), 1, n, f) : 0;
    fclose(f);
    return (long)r == n;
}

/// The sections of one stereo_check case file (int32 name length, name, int32 kind, int32 bytes, payload).
static map<string, vector<uint8_t>> readSections(const string& p) {
    vector<uint8_t> b;
    if (!readAll(p, b)) { fprintf(stderr, "cannot read %s\n", p.c_str()); exit(2); }
    map<string, vector<uint8_t>> s;
    size_t off = 0;
    auto i32 = [&]() { int32_t v; memcpy(&v, b.data() + off, 4); off += 4; return v; };
    while (off < b.size()) {
        int n = i32(); string name((const char*)b.data() + off, n); off += n;
        i32(); int sz = i32();
        s[name] = vector<uint8_t>(b.begin() + off, b.begin() + off + sz); off += sz;
    }
    return s;
}
static vector<float> floats(const vector<uint8_t>& d) { vector<float> v(d.size() / 4); memcpy(v.data(), d.data(), d.size()); return v; }
static vector<int32_t> ints(const vector<uint8_t>& d) { vector<int32_t> v(d.size() / 4); memcpy(v.data(), d.data(), d.size()); return v; }
static cv::Mat image8(const vector<uint8_t>& d) {
    int32_t w, h; memcpy(&w, d.data(), 4); memcpy(&h, d.data() + 4, 4);
    cv::Mat m(h, w, CV_8U);
    memcpy(m.data, d.data() + 8, (size_t)w * h);
    return m;
}

struct Out {
    vector<uint8_t> all, cur;
    string name;
    void begin(const string& n) { name = n; cur.clear(); }
    void raw(const void* p, size_t n) { const uint8_t* c = (const uint8_t*)p; cur.insert(cur.end(), c, c + n); }
    void i(int64_t v) { int32_t x = (int32_t)v; raw(&x, 4); }
    void u(uint32_t v) { raw(&v, 4); }
    void f(float v) { raw(&v, 4); }
    void d(double v) { raw(&v, 8); }
    void b(bool v) { uint8_t x = v ? 1 : 0; raw(&x, 1); }
    void v3(const Eigen::Vector3f& v) { f(v(0)); f(v(1)); f(v(2)); }
    void m3(const Eigen::Matrix3f& m) { for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) f(m(r, c)); }
    void se3(const Sophus::SE3f& T) {
        const Eigen::Quaternionf q = T.unit_quaternion();
        f(q.x()); f(q.y()); f(q.z()); f(q.w()); v3(T.translation());
    }
    void kp(const cv::KeyPoint& k) { f(k.pt.x); f(k.pt.y); f(k.size); f(k.angle); f(k.response); i(k.octave); }
    void end() {
        int32_t l = (int32_t)name.size();
        all.insert(all.end(), (uint8_t*)&l, (uint8_t*)&l + 4);
        all.insert(all.end(), name.begin(), name.end());
        int32_t kind = 0;
        all.insert(all.end(), (uint8_t*)&kind, (uint8_t*)&kind + 4);
        int32_t n = (int32_t)cur.size();
        all.insert(all.end(), (uint8_t*)&n, (uint8_t*)&n + 4);
        all.insert(all.end(), cur.begin(), cur.end());
    }
    void save(const string& p) {
        FILE* fp = fopen(p.c_str(), "wb");
        if (!fp) { fprintf(stderr, "cannot write %s\n", p.c_str()); exit(2); }
        fwrite(all.data(), 1, all.size(), fp); fclose(fp);
    }
};

/// splitmix64; uf(a, b) a float in [a, b), ui(n) an int in [0, n).
struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed) : s(seed) {}
    uint64_t next() { uint64_t z = (s += 0x9E3779B97F4A7C15ULL); z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL; z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL; return z ^ (z >> 31); }
    float uf(float a, float b) { return a + (b - a) * (float)((next() >> 40) * (1.0 / 16777216.0)); }
    int ui(int n) { return (int)(next() % (uint64_t)n); }
};

/// The pose as main.swift rebuilds it from the written quaternion and translation (SE3f(q, t)
/// normalises q again, which is not always idempotent in float), so that both sides use
/// bit-identical poses: every pose is written with o.se3(T) and then used as canon(T).
static Sophus::SE3f canon(const Sophus::SE3f& T) {
    const Eigen::Quaternionf q = T.unit_quaternion();
    return Sophus::SE3f(Eigen::Quaternionf(q.w(), q.x(), q.y(), q.z()), T.translation());
}
static Sophus::SE3f randomPose(Rng& r, float ang, float tr) {
    const float wx = r.uf(-ang, ang), wy = r.uf(-ang, ang), wz = r.uf(-ang, ang);
    const float tx = r.uf(-tr, tr), ty = r.uf(-tr, tr), tz = r.uf(-tr, tr);
    return Sophus::SE3f(Sophus::SO3f::exp(Eigen::Vector3f(wx, wy, wz)), Eigen::Vector3f(tx, ty, tz));
}

// ---------------------------------------------------------------------------------------------
// dumps (mirrored by stereo/main.swift)

static Frame* gA = nullptr;

static void dumpGrid(Out& o, const string& name, std::vector<std::size_t> (&g)[FRAME_GRID_COLS][FRAME_GRID_ROWS]) {
    o.begin(name);
    for (int i = 0; i < FRAME_GRID_COLS; i++)
        for (int j = 0; j < FRAME_GRID_ROWS; j++) { o.i((int)g[i][j].size()); for (size_t v : g[i][j]) o.i((int64_t)v); }
    o.end();
}

static void dumpPose(Out& o, const string& tag, Frame& F, bool fisheye, bool vwDefined) {
    o.begin(tag + ".pose");
    o.b(F.HasPose());
    if (F.HasPose()) {
        o.se3(F.GetPose());
        o.m3(F.GetRwc()); o.v3(F.GetOw()); o.v3(F.GetCameraCenter()); o.m3(F.GetRotationInverse());
        o.m3(F.mRcw); o.v3(F.mtcw);
        o.v3(F.GetImuPosition()); o.m3(F.GetImuRotation()); o.se3(F.GetImuPose());
    }
    if (!fisheye || F.HasPose()) o.b(F.isSet());   // the fisheye constructor leaves mbIsSet uninitialised
    o.b(F.HasVelocity());
    if (F.HasVelocity() || vwDefined) o.v3(F.mVw);
    o.end();
}

/// Every member the constructors (or the copy constructor) define. kind: 0 stereo, 1 fisheye, 2 RGB-D.
static void dumpFrame(Out& o, const string& tag, Frame& F, int kind, bool vwDefined) {
    const bool fisheye = kind == 1;
    o.begin(tag + ".scalars");
    o.i(F.N); o.i((int64_t)F.mnId - 5000); o.i(F.mnScaleLevels); o.f(F.mfScaleFactor); o.f(F.mfLogScaleFactor);
    o.f(F.mbf); o.f(F.mThDepth); o.d(F.mTimeStamp); o.i(F.monoLeft);
    if (F.N > 0 || kind != 2) o.i(F.monoRight);   // RGB-D sets monoRight only after the early return
    o.b(F.mbImuPreintegrated);   // not imuIsPreintegrated(): mpMutexImu is NULL after the early return (N == 0)
    o.i(F.mpPrevFrame == nullptr ? 0 : F.mpPrevFrame == gA ? 1 : 2);
    o.b(F.mpcpi == nullptr); o.b(F.mpImuPreintegrated == nullptr); o.b(F.mpImuPreintegratedFrame == nullptr);
    o.b(F.mpReferenceKF == nullptr); o.b(F.mpORBextractorRight == nullptr); o.b(F.mpCamera2 == nullptr);
    o.b(F.mpORBvocabulary != nullptr); o.i((int)F.mNameFile.size());
    o.m3(F.mK_);
    o.i((int)F.mDistCoef.total());
    for (int k = 0; k < (int)F.mDistCoef.total(); k++) o.f(F.mDistCoef.at<float>(k));
    o.f(Frame::fx); o.f(Frame::fy); o.f(Frame::cx); o.f(Frame::cy); o.f(Frame::invfx); o.f(Frame::invfy);
    o.f(Frame::mnMinX); o.f(Frame::mnMaxX); o.f(Frame::mnMinY); o.f(Frame::mnMaxY);
    o.f(Frame::mfGridElementWidthInv); o.f(Frame::mfGridElementHeightInv); o.b(Frame::mbInitialComputations);
    if (fisheye) { o.i(F.Nleft); o.i(F.Nright); }
    if (F.N > 0) {
        o.f(F.mb); o.i(F.Nleft); o.i(F.Nright);
        if (fisheye) o.i(F.mnCloseMPs);
    }
    o.f(F.mImuBias.bax); o.f(F.mImuBias.bay); o.f(F.mImuBias.baz);
    o.f(F.mImuBias.bwx); o.f(F.mImuBias.bwy); o.f(F.mImuBias.bwz);
    o.end();

    o.begin(tag + ".scales");
    o.i((int)F.mvScaleFactors.size());
    for (float v : F.mvScaleFactors) o.f(v);
    for (float v : F.mvInvScaleFactors) o.f(v);
    for (float v : F.mvLevelSigma2) o.f(v);
    for (float v : F.mvInvLevelSigma2) o.f(v);
    o.end();

    o.begin(tag + ".keys"); for (const cv::KeyPoint& k : F.mvKeys) o.kp(k); o.end();
    o.begin(tag + ".keysRight"); for (const cv::KeyPoint& k : F.mvKeysRight) o.kp(k); o.end();
    o.begin(tag + ".keysUn"); for (const cv::KeyPoint& k : F.mvKeysUn) o.kp(k); o.end();
    o.begin(tag + ".desc"); for (int r = 0; r < F.mDescriptors.rows; r++) o.raw(F.mDescriptors.ptr<uint8_t>(r), 32); o.end();
    o.begin(tag + ".descRight"); for (int r = 0; r < F.mDescriptorsRight.rows; r++) o.raw(F.mDescriptorsRight.ptr<uint8_t>(r), 32); o.end();

    // fisheye constructor only: the image clones (viewer); the copy constructor does not copy them
    o.begin(tag + ".images");
    for (cv::Mat* m : {&F.imgLeft, &F.imgRight}) {
        o.i(m->cols); o.i(m->rows);
        for (int r = 0; r < m->rows; r++) o.raw(m->ptr<uint8_t>(r), m->cols);
    }
    o.end();

    if (F.N == 0) { dumpPose(o, tag, F, fisheye, false); return; }

    o.begin(tag + ".stereo");
    o.i((int)F.mvuRight.size()); for (float v : F.mvuRight) o.f(v);
    o.i((int)F.mvDepth.size()); for (float v : F.mvDepth) o.f(v);
    o.i((int)F.mvpMapPoints.size()); for (MapPoint* p : F.mvpMapPoints) o.b(p == nullptr);
    o.i((int)F.mvbOutlier.size()); for (bool v : F.mvbOutlier) o.b(v);
    o.end();

    o.begin(tag + ".twoCameras");
    o.i((int)F.mvLeftToRightMatch.size()); for (int v : F.mvLeftToRightMatch) o.i(v);
    o.i((int)F.mvRightToLeftMatch.size()); for (int v : F.mvRightToLeftMatch) o.i(v);
    o.i((int)F.mvStereo3Dpoints.size());
    for (size_t i = 0; i < F.mvLeftToRightMatch.size(); i++) if (F.mvLeftToRightMatch[i] >= 0) { o.i((int)i); o.v3(F.mvStereo3Dpoints[i]); }
    o.se3(F.GetRelativePoseTlr()); o.se3(F.GetRelativePoseTrl());
    o.m3(F.GetRelativePoseTlr_rotation()); o.v3(F.GetRelativePoseTlr_translation());
    if (fisheye) { o.m3(F.mRlr); o.v3(F.mtlr); }
    o.end();

    dumpGrid(o, tag + ".grid", F.mGrid);
    dumpGrid(o, tag + ".gridRight", F.mGridRight);

    o.begin(tag + ".viewer");
    o.i((int)F.mmProjectPoints.size()); for (auto& e : F.mmProjectPoints) { o.i((int64_t)e.first); o.f(e.second.x); o.f(e.second.y); }
    o.i((int)F.mmMatchedInImage.size()); for (auto& e : F.mmMatchedInImage) { o.i((int64_t)e.first); o.f(e.second.x); o.f(e.second.y); }
    o.end();

    dumpPose(o, tag, F, fisheye, vwDefined);
}

static void dumpBow(Out& o, const string& tag, Frame& F) {
    o.begin(tag + ".bow");
    o.i((int)F.mBowVec.size());
    for (auto& e : F.mBowVec) { o.u(e.first); o.d(e.second); }
    o.i((int)F.mFeatVec.size());
    for (auto& e : F.mFeatVec) { o.u(e.first); o.i((int)e.second.size()); for (unsigned int x : e.second) o.u(x); }
    o.end();
}

/// Random GetFeaturesInArea queries (inputs written as in.<tag>), both cameras.
static void areaQueries(Out& o, const string& tag, Frame& F, int w, int h, Rng& r) {
    struct Q { float x, y, rad; int mn, mx, br; };
    vector<Q> qs;
    const int lv[][2] = {{-1, -1}, {0, -1}, {1, 3}, {2, -1}, {-1, 2}, {0, 0}, {5, 7}, {3, 1}};
    for (int k = 0; k < 60; k++) {
        Q q; q.x = r.uf(-30.f, w + 30.f); q.y = r.uf(-30.f, h + 30.f);
        const float radii[] = {0.f, 3.f, 7.5f, 15.f, 40.f, 100.f};
        q.rad = radii[r.ui(6)];
        int l = r.ui(8); q.mn = lv[l][0]; q.mx = lv[l][1]; q.br = r.ui(2);
        qs.push_back(q);
    }
    // at keypoints of both cameras
    for (int k = 0; k < 20 && F.N > 0; k++) {
        int i = r.ui(F.N);
        const cv::KeyPoint& kp = (F.Nleft == -1) ? F.mvKeysUn[i] : (i < F.Nleft ? F.mvKeys[i] : F.mvKeysRight[i - F.Nleft]);
        Q q; q.x = kp.pt.x + r.uf(-2.f, 2.f); q.y = kp.pt.y + r.uf(-2.f, 2.f); q.rad = r.uf(0.f, 20.f);
        int l = r.ui(8); q.mn = lv[l][0]; q.mx = lv[l][1]; q.br = (F.Nleft != -1 && i >= F.Nleft) ? 1 : r.ui(2);
        qs.push_back(q);
    }
    o.begin("in." + tag);
    for (auto& q : qs) { o.f(q.x); o.f(q.y); o.f(q.rad); o.i(q.mn); o.i(q.mx); o.i(q.br); }
    o.end();
    o.begin(tag);
    for (auto& q : qs) {
        vector<size_t> v = F.GetFeaturesInArea(q.x, q.y, q.rad, q.mn, q.mx, q.br != 0);
        o.i((int)v.size()); for (size_t x : v) o.i((int64_t)x);
    }
    o.end();
}

// ---------------------------------------------------------------------------------------------

static Map* gMap = nullptr;
static ORBVocabulary* gVoc = nullptr;
static cv::Mat gTum1D;

/// Builds the case's Frame (kind 0 stereo, 1 fisheye, 2 RGB-D). Stereo frames go into `storage`
/// with mb preset (see the header).
struct CaseIn {
    int kind; vector<float> orb, cam1, cam2, K; float bf; cv::Mat imL, imR, depth, Kmat, D;
    vector<int32_t> lap; Sophus::SE3f Tlr;
};

static Frame* build(CaseIn& c, ORBextractor* eL, ORBextractor* eR, double ts, Frame* pPrev, unsigned char* storage,
                    GeometricCamera* cam1, GeometricCamera* cam2) {
    const float thDepth = 2.75f;
    if (c.kind == 0) {
        memset(storage, 0, sizeof(Frame));
        // (5 Dec 2026) 0 instead while Frame::mbInitialComputations is true, i.e. for the first Frame of the process: what the
        // C++ reads there in practice (zero-filled memory) and what the port passes (Frame.swift); bf / fx after that.
        const float mbPre = Frame::mbInitialComputations ? 0.f : c.bf / c.Kmat.at<float>(0, 0);
        memcpy(storage + offsetof(Frame, mb), &mbPre, sizeof mbPre);
        return new (storage) Frame(c.imL, c.imR, ts, eL, eR, gVoc, c.Kmat, c.D, c.bf, thDepth, cam1, pPrev);
    } else if (c.kind == 1) {
        return new Frame(c.imL, c.imR, ts, eL, eR, gVoc, c.Kmat, c.D, c.bf, thDepth, cam1, cam2, c.Tlr, pPrev);
    }
    return new Frame(c.imL, c.depth, ts, eL, gVoc, c.Kmat, c.D, c.bf, thDepth, cam1, pPrev);
}

static void destroy(Frame* F, int kind) { if (kind == 0) F->~Frame(); else delete F; }

static int runCase(const string& dir, int k) {
    char nb[64]; snprintf(nb, sizeof nb, "/case_%04d.bin", k);
    auto s = readSections(dir + nb);
    const int mode = ints(s["in.mode"])[0];
    if (mode >= 3 || s.count("in.threw")) return 0;
    CaseIn c; c.kind = mode;
    c.orb = floats(s["in.orb"]); c.cam1 = floats(s["in.cam1"]); c.K = floats(s["in.K"]); c.bf = floats(s["in.bf"])[0];
    c.imL = image8(s["in.left"]);
    c.Kmat = cv::Mat::eye(3, 3, CV_32F);
    c.Kmat.at<float>(0, 0) = c.K[0]; c.Kmat.at<float>(1, 1) = c.K[1]; c.Kmat.at<float>(0, 2) = c.K[2]; c.Kmat.at<float>(1, 2) = c.K[3];
    c.D = s.count("in.keysUn") ? gTum1D.clone() : cv::Mat::zeros(4, 1, CV_32F);
    GeometricCamera* cam1 = nullptr; GeometricCamera* cam2 = nullptr;
    if (mode == 1) {
        c.cam2 = floats(s["in.cam2"]); c.lap = ints(s["in.lap"]);
        KannalaBrandt8* k1 = new KannalaBrandt8(c.cam1); k1->mvLappingArea = {c.lap[0], c.lap[1]};
        KannalaBrandt8* k2 = new KannalaBrandt8(c.cam2); k2->mvLappingArea = {c.lap[2], c.lap[3]};
        cam1 = k1; cam2 = k2;
        vector<float> tm = floats(s["in.TlrMat"]);
        cv::Mat T(4, 4, CV_32F); memcpy(T.data, tm.data(), 64);
        c.Tlr = Converter::toSophus(T);
    } else {
        cam1 = new Pinhole(c.cam1);
    }
    if (mode == 0 || mode == 1) c.imR = image8(s["in.right"]);
    if (mode == 2) {
        if (s.count("in.depth32")) {
            auto& d = s["in.depth32"]; int32_t w, h; memcpy(&w, d.data(), 4); memcpy(&h, d.data() + 4, 4);
            c.depth = cv::Mat(h, w, CV_32F); memcpy(c.depth.data, d.data() + 8, (size_t)w * h * 4);
        } else {
            // Tracking::newParameterLoader + GrabImageRGBD
            auto& d = s["in.depth"]; int32_t w, h; memcpy(&w, d.data(), 4); memcpy(&h, d.data() + 4, 4);
            cv::Mat d16(h, w, CV_16U); memcpy(d16.data, d.data() + 8, (size_t)w * h * 2);
            float dmf = floats(s["in.depthFactor"])[0];
            if (fabs(dmf) < 1e-5) dmf = 1; else dmf = 1.0f / dmf;
            c.depth = d16;
            if ((fabs(dmf - 1.0f) > 1e-5) || c.depth.type() != CV_32F) c.depth.convertTo(c.depth, CV_32F, dmf);
        }
    }
    ORBextractor eL((int)c.orb[0], c.orb[4], (int)c.orb[1], (int)c.orb[2], (int)c.orb[3]);
    ORBextractor eR((int)c.orb[0], c.orb[4], (int)c.orb[1], (int)c.orb[2], (int)c.orb[3]);
    alignas(Frame) static unsigned char stA[sizeof(Frame)], stB[sizeof(Frame)];

    Out o;
    Rng r(0xF00DULL + (uint64_t)k * 7919ULL);
    const bool fisheye = mode == 1;
    Frame::mbInitialComputations = true;
    Frame::nNextId = 5000;
    Frame* A = nullptr;
    try { A = build(c, &eL, &eR, 1.25, nullptr, stA, cam1, cam2); }
    catch (const std::exception& ex) { o.begin("in.threw"); o.raw(ex.what(), strlen(ex.what())); o.end(); o.save(dir + "/ext_" + to_string(k) + ".bin"); return 0; }
    gA = A;
    dumpFrame(o, "out.A", *A, mode, !fisheye);
    if (A->N == 0) { o.save(dir + "/ext_" + to_string(k) + ".bin"); destroy(A, mode); return 0; }
    A->ComputeBoW(); dumpBow(o, "out.A", *A);

    // pose and velocity of A, then perturbed statics (B must keep them: mbInitialComputations is false)
    Sophus::SE3f TA = randomPose(r, 0.4f, 0.5f);
    const float vx = r.uf(-1, 1), vy = r.uf(-1, 1), vz = r.uf(-1, 1);
    Eigen::Vector3f vA(vx, vy, vz);
    o.begin("in.poseA"); o.se3(TA); o.v3(vA); o.end();
    TA = canon(TA);
    A->SetPose(TA); A->SetVelocity(vA);
    Frame::mnMinX += 0.5f; Frame::mnMinY -= 0.25f; Frame::mfGridElementWidthInv *= 1.0625f;
    Frame::mfGridElementHeightInv *= 0.9375f; Frame::cx += 0.75f; Frame::cy -= 0.5f; Frame::invfy *= 1.03125f;

    Frame* B = build(c, &eL, &eR, 1.5, A, stB, cam1, cam2);
    dumpFrame(o, "out.B", *B, mode, false);
    const int w = c.imL.cols, h = c.imL.rows;
    areaQueries(o, "out.areaB", *B, w, h, r);
    Sophus::SE3f TB = randomPose(r, 0.5f, 1.0f);
    o.begin("in.poseB"); o.se3(TB); o.end();
    TB = canon(TB);
    B->SetPose(TB);
    o.begin("out.unprojB");
    if (!fisheye) {
        for (int i = 0; i < B->N; i++) { Eigen::Vector3f x(0, 0, 0); bool ok = B->UnprojectStereo(i, x); o.b(ok); o.v3(ok ? x : Eigen::Vector3f(0, 0, 0)); }
    } else {
        for (int i = 0; i < B->Nleft; i++) if (B->mvLeftToRightMatch[i] >= 0) { o.i(i); o.v3(B->UnprojectStereoFishEye(i)); }
    }
    o.end();
    B->ComputeBoW();
    for (int i = 0; i < B->N; i += 7) B->mvbOutlier[i] = true;
    B->mmProjectPoints[3] = cv::Point2f(1.5f, 2.5f); B->mmProjectPoints[11] = cv::Point2f(-4.f, 8.f);
    B->mmMatchedInImage[5] = cv::Point2f(3.f, 4.f);

    Frame* C = new Frame(*B);
    dumpFrame(o, "out.C", *C, mode, false);
    dumpBow(o, "out.C", *C);
    areaQueries(o, "out.areaC", *C, w, h, r);

    // random map points made from C (pose TB): left indices, for fisheye also right ones where the
    // C++ reads mvKeysRight[idxF] in range (idxF < Nright)
    struct MP { Eigen::Vector3f P; int idx; int nmode; Eigen::Vector3f n; int maxS, minS; };
    vector<MP> specs;
    const int nLeft = fisheye ? C->Nleft : C->N;
    for (int m = 0; m < 80; m++) {
        MP s;
        const float z = r.uf(-1.f, 9.f), px = r.uf(-1.5f, 1.5f), py = r.uf(-1.5f, 1.5f);
        Eigen::Vector3f Pc(px * fabs(z), py * fabs(z), z);
        s.P = C->GetRwc() * Pc + C->GetOw();
        bool right = fisheye && C->Nright > C->Nleft && r.ui(3) == 0;
        if (right) s.idx = C->Nleft + r.ui(C->Nright - C->Nleft);
        else s.idx = nLeft > 0 ? r.ui(nLeft) : 0;
        if (!right && nLeft == 0) continue;
        s.nmode = r.ui(4);   // 0 keep, 1 reversed, 2 random, 3 keep
        const float nx = r.uf(-1, 1), ny = r.uf(-1, 1), nz = r.uf(-1, 1);
        s.n = Eigen::Vector3f(nx, ny, nz);
        s.maxS = r.ui(5) == 0; s.minS = r.ui(6) == 0;
        specs.push_back(s);
    }
    o.begin("in.mps");
    for (auto& s : specs) { o.v3(s.P); o.i(s.idx); o.i(s.nmode); o.v3(s.n); o.i(s.maxS); o.i(s.minS); }
    o.end();
    vector<MapPoint*> mps;
    o.begin("out.mpsMade");
    for (auto& s : specs) {
        MapPoint* p = new MapPoint(s.P, gMap, C, s.idx);
        o.v3(p->GetNormal()); o.f(p->GetMaxDistanceInvariance()); o.f(p->GetMinDistanceInvariance());
        if (s.nmode == 1) p->mNormalVector = -p->mNormalVector;
        if (s.nmode == 2) p->mNormalVector = s.n;
        if (s.maxS) p->mfMaxDistance *= 0.5f;
        if (s.minS) p->mfMinDistance *= 3.0f;
        mps.push_back(p);
    }
    o.end();
    const float cosLimits[] = {0.5f, -1.f, 0.f, 0.9f};
    o.begin("in.posesC");
    vector<Sophus::SE3f> poses;
    for (int p = 0; p < 4; p++) { Sophus::SE3f T = (p == 0 ? TB : TB * randomPose(r, p == 3 ? 3.0f : 0.3f, 0.4f)); o.se3(T); poses.push_back(canon(T)); }
    o.end();
    o.begin("out.frustumC");
    for (int p = 0; p < 4; p++) {
        C->SetPose(poses[p]);
        for (auto* mp : mps) {
            mp->mTrackProjX = mp->mTrackProjY = mp->mTrackProjXR = mp->mTrackProjYR = -777.f;
            mp->mTrackDepth = mp->mTrackDepthR = mp->mTrackViewCos = mp->mTrackViewCosR = -777.f;
            mp->mnTrackScaleLevel = mp->mnTrackScaleLevelR = -777;
            mp->mbTrackInView = mp->mbTrackInViewR = true;
            bool res = C->isInFrustum(mp, cosLimits[p]);
            o.b(res); o.b(mp->mbTrackInView); o.b(mp->mbTrackInViewR); o.i(mp->mnTrackScaleLevel); o.i(mp->mnTrackScaleLevelR);
            o.f(mp->mTrackProjX); o.f(mp->mTrackProjY); o.f(mp->mTrackProjXR); o.f(mp->mTrackProjYR);
            o.f(mp->mTrackViewCos); o.f(mp->mTrackViewCosR); o.f(mp->mTrackDepth); o.f(mp->mTrackDepthR);
        }
    }
    o.end();
    for (auto* mp : mps) delete mp;
    o.save(dir + "/ext_" + to_string(k) + ".bin");
    delete C;
    destroy(B, mode);
    destroy(A, mode);
    return 0;
}

int main(int argc, char** argv) {
    if (argc != 4) { fprintf(stderr, "usage: frame_stereo_oracle <ORBvoc.bin> <workdir> <TUM1.yaml>\n"); return 1; }
    gVoc = new ORBVocabulary();
    if (!gVoc->loadFromBinaryFile(argv[1])) { fprintf(stderr, "cannot load %s\n", argv[1]); return 2; }
    gMap = new Map();
    {
        // TUM1's k1 k2 p1 p2 k3, as stereo_check's distorted RGB-D cases pass them
        cv::FileStorage fs(argv[3], cv::FileStorage::READ);
        gTum1D = cv::Mat(5, 1, CV_32F);
        gTum1D.at<float>(0) = (float)fs["Camera1.k1"].real(); gTum1D.at<float>(1) = (float)fs["Camera1.k2"].real();
        gTum1D.at<float>(2) = (float)fs["Camera1.p1"].real(); gTum1D.at<float>(3) = (float)fs["Camera1.p2"].real();
        gTum1D.at<float>(4) = (float)fs["Camera1.k3"].real();
    }
    vector<uint8_t> b;
    if (!readAll(string(argv[2]) + "/cases.txt", b)) { fprintf(stderr, "no cases.txt\n"); return 2; }
    const int n = atoi(string(b.begin(), b.end()).c_str());
    for (int k = 0; k < n; k++) runCase(argv[2], k);
    printf("frame stereo oracle done: %d cases read\n", n);
    return 0;
}
