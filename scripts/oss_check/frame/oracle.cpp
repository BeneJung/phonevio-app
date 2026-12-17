//
//  oracle.cpp  (scripts/oss_check/frame)
//  phonevio: C++ oracle for the verification of OrbSlamSwift unit "frame" (Frame.swift).
//
//  It calls the ORIGINAL classes of the C++ ORB-SLAM3 build (~/.orbslam3-upstream/src/ORB_SLAM3,
//  linked from liborbslam3.a): ORB_SLAM3::Frame (monocular constructor, copy constructor,
//  ComputeBoW, GetFeaturesInArea, SetPose, SetVelocity, SetImuPoseVelocity, GetImuPosition /
//  Rotation / Pose, inRefCoordinates, UnprojectStereo, SetNewBias, isInFrustum,
//  ProjectPointDistort, the static calibration and grid members), ORB_SLAM3::ORBextractor,
//  ORB_SLAM3::Pinhole, IMU::Calib / Bias, ORBVocabulary::loadFromBinaryFile and
//  MapPoint(Pos, Map*, Frame*, idxF) for the frustum tests.
//
//  Usage (run by main.swift, frame_check, not by hand):
//    frame_oracle <ORBvoc.bin> <workdir> <nCases>
//  reads <workdir>/case_<k>.bin (written by main.swift; layout in readCase) and writes
//  <workdir>/cpp_<k>.bin: a list of sections (int32 name length, name, int32 record size or 0,
//  int32 payload bytes, payload). main.swift writes the same sections from the Swift port
//  (dumpCase there mirrors runCase here line for line) and compares them byte for byte.
//  Values whose C++ value is undefined (uninitialised members) are not written.
//
//  Build: see build.sh in this folder.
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
#include <string>
#include <vector>
#include <opencv2/core/core.hpp>
#include "Frame.h"
#include "MapPoint.h"
#include "Map.h"
#include "ORBVocabulary.h"
#include "ORBextractor.h"
#include "ImuTypes.h"
#include "CameraModels/Pinhole.h"

using namespace std;
using namespace ORB_SLAM3;

// ---------------------------------------------------------------------------------------------
// binary IO

static bool readAll(const string& p, vector<uint8_t>& out) {
    FILE* f = fopen(p.c_str(), "rb");
    if (!f) return false;
    fseek(f, 0, SEEK_END); long n = ftell(f); fseek(f, 0, SEEK_SET);
    out.resize(n);
    size_t r = n > 0 ? fread(out.data(), 1, n, f) : 0;
    fclose(f);
    return (long)r == n;
}
struct In {
    const vector<uint8_t>& b; size_t off = 0;
    explicit In(const vector<uint8_t>& d) : b(d) {}
    int32_t i() { int32_t v; memcpy(&v, b.data() + off, 4); off += 4; return v; }
    float f() { float v; memcpy(&v, b.data() + off, 4); off += 4; return v; }
    double d() { double v; memcpy(&v, b.data() + off, 8); off += 8; return v; }
};

/// One output file: a list of named sections.
struct Out {
    vector<uint8_t> all, cur;
    string name; int32_t rec = 0;
    void begin(const string& n, int32_t recordSize) { name = n; rec = recordSize; cur.clear(); }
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
        all.insert(all.end(), (uint8_t*)&rec, (uint8_t*)&rec + 4);
        int32_t n = (int32_t)cur.size();
        all.insert(all.end(), (uint8_t*)&n, (uint8_t*)&n + 4);
        all.insert(all.end(), cur.begin(), cur.end());
    }
    void save(const string& p) {
        FILE* fp = fopen(p.c_str(), "wb");
        if (!fp) { fprintf(stderr, "oracle: cannot write %s\n", p.c_str()); exit(2); }
        fwrite(all.data(), 1, all.size(), fp); fclose(fp);
    }
};

static Sophus::SE3f readSE3(In& in) {
    float qx = in.f(), qy = in.f(), qz = in.f(), qw = in.f();
    float tx = in.f(), ty = in.f(), tz = in.f();
    return Sophus::SE3f(Eigen::Quaternionf(qw, qx, qy, qz), Eigen::Vector3f(tx, ty, tz));
}

// ---------------------------------------------------------------------------------------------
// dumps (mirrored by main.swift)

static void dumpCalib(Out& o, const IMU::Calib& c) {
    o.se3(c.mTcb); o.se3(c.mTbc);
    for (int k = 0; k < 6; k++) o.f(c.Cov.diagonal()(k));
    for (int k = 0; k < 6; k++) o.f(c.CovWalk.diagonal()(k));
    o.b(c.mbIsSet);
}

static void dumpPose(Out& o, const string& tag, Frame& F) {
    o.begin(tag + ".pose", 0);
    o.b(F.HasPose());
    if (F.HasPose()) {
        o.se3(F.GetPose());
        o.m3(F.GetRwc()); o.v3(F.GetOw()); o.v3(F.GetCameraCenter()); o.m3(F.GetRotationInverse());
        o.v3(F.GetImuPosition()); o.m3(F.GetImuRotation()); o.se3(F.GetImuPose());
    }
    o.b(F.isSet());
    o.b(F.HasVelocity());
    if (F.HasVelocity()) o.v3(F.GetVelocity());
    o.end();
}

/// Everything the constructor sets. Members that the C++ leaves uninitialised for N == 0 (mb,
/// mnCloseMPs, Nleft, Nright, monoRight) are written only for N > 0; mVw only with a velocity.
static void dumpFrame(Out& o, const string& tag, Frame& F) {
    o.begin(tag + ".scalars", 0);
    o.i(F.N); o.i((int64_t)F.mnId); o.i(F.mnScaleLevels); o.f(F.mfScaleFactor); o.f(F.mfLogScaleFactor);
    o.f(F.mbf); o.f(F.mThDepth); o.d(F.mTimeStamp); o.i(F.monoLeft);
    o.b(F.imuIsPreintegrated());
    o.b(F.mpPrevFrame != nullptr); o.b(F.mpcpi == nullptr); o.b(F.mpImuPreintegrated == nullptr);
    o.b(F.mpImuPreintegratedFrame == nullptr); o.b(F.mpReferenceKF == nullptr);
    o.m3(F.mK_);
    o.i((int)F.mDistCoef.total());
    for (int k = 0; k < (int)F.mDistCoef.total(); k++) o.f(F.mDistCoef.at<float>(k));
    o.f(Frame::fx); o.f(Frame::fy); o.f(Frame::cx); o.f(Frame::cy); o.f(Frame::invfx); o.f(Frame::invfy);
    o.f(Frame::mnMinX); o.f(Frame::mnMaxX); o.f(Frame::mnMinY); o.f(Frame::mnMaxY);
    o.f(Frame::mfGridElementWidthInv); o.f(Frame::mfGridElementHeightInv); o.b(Frame::mbInitialComputations);
    if (F.N > 0) { o.f(F.mb); o.i(F.mnCloseMPs); o.i(F.Nleft); o.i(F.Nright); o.i(F.monoRight); }
    dumpCalib(o, F.mImuCalib);
    o.f(F.mImuBias.bax); o.f(F.mImuBias.bay); o.f(F.mImuBias.baz);
    o.f(F.mImuBias.bwx); o.f(F.mImuBias.bwy); o.f(F.mImuBias.bwz);
    o.end();

    o.begin(tag + ".scales", 0);
    o.i((int)F.mvScaleFactors.size());
    for (float v : F.mvScaleFactors) o.f(v);
    for (float v : F.mvInvScaleFactors) o.f(v);
    for (float v : F.mvLevelSigma2) o.f(v);
    for (float v : F.mvInvLevelSigma2) o.f(v);
    o.end();

    o.begin(tag + ".keys", 24);
    for (const cv::KeyPoint& k : F.mvKeys) o.kp(k);
    o.end();
    o.begin(tag + ".keysun", 24);
    for (const cv::KeyPoint& k : F.mvKeysUn) o.kp(k);
    o.end();
    o.begin(tag + ".desc", 32);
    if (F.N > 0) for (int r = 0; r < F.mDescriptors.rows; r++) o.raw(F.mDescriptors.ptr<uint8_t>(r), 32);
    o.end();

    o.begin(tag + ".stereo", 0);
    o.i((int)F.mvuRight.size()); for (float v : F.mvuRight) o.f(v);
    o.i((int)F.mvDepth.size()); for (float v : F.mvDepth) o.f(v);
    o.i((int)F.mvpMapPoints.size()); for (MapPoint* p : F.mvpMapPoints) o.b(p == nullptr);
    o.i((int)F.mvbOutlier.size()); for (bool v : F.mvbOutlier) o.b(v);
    o.end();

    o.begin(tag + ".grid", 0);
    for (int i = 0; i < FRAME_GRID_COLS; i++)
        for (int j = 0; j < FRAME_GRID_ROWS; j++) {
            o.i((int)F.mGrid[i][j].size());
            for (size_t idx : F.mGrid[i][j]) o.i((int64_t)idx);
        }
    o.end();
}

static void dumpBow(Out& o, const string& tag, Frame& F) {
    o.begin(tag + ".bow", 0);
    o.i((int)F.mBowVec.size());
    for (auto& e : F.mBowVec) { o.u(e.first); o.d(e.second); }
    o.i((int)F.mFeatVec.size());
    for (auto& e : F.mFeatVec) {
        o.u(e.first); o.i((int)e.second.size());
        for (unsigned int x : e.second) o.u(x);
    }
    o.end();
}

// ---------------------------------------------------------------------------------------------

struct MPSpec { float p[3]; int idxF; int hasNormal; float n[3]; float cosLimit; int poseSel; int hasMove; float q[3]; };

static int runCase(ORBVocabulary* voc, const string& dir, int k) {
    vector<uint8_t> buf;
    if (!readAll(dir + "/case_" + to_string(k) + ".bin", buf)) { fprintf(stderr, "oracle: missing case %d\n", k); return 4; }
    In in(buf);
    const int w = in.i(), h = in.i();
    cv::Mat im(h, w, CV_8U);
    memcpy(im.data, buf.data() + in.off, (size_t)w * h); in.off += (size_t)w * h;
    const int nFeatures = in.i(); const float scaleFactor = in.f(); const int nLevels = in.i();
    const int iniTh = in.i(), minTh = in.i();
    const float fx = in.f(), fy = in.f(), cx = in.f(), cy = in.f();
    const int nDist = in.i();
    cv::Mat distCoef(nDist, 1, CV_32F);
    for (int j = 0; j < nDist; j++) distCoef.at<float>(j) = in.f();
    const float bf = in.f(), thDepth = in.f();
    const double ts = in.d();
    const Sophus::SE3f TA = readSE3(in), TB = readSE3(in);
    const Sophus::SE3f Tbc = readSE3(in);
    const float ng = in.f(), na = in.f(), ngw = in.f(), naw = in.f();
    Eigen::Matrix3f Rwb; for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) Rwb(r, c) = in.f();
    Eigen::Vector3f twb, Vwb, vel;
    for (int j = 0; j < 3; j++) twb(j) = in.f();
    for (int j = 0; j < 3; j++) Vwb(j) = in.f();
    for (int j = 0; j < 3; j++) vel(j) = in.f();
    float bias[6]; for (int j = 0; j < 6; j++) bias[j] = in.f();
    const int nQ = in.i();
    struct Q { float x, y, r; int minL, maxL; };
    vector<Q> qs(nQ);
    for (auto& q : qs) { q.x = in.f(); q.y = in.f(); q.r = in.f(); q.minL = in.i(); q.maxL = in.i(); }
    const int nMP = in.i();
    vector<MPSpec> mps(nMP);
    for (auto& m : mps) {
        for (int j = 0; j < 3; j++) m.p[j] = in.f();
        m.idxF = in.i(); m.hasNormal = in.i();
        for (int j = 0; j < 3; j++) m.n[j] = in.f();
        m.cosLimit = in.f(); m.poseSel = in.i();
        m.hasMove = in.i();
        for (int j = 0; j < 3; j++) m.q[j] = in.f();
    }
    const int nRef = in.i();
    vector<Eigen::Vector3f> refs(nRef);
    for (auto& p : refs) { p(0) = in.f(); p(1) = in.f(); p(2) = in.f(); }

    Out o;
    ORBextractor extractor(nFeatures, scaleFactor, nLevels, iniTh, minTh);
    vector<float> camParams = {fx, fy, cx, cy};
    Pinhole* cam = new Pinhole(camParams);
    IMU::Calib calib(Tbc, ng, na, ngw, naw);

    // 1. the monocular constructor, first frame of a calibration
    Frame::mbInitialComputations = true;
    Frame F1(im, ts, &extractor, voc, cam, distCoef, bf, thDepth, nullptr, calib);
    dumpFrame(o, "F1", F1);
    // 2. ComputeBoW (twice: the second call must not change anything)
    F1.ComputeBoW();
    F1.ComputeBoW();
    dumpBow(o, "F1", F1);
    // 3. GetFeaturesInArea
    o.begin("F1.area", 0);
    for (auto& q : qs) {
        vector<size_t> v = F1.GetFeaturesInArea(q.x, q.y, q.r, q.minL, q.maxL);
        o.i((int)v.size());
        for (size_t x : v) o.i((int64_t)x);
    }
    o.end();
    // 4. a second frame: statics already computed, previous frame with a velocity
    F1.SetVelocity(vel);
    Frame F2(im, ts + 0.0333, &extractor, voc, cam, distCoef, bf, thDepth, &F1, calib);
    dumpFrame(o, "F2", F2);
    dumpPose(o, "F2", F2);
    // 5. pose
    F1.SetPose(TA);
    IMU::Bias b(bias[0], bias[1], bias[2], bias[3], bias[4], bias[5]);
    F1.SetNewBias(b);
    dumpPose(o, "F1", F1);
    o.begin("F1.ref", 0);
    for (auto& p : refs) o.v3(F1.inRefCoordinates(p));
    if (F1.N > 0) {
        Eigen::Vector3f x3D(-5, -6, -7);
        o.b(F1.UnprojectStereo(0, x3D)); o.v3(x3D);
    }
    o.end();
    // 6. copy constructor
    Frame Fc(F1);
    dumpFrame(o, "Fc", Fc);
    dumpBow(o, "Fc", Fc);
    dumpPose(o, "Fc", Fc);
    // 7. SetImuPoseVelocity on a copy
    Frame Fi(F1);
    Fi.SetImuPoseVelocity(Rwb, twb, Vwb);
    dumpPose(o, "Fi", Fi);
    // 8. isInFrustum / ProjectPointDistort: map points made by MapPoint(Pos, Map*, Frame*, idxF)
    //    from a copy with pose TB; tested on F1 (pose TA) or on a copy with the identity pose.
    if (F1.N > 0) {
        Frame FB(F1); FB.SetPose(TB);
        Frame FI(F1); FI.SetPose(Sophus::SE3f());
        Map* pMap = new Map();
        o.begin("F1.frustum", 63);  // 63-byte records
        for (auto& m : mps) {
            Eigen::Vector3f P(m.p[0], m.p[1], m.p[2]);
            MapPoint* pMP = new MapPoint(P, pMap, &FB, m.idxF);
            if (m.hasNormal) pMP->SetNormalVector(Eigen::Vector3f(m.n[0], m.n[1], m.n[2]));
            if (m.hasMove) pMP->SetWorldPos(Eigen::Vector3f(m.q[0], m.q[1], m.q[2]));
            pMP->mbTrackInView = true; pMP->mTrackProjX = -7; pMP->mTrackProjY = -7; pMP->mTrackProjXR = -7;
            pMP->mTrackDepth = -7; pMP->mnTrackScaleLevel = -7; pMP->mTrackViewCos = -7;
            Frame& T = m.poseSel == 0 ? F1 : FI;
            const bool r = T.isInFrustum(pMP, m.cosLimit);
            o.b(r); o.b(pMP->mbTrackInView); o.f(pMP->mTrackProjX); o.f(pMP->mTrackProjY); o.f(pMP->mTrackProjXR);
            o.f(pMP->mTrackDepth); o.i(pMP->mnTrackScaleLevel); o.f(pMP->mTrackViewCos);
            o.f(pMP->GetMaxDistanceInvariance()); o.f(pMP->GetMinDistanceInvariance()); o.v3(pMP->GetNormal());
            cv::Point2f kp(-9, -9); float u = -9, v = -9;
            const bool r2 = T.ProjectPointDistort(pMP, kp, u, v);
            o.b(r2); o.f(kp.x); o.f(kp.y); o.f(u); o.f(v);
        }
        o.end();
    }
    o.save(dir + "/cpp_" + to_string(k) + ".bin");
    return 0;
}

int main(int argc, char** argv) {
    if (argc != 4) { fprintf(stderr, "usage: frame_oracle <ORBvoc.bin> <workdir> <nCases>\n"); return 1; }
    ORBVocabulary* voc = new ORBVocabulary();
    if (!voc->loadFromBinaryFile(argv[1])) { fprintf(stderr, "oracle: cannot load %s\n", argv[1]); return 2; }
    const int n = atoi(argv[3]);
    for (int k = 0; k < n; k++) {
        int r = runCase(voc, argv[2], k);
        if (r != 0) return r;
    }
    printf("oracle done %d cases\n", n);
    return 0;
}
