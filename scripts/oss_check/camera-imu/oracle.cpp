//
//  oracle.cpp (scripts/oss_check/camera-imu)
//  phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), unit "camera-imu".
//
//  The C++ side of the check. It calls the ORIGINAL ORB-SLAM3 classes of the C++ ORB-SLAM3 static library
//  (~/.orbslam3-upstream/build/macos/liborbslam3.a, the code the app's iOS build compiles) and OpenCV 4.10
//  and writes their inputs and results to a text file. main.swift (the Swift side) reads that file,
//  recomputes every result with OrbSlamSwift and compares bit for bit.
//
//  Modes:
//    oracle camera   <frames.txt> <out.txt>
//        Pinhole: project (cv::Point3f, Vector3f, Vector3d), projectMat, unprojectEig, unproject,
//        projectJac, toK_, uncertainty2, IsEqual, epipolarConstrain; cv::undistortPoints as
//        Frame::UndistortKeyPoints calls it (K and P = K as CV_32F, distortion N x 1 CV_32F, in place),
//        with CV_32FC2 points (as ORB-SLAM3). (The port has no double
//        overload, so there are no CV_64FC2 records.)
//        Inputs: real ORB keypoints (C++ ORBextractor 1500/1.2/8/20/7 on the first frames of frames.txt)
//        and seeded synthetic points. epipolarConstrain returns a bool; to compare its internal
//        dsqr bit for bit the oracle also records the smallest float `unc` for which it returns true
//        (a bisection over the float bit patterns: dsqr < 3.84*unc is monotone in unc).
//    oracle imu      <recording dir> <out.txt>
//        Reads <rec>/orbslam3.yaml with ORB_SLAM3::Settings (IMU_MONOCULAR), builds IMU::Calib as
//        Tracking does (noise * sqrt(freq), walk / sqrt(freq)), reads <rec>/euroc like the
//        mono_inertial runner and, for every frame, forms the IMU measurements exactly as
//        Tracking::PreintegrateIMU does (queue, interpolation at the frame times, mImuPer = 0.001).
//        Per frame interval: Preintegrated(bias != 0) + IntegrateNewMeasurement, copy constructor,
//        SetNewBias, GetDelta* / GetUpdated* / GetOriginal*, GetDeltaBias, Reintegrate, MergePrevious,
//        CopyFrom; a keyframe-like Preintegrated over 10 frame intervals; and the free functions
//        IntegratedRotation, RightJacobianSO3, InverseRightJacobianSO3, NormalizeRotation on seeded inputs.
//    oracle settings <settings.yaml> <sensor 0|3> <out.txt>
//        ORB_SLAM3::Settings(yaml, sensor): all getters and the private members the port keeps.
//    oracle filestorage <cases.txt> <docdir> <out.txt>
//        cv::FileStorage(file, READ) on every document of cases.txt (written to <docdir>, the markers
//        <TAB> <CR> <BOM> <NOEOL> stand for a tab, a carriage return, a UTF-8 BOM and "no line end
//        after the last line"): whether OpenCV throws, and every node to depth 3 (type, size, int,
//        float, double, string); for map nodes also node.mat() as Converter::toSophus reads it
//        (rowRange(0,3).colRange(0,3).at<float>, rowRange(0,3).col(3).at<float>).
//
//  Output: one record per line, "<TAG> <values>", every float / double as its bit pattern in hex
//  (%08x / %016llx), so nothing is lost in printing.
//  Build and run: see build.sh and run.sh next to this file.
//
//  This file is part of phonevio's translation of ORB-SLAM3 and is under the GNU General Public
//  License, version 3 or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira,
//  Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <deque>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <mutex>
#include <iostream>
#include <algorithm>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <opencv2/core/core.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/features2d/features2d.hpp>
#include <opencv2/core/persistence.hpp>
#include <sophus/se3.hpp>
#include <ImageIO/ImageIO.h>
#include <CoreGraphics/CoreGraphics.h>
#include "SerializationUtils.h"
#include "GeometricTools.h"
#include "Converter.h"

// The private members (Settings::originalCalib1_, Preintegrated::mvMeasurements ...) are read
// directly; every library header is included above, so only these classes are affected.
#define private public
#define protected public
#include "ImuTypes.h"
#include "CameraModels/GeometricCamera.h"
#include "CameraModels/Pinhole.h"
#include "Settings.h"
#undef private
#undef protected
#include "ORBextractor.h"
#include "System.h"

using namespace std;

// MARK: - output

static FILE* gOut = nullptr;

static void putF(float v) { uint32_t u; memcpy(&u, &v, 4); fprintf(gOut, " %08x", u); }
static void putD(double v) { uint64_t u; memcpy(&u, &v, 8); fprintf(gOut, " %016llx", (unsigned long long)u); }
static void putI(long long v) { fprintf(gOut, " %lld", v); }
static void putS(const string& s) {
    // strings are written as hex bytes ("-" for an empty string)
    if (s.empty()) { fprintf(gOut, " -"); return; }
    fprintf(gOut, " ");
    for (unsigned char c : s) fprintf(gOut, "%02x", c);
}
static void tag(const char* t) { fprintf(gOut, "%s", t); }
static void endl_() { fprintf(gOut, "\n"); }

static void putM3f(const Eigen::Matrix3f& M) { for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) putF(M(r, c)); }
static void putV3f(const Eigen::Vector3f& v) { for (int i = 0; i < 3; i++) putF(v(i)); }
static void putBias(const ORB_SLAM3::IMU::Bias& b) { putF(b.bax); putF(b.bay); putF(b.baz); putF(b.bwx); putF(b.bwy); putF(b.bwz); }

// MARK: - seeded generator (inputs only; they are written to the file)

static uint64_t gRng = 0x9E3779B97F4A7C15ULL;
static double urand() {  // xorshift64*, [0, 1)
    gRng ^= gRng >> 12; gRng ^= gRng << 25; gRng ^= gRng >> 27;
    return (double)((gRng * 2685821657736338717ULL) >> 11) * (1.0 / 9007199254740992.0);
}
static double urange(double a, double b) { return a + (b - a) * urand(); }

// MARK: - images and keypoints (real data)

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

static vector<string> readLines(const string& path) {
    vector<string> v;
    ifstream f(path);
    string l;
    while (getline(f, l)) if (!l.empty()) v.push_back(l);
    return v;
}

// MARK: - camera

static int epiFlipUnc(ORB_SLAM3::Pinhole& c1, ORB_SLAM3::GeometricCamera* c2, const cv::KeyPoint& k1, const cv::KeyPoint& k2,
                      const Eigen::Matrix3f& R12, const Eigen::Vector3f& t12, float sigma, uint32_t& flip) {
    // smallest positive float unc (by bit pattern) with epipolarConstrain == true; 0 if none up to +inf
    auto test = [&](uint32_t bits) { float u; memcpy(&u, &bits, 4); return c1.epipolarConstrain(c2, k1, k2, R12, t12, sigma, u); };
    uint32_t lo = 0, hi = 0x7f800000u;  // test(lo) false (unc = 0), hi = +inf
    if (!test(hi)) { flip = 0; return 0; }
    if (test(lo)) { flip = 0; return 1; }
    while (hi - lo > 1) {
        uint32_t mid = lo + (hi - lo) / 2;
        if (test(mid)) hi = mid; else lo = mid;
    }
    flip = hi;
    return 2;
}

static Eigen::Matrix3d expSO3d(const Eigen::Vector3d& w) { return Sophus::SO3d::exp(w).matrix(); }

static int modeCamera(const string& framesList) {
    vector<vector<float>> params = {
        {447.0372f, 447.0372f, 318.4605f, 242.7765f},  // iphone-lego1
        {722.2667f, 722.2667f, 428.7067f, 236.0467f},  // advio-15
        {527.2318f, 527.2318f, 311.5985f, 239.8802f},  // 76f5cdbb01
        {458.654f, 457.296f, 367.215f, 248.375f},      // EuRoC cam0 (fx != fy)
    };
    vector<pair<int, int>> sizes = {{640, 480}, {853, 480}, {640, 480}, {752, 480}};
    vector<ORB_SLAM3::Pinhole*> cams;
    for (auto& p : params) cams.push_back(new ORB_SLAM3::Pinhole(p));

    // Real keypoints: C++ ORBextractor on the first 4 frames of frames.txt
    vector<vector<cv::KeyPoint>> realKps;
    {
        vector<string> frames = readLines(framesList);
        ORB_SLAM3::ORBextractor ex(1500, 1.2f, 8, 20, 7);
        for (size_t i = 0; i < frames.size() && realKps.size() < 4; i++) {
            cv::Mat im;
            if (!readGray(frames[i], im)) { fprintf(stderr, "cannot read %s\n", frames[i].c_str()); return 1; }
            vector<cv::KeyPoint> kps; cv::Mat desc; vector<int> lap = {0, 0};
            ex(im, cv::Mat(), kps, desc, lap);
            realKps.push_back(kps);
        }
    }

    for (size_t ci = 0; ci < cams.size(); ci++) {
        ORB_SLAM3::Pinhole& cam = *cams[ci];
        int W = sizes[ci].first, H = sizes[ci].second;
        tag("CAM"); putI(ci); for (float p : params[ci]) putF(p); putI(W); putI(H); endl_();
        tag("TOK"); putI(ci); putM3f(cam.toK_()); endl_();
        tag("UNC2"); putI(ci); putF(cam.uncertainty2(Eigen::Vector2d(1, 2))); endl_();
        for (int n = 0; n < 3000; n++) {
            double x = urange(-3, 3), y = urange(-3, 3), z;
            int kind = n % 10;
            if (kind < 7) z = urange(0.2, 12); else if (kind == 7) z = urange(1e-4, 1e-2); else if (kind == 8) z = -urange(0.1, 5); else z = urange(50, 500);
            Eigen::Vector3f vf((float)x, (float)y, (float)z);
            cv::Point3f pf(vf(0), vf(1), vf(2));
            Eigen::Vector2f a = cam.project(vf);
            cv::Point2f b = cam.project(pf);
            Eigen::Vector2f c = cam.projectMat(pf);
            tag("PROJF"); putI(ci); putV3f(vf); putF(a(0)); putF(a(1)); putF(b.x); putF(b.y); putF(c(0)); putF(c(1)); endl_();
            Eigen::Vector3d vd(x, y, z);
            Eigen::Vector2d d = cam.project(vd);
            Eigen::Matrix<double, 2, 3> J = cam.projectJac(vd);
            tag("PROJD"); putI(ci); putD(x); putD(y); putD(z); putD(d(0)); putD(d(1));
            for (int r = 0; r < 2; r++) for (int cc = 0; cc < 3; cc++) putD(J(r, cc));
            endl_();
            cv::Point2f uv((float)urange(-60, W + 60), (float)urange(-60, H + 60));
            Eigen::Vector3f ue = cam.unprojectEig(uv);
            cv::Point3f up = cam.unproject(uv);
            tag("UNPROJ"); putI(ci); putF(uv.x); putF(uv.y); putV3f(ue); putF(up.x); putF(up.y); putF(up.z); endl_();
        }
        // IsEqual (C++ abs on the float difference against the double 1e-6)
        for (int d = 0; d < 9; d++) {
            vector<float> q = params[ci];
            float deltas[9] = {0.f, 1e-7f, 5e-7f, 9.9e-7f, 1.5e-6f, 1e-5f, 0.4f, 0.6f, 2.0f};
            int which = d % 4;
            q[which] = q[which] + deltas[d];
            ORB_SLAM3::Pinhole other(q);
            tag("ISEQ"); putI(ci); for (float v : q) putF(v); putI(cam.IsEqual(&other) ? 1 : 0); endl_();
        }
    }

    // epipolarConstrain: geometric cases (consistent pairs with pixel noise, both cameras) ...
    for (int n = 0; n < 4000; n++) {
        int i1 = n % 4, i2 = (n / 4) % 4;
        ORB_SLAM3::Pinhole& c1 = *cams[i1];
        ORB_SLAM3::GeometricCamera* c2 = cams[i2];
        Eigen::Vector3d w(urange(-0.4, 0.4), urange(-0.4, 0.4), urange(-0.4, 0.4));
        Eigen::Matrix3d R21 = expSO3d(w);
        Eigen::Vector3d t21(urange(-0.5, 0.5), urange(-0.5, 0.5), urange(-0.5, 0.5));
        if (n % 97 == 0) t21.setZero();  // den == 0
        Eigen::Vector3d X(urange(-2, 2), urange(-2, 2), urange(0.5, 8));
        Eigen::Vector3d X2 = R21 * X + t21;
        double s = (n % 3 == 0) ? 0.0 : urange(0, 4);
        cv::KeyPoint k1, k2;
        k1.pt = cv::Point2f((float)(params[i1][0] * X(0) / X(2) + params[i1][2] + urange(-s, s)),
                            (float)(params[i1][1] * X(1) / X(2) + params[i1][3] + urange(-s, s)));
        k2.pt = cv::Point2f((float)(params[i2][0] * X2(0) / X2(2) + params[i2][2] + urange(-s, s)),
                            (float)(params[i2][1] * X2(1) / X2(2) + params[i2][3] + urange(-s, s)));
        Eigen::Matrix3f R12 = R21.transpose().cast<float>();
        Eigen::Vector3f t12 = (-R21.transpose() * t21).cast<float>();
        float sigma = (float)pow(1.2, 2 * (n % 8));
        float unc = (n % 5 == 0) ? sigma : 1.0f;
        bool r = c1.epipolarConstrain(c2, k1, k2, R12, t12, sigma, unc);
        uint32_t flip; int kind = epiFlipUnc(c1, c2, k1, k2, R12, t12, sigma, flip);
        tag("EPI"); putI(i1); putI(i2); putF(k1.pt.x); putF(k1.pt.y); putF(k2.pt.x); putF(k2.pt.y);
        putM3f(R12); putV3f(t12); putF(sigma); putF(unc); putI(r ? 1 : 0); putI(kind); fprintf(gOut, " %08x", flip); endl_();
    }
    // ... and real keypoint pairs of consecutive real frames with a random relative pose
    for (size_t f = 0; f + 1 < realKps.size(); f++) {
        const vector<cv::KeyPoint>& A = realKps[f];
        const vector<cv::KeyPoint>& B = realKps[f + 1];
        for (size_t n = 0; n < 600 && n < A.size() && n < B.size(); n++) {
            int i1 = (int)(n % 2), i2 = (int)((n / 2) % 2);
            Eigen::Vector3d w(urange(-0.2, 0.2), urange(-0.2, 0.2), urange(-0.2, 0.2));
            Eigen::Matrix3f R12 = expSO3d(w).cast<float>();
            Eigen::Vector3f t12((float)urange(-0.3, 0.3), (float)urange(-0.3, 0.3), (float)urange(-0.3, 0.3));
            const cv::KeyPoint& k1 = A[n];
            const cv::KeyPoint& k2 = B[(n * 7) % B.size()];
            float sigma = 1.44f, unc = 1.0f;
            bool r = cams[i1]->epipolarConstrain(cams[i2], k1, k2, R12, t12, sigma, unc);
            uint32_t flip; int kind = epiFlipUnc(*cams[i1], cams[i2], k1, k2, R12, t12, sigma, flip);
            tag("EPI"); putI(i1); putI(i2); putF(k1.pt.x); putF(k1.pt.y); putF(k2.pt.x); putF(k2.pt.y);
            putM3f(R12); putV3f(t12); putF(sigma); putF(unc); putI(r ? 1 : 0); putI(kind); fprintf(gOut, " %08x", flip); endl_();
        }
    }

    // cv::undistortPoints as Frame::UndistortKeyPoints / ComputeImageBounds call it
    vector<vector<float>> dists = {
        {0.f, 0.f, 0.f, 0.f},
        {0.f, 0.f, 0.f, 0.f, 0.f},
        {-0.28340811f, 0.07395907f, 0.00019359f, 1.76187114e-05f},      // EuRoC cam0
        {-0.28340811f, 0.07395907f, 0.00019359f, 1.76187114e-05f, 0.02f},
        {-0.6f, 0.3f, 0.002f, -0.001f, -0.08f},                        // strong barrel
        {0.4f, 0.2f, -0.003f, 0.004f},                                 // pincushion
        {-1.5f, 0.0f, 0.0f, 0.0f, 0.0f},                               // icdist < 0 far out
        {0.0123f, -0.0456f, 0.000789f, -0.000321f, 0.0111f},           // phone-like, small
    };
    for (size_t ci = 0; ci < cams.size(); ci++) {
        int W = sizes[ci].first, H = sizes[ci].second;
        for (size_t di = 0; di < dists.size(); di++) {
            vector<cv::Point2f> pts;
            // image corners as ComputeImageBounds, then real keypoints, then synthetic ones
            pts.push_back(cv::Point2f(0.0f, 0.0f)); pts.push_back(cv::Point2f((float)W, 0.0f));
            pts.push_back(cv::Point2f(0.0f, (float)H)); pts.push_back(cv::Point2f((float)W, (float)H));
            const vector<cv::KeyPoint>& kps = realKps[(ci + di) % realKps.size()];
            for (size_t k = 0; k < kps.size() && k < 800; k++) pts.push_back(kps[k].pt);
            for (int k = 0; k < 400; k++) {
                if (k % 4 == 3) pts.push_back(cv::Point2f((float)urange(-3 * W, 4 * W), (float)urange(-3 * H, 4 * H)));
                else pts.push_back(cv::Point2f((float)urange(-20, W + 20), (float)urange(-20, H + 20)));
            }
            int N = (int)pts.size();
            cv::Mat mat(N, 2, CV_32F);
            for (int i = 0; i < N; i++) { mat.at<float>(i, 0) = pts[i].x; mat.at<float>(i, 1) = pts[i].y; }
            cv::Mat K = cams[ci]->toK();
            cv::Mat mK = K.clone();
            cv::Mat D((int)dists[di].size(), 1, CV_32F);
            for (size_t j = 0; j < dists[di].size(); j++) D.at<float>((int)j) = dists[di][j];
            mat = mat.reshape(2);
            cv::undistortPoints(mat, mat, K, D, cv::Mat(), mK);
            mat = mat.reshape(1);
            tag("UND"); putI(ci); putI(dists[di].size()); for (float v : dists[di]) putF(v); putI(N); endl_();
            for (int i = 0; i < N; i++) {
                tag("UP"); putF(pts[i].x); putF(pts[i].y); putF(mat.at<float>(i, 0)); putF(mat.at<float>(i, 1)); endl_();
            }
        }
    }
    return 0;
}

// MARK: - IMU

static void dumpPre(const char* t, int id, ORB_SLAM3::IMU::Preintegrated* p) {
    tag(t); putI(id);
    putF(p->dT);
    for (int r = 0; r < 15; r++) for (int c = 0; c < 15; c++) putF(p->C(r, c));
    for (int r = 0; r < 15; r++) for (int c = 0; c < 15; c++) putF(p->Info(r, c));
    for (int i = 0; i < 6; i++) putF(p->Nga.diagonal()(i));
    for (int i = 0; i < 6; i++) putF(p->NgaWalk.diagonal()(i));
    putBias(p->b); putBias(p->bu);
    for (int i = 0; i < 6; i++) putF(p->db(i));
    putM3f(p->dR); putV3f(p->dV); putV3f(p->dP);
    putM3f(p->JRg); putM3f(p->JVg); putM3f(p->JVa); putM3f(p->JPg); putM3f(p->JPa);
    putV3f(p->avgA); putV3f(p->avgW);
    putI(p->mvMeasurements.size());
    for (auto& m : p->mvMeasurements) { putV3f(m.a); putV3f(m.w); putF(m.t); }
    // getters
    putM3f(p->GetUpdatedDeltaRotation()); putV3f(p->GetUpdatedDeltaVelocity()); putV3f(p->GetUpdatedDeltaPosition());
    putM3f(p->GetOriginalDeltaRotation()); putV3f(p->GetOriginalDeltaVelocity()); putV3f(p->GetOriginalDeltaPosition());
    putBias(p->GetOriginalBias()); putBias(p->GetUpdatedBias());
    Eigen::Matrix<float, 6, 1> db = p->GetDeltaBias();
    for (int i = 0; i < 6; i++) putF(db(i));
    endl_();
}

static void dumpBiasQueries(int id, ORB_SLAM3::IMU::Preintegrated* p, const ORB_SLAM3::IMU::Bias& bq) {
    tag("QUERY"); putI(id); putBias(bq);
    putM3f(p->GetDeltaRotation(bq)); putV3f(p->GetDeltaVelocity(bq)); putV3f(p->GetDeltaPosition(bq));
    putBias(p->GetDeltaBias(bq));
    endl_();
}

static int modeImu(const string& rec) {
    string yaml = rec + "/orbslam3.yaml", root = rec + "/euroc";
    ORB_SLAM3::Settings settings(yaml, ORB_SLAM3::System::IMU_MONOCULAR);
    float Ng = settings.noiseGyro(), Na = settings.noiseAcc(), Ngw = settings.gyroWalk(), Naw = settings.accWalk();
    float mImuFreq = settings.imuFrequency();
    const float sf = sqrt(mImuFreq);
    Sophus::SE3f Tbc = settings.Tbc();
    ORB_SLAM3::IMU::Calib calib(Tbc, Ng * sf, Na * sf, Ngw / sf, Naw / sf);
    tag("CALIB"); putF(Ng); putF(Na); putF(Ngw); putF(Naw); putF(mImuFreq); putF(sf);
    { Eigen::Matrix4f m = Tbc.matrix(); for (int r = 0; r < 4; r++) for (int c = 0; c < 4; c++) putF(m(r, c)); }
    { Eigen::Matrix4f m = calib.mTcb.matrix(); for (int r = 0; r < 4; r++) for (int c = 0; c < 4; c++) putF(m(r, c)); }
    { Eigen::Matrix4f m = calib.mTbc.matrix(); for (int r = 0; r < 4; r++) for (int c = 0; c < 4; c++) putF(m(r, c)); }
    for (int i = 0; i < 6; i++) putF(calib.Cov.diagonal()(i));
    for (int i = 0; i < 6; i++) putF(calib.CovWalk.diagonal()(i));
    putI(calib.mbIsSet ? 1 : 0);
    endl_();

    // the recording, read as the mono_inertial runner reads it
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
    if (stamps.empty() || imu.empty()) { fprintf(stderr, "no frames or IMU in %s\n", root.c_str()); return 1; }

    const double mImuPer = 0.001;
    deque<ORB_SLAM3::IMU::Point> mlQueueImuData;
    size_t next = 0;
    while (next < imu.size() && imu[next][0] <= stamps[0] * 1e-9) ++next;
    if (next > 0) --next;

    ORB_SLAM3::IMU::Bias b0(0.05f, -0.03f, 0.08f, 0.002f, -0.004f, 0.003f);
    ORB_SLAM3::IMU::Bias b1(0.051f, -0.0315f, 0.0792f, 0.0021f, -0.00395f, 0.00312f);
    ORB_SLAM3::IMU::Bias bq(0.049f, -0.0302f, 0.0811f, 0.00197f, -0.00404f, 0.00298f);
    ORB_SLAM3::IMU::Preintegrated* prev = nullptr;
    ORB_SLAM3::IMU::Preintegrated* pKF = new ORB_SLAM3::IMU::Preintegrated(b0, calib);
    int kfCount = 0, intervals = 0;
    double prevT = stamps[0] * 1e-9;
    for (size_t k = 0; k < stamps.size(); ++k) {
        double t = stamps[k] * 1e-9;
        if (k > 0) {
            while (next < imu.size() && imu[next][0] <= t) {
                const vector<double>& s = imu[next];
                mlQueueImuData.push_back(ORB_SLAM3::IMU::Point((float)s[1], (float)s[2], (float)s[3], (float)s[4], (float)s[5], (float)s[6], s[0]));
                ++next;
            }
        }
        if (k == 0) { prevT = t; continue; }
        // Tracking::PreintegrateIMU
        vector<ORB_SLAM3::IMU::Point> mvImuFromLastFrame;
        if (mlQueueImuData.empty()) { prevT = t; continue; }
        while (true) {
            if (!mlQueueImuData.empty()) {
                ORB_SLAM3::IMU::Point* m = &mlQueueImuData.front();
                if (m->t < prevT - mImuPer) mlQueueImuData.pop_front();
                else if (m->t < t - mImuPer) { mvImuFromLastFrame.push_back(*m); mlQueueImuData.pop_front(); }
                else { mvImuFromLastFrame.push_back(*m); break; }
            } else break;
        }
        const int n = (int)mvImuFromLastFrame.size() - 1;
        if (n <= 0) { prevT = t; continue; }
        ORB_SLAM3::IMU::Preintegrated* pF = new ORB_SLAM3::IMU::Preintegrated(b0, calib);
        for (int i = 0; i < n; i++) {
            float tstep;
            Eigen::Vector3f acc, angVel;
            if ((i == 0) && (i < (n - 1))) {
                float tab = mvImuFromLastFrame[i + 1].t - mvImuFromLastFrame[i].t;
                float tini = mvImuFromLastFrame[i].t - prevT;
                acc = (mvImuFromLastFrame[i].a + mvImuFromLastFrame[i + 1].a -
                       (mvImuFromLastFrame[i + 1].a - mvImuFromLastFrame[i].a) * (tini / tab)) * 0.5f;
                angVel = (mvImuFromLastFrame[i].w + mvImuFromLastFrame[i + 1].w -
                          (mvImuFromLastFrame[i + 1].w - mvImuFromLastFrame[i].w) * (tini / tab)) * 0.5f;
                tstep = mvImuFromLastFrame[i + 1].t - prevT;
            } else if (i < (n - 1)) {
                acc = (mvImuFromLastFrame[i].a + mvImuFromLastFrame[i + 1].a) * 0.5f;
                angVel = (mvImuFromLastFrame[i].w + mvImuFromLastFrame[i + 1].w) * 0.5f;
                tstep = mvImuFromLastFrame[i + 1].t - mvImuFromLastFrame[i].t;
            } else if ((i > 0) && (i == (n - 1))) {
                float tab = mvImuFromLastFrame[i + 1].t - mvImuFromLastFrame[i].t;
                float tend = mvImuFromLastFrame[i + 1].t - t;
                acc = (mvImuFromLastFrame[i].a + mvImuFromLastFrame[i + 1].a -
                       (mvImuFromLastFrame[i + 1].a - mvImuFromLastFrame[i].a) * (tend / tab)) * 0.5f;
                angVel = (mvImuFromLastFrame[i].w + mvImuFromLastFrame[i + 1].w -
                          (mvImuFromLastFrame[i + 1].w - mvImuFromLastFrame[i].w) * (tend / tab)) * 0.5f;
                tstep = t - mvImuFromLastFrame[i].t;
            } else {
                acc = mvImuFromLastFrame[i].a;
                angVel = mvImuFromLastFrame[i].w;
                tstep = t - prevT;
            }
            pF->IntegrateNewMeasurement(acc, angVel, tstep);
            pKF->IntegrateNewMeasurement(acc, angVel, tstep);
        }
        int id = intervals++;
        dumpPre("PRE", id, pF);                       // fresh integration (the measurements are in it)
        ORB_SLAM3::IMU::Preintegrated* pCopy = new ORB_SLAM3::IMU::Preintegrated(pF);
        dumpBiasQueries(id, pF, bq);
        pF->SetNewBias(b1);
        dumpPre("NEWBIAS", id, pF);
        dumpBiasQueries(id, pF, bq);
        pF->Reintegrate();
        dumpPre("REINT", id, pF);
        if (prev) {
            ORB_SLAM3::IMU::Preintegrated* pM = new ORB_SLAM3::IMU::Preintegrated(pCopy);
            pM->SetNewBias(b1);
            pM->MergePrevious(prev);
            dumpPre("MERGE", id, pM);
            delete pM;
        }
        ORB_SLAM3::IMU::Preintegrated* pCF = new ORB_SLAM3::IMU::Preintegrated(b1, calib);
        pCF->CopyFrom(pCopy);
        dumpPre("COPYFROM", id, pCF);
        delete pCF;
        delete pF;
        delete prev;
        prev = pCopy;
        if (++kfCount == 10) {  // keyframe-like preintegration over 10 intervals
            dumpPre("KF", id, pKF);
            delete pKF;
            pKF = new ORB_SLAM3::IMU::Preintegrated(b0, calib);
            kfCount = 0;
        }
        prevT = t;
    }

    // free functions on seeded inputs
    for (int n = 0; n < 3000; n++) {
        double mag = pow(10.0, urange(-7, 0.5));
        Eigen::Vector3d dir(urange(-1, 1), urange(-1, 1), urange(-1, 1));
        dir.normalize();
        Eigen::Vector3f v = (dir * mag).cast<float>();
        Eigen::Matrix3f J = ORB_SLAM3::IMU::RightJacobianSO3(v(0), v(1), v(2));
        Eigen::Matrix3f Jv = ORB_SLAM3::IMU::RightJacobianSO3(v);
        Eigen::Matrix3f Ji = ORB_SLAM3::IMU::InverseRightJacobianSO3(v(0), v(1), v(2));
        Eigen::Matrix3f Jiv = ORB_SLAM3::IMU::InverseRightJacobianSO3(v);
        ORB_SLAM3::IMU::Bias bb((float)urange(-0.1, 0.1), (float)urange(-0.1, 0.1), (float)urange(-0.1, 0.1),
                                (float)urange(-0.01, 0.01), (float)urange(-0.01, 0.01), (float)urange(-0.01, 0.01));
        float dt = (float)urange(0.0005, 0.05);
        Eigen::Vector3f w = (v / dt);
        ORB_SLAM3::IMU::IntegratedRotation ir(w, bb, dt);
        tag("FUNC"); putV3f(v); putM3f(J); putM3f(Jv); putM3f(Ji); putM3f(Jiv);
        putV3f(w); putBias(bb); putF(dt); putM3f(ir.deltaR); putM3f(ir.rightJ);  // ir.deltaT is never assigned by the C++ constructor
        endl_();
        // NormalizeRotation of a perturbed rotation
        Eigen::Matrix3f R = Sophus::SO3d::exp(dir * mag * 3).matrix().cast<float>();
        double eps = pow(10.0, urange(-7, -1));
        for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) R(r, c) += (float)urange(-eps, eps);
        if (n % 50 == 0) R(0, 0) = -R(0, 0);  // a reflection-like input
        Eigen::Matrix3f Rn = ORB_SLAM3::IMU::NormalizeRotation(R);
        tag("NORM"); putM3f(R); putM3f(Rn); endl_();
    }
    return 0;
}

// MARK: - Settings

static int modeSettings(const string& yaml, int sensor) {
    ORB_SLAM3::Settings s(yaml, sensor);
    tag("SENSOR"); putI(s.sensor_); endl_();
    tag("CAMTYPE"); putI((int)s.cameraType()); endl_();
    tag("CAM1"); putI(s.camera1()->GetType()); putI(s.camera1()->size());
    for (size_t i = 0; i < s.camera1()->size(); i++) putF(s.camera1()->getParameter((int)i));
    endl_();
    tag("ORIGCAM1"); putI(s.originalCalib1_->size());
    for (size_t i = 0; i < s.originalCalib1_->size(); i++) putF(s.originalCalib1_->getParameter((int)i));
    endl_();
    tag("CAM1K"); putM3f(static_cast<ORB_SLAM3::Pinhole*>(s.camera1())->toK_()); endl_();
    cv::Mat D = s.camera1DistortionCoef();
    tag("DIST"); putI(D.rows * D.cols); for (int i = 0; i < D.rows * D.cols; i++) putF(D.at<float>(i)); endl_();
    tag("UNDIST"); putI(s.needToUndistort()); endl_();
    tag("ORIGSIZE"); putI(s.originalImSize_.width); putI(s.originalImSize_.height); endl_();
    tag("NEWSIZE"); putI(s.newImSize().width); putI(s.newImSize().height); endl_();
    tag("FPS"); putF(s.fps()); endl_();
    tag("RGB"); putI(s.rgb()); endl_();
    tag("RESIZE"); putI(s.needToResize()); endl_();
    tag("RECTIFY"); putI(s.needToRectify()); endl_();
    if (sensor == ORB_SLAM3::System::IMU_MONOCULAR) {
        tag("IMUNOISE"); putF(s.noiseGyro()); putF(s.noiseAcc()); putF(s.gyroWalk()); putF(s.accWalk()); putF(s.imuFrequency()); endl_();
        Sophus::SE3f T = s.Tbc();
        tag("TBC");
        Eigen::Matrix4f m = T.matrix(); for (int r = 0; r < 4; r++) for (int c = 0; c < 4; c++) putF(m(r, c));
        Eigen::Quaternionf q = T.unit_quaternion(); putF(q.x()); putF(q.y()); putF(q.z()); putF(q.w());
        endl_();
        tag("INSERTKF"); putI(s.insertKFsWhenLost()); endl_();
    }
    tag("ORB"); putI(s.nFeatures()); putF(s.scaleFactor()); putI(s.nLevels()); putF(s.initThFAST()); putF(s.minThFAST()); endl_();
    tag("ATLAS"); putS(s.atlasLoadFile()); putS(s.atlasSaveFile()); endl_();
    tag("THFAR"); putF(s.thFarPoints()); endl_();
    return 0;
}

// MARK: - FileStorage

static void dumpNode(const cv::FileNode& n, const string& path, int depth) {
    tag("FSNODE"); putS(path); putI(n.empty() ? -1 : n.type()); putI((long long)n.size());
    putI(n.isInt()); putI(n.isReal()); putI(n.isString());
    putD(n.real()); putI((int)n); putF((float)n); putS(n.string());
    endl_();
    if (n.isMap()) {
        tag("FSMAT");
        try {
            cv::Mat T = n.mat();
            cv::Mat R = T.rowRange(0, 3).colRange(0, 3);
            cv::Mat t = T.rowRange(0, 3).col(3);
            putI(1);
            for (int r = 0; r < 3; r++) { for (int c = 0; c < 3; c++) putF(R.at<float>(r, c)); putF(t.at<float>(r)); }
        } catch (cv::Exception&) { putI(0); }
        endl_();
    }
    if (depth >= 3) return;
    if (n.isMap()) {
        for (cv::FileNodeIterator it = n.begin(); it != n.end(); ++it) dumpNode(*it, path + "/" + (*it).name(), depth + 1);
    } else if (n.isSeq()) {
        int i = 0;
        for (cv::FileNodeIterator it = n.begin(); it != n.end(); ++it, ++i) dumpNode(*it, path + "/" + to_string(i), depth + 1);
    }
}

static int modeFileStorage(const string& casesPath, const string& docDir) {
    vector<pair<string, string>> docs;
    {
        ifstream f(casesPath);
        string line;
        while (getline(f, line)) {
            if (line.compare(0, 4, "=== ") == 0) { docs.push_back({line.substr(4), ""}); continue; }
            if (docs.empty()) continue;
            string& d = docs.back().second;
            if (line == "<NOEOL>") { if (!d.empty() && d.back() == '\n') d.pop_back(); continue; }
            string out;
            for (size_t i = 0; i < line.size();) {
                if (line.compare(i, 5, "<TAB>") == 0) { out += '\t'; i += 5; }
                else if (line.compare(i, 4, "<CR>") == 0) { out += '\r'; i += 4; }
                else if (line.compare(i, 5, "<BOM>") == 0) { out += "\xEF\xBB\xBF"; i += 5; }
                else out += line[i++];
            }
            d += out + "\n";
        }
    }
    for (size_t k = 0; k < docs.size(); k++) {
        string path = docDir + "/" + to_string(k) + ".yaml";
        { ofstream o(path, ios::binary); o << docs[k].second; }
        tag("FSDOC"); putS(docs[k].first); putS(path);
        try {
            cv::FileStorage fs(path, cv::FileStorage::READ);
            putI(1); putI(fs.isOpened()); endl_();
            if (fs.isOpened()) {
                cv::FileNode root = fs.root();
                dumpNode(root, "", 0);
            }
        } catch (cv::Exception& e) { putI(0); endl_(); }
    }
    return 0;
}

int main(int argc, char** argv) {
    if (argc < 4) {
        fprintf(stderr, "usage: oracle camera <frames.txt> <out> | imu <recording dir> <out> | settings <yaml> <sensor> <out>"
                        " | filestorage <cases.txt> <docdir> <out>\n");
        return 2;
    }
    string mode = argv[1];
    string outPath = argv[argc - 1];
    gOut = fopen(outPath.c_str(), "w");
    if (!gOut) { fprintf(stderr, "cannot write %s\n", outPath.c_str()); return 2; }
    int r = 2;
    if (mode == "camera") r = modeCamera(argv[2]);
    else if (mode == "imu") r = modeImu(argv[2]);
    else if (mode == "settings" && argc == 5) r = modeSettings(argv[2], atoi(argv[3]));
    else if (mode == "filestorage" && argc == 5) r = modeFileStorage(argv[2], argv[3]);
    else fprintf(stderr, "unknown mode %s\n", mode.c_str());
    fclose(gOut);
    return r;
}
