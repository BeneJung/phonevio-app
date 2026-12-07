//
//  oracle.cpp (scripts/settings_stereo_check)
//  phonevio: verification of SettingsStereo.swift and CVStereoRectify.swift (OrbSlamSwift)
//  against the original ORB-SLAM3 Settings and OpenCV 4.10.
//
//  The C++ side of the check. It calls the ORIGINAL ORB_SLAM3::Settings of the C++ ORB-SLAM3 static library
//  (~/.orbslam3-upstream/build/macos/liborbslam3.a) and its OpenCV 4.10 (Mac arm64) and writes inputs and
//  results: scalars to a text file (one record per line, "<TAG> <values>", floats / doubles as bit
//  patterns in hex), arrays (maps, images) to a binary file whose byte offsets the text names.
//
//  Modes:
//    oracle settings <yaml> <sensor> <out.txt> <out.bin>
//        ORB_SLAM3::Settings(yaml, sensor): every member for that sensor; if it rectifies, the
//        maps M1l M2l M1r M2r and the stereoRectify outputs R1 R2 P1 P2 Q, recomputed exactly as
//        Settings::precomputeRectificationMaps does (and checked against the stored maps).
//    oracle rectify <n> <seed> <out.txt> <out.bin>
//        n random cases of cv::stereoRectify (random K, distortion none / 4 / 5 float coefficients,
//        R, T horizontal or vertical, flags, alpha, newImageSize) followed by
//        cv::initUndistortRectifyMap(K, D, R1/R2, P1/P2, size, CV_32F) for both cameras; also
//        cv::Rodrigues in both directions and cv::undistortPoints with R and P on random inputs.
//    oracle remap <n> <seed> <out.txt> <out.bin>
//        n random cv::remap(INTER_LINEAR) cases: random 8-bit image, random CV_32FC1 maps (inside,
//        outside, borders, exact grid values and ties, huge values, NaN).
//    oracle edge <out.txt> <out.bin>
//        targeted cases for the branches the random ones do not reach (singular and out-of-range
//        Rodrigues inputs, half turns, icdist < 0, 8 / 12 / 14 coefficients, tiny map sizes, no R /
//        no newCameraMatrix, singular newCameraMatrix, exact-axis baselines, remap column blocks
//        with huge / infinite / NaN coordinates), written as RODR, UNDP, MAPX, RECT and REMAP records.
//    oracle euroc <mav0 dir> <yaml> <sensor> <nframes> <out.txt> <out.bin>
//        Settings(yaml, sensor) and, for the first nframes of cam0/data.csv, cv::imread of the
//        left and right PNG (IMREAD_UNCHANGED, as stereo_euroc.cc) and cv::remap with M1l/M2l,
//        M1r/M2r and INTER_LINEAR, as System::TrackStereo: the input pixels' FNV-1a hash and the
//        output images.
//
//  Build and run: see build.sh next to this file.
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
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <random>
#include <iostream>
#include <mutex>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <opencv2/core/core.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/core/eigen.hpp>
#include <sophus/se3.hpp>
#include "SerializationUtils.h"
#include "GeometricTools.h"
#include "Converter.h"

#define private public
#define protected public
#include "CameraModels/GeometricCamera.h"
#include "CameraModels/Pinhole.h"
#include "CameraModels/KannalaBrandt8.h"
#include "Settings.h"
#undef private
#undef protected
#include "System.h"

using namespace std;

// MARK: - output

static FILE* gOut = nullptr;
static FILE* gBin = nullptr;
static long long gBinOff = 0;

static void putF(float v) { uint32_t u; memcpy(&u, &v, 4); fprintf(gOut, " %08x", u); }
static void putD(double v) { uint64_t u; memcpy(&u, &v, 8); fprintf(gOut, " %016llx", (unsigned long long)u); }
static void putI(long long v) { fprintf(gOut, " %lld", v); }
static void putS(const string& s) {
    if (s.empty()) { fprintf(gOut, " -"); return; }
    fprintf(gOut, " ");
    for (unsigned char c : s) fprintf(gOut, "%02x", c);
}
static void tag(const char* t) { fprintf(gOut, "%s", t); }
static void endl_() { fprintf(gOut, "\n"); }
/// Writes raw bytes to the binary file and their offset and length to the text line.
static void putBlob(const void* p, size_t n) {
    fwrite(p, 1, n, gBin);
    putI(gBinOff); putI((long long)n);
    gBinOff += (long long)n;
}
static void putMat(const cv::Mat& m) {   // any continuous matrix
    cv::Mat c = m.isContinuous() ? m : m.clone();
    putI(c.rows); putI(c.cols); putI(c.type());
    putBlob(c.data, c.total() * c.elemSize());
}
static void putMatD(const cv::Mat& m) {   // small double matrix inline
    cv::Mat d; m.convertTo(d, CV_64F);
    putI(d.rows); putI(d.cols);
    for (int r = 0; r < d.rows; r++) for (int c = 0; c < d.cols; c++) putD(d.at<double>(r, c));
}
static void putSE3(const Sophus::SE3f& T) {
    Eigen::Matrix4f m = T.matrix(); for (int r = 0; r < 4; r++) for (int c = 0; c < 4; c++) putF(m(r, c));
    Eigen::Quaternionf q = T.unit_quaternion(); putF(q.x()); putF(q.y()); putF(q.z()); putF(q.w());
}
static void putCam(const char* t, ORB_SLAM3::GeometricCamera* c) {
    tag(t);
    if (!c) { putI(-1); endl_(); return; }
    putI(c->GetType()); putI(c->size());
    for (size_t i = 0; i < c->size(); i++) putF(c->getParameter((int)i));
    endl_();
}
static uint64_t fnv1a(const unsigned char* p, size_t n) {
    uint64_t h = 1469598103934665603ULL;
    for (size_t i = 0; i < n; i++) { h ^= p[i]; h *= 1099511628211ULL; }
    return h;
}

// MARK: - Settings

static int modeSettings(const string& yaml, int sensor) {
    using ORB_SLAM3::System;
    ORB_SLAM3::Settings s(yaml, sensor);
    tag("SENSOR"); putI(s.sensor_); endl_();
    tag("CAMTYPE"); putI((int)s.cameraType_); endl_();
    putCam("CAM1", s.calibration1_);
    putCam("ORIGCAM1", s.originalCalib1_);
    if (s.cameraType_ == ORB_SLAM3::Settings::KannalaBrandt) {
        auto v = static_cast<ORB_SLAM3::KannalaBrandt8*>(s.calibration1_)->mvLappingArea;
        auto o = static_cast<ORB_SLAM3::KannalaBrandt8*>(s.originalCalib1_)->mvLappingArea;
        tag("LAP1"); putI(v.size()); for (int x : v) putI(x); putI(o.size()); for (int x : o) putI(x); endl_();
    }
    tag("DIST1"); putI(s.vPinHoleDistorsion1_.size()); for (float d : s.vPinHoleDistorsion1_) putF(d); endl_();
    tag("UNDIST"); putI(s.bNeedToUndistort_); endl_();
    bool stereo = sensor == System::STEREO || sensor == System::IMU_STEREO;
    bool rgbd = sensor == System::RGBD || sensor == System::IMU_RGBD;
    bool inertial = sensor == System::IMU_MONOCULAR || sensor == System::IMU_STEREO || sensor == System::IMU_RGBD;
    if (stereo) {
        if (s.cameraType_ != ORB_SLAM3::Settings::Rectified) {
            putCam("CAM2", s.calibration2_);
            putCam("ORIGCAM2", s.originalCalib2_);
        }
        if (s.cameraType_ == ORB_SLAM3::Settings::KannalaBrandt) {
            auto v = static_cast<ORB_SLAM3::KannalaBrandt8*>(s.calibration2_)->mvLappingArea;
            auto o = static_cast<ORB_SLAM3::KannalaBrandt8*>(s.originalCalib2_)->mvLappingArea;
            tag("LAP2"); putI(v.size()); for (int x : v) putI(x); putI(o.size()); for (int x : o) putI(x); endl_();
        }
        tag("DIST2"); putI(s.vPinHoleDistorsion2_.size()); for (float d : s.vPinHoleDistorsion2_) putF(d); endl_();
        tag("TLR"); putSE3(s.Tlr_); endl_();
    }
    if (stereo || rgbd) {
        tag("BASE"); putF(s.b_); putF(s.bf_); putF(s.thDepth_); endl_();
    }
    if (rgbd) { tag("DEPTHFACTOR"); putF(s.depthMapFactor_); endl_(); }
    tag("ORIGSIZE"); putI(s.originalImSize_.width); putI(s.originalImSize_.height); endl_();
    tag("NEWSIZE"); putI(s.newImSize_.width); putI(s.newImSize_.height); endl_();
    tag("FPS"); putF(s.fps_); endl_();
    tag("RGB"); putI(s.bRGB_); endl_();
    tag("FLAGS"); putI(s.bNeedToResize1_); putI(s.bNeedToResize2_); putI(s.bNeedToRectify_); endl_();
    if (inertial) {
        tag("IMU"); putF(s.noiseGyro_); putF(s.noiseAcc_); putF(s.gyroWalk_); putF(s.accWalk_); putF(s.imuFrequency_);
        putI(s.insertKFsWhenLost_); endl_();
        tag("TBC"); putSE3(s.Tbc_); endl_();
    }
    tag("ORB"); putI(s.nFeatures_); putF(s.scaleFactor_); putI(s.nLevels_); putI(s.initThFAST_); putI(s.minThFAST_); endl_();
    tag("VIEWER"); putF(s.keyFrameSize_); putF(s.keyFrameLineWidth_); putF(s.graphLineWidth_); putF(s.pointSize_);
    putF(s.cameraSize_); putF(s.cameraLineWidth_); putF(s.viewPointX_); putF(s.viewPointY_); putF(s.viewPointZ_);
    putF(s.viewPointF_); putF(s.imageViewerScale_); endl_();
    tag("ATLAS"); putS(s.sLoadFrom_); putS(s.sSaveto_); endl_();
    tag("THFAR"); putF(s.thFarPoints_); endl_();

    if (s.bNeedToRectify_) {
        // Settings::precomputeRectificationMaps, recomputed from the original calibrations (which
        // equal calibration1_ / calibration2_ before that function overwrote camera 1).
        cv::Mat K1 = static_cast<ORB_SLAM3::Pinhole*>(s.originalCalib1_)->toK();
        K1.convertTo(K1, CV_64F);
        cv::Mat K2 = static_cast<ORB_SLAM3::Pinhole*>(s.calibration2_)->toK();
        K2.convertTo(K2, CV_64F);
        cv::Mat cvTlr;
        cv::eigen2cv(s.Tlr_.inverse().matrix3x4(), cvTlr);
        cv::Mat R12 = cvTlr.rowRange(0, 3).colRange(0, 3);
        R12.convertTo(R12, CV_64F);
        cv::Mat t12 = cvTlr.rowRange(0, 3).col(3);
        t12.convertTo(t12, CV_64F);
        cv::Mat R_r1_u1, R_r2_u2, P1, P2, Q;
        cv::stereoRectify(K1, s.camera1DistortionCoef(), K2, s.camera2DistortionCoef(), s.newImSize_, R12, t12,
                          R_r1_u1, R_r2_u2, P1, P2, Q, cv::CALIB_ZERO_DISPARITY, -1, s.newImSize_);
        cv::Mat M1l, M2l, M1r, M2r;
        cv::initUndistortRectifyMap(K1, s.camera1DistortionCoef(), R_r1_u1, P1.rowRange(0, 3).colRange(0, 3),
                                    s.newImSize_, CV_32F, M1l, M2l);
        cv::initUndistortRectifyMap(K2, s.camera2DistortionCoef(), R_r2_u2, P2.rowRange(0, 3).colRange(0, 3),
                                    s.newImSize_, CV_32F, M1r, M2r);
        auto same = [](const cv::Mat& a, const cv::Mat& b) {
            return a.size() == b.size() && a.type() == b.type() && memcmp(a.data, b.data, a.total() * a.elemSize()) == 0;
        };
        bool ok = same(M1l, s.M1l_) && same(M2l, s.M2l_) && same(M1r, s.M1r_) && same(M2r, s.M2r_);
        tag("RECOMPUTED"); putI(ok); endl_();
        tag("D1D2"); cv::Mat d1 = s.camera1DistortionCoef(), d2 = s.camera2DistortionCoef();
        putI(d1.total()); for (size_t i = 0; i < d1.total(); i++) putF(d1.at<float>((int)i));
        putI(d2.total()); for (size_t i = 0; i < d2.total(); i++) putF(d2.at<float>((int)i)); endl_();
        tag("R1"); putMatD(R_r1_u1); endl_();
        tag("R2"); putMatD(R_r2_u2); endl_();
        tag("P1"); putMatD(P1); endl_();
        tag("P2"); putMatD(P2); endl_();
        tag("Q"); putMatD(Q); endl_();
        tag("M1L"); putMat(s.M1l_); endl_();
        tag("M2L"); putMat(s.M2l_); endl_();
        tag("M1R"); putMat(s.M1r_); endl_();
        tag("M2R"); putMat(s.M2r_); endl_();
    }
    return 0;
}

// MARK: - random rectification cases

static int modeRectify(int n, unsigned seed) {
    std::mt19937 rng(seed);
    auto U = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); };
    auto I = [&](int a, int b) { return std::uniform_int_distribution<int>(a, b)(rng); };

    // Rodrigues both ways
    for (int i = 0; i < n; i++) {
        cv::Mat rv(3, 1, CV_64F);
        int kind = i % 5;
        double ang = kind == 0 ? U(0, 3.14159) : kind == 1 ? U(0, 1e-3) : kind == 2 ? U(3.1, 3.14159265358979) : kind == 3 ? U(0, 1e-17) : U(0, 0.2);
        double ax = U(-1, 1), ay = U(-1, 1), az = U(-1, 1), an = std::sqrt(ax * ax + ay * ay + az * az);
        rv.at<double>(0) = ax / an * ang; rv.at<double>(1) = ay / an * ang; rv.at<double>(2) = az / an * ang;
        cv::Mat R; cv::Rodrigues(rv, R);
        // perturbed matrix for the matrix -> vector direction
        cv::Mat Rp = R.clone();
        if (i % 3 == 1) for (int k = 0; k < 9; k++) ((double*)Rp.data)[k] += U(-1e-3, 1e-3);
        if (i % 7 == 3) Rp = (cv::Mat_<double>(3, 3) << 1, 0, 0, 0, 1, 0, 0, 0, 1);
        if (i % 11 == 5) Rp = (cv::Mat_<double>(3, 3) << -1, 0, 0, 0, -1, 0, 0, 0, 1);
        if (i % 13 == 6) Rp = (cv::Mat_<double>(3, 3) << 1, 0, 0, 0, -1, 0, 0, 0, -1);
        cv::Mat rv2; cv::Rodrigues(Rp, rv2);
        tag("RODR"); putMatD(rv); putMatD(R); putMatD(Rp); putMatD(rv2); endl_();
    }

    // undistortPoints with R and P (double points), as icvGetRectangles calls it
    for (int i = 0; i < n; i++) {
        double fx = U(150, 900);
        cv::Mat K = (cv::Mat_<double>(3, 3) << (double)(float)fx, 0, (double)(float)U(100, 400), 0, (double)(float)(fx * U(0.95, 1.05)), (double)(float)U(80, 300), 0, 0, 1);
        int nd = i % 3 == 0 ? 0 : (i % 3 == 1 ? 4 : 5);
        cv::Mat D(nd, 1, CV_32F);
        for (int k = 0; k < nd; k++) D.at<float>(k) = (float)(k == 0 ? U(-0.35, 0.1) : k == 1 ? U(-0.1, 0.15) : k == 4 ? U(-0.02, 0.02) : U(-2e-3, 2e-3));
        cv::Mat rv = (cv::Mat_<double>(3, 1) << U(-0.05, 0.05), U(-0.05, 0.05), U(-0.05, 0.05));
        cv::Mat R; cv::Rodrigues(rv, R);
        cv::Mat P = (cv::Mat_<double>(3, 4) << U(150, 900), 0, U(100, 400), U(-50, 50), 0, U(150, 900), U(80, 300), 0, 0, 0, 1, 0);
        int np = 20;
        cv::Mat pts(1, np, CV_64FC2);
        for (int k = 0; k < np; k++) { pts.at<cv::Vec2d>(k)[0] = U(-20, 800); pts.at<cv::Vec2d>(k)[1] = U(-20, 600); }
        cv::Mat out;
        cv::undistortPoints(pts, out, K, nd ? D : cv::Mat(), R, P);
        tag("UNDP"); putMatD(K); putI(nd); for (int k = 0; k < nd; k++) putF(D.at<float>(k)); putMatD(R); putMatD(P);
        putI(np); for (int k = 0; k < np; k++) { putD(pts.at<cv::Vec2d>(k)[0]); putD(pts.at<cv::Vec2d>(k)[1]); putD(out.at<cv::Vec2d>(k)[0]); putD(out.at<cv::Vec2d>(k)[1]); }
        endl_();
    }

    // stereoRectify + initUndistortRectifyMap
    for (int i = 0; i < n; i++) {
        int w, h;
        if (i % 10 == 0) { w = 752; h = 480; }
        else { w = I(8, 260); h = I(6, 200); }
        auto mkK = [&]() {
            double fx = U(0.6, 1.6) * w;
            return cv::Mat((cv::Mat_<float>(3, 3) << (float)fx, 0.f, (float)(w * 0.5 + U(-0.08, 0.08) * w), 0.f,
                            (float)(fx * U(0.97, 1.03)), (float)(h * 0.5 + U(-0.08, 0.08) * h), 0.f, 0.f, 1.f));
        };
        cv::Mat K1f = mkK(), K2f = mkK();
        cv::Mat K1, K2; K1f.convertTo(K1, CV_64F); K2f.convertTo(K2, CV_64F);
        auto mkD = [&](int nd) {
            cv::Mat D(nd, 1, CV_32F);
            for (int k = 0; k < nd; k++) D.at<float>(k) = (float)(k == 0 ? U(-0.35, 0.1) : k == 1 ? U(-0.1, 0.15) : k == 4 ? U(-0.02, 0.02) : U(-2e-3, 2e-3));
            return D;
        };
        int nd1 = I(0, 2) == 0 ? 0 : (I(0, 1) ? 4 : 5), nd2 = I(0, 2) == 0 ? 0 : (I(0, 1) ? 4 : 5);
        cv::Mat D1 = mkD(nd1), D2 = mkD(nd2);
        double ang = i % 9 == 4 ? 0.0 : U(0, i % 4 == 0 ? 0.3 : 0.03);
        double ax = U(-1, 1), ay = U(-1, 1), az = U(-1, 1), an = std::sqrt(ax * ax + ay * ay + az * az);
        cv::Mat rv = (cv::Mat_<double>(3, 1) << ax / an * ang, ay / an * ang, az / an * ang);
        cv::Mat Rd; cv::Rodrigues(rv, Rd);
        cv::Mat Rf; Rd.convertTo(Rf, CV_32F); cv::Mat R; Rf.convertTo(R, CV_64F);   // via float, as ORB-SLAM3
        bool vertical = i % 4 == 3;
        double base = U(0.04, 0.6) * (I(0, 1) ? 1 : -1);
        cv::Mat T = vertical ? (cv::Mat_<double>(3, 1) << U(-0.01, 0.01), base, U(-0.01, 0.01))
                             : (cv::Mat_<double>(3, 1) << base, U(-0.01, 0.01), U(-0.01, 0.01));
        int flags = I(0, 9) < 7 ? cv::CALIB_ZERO_DISPARITY : 0;
        double alphas[] = {-1, -1, -1, 0, 0.5, 1, 0.3, 2};
        double alpha = alphas[I(0, 7)];
        int nsk = I(0, 9);
        cv::Size newSize = nsk < 5 ? cv::Size(w, h) : nsk < 7 ? cv::Size(0, 0) : cv::Size(I(8, 260), I(6, 200));
        cv::Mat R1, R2, P1, P2, Q;
        cv::stereoRectify(K1, nd1 ? D1 : cv::Mat(), K2, nd2 ? D2 : cv::Mat(), cv::Size(w, h), R, T,
                          R1, R2, P1, P2, Q, flags, alpha, newSize);
        cv::Size ms = newSize.width * newSize.height != 0 ? newSize : cv::Size(w, h);
        cv::Mat M1l, M2l, M1r, M2r;
        cv::initUndistortRectifyMap(K1, nd1 ? D1 : cv::Mat(), R1, P1.rowRange(0, 3).colRange(0, 3), ms, CV_32F, M1l, M2l);
        cv::initUndistortRectifyMap(K2, nd2 ? D2 : cv::Mat(), R2, P2.rowRange(0, 3).colRange(0, 3), ms, CV_32F, M1r, M2r);
        tag("RECT"); putI(w); putI(h); putMatD(K1); putMatD(K2);
        putI(nd1); for (int k = 0; k < nd1; k++) putF(D1.at<float>(k));
        putI(nd2); for (int k = 0; k < nd2; k++) putF(D2.at<float>(k));
        putMatD(R); putMatD(T); putI(flags); putD(alpha); putI(newSize.width); putI(newSize.height);
        putMatD(R1); putMatD(R2); putMatD(P1); putMatD(P2); putMatD(Q);
        putMat(M1l); putMat(M2l); putMat(M1r); putMat(M2r);
        endl_();
    }
    return 0;
}

// MARK: - random remap cases

static int modeRemap(int n, unsigned seed) {
    std::mt19937 rng(seed);
    auto U = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); };
    auto I = [&](int a, int b) { return std::uniform_int_distribution<int>(a, b)(rng); };
    for (int i = 0; i < n; i++) {
        int sw = i % 8 == 0 ? I(1, 3) : I(2, 300), sh = i % 9 == 0 ? I(1, 3) : I(2, 200);
        int dw = i % 10 == 0 ? 752 : I(1, 300), dh = i % 10 == 0 ? 40 : I(1, 150);
        cv::Mat src(sh, sw, CV_8UC1);
        for (int k = 0; k < sw * sh; k++) src.data[k] = (unsigned char)I(0, 255);
        cv::Mat mx(dh, dw, CV_32FC1), my(dh, dw, CV_32FC1);
        int kind = i % 6;
        for (int r = 0; r < dh; r++) {
            for (int c = 0; c < dw; c++) {
                float x, y;
                int t = I(0, 99);
                if (kind == 5 && t < 30) { x = (float)U(-1e10, 1e10); y = (float)U(-1e10, 1e10); }
                else if (t < 60) { x = (float)U(-1.5, sw + 0.5); y = (float)U(-1.5, sh + 0.5); }
                else if (t < 75) { x = (float)(I(-128, sw * 64 + 128) / 64.0); y = (float)(I(-128, sh * 64 + 128) / 64.0); }   // ties of the rounding
                else if (t < 85) { x = (float)I(-2, sw + 1); y = (float)I(-2, sh + 1); }
                else if (t < 95) { x = (float)U(-3000, 3000); y = (float)U(-3000, 3000); }
                else if (t < 97) { x = (float)U(-1e8, 1e8); y = (float)U(-1e8, 1e8); }
                else if (t < 98) { x = NAN; y = (float)U(0, sh); }
                else { x = (float)U(-40000, 40000); y = (float)U(-40000, 40000); }
                mx.at<float>(r, c) = x; my.at<float>(r, c) = y;
            }
        }
        cv::Mat dst;
        cv::remap(src, dst, mx, my, cv::INTER_LINEAR);
        tag("REMAP"); putMat(src); putMat(mx); putMat(my); putMat(dst); endl_();
    }
    return 0;
}

// MARK: - targeted edge cases (branches the random cases do not reach)

static void edgeRodr(const cv::Mat& rv, const cv::Mat& Rp) {
    cv::Mat R; cv::Rodrigues(rv, R);
    cv::Mat rv2; cv::Rodrigues(Rp, rv2);
    tag("RODR"); putMatD(rv); putMatD(R); putMatD(Rp); putMatD(rv2); endl_();
}

static void edgeRect(int w, int h, const cv::Mat& K1, const cv::Mat& D1, const cv::Mat& K2, const cv::Mat& D2,
                     const cv::Mat& R, const cv::Mat& T, int flags, double alpha, cv::Size newSize) {
    cv::Mat R1, R2, P1, P2, Q;
    cv::stereoRectify(K1, D1, K2, D2, cv::Size(w, h), R, T, R1, R2, P1, P2, Q, flags, alpha, newSize);
    cv::Size ms = newSize.width * newSize.height != 0 ? newSize : cv::Size(w, h);
    cv::Mat M1l, M2l, M1r, M2r;
    cv::initUndistortRectifyMap(K1, D1, R1, P1.rowRange(0, 3).colRange(0, 3), ms, CV_32F, M1l, M2l);
    cv::initUndistortRectifyMap(K2, D2, R2, P2.rowRange(0, 3).colRange(0, 3), ms, CV_32F, M1r, M2r);
    tag("RECT"); putI(w); putI(h); putMatD(K1); putMatD(K2);
    putI(D1.total()); for (size_t k = 0; k < D1.total(); k++) putF(D1.at<float>((int)k));
    putI(D2.total()); for (size_t k = 0; k < D2.total(); k++) putF(D2.at<float>((int)k));
    putMatD(R); putMatD(T); putI(flags); putD(alpha); putI(newSize.width); putI(newSize.height);
    putMatD(R1); putMatD(R2); putMatD(P1); putMatD(P2); putMatD(Q);
    putMat(M1l); putMat(M2l); putMat(M1r); putMat(M2r);
    endl_();
}

static int modeEdge() {
    std::mt19937 rng(12345);
    auto U = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); };
    auto I = [&](int a, int b) { return std::uniform_int_distribution<int>(a, b)(rng); };
    auto M33 = [](double a, double b, double c, double d, double e, double f, double g, double h, double i) {
        return cv::Mat((cv::Mat_<double>(3, 3) << a, b, c, d, e, f, g, h, i));
    };
    auto V3 = [](double a, double b, double c) { return cv::Mat((cv::Mat_<double>(3, 1) << a, b, c)); };
    const double PI = 3.14159265358979323846;

    // 1. Rodrigues: singular matrices (SVD random fallback), checkRange, clamps, 180 degree signs and flip
    std::vector<cv::Mat> mats = {
        M33(0, 0, 0, 0, 0, 0, 0, 0, 0), M33(1, 0, 0, 0, 1, 0, 0, 0, 0), M33(1, 0, 0, 0, 0, 0, 0, 0, 0),
        M33(1, 2, 3, 2, 4, 6, 3, 6, 9), M33(1, 2, 3, 4, 5, 6, 7, 8, 9), M33(0, 0, 1, 0, 0, 0, 0, 0, 0),
        M33(0, 1e-310, 0, 0, 0, 0, 0, 0, 0), M33(100, 0, 0, 0, 1, 0, 0, 0, 1), M33(-100, 0, 0, 0, 1, 0, 0, 0, 1),
        M33(NAN, 0, 0, 0, 1, 0, 0, 0, 1), M33(INFINITY, 0, 0, 0, 1, 0, 0, 0, 1), M33(-1, 0, 0, 0, -1, 0, 0, 0, -1),
        M33(2, 0, 0, 0, 2, 0, 0, 0, 2), M33(1 + 1e-15, 0, 0, 0, 1, 0, 0, 0, 1 + 1e-15),
        M33(-1, 0, 0, 0, -1 - 1e-15, 0, 0, 0, 1), M33(-1, 0, 0, 0, 1, 0, 0, 0, -1),
    };
    double axes[][3] = {{0.1, -0.6, 0.79}, {-0.3, 0.2, 0.93}, {0.05, 0.7, -0.71}, {1, 1, 0}, {1, -1, 0}, {0, 1, -1},
                        {1, 1, 1}, {-1, 1, 1}, {1, -1, 1}, {1, 1, -1}, {0.02, 0.6, 0.8}, {0.02, -0.6, 0.8},
                        {0.02, 0.6, -0.8}, {-0.02, -0.6, -0.8}, {0.7, 0.01, -0.7}, {0.6, 0.8, 0.0}};
    for (auto& a : axes) {
        double n = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
        for (double ang : {PI, PI - 1e-7, PI - 3e-6, PI + 1e-9}) {
            cv::Mat rv = V3(a[0] / n * ang, a[1] / n * ang, a[2] / n * ang);
            cv::Mat R; cv::Rodrigues(rv, R);
            mats.push_back(R);
        }
    }
    for (int k = 0; k < 40; k++) {   // general matrices, near-identity and near-180 perturbations
        cv::Mat G(3, 3, CV_64F);
        for (int e = 0; e < 9; e++) ((double*)G.data)[e] = k < 20 ? U(-5, 5) : U(-1e-14, 1e-14) + (e % 4 == 0 ? (k % 2 ? 1.0 : (e == 8 ? 1.0 : -1.0)) : 0.0);
        mats.push_back(G);
    }
    std::vector<cv::Mat> rvs = {V3(0, 0, 0), V3(1e-300, 0, 0), V3(2.2e-16, 0, 0), V3(0, 0, 2 * PI), V3(0, 7, 0),
                                V3(-PI, 0, 0), V3(1e-8, -1e-8, 3e-9)};
    for (size_t k = 0; k < mats.size(); k++) edgeRodr(rvs[k % rvs.size()], mats[k]);

    // 2. undistortPoints: icdist < 0, 8 / 12 / 14 coefficients (tilt), R and P
    for (int nd : {4, 5, 8, 12, 14, 5, 8, 14}) {
        cv::Mat K = M33(400, 0, 320, 0, 410, 240, 0, 0, 1);
        cv::Mat D(nd, 1, CV_32F);
        for (int k = 0; k < nd; k++) D.at<float>(k) = (float)(k == 0 ? (nd == 5 || nd == 4 ? -1.5 : U(-0.4, 0.1)) : k == 1 ? U(-0.1, 0.4) : k < 4 ? U(-3e-3, 3e-3) : k < 8 ? U(-0.05, 0.05) : k < 12 ? U(-3e-3, 3e-3) : U(-0.08, 0.08));
        cv::Mat R; cv::Rodrigues(V3(0.01, -0.02, 0.005), R);
        cv::Mat P = (cv::Mat_<double>(3, 4) << 380, 0, 300, 12, 0, 380, 250, 0, 0, 0, 1, 0);
        int np = 60;
        cv::Mat pts(1, np, CV_64FC2);
        for (int k = 0; k < np; k++) { pts.at<cv::Vec2d>(k)[0] = U(-900, 1500); pts.at<cv::Vec2d>(k)[1] = U(-700, 1200); }
        cv::Mat out;
        cv::undistortPoints(pts, out, K, D, R, P);
        tag("UNDP"); putMatD(K); putI(nd); for (int k = 0; k < nd; k++) putF(D.at<float>(k)); putMatD(R); putMatD(P);
        putI(np); for (int k = 0; k < np; k++) { putD(pts.at<cv::Vec2d>(k)[0]); putD(pts.at<cv::Vec2d>(k)[1]); putD(out.at<cv::Vec2d>(k)[0]); putD(out.at<cv::Vec2d>(k)[1]); }
        endl_();
    }

    // 3. initUndistortRectifyMap directly: tiny sizes, no R, no newCameraMatrix, 8 / 12 / 14 coefficients,
    //    a rotation that sends w through 0 inside the image
    int sizes[][2] = {{1, 1}, {2, 3}, {3, 1}, {4, 1}, {5, 2}, {7, 3}, {8, 1}, {9, 5}, {33, 17}, {64, 9}};
    int nds[] = {0, 4, 5, 8, 12, 14};
    for (int c = 0; c < 36; c++) {
        int w = sizes[c % 10][0], h = sizes[c % 10][1], nd = nds[c % 6];
        bool hasR = c % 4 != 1, hasP = c % 3 != 2;
        cv::Mat K = M33(U(20, 60), 0, U(0, w), 0, U(20, 60), U(0, h), 0, 0, 1);
        cv::Mat D(nd, 1, CV_32F);
        for (int k = 0; k < nd; k++) D.at<float>(k) = (float)(k == 0 ? U(-0.4, 0.1) : k == 1 ? U(-0.1, 0.2) : k < 4 ? U(-3e-3, 3e-3) : k < 8 ? U(-0.05, 0.05) : k < 12 ? U(-3e-3, 3e-3) : U(-0.08, 0.08));
        cv::Mat R; cv::Rodrigues(c >= 30 ? V3(0, 1.45, 0.05) : V3(U(-0.1, 0.1), U(-0.1, 0.1), U(-0.1, 0.1)), R);
        cv::Mat P = M33(U(20, 60), 0, U(0, w), 0, U(20, 60), U(0, h), 0, 0, 1);
        if (c >= 30) { P = M33(30, 0, w * 0.5, 0, 30, h * 0.5, 0, 0, 1); hasR = true; hasP = true; }
        cv::Mat m1, m2;
        cv::initUndistortRectifyMap(K, nd ? D : cv::Mat(), hasR ? R : cv::Mat(), hasP ? P : cv::Mat(), cv::Size(w, h), CV_32F, m1, m2);
        tag("MAPX"); putMatD(K); putI(nd); for (int k = 0; k < nd; k++) putF(D.at<float>(k));
        putI(hasR); putMatD(R); putI(hasP); putMatD(P); putI(w); putI(h); putMat(m1); putMat(m2); endl_();
    }
    // singular newCameraMatrix * R: cv::invert gives zeros and the maps are NaN
    for (int c = 0; c < 2; c++) {
        cv::Mat K = M33(40, 0, 10, 0, 40, 8, 0, 0, 1);
        cv::Mat D = (cv::Mat_<float>(4, 1) << -0.2f, 0.05f, 0.001f, -0.001f);
        cv::Mat R = cv::Mat::eye(3, 3, CV_64F);
        cv::Mat P = c == 0 ? M33(0, 0, 0, 0, 0, 0, 0, 0, 0) : M33(0, 0, 10, 0, 0, 8, 0, 0, 1);
        int w = 9, h = 3;
        cv::Mat m1, m2;
        cv::initUndistortRectifyMap(K, D, R, P, cv::Size(w, h), CV_32F, m1, m2);
        tag("MAPX"); putMatD(K); putI(4); for (int k = 0; k < 4; k++) putF(D.at<float>(k));
        putI(1); putMatD(R); putI(1); putMatD(P); putI(w); putI(h); putMat(m1); putMat(m2); endl_();
    }

    // 4. stereoRectify: exact axes (nw == 0), |t0| == |t1|, t along z, tiny baseline, 1x1 and 2x2
    //    images, newImageSize with one zero, strong distortion with alpha >= 0, half-turn rotation
    cv::Mat Ke = M33(458.654, 0, 367.215, 0, 457.296, 248.375, 0, 0, 1);
    cv::Mat Ke2 = M33(457.587, 0, 379.999, 0, 456.134, 255.238, 0, 0, 1);
    cv::Mat De = (cv::Mat_<float>(4, 1) << -0.28340811f, 0.07395907f, 0.00019359f, 1.76187114e-05f);
    cv::Mat Ds = (cv::Mat_<float>(5, 1) << -0.9f, 0.4f, 0.001f, -0.002f, -0.05f);
    cv::Mat I3 = cv::Mat::eye(3, 3, CV_64F), none;
    int ZD = cv::CALIB_ZERO_DISPARITY;
    cv::Mat Rh; cv::Rodrigues(V3(0, PI, 0), Rh);
    cv::Mat Rb; cv::Rodrigues(V3(0.3, -0.9, 0.4), Rb);
    edgeRect(752, 480, Ke, De, Ke2, De, I3, V3(-0.11, 0, 0), ZD, -1, cv::Size(752, 480));
    edgeRect(752, 480, Ke, De, Ke2, De, I3, V3(0.11, 0, 0), 0, 0, cv::Size(752, 480));
    edgeRect(752, 480, Ke, De, Ke2, De, I3, V3(0, -0.11, 0), ZD, 1, cv::Size(752, 480));
    edgeRect(752, 480, Ke, De, Ke2, De, I3, V3(0.1, 0.1, 0), ZD, -1, cv::Size(752, 480));
    edgeRect(752, 480, Ke, De, Ke2, De, I3, V3(0.1, -0.1, 0.02), 0, 0.5, cv::Size(752, 480));
    edgeRect(752, 480, Ke, De, Ke2, De, I3, V3(0, 0, 0.2), ZD, -1, cv::Size(752, 480));
    edgeRect(752, 480, Ke, De, Ke2, De, I3, V3(1e-12, 0, 0), ZD, -1, cv::Size(752, 480));
    edgeRect(1, 1, Ke, De, Ke2, De, I3, V3(-0.11, 0.001, 0), ZD, -1, cv::Size(1, 1));
    edgeRect(1, 1, Ke, none, Ke2, none, I3, V3(-0.11, 0.001, 0), ZD, 0, cv::Size(1, 1));
    edgeRect(2, 2, Ke, De, Ke2, none, Rb, V3(-0.11, 0.001, 0.01), 0, 1, cv::Size(2, 2));
    edgeRect(37, 29, Ke, De, Ke2, De, Rb, V3(-0.11, 0.001, 0.01), ZD, -1, cv::Size(37, 0));
    edgeRect(37, 29, Ke, De, Ke2, De, Rb, V3(-0.11, 0.001, 0.01), ZD, 0.7, cv::Size(0, 40));
    edgeRect(160, 120, Ke, Ds, Ke2, Ds, Rb, V3(-0.11, 0.01, 0.01), ZD, 0, cv::Size(160, 120));
    edgeRect(160, 120, Ke, Ds, Ke2, De, Rb, V3(0.01, 0.2, 0.01), 0, 1, cv::Size(161, 119));
    edgeRect(160, 120, Ke, De, Ke2, De, Rh, V3(-0.11, 0.001, 0.0), ZD, -1, cv::Size(160, 120));
    edgeRect(160, 120, Ke, De, Ke2, De, Rh, V3(-0.11, 0.001, 0.0), 0, 0, cv::Size(160, 120));

    // 5. remap: column blocks with scalar tails and huge / infinite / NaN coordinates, 1-pixel sources,
    //    exact border coordinates
    struct RC { int sw, sh, dw, dh; };
    RC rcs[] = {{5, 4, 16390, 1}, {7, 6, 5461 * 2 + 3, 3}, {1, 1, 40, 7}, {1, 9, 33, 5}, {9, 1, 33, 5}, {300, 200, 301, 129}};
    for (auto rc : rcs) {
        cv::Mat src(rc.sh, rc.sw, CV_8UC1);
        for (int k = 0; k < rc.sw * rc.sh; k++) src.data[k] = (unsigned char)I(1, 255);
        cv::Mat mx(rc.dh, rc.dw, CV_32FC1), my(rc.dh, rc.dw, CV_32FC1);
        float specials[] = {INFINITY, -INFINITY, NAN, -0.0f, 0.0f, 1e10f, -1e10f, 67108864.f, -67108864.f, 67108868.f,
                            (float)(rc.sw - 1), (float)(rc.sw - 1) + 1.f / 64, -1.f + 1.f / 64, -1.f / 64, -1.f, -1.f / 128,
                            (float)rc.sw, (float)rc.sw - 1.f / 64, 32767.f, -32768.f, 1048576.f, 2.1e9f};
        int ns = sizeof(specials) / sizeof(float);
        for (int r = 0; r < rc.dh; r++) for (int c = 0; c < rc.dw; c++) {
            int t = I(0, 9);
            float x = t < 4 ? specials[I(0, ns - 1)] : (float)U(-1.5, rc.sw + 0.5);
            float y = t < 2 || t == 9 ? specials[I(0, ns - 1)] : (float)U(-1.5, rc.sh + 0.5);
            if (y == (float)(rc.sw - 1) && I(0, 1)) y = (float)(rc.sh - 1);
            mx.at<float>(r, c) = x; my.at<float>(r, c) = y;
        }
        cv::Mat dst;
        cv::remap(src, dst, mx, my, cv::INTER_LINEAR);
        tag("REMAP"); putMat(src); putMat(mx); putMat(my); putMat(dst); endl_();
    }
    return 0;
}

// MARK: - EuRoC frames

static int modeEuroc(const string& mav0, const string& yaml, int sensor, int nframes) {
    ORB_SLAM3::Settings s(yaml, sensor);
    if (!s.needToRectify()) { fprintf(stderr, "settings do not rectify\n"); return 1; }
    ifstream f(mav0 + "/cam0/data.csv");
    string line;
    vector<string> names;
    while (getline(f, line)) {
        if (line.empty() || line[0] == '#') continue;
        size_t comma = line.find(',');
        string name = line.substr(comma + 1);
        while (!name.empty() && (name.back() == '\r' || name.back() == ' ')) name.pop_back();
        names.push_back(name);
        if ((int)names.size() >= nframes) break;
    }
    cv::Mat M1l = s.M1l(), M2l = s.M2l(), M1r = s.M1r(), M2r = s.M2r();
    tag("MAPS"); putMat(M1l); putMat(M2l); putMat(M1r); putMat(M2r); endl_();
    for (const string& name : names) {
        cv::Mat imLeft = cv::imread(mav0 + "/cam0/data/" + name, cv::IMREAD_UNCHANGED);
        cv::Mat imRight = cv::imread(mav0 + "/cam1/data/" + name, cv::IMREAD_UNCHANGED);
        if (imLeft.empty() || imRight.empty() || imLeft.type() != CV_8UC1 || imRight.type() != CV_8UC1) {
            fprintf(stderr, "cannot read %s as 8-bit grey\n", name.c_str()); return 1;
        }
        cv::Mat imLeftRect, imRightRect;
        cv::remap(imLeft, imLeftRect, M1l, M2l, cv::INTER_LINEAR);
        cv::remap(imRight, imRightRect, M1r, M2r, cv::INTER_LINEAR);
        tag("FRAME"); putS(name);
        fprintf(gOut, " %016llx %016llx", (unsigned long long)fnv1a(imLeft.data, imLeft.total()),
                (unsigned long long)fnv1a(imRight.data, imRight.total()));
        putMat(imLeftRect); putMat(imRightRect); endl_();
    }
    return 0;
}

int main(int argc, char** argv) {
    if (argc < 2) { fprintf(stderr, "usage: see oracle.cpp\n"); return 2; }
    string mode = argv[1];
    auto open2 = [&](const char* t, const char* b) {
        gOut = fopen(t, "w"); gBin = fopen(b, "wb");
        if (!gOut || !gBin) { fprintf(stderr, "cannot write %s / %s\n", t, b); exit(2); }
    };
    int r = 2;
    if (mode == "settings" && argc == 6) { open2(argv[4], argv[5]); r = modeSettings(argv[2], atoi(argv[3])); }
    else if (mode == "rectify" && argc == 6) { open2(argv[4], argv[5]); r = modeRectify(atoi(argv[2]), (unsigned)atoi(argv[3])); }
    else if (mode == "remap" && argc == 6) { open2(argv[4], argv[5]); r = modeRemap(atoi(argv[2]), (unsigned)atoi(argv[3])); }
    else if (mode == "edge" && argc == 4) { open2(argv[2], argv[3]); r = modeEdge(); }
    else if (mode == "euroc" && argc == 8) { open2(argv[6], argv[7]); r = modeEuroc(argv[2], argv[3], atoi(argv[4]), atoi(argv[5])); }
    else { fprintf(stderr, "bad arguments\n"); return 2; }
    if (gOut) fclose(gOut);
    if (gBin) fclose(gBin);
    return r;
}
