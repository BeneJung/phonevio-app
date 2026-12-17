//
//  oracle.cpp (scripts/oss_check/cameras-settings)
//  phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), unit "cameras-settings"
//  (GeometricCamera.swift, KannalaBrandt8.swift, Settings.swift, SettingsStereo.swift,
//  CVStereoRectify.swift).
//
//  The C++ side of the check. It calls the ORIGINAL ORB_SLAM3::Settings, Pinhole and KannalaBrandt8 of
//  the C++ ORB-SLAM3 static library (~/.orbslam3-upstream/build/macos/liborbslam3.a) and OpenCV 4.10 (Mac arm64)
//  and writes inputs and results: scalars to a text file (one record per line, "<TAG> <values>",
//  floats / doubles as bit patterns in hex), arrays (maps, images) to a binary file whose byte
//  offsets the text names. The record format of "settings" and "euroc" is the one of
//  scripts/settings_stereo_check/oracle.cpp, plus the IDS record.
//
//  Modes:
//    oracle settings <yaml> <sensor> <out.txt> <out.bin>
//        ORB_SLAM3::Settings(yaml, sensor): every member for that sensor, the camera ids the
//        constructor hands out (IDS: ids relative to GeometricCamera::nNextId before the
//        constructor, and how many it used), and, if it rectifies, R1 R2 P1 P2 Q (recomputed exactly
//        as precomputeRectificationMaps does, and checked against the stored maps) and the stored maps
//        M1l M2l M1r M2r.
//    oracle euroc <mav0 dir> <yaml> <sensor> <nframes> <out.txt> <out.bin>
//        Settings(yaml, sensor) and, for the first nframes of cam0/data.csv, cv::imread of both PNGs
//        and cv::remap with Settings' maps (INTER_LINEAR), as System::TrackStereo does.
//    oracle mixed <n> <out.txt>
//        the camera functions across camera models, which no other check covers: Pinhole::
//        epipolarConstrain with a KannalaBrandt8 second camera, KannalaBrandt8::epipolarConstrain and
//        TriangulateMatches with a Pinhole second camera, Pinhole / KB8 IsEqual of the other model,
//        and the camera ids of every constructor (Pinhole(vector), Pinhole(Pinhole*),
//        KannalaBrandt8(), (vector), (vector, precision), (KannalaBrandt8*)).
//
//  Build and run: see build.sh / README.md next to this file.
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
#include <string>
#include <vector>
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
static void putBlob(const void* p, size_t n) {
    fwrite(p, 1, n, gBin);
    putI(gBinOff); putI((long long)n);
    gBinOff += (long long)n;
}
static void putMat(const cv::Mat& m) {
    cv::Mat c = m.isContinuous() ? m : m.clone();
    putI(c.rows); putI(c.cols); putI(c.type());
    putBlob(c.data, c.total() * c.elemSize());
}
static void putMatD(const cv::Mat& m) {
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
    const long long id0 = (long long)ORB_SLAM3::GeometricCamera::nNextId;
    ORB_SLAM3::Settings s(yaml, sensor);
    const long long id1 = (long long)ORB_SLAM3::GeometricCamera::nNextId;
    auto rel = [&](ORB_SLAM3::GeometricCamera* c) { return c ? (long long)c->GetId() - id0 : -1LL; };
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
    // the camera ids (GeometricCamera::nNextId is global: the Atlas stores cameras by id).
    // calibration2_ / originalCalib2_ are uninitialised pointers unless readCamera2 made a camera
    // (STEREO / IMU_STEREO, not Rectified): -1 then.
    bool cam2 = stereo && s.cameraType_ != ORB_SLAM3::Settings::Rectified;
    tag("IDS"); putI(rel(s.calibration1_)); putI(rel(s.originalCalib1_)); putI(cam2 ? rel(s.calibration2_) : -1LL);
    putI(cam2 ? rel(s.originalCalib2_) : -1LL); putI(id1 - id0); endl_();

    if (s.bNeedToRectify_) {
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

// MARK: - EuRoC frames rectified with Settings' maps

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

// MARK: - cameras across models

/// xorshift64* (the same generator in main.swift is not needed: every input is written out)
static uint64_t gRng = 0x9E3779B97F4A7C15ULL;
static double urand() {
    gRng ^= gRng >> 12; gRng ^= gRng << 25; gRng ^= gRng >> 27;
    return (double)((gRng * 2685821657736338717ULL) >> 11) * (1.0 / 9007199254740992.0);
}
static double U(double a, double b) { return a + (b - a) * urand(); }

static Eigen::Matrix3f rotation(double ax, double ay, double az) {
    Eigen::AngleAxisd r(std::sqrt(ax * ax + ay * ay + az * az),
                        Eigen::Vector3d(ax, ay, az).norm() > 0 ? Eigen::Vector3d(ax, ay, az).normalized() : Eigen::Vector3d(1, 0, 0));
    return r.toRotationMatrix().cast<float>();
}

static int modeMixed(int n) {
    using namespace ORB_SLAM3;
    // the ids of every constructor, relative to nNextId at the start
    const long long id0 = (long long)GeometricCamera::nNextId;
    // EuRoC cam0 (Examples/Monocular/EuRoC.yaml) and TUM-VI 512 cam0 (Examples/Monocular/TUM-VI.yaml)
    Pinhole pin(vector<float>{458.654f, 457.296f, 367.215f, 248.375f});
    Pinhole pinCopy(&pin);
    KannalaBrandt8 kb(vector<float>{190.97847715128717f, 190.9733070521226f, 254.93170605935475f, 256.8974428996504f,
                                    0.0034823894022493434f, 0.0007150348452162257f, -0.0020532361418706202f,
                                    0.00020293673591811182f});
    KannalaBrandt8 kbDefault;
    KannalaBrandt8 kbPrec(kb.mvParameters, 1e-4f);
    KannalaBrandt8 kbCopy(&kb);
    tag("IDS"); putI(pin.GetId() - id0); putI(pinCopy.GetId() - id0); putI(kb.GetId() - id0);
    putI(kbDefault.GetId() - id0); putI(kbPrec.GetId() - id0); putI(kbCopy.GetId() - id0);
    putI((long long)GeometricCamera::nNextId - id0);
    putI(kbDefault.size()); putI(kbDefault.mvLappingArea.size()); putI(kbCopy.mvLappingArea.size());
    putI(kbCopy.mvLappingArea[0]); putI(kbCopy.mvLappingArea[1]); putF(kbCopy.GetPrecision());
    putI(pin.IsEqual(&kb)); putI(kb.IsEqual(&pin)); putI(pin.IsEqual(&pinCopy)); putI(kb.IsEqual(&kbCopy));
    putI(kb.IsEqual(&kbPrec)); endl_();

    const float sig[] = {1.0f, 1.44f, 2.0736f, 4.2998f, 8.9161f};
    const float unc[] = {1.0f, 1.44f, 2.0736f, 4.2998f, 8.9161f};
    for (int i = 0; i < n; i++) {
        // camera 1 / camera 2 models: 0 = Pinhole c1 with KB8 c2, 1 = KB8 c1 with Pinhole c2
        int kind = i % 2;
        GeometricCamera* c1 = kind == 0 ? (GeometricCamera*)&pin : (GeometricCamera*)&kb;
        GeometricCamera* c2 = kind == 0 ? (GeometricCamera*)&kb : (GeometricCamera*)&pin;
        double ang = (i % 7 == 0) ? 0.0 : U(0.0, 0.3);
        Eigen::Matrix3f R12 = rotation(U(-1, 1) * ang, U(-1, 1) * ang, U(-1, 1) * ang);
        Eigen::Vector3f t12((float)U(-0.3, 0.3), (float)U(-0.05, 0.05), (float)U(-0.05, 0.05));
        if (i % 11 == 0) t12 = Eigen::Vector3f(0.11f, 0.0f, 0.0f);
        // a point in camera 2, its image in both cameras (with pixel noise), or two unrelated points
        Eigen::Vector3f X2((float)U(-2, 2), (float)U(-1.5, 1.5), (float)U(0.3, 12));
        Eigen::Vector3f X1 = R12 * X2 + t12;
        Eigen::Vector2f p1 = c1->project(X1), p2 = c2->project(X2);
        double noise = (i % 5 == 0) ? 0.0 : (i % 5 == 1 ? 0.5 : (i % 5 == 2 ? 2.0 : (i % 5 == 3 ? 6.0 : 0.0)));
        cv::KeyPoint k1, k2;
        k1.pt = cv::Point2f(p1(0) + (float)U(-noise, noise), p1(1) + (float)U(-noise, noise));
        k2.pt = cv::Point2f(p2(0) + (float)U(-noise, noise), p2(1) + (float)U(-noise, noise));
        if (i % 13 == 4) { k2.pt = cv::Point2f((float)U(0, 512), (float)U(0, 512)); }
        if (i % 17 == 8) { k1.pt = cv::Point2f((float)c1->getParameter(2), (float)c1->getParameter(3)); }
        float sl = sig[i % 5], un = unc[(i / 5) % 5];
        tag("MIX"); putI(kind); putF(k1.pt.x); putF(k1.pt.y); putF(k2.pt.x); putF(k2.pt.y);
        for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) putF(R12(r, c));
        putF(t12(0)); putF(t12(1)); putF(t12(2)); putF(sl); putF(un);
        putI(c1->epipolarConstrain(c2, k1, k2, R12, t12, sl, un));
        if (kind == 1) {
            Eigen::Vector3f p3D(-7777.f, -7777.f, -7777.f);
            float z = kb.TriangulateMatches(c2, k1, k2, R12, t12, sl, un, p3D);
            putF(z); putF(p3D(0)); putF(p3D(1)); putF(p3D(2));
        }
        endl_();
    }
    return 0;
}

int main(int argc, char** argv) {
    if (argc < 2) { fprintf(stderr, "usage: see oracle.cpp\n"); return 2; }
    string mode = argv[1];
    auto open2 = [&](const char* t, const char* b) {
        gOut = fopen(t, "w"); gBin = b ? fopen(b, "wb") : nullptr;
        if (!gOut || (b && !gBin)) { fprintf(stderr, "cannot write %s\n", t); exit(2); }
    };
    int r = 2;
    if (mode == "settings" && argc == 6) { open2(argv[4], argv[5]); r = modeSettings(argv[2], atoi(argv[3])); }
    else if (mode == "euroc" && argc == 8) { open2(argv[6], argv[7]); r = modeEuroc(argv[2], argv[3], atoi(argv[4]), atoi(argv[5])); }
    else if (mode == "mixed" && argc == 4) { open2(argv[3], nullptr); r = modeMixed(atoi(argv[2])); }
    else { fprintf(stderr, "bad arguments\n"); return 2; }
    if (gOut) fclose(gOut);
    if (gBin) fclose(gBin);
    return r;
}
