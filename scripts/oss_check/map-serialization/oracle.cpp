// scripts/oss_check/map-serialization/oracle.cpp  (phonevio, OrbSlamSwift verification,
// unit "map-serialization")
//
// C++ oracle of the map-serialization check: runs an operation script (spec.txt, written by
// mapser_check, see main.swift) on the ORIGINAL ORB-SLAM3 classes Atlas, Map, KeyFrame, MapPoint,
// KeyFrameDatabase, Frame, Pinhole, KannalaBrandt8, ORBextractor, IMU::Preintegrated of the C++ ORB-SLAM3 Mac
// library ~/.orbslam3-upstream/build/macos/liborbslam3.a, and writes the state dumps to a text file:
//
//   mapser_oracle <spec.txt> <out.txt>
//
// The script builds a synthetic atlas from real images (EuRoC MH_01 mono with IMU preintegration from
// imu0; TUM-VI room1 fisheye, incl. two-camera keyframes), calls Atlas::PreSave, dumps every mBackup*
// member, emulates what a Boost load leaves (EMULOAD, below), calls Atlas::PostLoad and dumps the
// restored references (as ids) and the derived state (pose inverse, mTrl, covisibility order,
// keyframe database inverted file). mapser_check runs the same script on OrbSlamSwift and compares
// the dumps line by line. Floats are written as bit patterns (f%08x), so equal lines mean bit-identical
// values.
//
// Access: the protected / private members are read through "#define protected public" and
// "#define private public", set after every system and third-party header has been included, so only
// the ORB-SLAM3 class definitions change (access specifiers do not change the layout).
//
// Order. std::set<KeyFrame*> / std::set<MapPoint*> / std::map<KeyFrame*, ...> are ordered by address
// in the C++ and by mnId in the port (PORTING.md section 4). KeyFrames and MapPoints are built with
// placement new in one contiguous buffer each, in id order, so address order == id order (checked,
// "ADDRESS ORDER == ID ORDER: yes"). That makes the C++ order of mvpBackupMapPoints /
// mvpBackupKeyFrames, mvBackupChildrensId / LoopEdges / MergeEdges and the inverted file the one the
// port produces.
//
// EMULOAD (a Boost load in memory). A loaded object is a default-constructed one (Atlas(), Map(),
// KeyFrame(), MapPoint()) into which the serialize() members are read. EMULOAD therefore resets, on
// every saved map / keyframe / map point, exactly the members serialize() does not store to the value
// the default constructor gives them: Atlas mspMaps, mspBadMaps, mpCurrentMap = NULL (the System then
// calls CreateNewMap, E8); Map mspKeyFrames, mspMapPoints, mvpKeyFrameOrigins, mvpReferenceMapPoints,
// msOptKFs, msFixedKFs, mpKFinitial / mpKFlowerID = NULL (uninitialised in Map(); PostLoad sets them
// only when the backup id is not -1), mpFirstRegionKF, counters, mIsInUse, mbBad = false (mbBad is not
// stored: a bad map comes back good), mbFail; KeyFrame mvpMapPoints, connections and their order,
// parent (NULL as in KeyFrame()), children, loop / merge edges, mPrevKF / mNextKF (NULL),
// mpImuPreintegrated, mpMap, mpKeyFrameDB, mpORBvocabulary, mvpLoopCandKFs, mvpMergeCandKFs, mTwc / mRcw
// / mRwc / mTrl (recomputed by PostLoad); MapPoint mObservations, mpRefKF, mpReplaced, mpMap,
// mnVisible = mnFound = 1. mpCamera / mpCamera2 are left as they are: KeyFrame() does not initialise
// them, and PostLoad assigns both unconditionally (mnBackupIdCamera is unsigned int, so ">= 0" is
// always true and the backup -1 gives mpCamId[4294967295] = NULL). The keyframe database is a new,
// empty one (KeyFrameDatabase is not stored); the vocabulary is set again, as LoadAtlas does.
//
// phonevio, GPLv3 (it links ORB-SLAM3). ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos,
// Richard Elvira, Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of
// Zaragoza. Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós.

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <cmath>
#include <string>
#include <vector>
#include <list>
#include <set>
#include <map>
#include <unordered_map>
#include <unordered_set>
#include <memory>
#include <mutex>
#include <thread>
#include <condition_variable>
#include <atomic>
#include <chrono>
#include <fstream>
#include <sstream>
#include <iostream>
#include <algorithm>
#include <numeric>
#include <functional>
#include <tuple>
#include <new>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/Dense>
#include <opencv2/core/core.hpp>
#include <opencv2/core.hpp>
#include <opencv2/features2d/features2d.hpp>
#include <opencv2/imgproc.hpp>
#include <sophus/se3.hpp>
#include <sophus/sim3.hpp>

#define protected public
#define private public
#include "Atlas.h"
#include "Map.h"
#include "MapPoint.h"
#include "KeyFrame.h"
#include "Frame.h"
#include "KeyFrameDatabase.h"
#include "ORBextractor.h"
#include "ORBVocabulary.h"
#include "ImuTypes.h"
#include "CameraModels/Pinhole.h"
#include "CameraModels/KannalaBrandt8.h"
#undef protected
#undef private

using namespace ORB_SLAM3;

static FILE* gOut = nullptr;

static uint32_t fbits(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }
static float bitsf(uint32_t u) { float f; memcpy(&f, &u, 4); return f; }
static double bitsd(uint64_t u) { double d; memcpy(&d, &u, 8); return d; }
static std::string F(float f) { char b[16]; snprintf(b, sizeof b, "f%08x", fbits(f)); return b; }
static float pf(const std::string& s) { return bitsf((uint32_t)strtoul(s.c_str(), nullptr, 16)); }
static double pd(const std::string& s) { return bitsd((uint64_t)strtoull(s.c_str(), nullptr, 16)); }
static long pi(const std::string& s) { return strtol(s.c_str(), nullptr, 10); }

static uint64_t fnvf(uint64_t h, float f) {
    uint32_t u = fbits(f);
    for (int i = 0; i < 4; i++) { h ^= (u >> (8 * i)) & 0xff; h *= 1099511628211ULL; }
    return h;
}
static std::string H(uint64_t h) { char b[24]; snprintf(b, sizeof b, "%016llx", (unsigned long long)h); return b; }

struct Img { int w = 0, h = 0; std::vector<unsigned char> px; };
static Img readRaw(const std::string& path) {
    Img im;
    FILE* f = fopen(path.c_str(), "rb");
    if (!f) { fprintf(stderr, "cannot open %s\n", path.c_str()); exit(2); }
    int32_t wh[2];
    if (fread(wh, 4, 2, f) != 2) { fprintf(stderr, "bad image %s\n", path.c_str()); exit(2); }
    im.w = wh[0]; im.h = wh[1];
    im.px.resize((size_t)im.w * im.h);
    if (fread(im.px.data(), 1, im.px.size(), f) != im.px.size()) { fprintf(stderr, "short image %s\n", path.c_str()); exit(2); }
    fclose(f);
    return im;
}

// ---- object tables (indices as in the spec) ----
static const int MAXKF = 256, MAXMP = 8192;
static KeyFrame* kfBuf = nullptr;
static MapPoint* mpBuf = nullptr;
static std::vector<KeyFrame*> kfs;
static std::vector<MapPoint*> mps;
static std::vector<Frame*> frames;
static std::map<int, Img> imgs;
static std::vector<Map*> maps;
static std::vector<GeometricCamera*> cams;
static std::vector<ORBextractor*> exts;
static Atlas* atlas = nullptr;
static ORBVocabulary* voc = nullptr;
static KeyFrameDatabase* kfdb = nullptr;
static KeyFrameDatabase* kfdb2 = nullptr;
static std::vector<int> kfHadPre;      // per KF: mpImuPreintegrated != NULL at PRESAVE (-1: not presaved)
static std::vector<int> kfSaved, mpSaved;
static std::string specDir;

static const Img& image(int i) {
    auto it = imgs.find(i);
    if (it == imgs.end()) it = imgs.emplace(i, readRaw(specDir + "/img_" + std::to_string(i) + ".raw")).first;
    return it->second;
}

static void registerCurrent() {
    Map* m = atlas->mpCurrentMap;
    if (m && std::find(maps.begin(), maps.end(), m) == maps.end()) maps.push_back(m);
}

static bool isKF(KeyFrame* p) {
    uintptr_t a = (uintptr_t)p, b = (uintptr_t)kfBuf, e = (uintptr_t)(kfBuf + kfs.size());
    return p && a >= b && a < e && (a - b) % sizeof(KeyFrame) == 0;
}
static bool isMP(MapPoint* p) {
    uintptr_t a = (uintptr_t)p, b = (uintptr_t)mpBuf, e = (uintptr_t)(mpBuf + mps.size());
    return p && a >= b && a < e && (a - b) % sizeof(MapPoint) == 0;
}
// A reference as an id: -1 for NULL, "?" for a pointer that is none of the oracle's objects (the C++
// reads past the end of an emptied std::map in MapPoint::EraseObservation; see oss_check/map).
static std::string kid(KeyFrame* p) { if (!p) return "-1"; if (!isKF(p)) return "?"; return std::to_string(p->mnId); }
static std::string mid(MapPoint* p) { if (!p) return "-1"; if (!isMP(p)) return "?"; return std::to_string(p->mnId); }
static std::string mapid(Map* m) { return m ? std::to_string(m->GetId()) : "-1"; }
static std::string camid(GeometricCamera* c) {
    if (!c) return "-1";
    for (GeometricCamera* x : cams) if (x == c) return std::to_string(c->GetId());
    return "?";
}

static std::string se3(const Sophus::SE3f& T) {
    Eigen::Quaternionf q = T.unit_quaternion();
    Eigen::Vector3f t = T.translation();
    return F(q.x()) + "," + F(q.y()) + "," + F(q.z()) + "," + F(q.w()) + "," + F(t.x()) + "," + F(t.y()) + "," + F(t.z());
}
static std::string v3(const Eigen::Vector3f& v) { return F(v.x()) + "," + F(v.y()) + "," + F(v.z()); }
static std::string m3(const Eigen::Matrix3f& m) {
    std::string s;
    for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) s += (s.empty() ? "" : ",") + F(m(r, c));
    return s;
}
static std::string bias(const IMU::Bias& b) {
    return F(b.bax) + "," + F(b.bay) + "," + F(b.baz) + "," + F(b.bwx) + "," + F(b.bwy) + "," + F(b.bwz);
}

// Every member of an IMU::Preintegrated (the ones CopyFrom copies), floats as bits, matrices hashed.
static std::string preStr(IMU::Preintegrated* p) {
    std::ostringstream o;
    uint64_t hc = 1469598103934665603ULL, hi = hc, hj = hc, hm = hc;
    for (int r = 0; r < 15; r++) for (int c = 0; c < 15; c++) { hc = fnvf(hc, p->C(r, c)); hi = fnvf(hi, p->Info(r, c)); }
    const Eigen::Matrix3f* J[5] = { &p->JRg, &p->JVg, &p->JVa, &p->JPg, &p->JPa };
    for (int k = 0; k < 5; k++) for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) hj = fnvf(hj, (*J[k])(r, c));
    for (auto& m : p->mvMeasurements) {
        for (int i = 0; i < 3; i++) hm = fnvf(hm, m.a(i));
        for (int i = 0; i < 3; i++) hm = fnvf(hm, m.w(i));
        hm = fnvf(hm, m.t);
    }
    o << "dT=" << F(p->dT) << " C=" << H(hc) << " Info=" << H(hi) << " Nga=";
    for (int i = 0; i < 6; i++) o << (i ? "," : "") << F(p->Nga.diagonal()(i));
    o << " NgaW=";
    for (int i = 0; i < 6; i++) o << (i ? "," : "") << F(p->NgaWalk.diagonal()(i));
    o << " b=" << bias(p->b) << " dR=" << m3(p->dR) << " dV=" << v3(p->dV) << " dP=" << v3(p->dP) << " J=" << H(hj)
      << " avgA=" << v3(p->avgA) << " avgW=" << v3(p->avgW) << " bu=" << bias(p->bu) << " db=";
    for (int i = 0; i < 6; i++) o << (i ? "," : "") << F(p->db(i));
    o << " meas=" << p->mvMeasurements.size() << ":" << H(hm);
    return o.str();
}

static int kfIndex(KeyFrame* p) { for (size_t i = 0; i < kfs.size(); i++) if (kfs[i] == p) return (int)i; return -1; }

static void dumpAtlas(const std::string& tag) {
    std::ostringstream o;
    o << tag << " ATLAS maps=[";
    std::vector<Map*> vm(atlas->mspMaps.begin(), atlas->mspMaps.end());
    std::sort(vm.begin(), vm.end(), [](Map* a, Map* b) { return a->GetId() < b->GetId(); });
    for (size_t i = 0; i < vm.size(); i++) o << (i ? " " : "") << vm[i]->GetId() << ":" << (vm[i]->IsBad() ? 1 : 0) << ":" << (vm[i]->IsInUse() ? 1 : 0);
    o << "] backup=[";
    for (size_t i = 0; i < atlas->mvpBackupMaps.size(); i++) o << (i ? " " : "") << mapid(atlas->mvpBackupMaps[i]);
    o << "] bad=" << atlas->mspBadMaps.size() << " lastinit=" << atlas->mnLastInitKFidMap << " cur=" << mapid(atlas->mpCurrentMap) << " cams=[";
    for (size_t i = 0; i < atlas->mvpCameras.size(); i++) o << (i ? " " : "") << camid(atlas->mvpCameras[i]);
    o << "] atlaskfs=[";
    std::map<long unsigned int, KeyFrame*> ak = atlas->GetAtlasKeyframes();
    bool first = true;
    for (auto& e : ak) { o << (first ? "" : " ") << e.first << ":" << kid(e.second); first = false; }
    o << "]";
    fprintf(gOut, "%s\n", o.str().c_str());
}

static void dumpMap(const std::string& tag, int mi, bool backups) {
    Map* m = maps[mi];
    std::ostringstream o;
    o << tag << " MAP " << mi << " id=" << m->mnId << " bad=" << (m->mbBad ? 1 : 0) << " inuse=" << (m->mIsInUse ? 1 : 0)
      << " init=" << m->mnInitKFid << " max=" << m->mnMaxKFid << " big=" << m->mnBigChangeIdx
      << " imu=" << (m->mbImuInitialized ? 1 : 0) << (m->mbIsInertial ? 1 : 0) << (m->mbIMU_BA1 ? 1 : 0) << (m->mbIMU_BA2 ? 1 : 0)
      << " kfinit=" << kid(m->mpKFinitial) << " kflow=" << kid(m->mpKFlowerID) << " kfs=[";
    bool first = true;
    for (KeyFrame* k : m->mspKeyFrames) { o << (first ? "" : " ") << kid(k); first = false; }
    o << "] mps=[";
    first = true;
    for (MapPoint* p : m->mspMapPoints) { o << (first ? "" : " ") << mid(p); first = false; }
    o << "] origins=[";
    for (size_t i = 0; i < m->mvpKeyFrameOrigins.size(); i++) o << (i ? " " : "") << kid(m->mvpKeyFrameOrigins[i]);
    o << "]";
    if (backups) {
        o << " | bkfs=[";
        for (size_t i = 0; i < m->mvpBackupKeyFrames.size(); i++) o << (i ? " " : "") << kid(m->mvpBackupKeyFrames[i]);
        o << "] bmps=[";
        for (size_t i = 0; i < m->mvpBackupMapPoints.size(); i++) o << (i ? " " : "") << mid(m->mvpBackupMapPoints[i]);
        o << "] borigins=[";
        for (size_t i = 0; i < m->mvBackupKeyFrameOriginsId.size(); i++) o << (i ? " " : "") << m->mvBackupKeyFrameOriginsId[i];
        o << "] binit=" << (long)m->mnBackupKFinitialID << " blow=" << (long)m->mnBackupKFlowerID;
    }
    fprintf(gOut, "%s\n", o.str().c_str());
}

static void dumpKF(const std::string& tag, int k, bool backups) {
    KeyFrame* kf = kfs[k];
    std::ostringstream o;
    o << tag << " KF " << k << " id=" << kf->mnId << " bad=" << (kf->mbBad ? 1 : 0) << (kf->mbNotErase ? 1 : 0) << (kf->mbToBeErased ? 1 : 0)
      << " map=" << mapid(kf->mpMap) << " first=" << (kf->mbFirstConnection ? 1 : 0) << " origin=" << kf->mnOriginMapId
      << " N=" << kf->N << " NLR=" << kf->NLeft << "," << kf->NRight << " bImu=" << (kf->bImu ? 1 : 0)
      << " Tcw=" << se3(kf->mTcw) << " Twc=" << se3(kf->mTwc) << " Rcw=" << m3(kf->mRcw) << " Rwc=" << m3(kf->mRwc)
      << " Ow=" << v3(kf->GetCameraCenter()) << " Tlr=" << se3(kf->mTlr) << " Trl=" << se3(kf->mTrl);
    if (kf->mpCamera2) o << " right=" << se3(kf->GetRightPose()) << " rightC=" << v3(kf->GetRightCameraCenter());
    o << " vel=" << v3(kf->mVw) << " hasvel=" << (kf->mbHasVelocity ? 1 : 0) << " Owb=" << v3(kf->mOwb) << " bias=" << bias(kf->mImuBias)
      << " cam=" << camid(kf->mpCamera) << " cam2=" << camid(kf->mpCamera2)
      << " prev=" << kid(kf->mPrevKF) << " next=" << kid(kf->mNextKF) << " parent=" << kid(kf->mpParent) << " children=[";
    bool first = true;
    for (KeyFrame* c : kf->mspChildrens) { o << (first ? "" : " ") << kid(c); first = false; }
    o << "] loops=[";
    first = true;
    for (KeyFrame* c : kf->mspLoopEdges) { o << (first ? "" : " ") << kid(c); first = false; }
    o << "] merges=[";
    first = true;
    for (KeyFrame* c : kf->mspMergeEdges) { o << (first ? "" : " ") << kid(c); first = false; }
    o << "] conn=[";
    first = true;
    for (auto& e : kf->mConnectedKeyFrameWeights) { o << (first ? "" : " ") << kid(e.first) << ":" << e.second; first = false; }
    o << "] ordered=[";
    for (size_t i = 0; i < kf->mvpOrderedConnectedKeyFrames.size(); i++)
        o << (i ? " " : "") << kid(kf->mvpOrderedConnectedKeyFrames[i]) << ":" << (i < kf->mvOrderedWeights.size() ? std::to_string(kf->mvOrderedWeights[i]) : "x");
    o << "] nweights=" << kf->mvOrderedWeights.size() << " mps=" << kf->mvpMapPoints.size() << "[";
    first = true;
    for (size_t i = 0; i < kf->mvpMapPoints.size(); i++) {
        if (!kf->mvpMapPoints[i]) continue;
        o << (first ? "" : " ") << i << ":" << mid(kf->mvpMapPoints[i]);
        first = false;
    }
    o << "] pre=";
    if (!kf->mpImuPreintegrated) o << "none";
    else if (k < (int)kfHadPre.size() && kfHadPre[k] == 0) o << "default";   // the default-constructed backup (uninitialised in the C++)
    else o << "{" << preStr(kf->mpImuPreintegrated) << "}";
    o << " preIsBackup=" << (kf->mpImuPreintegrated == &kf->mBackupImuPreintegrated ? 1 : 0);
    o << " db=" << (kf->mpKeyFrameDB == kfdb ? "1" : kf->mpKeyFrameDB == kfdb2 ? "2" : kf->mpKeyFrameDB ? "?" : "-1")
      << " voc=" << (kf->mpORBvocabulary == voc ? "1" : kf->mpORBvocabulary ? "?" : "-1");
    if (backups) {
        o << " | bmps=" << kf->mvBackupMapPointsId.size() << "[";
        first = true;
        for (size_t i = 0; i < kf->mvBackupMapPointsId.size(); i++) {
            if (kf->mvBackupMapPointsId[i] == -1) continue;
            o << (first ? "" : " ") << i << ":" << kf->mvBackupMapPointsId[i];
            first = false;
        }
        o << "] bconn=[";
        first = true;
        for (auto& e : kf->mBackupConnectedKeyFrameIdWeights) { o << (first ? "" : " ") << e.first << ":" << e.second; first = false; }
        o << "] bparent=" << kf->mBackupParentId << " bchildren=[";
        for (size_t i = 0; i < kf->mvBackupChildrensId.size(); i++) o << (i ? " " : "") << kf->mvBackupChildrensId[i];
        o << "] bloops=[";
        for (size_t i = 0; i < kf->mvBackupLoopEdgesId.size(); i++) o << (i ? " " : "") << kf->mvBackupLoopEdgesId[i];
        o << "] bmerges=[";
        for (size_t i = 0; i < kf->mvBackupMergeEdgesId.size(); i++) o << (i ? " " : "") << kf->mvBackupMergeEdgesId[i];
        // unsigned int in the C++: -1 is stored as 4294967295; written as a signed 32-bit value
        o << "] bcam=" << (int)kf->mnBackupIdCamera << " bcam2=" << (int)kf->mnBackupIdCamera2
          << " bprev=" << kf->mBackupPrevKFId << " bnext=" << kf->mBackupNextKFId << " bpre=";
        if (kfHadPre[k] == 1) o << "{" << preStr(&kf->mBackupImuPreintegrated) << "}";
        else o << "-";
    }
    fprintf(gOut, "%s\n", o.str().c_str());
}

static void dumpMP(const std::string& tag, int m, bool backups) {
    MapPoint* p = mps[m];
    std::ostringstream o;
    o << tag << " MP " << m << " id=" << p->mnId << " bad=" << (p->mbBad ? 1 : 0) << " map=" << mapid(p->mpMap) << " nobs=" << p->nObs
      << " ref=" << kid(p->mpRefKF) << " repl=" << mid(p->mpReplaced) << " firstKF=" << p->mnFirstKFid
      << " pos=" << v3(p->mWorldPos) << " normal=" << v3(p->mNormalVector) << " dist=" << F(p->mfMinDistance) << "," << F(p->mfMaxDistance)
      << " desc=";
    if (p->mDescriptor.empty()) o << "none";
    else { char b[3]; for (int i = 0; i < p->mDescriptor.cols; i++) { snprintf(b, sizeof b, "%02x", p->mDescriptor.at<unsigned char>(0, i)); o << b; } }
    o << " obs=[";
    bool first = true;
    for (auto& e : p->mObservations) {
        o << (first ? "" : " ") << kid(e.first) << ":" << std::get<0>(e.second) << ":" << std::get<1>(e.second);
        first = false;
    }
    o << "]";
    if (backups) {
        o << " | bobs1=[";
        first = true;
        for (auto& e : p->mBackupObservationsId1) { o << (first ? "" : " ") << e.first << ":" << e.second; first = false; }
        o << "] bobs2=[";
        first = true;
        for (auto& e : p->mBackupObservationsId2) { o << (first ? "" : " ") << e.first << ":" << e.second; first = false; }
        o << "] bref=" << (long long)p->mBackupRefKFId << " brepl=" << p->mBackupReplacedId;
    }
    fprintf(gOut, "%s\n", o.str().c_str());
}

// DUMP <tag> <backups>: the atlas, every harness map, and the keyframes / map points: all of them
// before PRESAVE (no backups), only the saved ones after it (their backups are defined then).
static void dumpAll(const std::string& tag, bool backups) {
    dumpAtlas(tag);
    for (size_t i = 0; i < maps.size(); i++) dumpMap(tag, (int)i, backups);
    for (size_t k = 0; k < kfs.size(); k++) if (!backups || kfSaved[k]) dumpKF(tag, (int)k, backups);
    for (size_t m = 0; m < mps.size(); m++) if (!backups || mpSaved[m]) dumpMP(tag, (int)m, backups);
}

static void dumpKFDB(const std::string& tag, KeyFrameDatabase* db) {
    size_t words = 0, entries = 0;
    uint64_t h = 1469598103934665603ULL;
    for (size_t w = 0; w < db->mvInvertedFile.size(); w++) {
        const std::list<KeyFrame*>& l = db->mvInvertedFile[w];
        if (l.empty()) continue;
        words++;
        std::ostringstream o;
        o << tag << " KFDB w" << w << " [";
        bool first = true;
        for (KeyFrame* k : l) { o << (first ? "" : " ") << kid(k); first = false; entries++; }
        o << "]";
        fprintf(gOut, "%s\n", o.str().c_str());
    }
    (void)h;
    fprintf(gOut, "%s KFDB words=%zu entries=%zu size=%zu\n", tag.c_str(), words, entries, db->mvInvertedFile.size());
}

static Sophus::SE3f readSE3(const std::vector<std::string>& t, size_t i) {
    Eigen::Quaternionf q(pf(t[i]), pf(t[i + 1]), pf(t[i + 2]), pf(t[i + 3]));   // w, x, y, z
    Eigen::Vector3f tr(pf(t[i + 4]), pf(t[i + 5]), pf(t[i + 6]));
    return Sophus::SE3f(q, tr);
}

static void emulateLoad() {
    std::set<Map*> saved(atlas->mvpBackupMaps.begin(), atlas->mvpBackupMaps.end());
    atlas->mspMaps.clear();
    atlas->mspBadMaps.clear();
    atlas->mpCurrentMap = static_cast<Map*>(NULL);
    for (Map* m : saved) {
        m->mspKeyFrames.clear();
        m->mspMapPoints.clear();
        m->mvpKeyFrameOrigins.clear();
        m->mvpReferenceMapPoints.clear();
        m->msOptKFs.clear();
        m->msFixedKFs.clear();
        m->mpKFinitial = static_cast<KeyFrame*>(NULL);
        m->mpKFlowerID = static_cast<KeyFrame*>(NULL);
        m->mpFirstRegionKF = static_cast<KeyFrame*>(NULL);
        m->mnMapChange = 0;
        m->mnMapChangeNotified = 0;
        m->mIsInUse = false;
        m->mHasTumbnail = false;
        m->mbBad = false;
        m->mbFail = false;
        for (KeyFrame* kf : m->mvpBackupKeyFrames) {
            kf->mvpMapPoints.clear();
            kf->mConnectedKeyFrameWeights.clear();
            kf->mvpOrderedConnectedKeyFrames.clear();
            kf->mvOrderedWeights.clear();
            kf->mpParent = NULL;
            kf->mspChildrens.clear();
            kf->mspLoopEdges.clear();
            kf->mspMergeEdges.clear();
            kf->mPrevKF = static_cast<KeyFrame*>(NULL);
            kf->mNextKF = static_cast<KeyFrame*>(NULL);
            kf->mpImuPreintegrated = static_cast<IMU::Preintegrated*>(NULL);
            kf->mpMap = static_cast<Map*>(NULL);
            kf->mpKeyFrameDB = static_cast<KeyFrameDatabase*>(NULL);
            kf->mpORBvocabulary = static_cast<ORBVocabulary*>(NULL);
            kf->mvpLoopCandKFs.clear();
            kf->mvpMergeCandKFs.clear();
            kf->mTwc = Sophus::SE3f();
            kf->mRcw.setIdentity();
            kf->mRwc.setIdentity();
            kf->mTrl = Sophus::SE3f();
        }
        for (MapPoint* p : m->mvpBackupMapPoints) {
            p->mObservations.clear();
            p->mpRefKF = static_cast<KeyFrame*>(NULL);
            p->mpReplaced = static_cast<MapPoint*>(NULL);
            p->mpMap = static_cast<Map*>(NULL);
            p->mnVisible = 1;
            p->mnFound = 1;
        }
    }
    kfdb2 = new KeyFrameDatabase(*voc);
    atlas->SetKeyFrameDababase(kfdb2);
    atlas->SetORBVocabulary(voc);
}

int main(int argc, char** argv) {
    if (argc != 3) { fprintf(stderr, "usage: mapser_oracle <spec.txt> <out.txt>\n"); return 1; }
    std::ifstream in(argv[1]);
    specDir = argv[1];
    specDir = specDir.find('/') == std::string::npos ? std::string(".") : specDir.substr(0, specDir.rfind('/'));
    if (!in) { fprintf(stderr, "cannot open %s\n", argv[1]); return 1; }
    gOut = fopen(argv[2], "w");
    if (!gOut) { fprintf(stderr, "cannot write %s\n", argv[2]); return 1; }
    // ORB-SLAM3's console messages (CreateNewMap, AddKeyFrame, PostLoad errors) go to stderr.
    std::cout.rdbuf(std::cerr.rdbuf());

    if (posix_memalign((void**)&kfBuf, 64, sizeof(KeyFrame) * MAXKF) != 0) return 3;
    if (posix_memalign((void**)&mpBuf, 64, sizeof(MapPoint) * MAXMP) != 0) return 3;

    std::string line;
    int lineNo = 0;
    while (std::getline(in, line)) {
        lineNo++;
        std::istringstream ls(line);
        std::vector<std::string> t;
        std::string w;
        while (ls >> w) t.push_back(w);
        if (t.empty() || t[0][0] == '#') continue;
        const std::string& op = t[0];
        if (op == "VOC") {
            voc = new ORBVocabulary();
            if (!voc->loadFromBinaryFile(t[1])) { fprintf(stderr, "cannot load vocabulary %s\n", t[1].c_str()); return 2; }
            kfdb = new KeyFrameDatabase(*voc);
            atlas = new Atlas(0);
            atlas->SetKeyFrameDababase(kfdb);
            atlas->SetORBVocabulary(voc);
            registerCurrent();
            fprintf(gOut, "VOC words=%u\n", voc->size());
        } else if (op == "CAMP") {
            std::vector<float> p = { pf(t[1]), pf(t[2]), pf(t[3]), pf(t[4]) };
            cams.push_back(new Pinhole(p));
            fprintf(gOut, "CAM %zu id=%u type=%u\n", cams.size() - 1, cams.back()->GetId(), cams.back()->GetType());
        } else if (op == "CAMKB") {
            std::vector<float> p;
            for (int i = 1; i <= 8; i++) p.push_back(pf(t[i]));
            KannalaBrandt8* c = new KannalaBrandt8(p);
            c->mvLappingArea[0] = (int)pi(t[9]);
            c->mvLappingArea[1] = (int)pi(t[10]);
            cams.push_back(c);
            fprintf(gOut, "CAM %zu id=%u type=%u\n", cams.size() - 1, cams.back()->GetId(), cams.back()->GetType());
        } else if (op == "ADDCAM") {
            GeometricCamera* r = atlas->AddCamera(cams[pi(t[1])]);
            fprintf(gOut, "ADDCAM %ld -> %u\n", pi(t[1]), r->GetId());
        } else if (op == "EXT") {
            exts.push_back(new ORBextractor((int)pi(t[1]), pf(t[2]), (int)pi(t[3]), (int)pi(t[4]), (int)pi(t[5])));
        } else if (op == "FRAME") {
            // FRAME <img> <ts> <cam> <ext> <k1> <k2> <p1> <p2> <bf> <thDepth>
            const Img& im = image((int)pi(t[1]));
            cv::Mat m(im.h, im.w, CV_8UC1, const_cast<unsigned char*>(im.px.data()));
            cv::Mat dist(4, 1, CV_32F);
            for (int i = 0; i < 4; i++) dist.at<float>(i) = pf(t[5 + i]);
            Frame::mbInitialComputations = true;
            Frame* f = new Frame(m, pd(t[2]), exts[pi(t[4])], voc, cams[pi(t[3])], dist, pf(t[9]), pf(t[10]));
            frames.push_back(f);
            fprintf(gOut, "FRAME %zu id=%lu N=%d\n", frames.size() - 1, f->mnId, f->N);
        } else if (op == "FRAME2") {
            // FRAME2 <imgL> <imgR> <ts> <cam1> <cam2> <extL> <extR> <Tlr: qw qx qy qz tx ty tz> <bf> <thDepth>
            const Img& iL = image((int)pi(t[1]));
            const Img& iR = image((int)pi(t[2]));
            cv::Mat mL(iL.h, iL.w, CV_8UC1, const_cast<unsigned char*>(iL.px.data()));
            cv::Mat mR(iR.h, iR.w, CV_8UC1, const_cast<unsigned char*>(iR.px.data()));
            GeometricCamera* c1 = cams[pi(t[4])];
            cv::Mat K = cv::Mat::eye(3, 3, CV_32F);
            K.at<float>(0, 0) = c1->getParameter(0); K.at<float>(1, 1) = c1->getParameter(1);
            K.at<float>(0, 2) = c1->getParameter(2); K.at<float>(1, 2) = c1->getParameter(3);
            cv::Mat dist = cv::Mat::zeros(4, 1, CV_32F);
            Sophus::SE3f Tlr = readSE3(t, 8);
            Frame::mbInitialComputations = true;
            Frame* f = new Frame(mL, mR, pd(t[3]), exts[pi(t[6])], exts[pi(t[7])], voc, K, dist, pf(t[15]), pf(t[16]),
                                 c1, cams[pi(t[5])], Tlr);
            frames.push_back(f);
            fprintf(gOut, "FRAME %zu id=%lu N=%d Nleft=%d Nright=%d\n", frames.size() - 1, f->mnId, f->N, f->Nleft, f->Nright);
        } else if (op == "PREINT") {
            // PREINT <frame> <bias 6> <Tbc 7> <ng> <na> <ngw> <naw>
            IMU::Bias b(pf(t[2]), pf(t[3]), pf(t[4]), pf(t[5]), pf(t[6]), pf(t[7]));
            IMU::Calib c(readSE3(t, 8), pf(t[15]), pf(t[16]), pf(t[17]), pf(t[18]));
            frames[pi(t[1])]->mpImuPreintegrated = new IMU::Preintegrated(b, c);
        } else if (op == "IMU") {
            Eigen::Vector3f a(pf(t[2]), pf(t[3]), pf(t[4])), g(pf(t[5]), pf(t[6]), pf(t[7]));
            frames[pi(t[1])]->mpImuPreintegrated->IntegrateNewMeasurement(a, g, pf(t[8]));
        } else if (op == "PRESETBIAS") {
            frames[pi(t[1])]->mpImuPreintegrated->SetNewBias(IMU::Bias(pf(t[2]), pf(t[3]), pf(t[4]), pf(t[5]), pf(t[6]), pf(t[7])));
        } else if (op == "FPOSE") {
            frames[pi(t[1])]->SetPose(readSE3(t, 2));
        } else if (op == "FBIAS") {
            frames[pi(t[1])]->mImuBias = IMU::Bias(pf(t[2]), pf(t[3]), pf(t[4]), pf(t[5]), pf(t[6]), pf(t[7]));
        } else if (op == "KF") {
            Frame* f = frames[pi(t[1])];
            if ((int)kfs.size() >= MAXKF) { fprintf(stderr, "too many KFs\n"); return 3; }
            KeyFrame* kf = new (&kfBuf[kfs.size()]) KeyFrame(*f, atlas->GetCurrentMap(), kfdb);
            kfs.push_back(kf);
            atlas->AddKeyFrame(kf);
        } else if (op == "KFPOSE") {
            kfs[pi(t[1])]->SetPose(readSE3(t, 2));
        } else if (op == "KFVEL") {
            kfs[pi(t[1])]->SetVelocity(Eigen::Vector3f(pf(t[2]), pf(t[3]), pf(t[4])));
        } else if (op == "KFBOW") {
            kfs[pi(t[1])]->ComputeBoW();
        } else if (op == "MP") {
            KeyFrame* ref = kfs[pi(t[1])];
            Eigen::Vector3f pos(pf(t[2]), pf(t[3]), pf(t[4]));
            if ((int)mps.size() >= MAXMP) { fprintf(stderr, "too many MPs\n"); return 3; }
            MapPoint* p = new (&mpBuf[mps.size()]) MapPoint(pos, ref, atlas->GetCurrentMap());
            mps.push_back(p);
            atlas->AddMapPoint(p);
        } else if (op == "OBS") {
            MapPoint* p = mps[pi(t[1])];
            KeyFrame* kf = kfs[pi(t[2])];
            int idx = (int)pi(t[3]);
            p->AddObservation(kf, idx);
            kf->AddMapPoint(p, idx);
        } else if (op == "CDD") {
            mps[pi(t[1])]->ComputeDistinctiveDescriptors();
        } else if (op == "UND") {
            mps[pi(t[1])]->UpdateNormalAndDepth();
        } else if (op == "REPL") {
            mps[pi(t[1])]->Replace(mps[pi(t[2])]);
        } else if (op == "MPBAD") {
            mps[pi(t[1])]->SetBadFlag();
        } else if (op == "KFBAD") {
            kfs[pi(t[1])]->SetBadFlag();
        } else if (op == "UPDCONN") {
            kfs[pi(t[1])]->UpdateConnections();
        } else if (op == "CHANGEPARENT") {
            kfs[pi(t[1])]->ChangeParent(kfs[pi(t[2])]);
        } else if (op == "LOOPEDGE") {
            kfs[pi(t[1])]->AddLoopEdge(kfs[pi(t[2])]);
        } else if (op == "MERGEEDGE") {
            kfs[pi(t[1])]->AddMergeEdge(kfs[pi(t[2])]);
        } else if (op == "PREVNEXT") {
            kfs[pi(t[1])]->mNextKF = kfs[pi(t[2])];
            kfs[pi(t[2])]->mPrevKF = kfs[pi(t[1])];
        } else if (op == "NOTERASE") {
            kfs[pi(t[1])]->SetNotErase();
        } else if (op == "ORIGIN") {
            maps[pi(t[1])]->mvpKeyFrameOrigins.push_back(kfs[pi(t[2])]);
        } else if (op == "MAPFLAGS") {
            // MAPFLAGS <map>: SetInertialSensor, SetImuInitialized, SetIniertialBA1/2, InformNewBigChange (stored members)
            Map* m = maps[pi(t[1])];
            m->SetInertialSensor(); m->SetImuInitialized(); m->SetIniertialBA1(); m->SetIniertialBA2(); m->InformNewBigChange();
        } else if (op == "NEWMAP") {
            atlas->CreateNewMap();
            registerCurrent();
        } else if (op == "CHANGEMAP") {
            atlas->ChangeMap(maps[pi(t[1])]);
        } else if (op == "SENTINEL") {
            // test instrumentation: MapPoint::PreSave leaves mBackupRefKFId unchanged when the reference
            // keyframe is not saved; the C++ never initialises it, so both sides set it to a known value
            for (MapPoint* p : mps) p->mBackupRefKFId = (long unsigned int)pi(t[1]);
        } else if (op == "PRESAVE") {
            // per keyframe, set at its first PRESAVE only (a keyframe loaded without preintegration points
            // at its default-constructed backup afterwards)
            kfHadPre.resize(kfs.size(), -1);
            for (size_t k = 0; k < kfs.size(); k++) if (kfHadPre[k] == -1) kfHadPre[k] = kfs[k]->mpImuPreintegrated ? 1 : 0;
            atlas->PreSave();
            kfSaved.assign(kfs.size(), 0);
            mpSaved.assign(mps.size(), 0);
            for (Map* m : atlas->mvpBackupMaps) {
                for (KeyFrame* k : m->mvpBackupKeyFrames) kfSaved[kfIndex(k)] = 1;
                for (MapPoint* p : m->mvpBackupMapPoints) mpSaved[p - mpBuf] = 1;
            }
            size_t nk = 0, nm = 0;
            for (int v : kfSaved) nk += v;
            for (int v : mpSaved) nm += v;
            fprintf(gOut, "PRESAVE saved keyframes=%zu mappoints=%zu maps=%zu\n", nk, nm, atlas->mvpBackupMaps.size());
        } else if (op == "EMULOAD") {
            emulateLoad();
        } else if (op == "POSTLOAD") {
            atlas->PostLoad();
        } else if (op == "DUMP") {
            dumpAll(t[1], pi(t[2]) != 0);
        } else if (op == "DUMPKFDB") {
            dumpKFDB(t[1], t[2] == "2" ? kfdb2 : kfdb);
        } else if (op == "CHECKORDER") {
            bool ok = true;
            for (size_t i = 1; i < kfs.size(); i++) if (!((uintptr_t)kfs[i - 1] < (uintptr_t)kfs[i] && kfs[i - 1]->mnId < kfs[i]->mnId)) ok = false;
            for (size_t i = 1; i < mps.size(); i++) if (!((uintptr_t)mps[i - 1] < (uintptr_t)mps[i] && mps[i - 1]->mnId < mps[i]->mnId)) ok = false;
            fprintf(stderr, "ADDRESS ORDER == ID ORDER: %s (%zu KeyFrames, %zu MapPoints)\n", ok ? "yes" : "NO", kfs.size(), mps.size());
            if (!ok) return 4;
        } else {
            fprintf(stderr, "line %d: unknown op %s\n", lineNo, op.c_str());
            return 1;
        }
    }
    fclose(gOut);
    return 0;
}
