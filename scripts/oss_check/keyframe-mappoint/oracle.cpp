//
//  oracle.cpp  (scripts/oss_check/keyframe-mappoint)
//  phonevio: C++ oracle for the verification of OrbSlamSwift unit "keyframe-mappoint" (KeyFrame.swift,
//  MapPoint.swift, KeyFrameDatabase.swift; the parts added by the extensions: right camera E1-E5).
//
//  It runs the ORIGINAL classes of the C++ ORB-SLAM3 build (~/.orbslam3-upstream/src/ORB_SLAM3, linked from
//  liborbslam3.a): Settings (rectification maps, cameras), ORBextractor, the stereo / two-camera (fisheye)
//  / RGB-D Frame constructors, KeyFrame, MapPoint (all three constructors), Map, KeyFrameDatabase, on
//  frames spread over EuRoC MH_01 (stereo, rectified as System::TrackStereo), TUM-VI room1 512 (fisheye
//  stereo, CLAHE as stereo_tum_vi.cc) and TUM RGB-D fr1_desk (cvtColor as Tracking::GrabImageRGBD).
//
//  How: the oracle draws a scenario (operations with their arguments; positions and poses as float bit
//  patterns) and writes it as a script, one operation per line, executing every line itself on the C++
//  objects as it writes it. main.swift (keyframe_mappoint_check) executes the same script on the port and
//  writes the same text dump; the two dumps are compared line by line (floats as bit patterns). The
//  prepared images go to <workdir>/frame_<seq>_<k>.bin (sections as in scripts/stereo_check).
//
//  Operations (see exec() below; main.swift implements the same list):
//    SEQ mode                 new sequence: two Maps, one KeyFrameDatabase, Frame::mbInitialComputations
//    FRAME s k ts q t         build frame k of sequence s from its file, SetPose(q, t)
//    FMP idx x y z            MapPoint(Pos, Map0, &frame, idx) (frame constructor; left and right part)
//    KF map                   KeyFrame(frame, maps[map], db), Map::AddKeyFrame, ComputeBoW; dumps members
//    AREA kf x y r bRight     KeyFrame::GetFeaturesInArea
//    UNPROJ kf                KeyFrame::UnprojectStereo for every i < mvDepth.size()
//    MPK kf x y z             MapPoint(Pos, kf, kf's map), Map::AddMapPoint
//    OBS mp kf idx            MapPoint::AddObservation + KeyFrame::AddMapPoint (left or right index)
//    UPD mp                   ComputeDistinctiveDescriptors, UpdateNormalAndDepth
//    UC kf / DBADD kf / DBERASE kf / KFBAD kf / MAPBAD m
//    ERASEOBS mp kf / ERASEMATCH kf mp / REPLACE a b
//    DUMPMP tag / DUMPKFG tag map point and covisibility dumps
//    RESET                    loop / place-recognition markers of every keyframe set to a sentinel
//    NBEST kf n -             KeyFrameDatabase::DetectNBestCandidates (the C++ function)
//
//  Allocation: std::set<KeyFrame*> / std::map<KeyFrame*, ...> are ordered by ADDRESS in the C++ and by
//  mnId in the port (PORTING.md section 4). KeyFrames and MapPoints are placement-new'ed into zero-filled
//  arenas in creation order, so address order == mnId order (as the keyframe check's "ordered" mode).
//  The members the C++ constructors leave uninitialised (mLoopScore, mRelocScore, mInvDepth of normal
//  points, ...) read 0, as the port's.
//  The stereo Frame is built in zero-filled storage whose mb already holds bf / fx (the C++ constructor
//  reads mb before it sets it, see scripts/stereo_check/README.md); the port passes mb = mbf / fx.
//
//  Usage: keyframe_mappoint_oracle <workdir> <framesPerSequence> <Stereo_TUM-VI.yaml> <ORBvoc.bin>
//  Writes <workdir>/script.txt, <workdir>/cpp.txt and the frame files. Run through build.sh.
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
#include <algorithm>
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
// Read access to protected members (mGrid, mvInvertedFile, ...). The class layout does not depend on
// access specifiers.
#define private public
#define protected public
#include "Frame.h"
#include "KeyFrame.h"
#include "KeyFrameDatabase.h"
#include "MapPoint.h"
#include "Map.h"
#include "Settings.h"
#include "System.h"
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
// frame files (sections: int32 name length, name, int32 kind, int32 payload bytes, payload)

struct Out {
    vector<uint8_t> all, cur;
    string name; int32_t kind = 0;
    void begin(const string& n, int32_t k) { name = n; kind = k; cur.clear(); }
    void raw(const void* p, size_t n) { const uint8_t* c = (const uint8_t*)p; cur.insert(cur.end(), c, c + n); }
    void i(int64_t v) { int32_t x = (int32_t)v; raw(&x, 4); }
    void f(float v) { raw(&v, 4); }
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
static void writeImage8(Out& o, const string& name, const cv::Mat& im) {
    o.begin(name, 0); o.i(im.cols); o.i(im.rows);
    for (int r = 0; r < im.rows; r++) o.raw(im.ptr<uint8_t>(r), im.cols);
    o.end();
}

// ---------------------------------------------------------------------------------------------
// text output helpers (main.swift prints the same format)

static FILE* out;
static FILE* scr;
static string hexf(float v) { uint32_t u; memcpy(&u, &v, 4); char s[16]; snprintf(s, sizeof s, "%08x", u); return s; }
static string hexd(double v) { uint64_t u; memcpy(&u, &v, 8); char s[24]; snprintf(s, sizeof s, "%016llx", (unsigned long long)u); return s; }
static float fromHex(const string& s) { uint32_t u = (uint32_t)strtoul(s.c_str(), nullptr, 16); float v; memcpy(&v, &u, 4); return v; }
static double fromHexD(const string& s) { uint64_t u = (uint64_t)strtoull(s.c_str(), nullptr, 16); double v; memcpy(&v, &u, 8); return v; }
struct H64 {
    uint64_t h = 1469598103934665603ULL;
    void bytes(const void* p, size_t n) { const uint8_t* c = (const uint8_t*)p; for (size_t k = 0; k < n; k++) { h ^= c[k]; h *= 1099511628211ULL; } }
    void i(int64_t v) { bytes(&v, 8); }
    void f(float v) { bytes(&v, 4); }
    void d(double v) { bytes(&v, 8); }
    string s() const { char b[24]; snprintf(b, sizeof b, "%016llx", (unsigned long long)h); return b; }
};
static string m3(const Eigen::Matrix3f& R) {
    string s; for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) { s += hexf(R(r, c)); if (!(r == 2 && c == 2)) s += ","; } return s;
}
static string v3(const Eigen::Vector3f& v) { return hexf(v(0)) + "," + hexf(v(1)) + "," + hexf(v(2)); }
static string se3(const Sophus::SE3f& T) { return m3(T.rotationMatrix()) + ";" + v3(T.translation()); }
static string hashKeys(const vector<cv::KeyPoint>& k) {
    H64 h; for (auto& p : k) { h.f(p.pt.x); h.f(p.pt.y); h.f(p.angle); h.f(p.response); h.f(p.size); h.i(p.octave); }
    return to_string(k.size()) + ":" + h.s();
}
static string hashFloats(const vector<float>& v) { H64 h; for (float x : v) h.f(x); return to_string(v.size()) + ":" + h.s(); }
static string hashInts(const vector<int>& v) { H64 h; for (int x : v) h.i(x); return to_string(v.size()) + ":" + h.s(); }
static string hexDesc(const cv::Mat& d) {
    string s; if (d.empty()) return "-";
    for (int c = 0; c < 32; c++) { char b[4]; snprintf(b, sizeof b, "%02x", d.at<uint8_t>(0, c)); s += b; }
    return s;
}

// ---------------------------------------------------------------------------------------------
// arenas: placement new in creation order (address order == mnId order), zero-filled

struct Arena {
    char* base = nullptr; size_t stride = 0; int n = 0, used = 0;
    void init(size_t sz, int count) { stride = (sz + 63) & ~(size_t)63; n = count; if (posix_memalign((void**)&base, 64, stride * count)) exit(5); memset(base, 0, stride * count); }
    void* next() { if (used >= n) { fprintf(stderr, "oracle: arena full\n"); exit(5); } return base + (size_t)(used++) * stride; }
};
static Arena aKF, aMP;

// ---------------------------------------------------------------------------------------------
// state of the replay

static string workdir;
static ORBVocabulary* voc;
static Map* maps[2];
static KeyFrameDatabase* db;
static vector<KeyFrame*> kfs;
static vector<MapPoint*> mps;
static Frame* curF = nullptr;
static int curMode = 0;
static const long SENTINEL = 1000000;

struct FrameInput {
    int mode; float orb[5]; float K[4]; float bf, th; vector<float> cam1, cam2; int lap[4]; float Tlr[16];
    cv::Mat left, right, depth16; float depthFactorRaw;
};
static map<string, FrameInput> frameInputs;   // key "s k"
static map<string, ORBextractor*> extractors;
static ORBextractor* extractorFor(const float* orb, const string& which) {
    char key[160]; snprintf(key, sizeof key, "%g %g %g %g %g %s", orb[0], orb[1], orb[2], orb[3], orb[4], which.c_str());
    auto it = extractors.find(key);
    if (it != extractors.end()) return it->second;
    ORBextractor* e = new ORBextractor((int)orb[0], orb[4], (int)orb[1], (int)orb[2], (int)orb[3]);
    extractors[key] = e; return e;
}

static string ids(const vector<KeyFrame*>& v) {
    string s = "[";
    for (size_t i = 0; i < v.size(); i++) { if (i) s += ","; s += to_string(v[i]->mnId); }
    return s + "]";
}

static void dumpKF(KeyFrame* kf) {
    fprintf(out, "K %lu frame=%lu map=%lu N=%d NL=%d NR=%d imu=%d fx=%s fy=%s cx=%s cy=%s ifx=%s ify=%s bf=%s b=%s th=%s minX=%d minY=%d maxX=%d maxY=%d gw=%s gh=%s gc=%d gr=%d ts=%s\n",
            kf->mnId, kf->mnFrameId, kf->mnOriginMapId, kf->N, kf->NLeft, kf->NRight, (int)kf->bImu, hexf(kf->fx).c_str(), hexf(kf->fy).c_str(),
            hexf(kf->cx).c_str(), hexf(kf->cy).c_str(), hexf(kf->invfx).c_str(), hexf(kf->invfy).c_str(), hexf(kf->mbf).c_str(), hexf(kf->mb).c_str(),
            hexf(kf->mThDepth).c_str(), kf->mnMinX, kf->mnMinY, kf->mnMaxX, kf->mnMaxY, hexf(kf->mfGridElementWidthInv).c_str(),
            hexf(kf->mfGridElementHeightInv).c_str(), kf->mnGridCols, kf->mnGridRows, hexd(kf->mTimeStamp).c_str());
    H64 hd; for (int r = 0; r < kf->mDescriptors.rows; r++) hd.bytes(kf->mDescriptors.ptr<uint8_t>(r), 32);
    H64 hg; for (auto& col : kf->mGrid) { hg.i(col.size()); for (auto& cell : col) { hg.i(cell.size()); for (size_t v : cell) hg.i(v); } }
    H64 hgr; for (auto& col : kf->mGridRight) { hgr.i(col.size()); for (auto& cell : col) { hgr.i(cell.size()); for (size_t v : cell) hgr.i(v); } }
    vector<float> dist; for (int i = 0; i < (int)kf->mDistCoef.total(); i++) dist.push_back(kf->mDistCoef.at<float>(i));
    H64 hb; for (auto& e : kf->mBowVec) { hb.i(e.first); hb.d(e.second); }
    H64 hf; for (auto& e : kf->mFeatVec) { hf.i(e.first); hf.i(e.second.size()); for (unsigned x : e.second) hf.i(x); }
    int nmp = 0; for (MapPoint* p : kf->mvpMapPoints) if (p) nmp++;
    fprintf(out, "KH %lu keys=%s keysUn=%s keysR=%s uR=%s depth=%s desc=%d:%s grid=%zu:%s gridR=%zu:%s l2r=%s r2l=%s dist=%s K=%s bow=%zu:%s feat=%zu:%s mps=%zu:%d cam2=%d\n",
            kf->mnId, hashKeys(kf->mvKeys).c_str(), hashKeys(kf->mvKeysUn).c_str(), hashKeys(kf->mvKeysRight).c_str(), hashFloats(kf->mvuRight).c_str(),
            hashFloats(kf->mvDepth).c_str(), kf->mDescriptors.rows, hd.s().c_str(), kf->mGrid.size(), hg.s().c_str(), kf->mGridRight.size(), hgr.s().c_str(),
            hashInts(kf->mvLeftToRightMatch).c_str(), hashInts(kf->mvRightToLeftMatch).c_str(), hashFloats(dist).c_str(), m3(kf->mK_).c_str(),
            kf->mBowVec.size(), hb.s().c_str(), kf->mFeatVec.size(), hf.s().c_str(), kf->mvpMapPoints.size(), nmp, kf->mpCamera2 ? 1 : 0);
    fprintf(out, "KP %lu Tcw=%s Twc=%s O=%s R=%s t=%s\n", kf->mnId, se3(kf->GetPose()).c_str(), se3(kf->GetPoseInverse()).c_str(),
            v3(kf->GetCameraCenter()).c_str(), m3(kf->GetRotation()).c_str(), v3(kf->GetTranslation()).c_str());
    fprintf(out, "KR %lu RTcw=%s RTwc=%s RO=%s RR=%s Rt=%s Trl=%s Tlr=%s\n", kf->mnId, se3(kf->GetRightPose()).c_str(), se3(kf->GetRightPoseInverse()).c_str(),
            v3(kf->GetRightCameraCenter()).c_str(), m3(kf->GetRightRotation()).c_str(), v3(kf->GetRightTranslation()).c_str(),
            se3(kf->GetRelativePoseTrl()).c_str(), se3(kf->GetRelativePoseTlr()).c_str());
}

static void dumpMPs(const string& tag) {
    fprintf(out, "PHASE mp %s\n", tag.c_str());
    static const float dists[] = {0.05f, 0.5f, 1.f, 2.5f, 5.f, 12.f, 40.f};
    for (MapPoint* mp : mps) {
        map<KeyFrame*, tuple<int,int>> obs = mp->GetObservations();
        string so = "[";
        bool first = true;
        for (auto& e : obs) { if (!first) so += ","; first = false; so += to_string(e.first->mnId) + ":" + to_string(get<0>(e.second)) + ":" + to_string(get<1>(e.second)); }
        so += "]";
        KeyFrame* ref = mp->GetReferenceKeyFrame();
        MapPoint* rep = mp->GetReplaced();
        string ps;
        KeyFrame* pk = ref ? ref : kfs[0];
        for (float d : dists) ps += " " + to_string(mp->PredictScale(d, pk));
        ps += " |";
        for (float d : dists) ps += " " + to_string(mp->PredictScale(d, curF));
        fprintf(out, "M %lu bad=%d nobs=%d ref=%ld obs=%s desc=%s nrm=%s min=%s max=%s inv=%s,%s vis=%d found=%d rep=%ld first=%ld,%ld origin=%lu pos=%s ps=%s\n",
                mp->mnId, (int)mp->isBad(), mp->Observations(), ref ? (long)ref->mnId : -1L, so.c_str(), hexDesc(mp->GetDescriptor()).c_str(),
                v3(mp->GetNormal()).c_str(), hexf(mp->mfMinDistance).c_str(), hexf(mp->mfMaxDistance).c_str(), hexf(mp->GetMinDistanceInvariance()).c_str(),
                hexf(mp->GetMaxDistanceInvariance()).c_str(), mp->mnVisible, mp->mnFound, rep ? (long)rep->mnId : -1L, (long)mp->mnFirstKFid,
                (long)mp->mnFirstFrame, mp->mnOriginMapId, v3(mp->GetWorldPos()).c_str(), ps.c_str());
    }
}

static void dumpKFG(const string& tag) {
    fprintf(out, "PHASE kfg %s\n", tag.c_str());
    for (KeyFrame* kf : kfs) {
        KeyFrame* par = kf->GetParent();
        set<KeyFrame*> ch = kf->GetChilds();
        vector<KeyFrame*> chv(ch.begin(), ch.end());
        vector<KeyFrame*> ord = kf->GetVectorCovisibleKeyFrames();
        string so = "[";
        for (size_t i = 0; i < ord.size(); i++) { if (i) so += ","; so += to_string(ord[i]->mnId) + ":" + to_string(kf->GetWeight(ord[i])); }
        so += "]";
        set<MapPoint*> smp = kf->GetMapPoints();
        H64 h; for (MapPoint* p : smp) h.i((long)p->mnId);
        vector<MapPoint*> mm = kf->GetMapPointMatches();
        H64 h2; for (MapPoint* p : mm) h2.i(p ? (long)p->mnId : -1L);
        fprintf(out, "G %lu bad=%d parent=%ld childs=%s ord=%s nmp=%d tr0=%d tr2=%d tr3=%d mps=%zu:%s matches=%s\n", kf->mnId, (int)kf->isBad(),
                par ? (long)par->mnId : -1L, ids(chv).c_str(), so.c_str(), kf->GetNumberMPs(), kf->TrackedMapPoints(0), kf->TrackedMapPoints(2),
                kf->TrackedMapPoints(3), smp.size(), h.s().c_str(), h2.s().c_str());
    }
    for (int m = 0; m < 2; m++)
        fprintf(out, "MAP %d nkf=%lu nmp=%lu init=%lu\n", m, maps[m]->KeyFramesInMap(), maps[m]->MapPointsInMap(), maps[m]->GetInitKFid());
}

static void dumpPRMarks(const string& tag) {
    string s = "NS " + tag;
    for (KeyFrame* kf : kfs) s += " " + to_string(kf->mnId) + ":" + to_string((long)kf->mnPlaceRecognitionQuery) + ":" + to_string(kf->mnPlaceRecognitionWords) + ":" + hexf(kf->mPlaceRecognitionScore);
    fprintf(out, "%s\n", s.c_str());
}

// ---------------------------------------------------------------------------------------------
// the executor (main.swift has the same)

static vector<string> split(const string& l) { vector<string> t; istringstream ss(l); string w; while (ss >> w) t.push_back(w); return t; }

static void buildFrame(const string& key, double ts) {
    FrameInput& in = frameInputs[key];
    ORBextractor* eL = extractorFor(in.orb, "L");
    cv::Mat K = cv::Mat::eye(3, 3, CV_32F);
    K.at<float>(0, 0) = in.K[0]; K.at<float>(1, 1) = in.K[1]; K.at<float>(0, 2) = in.K[2]; K.at<float>(1, 2) = in.K[3];
    cv::Mat D = cv::Mat::zeros(4, 1, CV_32F);
    if (in.mode == 0) {
        ORBextractor* eR = extractorFor(in.orb, "R");
        GeometricCamera* cam = new Pinhole(in.cam1);
        // zero-filled storage whose mb holds bf / fx (see the header); never freed
        void* st = nullptr; if (posix_memalign(&st, 64, sizeof(Frame))) exit(5); memset(st, 0, sizeof(Frame));
        // (5 Dec 2026) 0 instead while Frame::mbInitialComputations is true, i.e. for the first Frame of the process: what the
        // C++ reads there in practice (zero-filled memory) and what the port passes (Frame.swift); bf / fx after that.
        const float mbPre = Frame::mbInitialComputations ? 0.f : in.bf / in.K[0]; memcpy((char*)st + offsetof(Frame, mb), &mbPre, sizeof mbPre);
        curF = new (st) Frame(in.left, in.right, ts, eL, eR, voc, K, D, in.bf, in.th, cam);
    } else if (in.mode == 1) {
        ORBextractor* eR = extractorFor(in.orb, "R");
        KannalaBrandt8* c1 = new KannalaBrandt8(in.cam1); c1->mvLappingArea = vector<int>{in.lap[0], in.lap[1]};
        KannalaBrandt8* c2 = new KannalaBrandt8(in.cam2); c2->mvLappingArea = vector<int>{in.lap[2], in.lap[3]};
        cv::Mat T(4, 4, CV_32F); for (int r = 0; r < 4; r++) for (int c = 0; c < 4; c++) T.at<float>(r, c) = in.Tlr[r * 4 + c];
        // Tlr from the 4x4 matrix as scripts/stereo_check passes it to the port (Converter::toSophus)
        Sophus::SE3f Tlr = Converter::toSophus(T);
        curF = new Frame(in.left, in.right, ts, eL, eR, voc, K, D, in.bf, in.th, c1, c2, Tlr);
    } else {
        GeometricCamera* cam = new Pinhole(in.cam1);
        float depthMapFactor = in.depthFactorRaw;
        if (fabs(depthMapFactor) < 1e-5) depthMapFactor = 1; else depthMapFactor = 1.0f / depthMapFactor;
        cv::Mat imDepth = in.depth16;
        if ((fabs(depthMapFactor - 1.0f) > 1e-5) || imDepth.type() != CV_32F) imDepth.convertTo(imDepth, CV_32F, depthMapFactor);
        curF = new Frame(in.left, imDepth, ts, eL, voc, K, D, in.bf, in.th, cam);
    }
}

static void exec(const string& line) {
    vector<string> t = split(line);
    const string& op = t[0];
    if (op == "SEQ") {
        curMode = stoi(t[1]);
        Frame::mbInitialComputations = true;
        maps[0] = new Map(); maps[1] = new Map();
        db = new KeyFrameDatabase(*voc);
        kfs.clear(); mps.clear(); curF = nullptr;
        fprintf(out, "SEQ %d maps=%lu,%lu\n", curMode, maps[0]->GetId(), maps[1]->GetId());
    } else if (op == "FRAME") {
        buildFrame(t[1] + " " + t[2], fromHexD(t[3]));
        Sophus::SE3f Tcw(Eigen::Quaternionf(fromHex(t[4]), fromHex(t[5]), fromHex(t[6]), fromHex(t[7])), Eigen::Vector3f(fromHex(t[8]), fromHex(t[9]), fromHex(t[10])));
        curF->SetPose(Tcw);
        fprintf(out, "F %lu N=%d Nl=%d Nr=%d\n", curF->mnId, curF->N, curF->Nleft, curF->Nright);
    } else if (op == "FMP") {
        int idx = stoi(t[1]);
        Eigen::Vector3f p(fromHex(t[2]), fromHex(t[3]), fromHex(t[4]));
        MapPoint* mp = ::new (aMP.next()) MapPoint(p, maps[0], curF, idx);
        fprintf(out, "FM %lu idx=%d first=%ld,%ld ref=%d origin=%lu nrm=%s min=%s max=%s desc=%s pos=%s\n", mp->mnId, idx, (long)mp->mnFirstKFid,
                (long)mp->mnFirstFrame, mp->mpRefKF ? 1 : 0, mp->mnOriginMapId, v3(mp->mNormalVector).c_str(), hexf(mp->mfMinDistance).c_str(),
                hexf(mp->mfMaxDistance).c_str(), hexDesc(mp->mDescriptor).c_str(), v3(mp->GetWorldPos()).c_str());
    } else if (op == "KF") {
        Map* pMap = maps[stoi(t[1])];
        KeyFrame* kf = ::new (aKF.next()) KeyFrame(*curF, pMap, db);
        kfs.push_back(kf);
        pMap->AddKeyFrame(kf);
        kf->ComputeBoW();
        dumpKF(kf);
    } else if (op == "AREA") {
        KeyFrame* kf = kfs[stoi(t[1])];
        float x = fromHex(t[2]), y = fromHex(t[3]), r = fromHex(t[4]); bool bRight = t[5] == "1";
        vector<size_t> v = kf->GetFeaturesInArea(x, y, r, bRight);
        string s = "A " + to_string(kf->mnId) + " " + t[2] + " " + t[3] + " " + t[4] + " " + t[5] + " [";
        for (size_t j = 0; j < v.size(); j++) { if (j) s += ","; s += to_string(v[j]); }
        fprintf(out, "%s]\n", s.c_str());
    } else if (op == "UNPROJ") {
        KeyFrame* kf = kfs[stoi(t[1])];
        H64 h; int nTrue = 0;
        for (size_t i = 0; i < kf->mvDepth.size(); i++) {
            Eigen::Vector3f x3D(7, 7, 7);
            bool ok = kf->UnprojectStereo((int)i, x3D);
            if (ok) nTrue++;
            h.i(ok ? 1 : 0); h.f(x3D(0)); h.f(x3D(1)); h.f(x3D(2));
        }
        fprintf(out, "U %lu n=%zu true=%d h=%s\n", kf->mnId, kf->mvDepth.size(), nTrue, h.s().c_str());
    } else if (op == "MPK") {
        KeyFrame* kf = kfs[stoi(t[1])];
        Eigen::Vector3f p(fromHex(t[2]), fromHex(t[3]), fromHex(t[4]));
        MapPoint* mp = ::new (aMP.next()) MapPoint(p, kf, kf->GetMap());
        mps.push_back(mp);
        kf->GetMap()->AddMapPoint(mp);
    } else if (op == "OBS") {
        MapPoint* mp = mps[stoi(t[1])]; KeyFrame* kf = kfs[stoi(t[2])]; int idx = stoi(t[3]);
        mp->AddObservation(kf, idx);
        kf->AddMapPoint(mp, idx);
    } else if (op == "UPD") {
        MapPoint* mp = mps[stoi(t[1])];
        mp->ComputeDistinctiveDescriptors();
        mp->UpdateNormalAndDepth();
    } else if (op == "UC") {
        kfs[stoi(t[1])]->UpdateConnections();
    } else if (op == "DBADD") {
        db->add(kfs[stoi(t[1])]);
    } else if (op == "DBERASE") {
        db->erase(kfs[stoi(t[1])]);
    } else if (op == "KFBAD") {
        kfs[stoi(t[1])]->SetBadFlag();
    } else if (op == "MAPBAD") {
        maps[stoi(t[1])]->SetBad();
    } else if (op == "ERASEOBS") {
        mps[stoi(t[1])]->EraseObservation(kfs[stoi(t[2])]);
    } else if (op == "ERASEMATCH") {
        kfs[stoi(t[1])]->EraseMapPointMatch(mps[stoi(t[2])]);
    } else if (op == "REPLACE") {
        mps[stoi(t[1])]->Replace(mps[stoi(t[2])]);
    } else if (op == "DUMPMP") {
        dumpMPs(t[1]);
    } else if (op == "DUMPKFG") {
        dumpKFG(t[1]);
    } else if (op == "RESET") {
        for (KeyFrame* kf : kfs) {
            kf->mnLoopQuery = SENTINEL; kf->mnLoopWords = 0; kf->mLoopScore = 0;
            kf->mnPlaceRecognitionQuery = SENTINEL; kf->mnPlaceRecognitionWords = 0; kf->mPlaceRecognitionScore = 0;
        }
    } else if (op == "NBEST") {
        KeyFrame* kf = kfs[stoi(t[1])]; int n = stoi(t[2]);
        vector<KeyFrame*> vl, vm;
        db->DetectNBestCandidates(kf, vl, vm, n);
        fprintf(out, "N %lu %d %s loop=%s merge=%s\n", kf->mnId, n, t[3].c_str(), ids(vl).c_str(), ids(vm).c_str());
        dumpPRMarks(to_string(kf->mnId));
    } else {
        fprintf(stderr, "oracle: unknown op %s\n", op.c_str()); exit(7);
    }
}

static void op(const string& line) {
    fprintf(scr, "%s\n", line.c_str());
    exec(line);
}

// ---------------------------------------------------------------------------------------------
// scenario

struct Lcg {
    uint64_t s;
    explicit Lcg(uint64_t seed) : s(seed * 6364136223846793005ULL + 1442695040888963407ULL) {}
    uint32_t next() { s = s * 6364136223846793005ULL + 1442695040888963407ULL; return (uint32_t)(s >> 33); }
    float uf(float a, float b) { return a + (b - a) * (float)(next() & 0xffffff) / 16777216.0f; }
    int ui(int n) { return (int)(next() % (uint32_t)n); }
};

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
static void saveFrameInput(int s, int k, FrameInput& in) {
    Out o;
    o.begin("in.mode", 2); o.i(in.mode); o.end();
    o.begin("in.orb", 1); for (float v : in.orb) o.f(v); o.end();
    o.begin("in.K", 1); for (float v : in.K) o.f(v); o.end();
    o.begin("in.bf", 1); o.f(in.bf); o.end();
    o.begin("in.th", 1); o.f(in.th); o.end();
    o.begin("in.cam1", 1); for (float v : in.cam1) o.f(v); o.end();
    if (in.mode == 1) {
        o.begin("in.cam2", 1); for (float v : in.cam2) o.f(v); o.end();
        o.begin("in.lap", 2); for (int v : in.lap) o.i(v); o.end();
        o.begin("in.TlrMat", 1); for (float v : in.Tlr) o.f(v); o.end();
    }
    writeImage8(o, "in.left", in.left);
    if (in.mode != 2) writeImage8(o, "in.right", in.right);
    else {
        o.begin("in.depth", 0); o.i(in.depth16.cols); o.i(in.depth16.rows);
        for (int r = 0; r < in.depth16.rows; r++) o.raw(in.depth16.ptr<uint16_t>(r), in.depth16.cols * 2);
        o.end();
        o.begin("in.depthFactor", 1); o.f(in.depthFactorRaw); o.end();
    }
    char b[64]; snprintf(b, sizeof b, "/frame_%d_%d.bin", s, k);
    if (!o.save(workdir + b)) { fprintf(stderr, "cannot write %s\n", b); exit(1); }
    char key[32]; snprintf(key, sizeof key, "%d %d", s, k);
    frameInputs[key] = in;
}

// frames of the three sequences
static vector<FrameInput> loadEuroc(int nPer) {
    Settings* s = new Settings(EX + "/Stereo/EuRoC.yaml", System::STEREO);
    GeometricCamera* cam = s->camera1();
    FrameInput base{};
    base.mode = 0;
    base.orb[0] = s->nFeatures(); base.orb[1] = s->nLevels(); base.orb[2] = s->initThFAST(); base.orb[3] = s->minThFAST(); base.orb[4] = s->scaleFactor();
    for (int k = 0; k < 4; k++) base.K[k] = cam->getParameter(k);
    base.bf = s->bf(); base.th = s->b() * s->thDepth();
    for (int k = 0; k < 4; k++) base.cam1.push_back(cam->getParameter(k));
    vector<string> ts = readLines(EX + "/Stereo/EuRoC_TimeStamps/MH01.txt");
    string dir = DS + "/euroc/MH_01_easy/mav0/";
    vector<FrameInput> v;
    for (int idx : spread((int)ts.size(), nPer)) {
        cv::Mat imL = cv::imread(dir + "cam0/data/" + ts[idx] + ".png", cv::IMREAD_UNCHANGED);
        cv::Mat imR = cv::imread(dir + "cam1/data/" + ts[idx] + ".png", cv::IMREAD_UNCHANGED);
        if (imL.empty() || imR.empty()) { fprintf(stderr, "missing image %s\n", ts[idx].c_str()); exit(1); }
        FrameInput in = base;
        cv::remap(imL, in.left, s->M1l(), s->M2l(), cv::INTER_LINEAR);
        cv::remap(imR, in.right, s->M1r(), s->M2r(), cv::INTER_LINEAR);
        v.push_back(in);
    }
    return v;
}
static vector<FrameInput> loadTumVi(const string& settingsPath, int nPer) {
    Settings* s = new Settings(settingsPath, System::STEREO);
    GeometricCamera* c1 = s->camera1();
    GeometricCamera* c2 = s->camera2();
    FrameInput base{};
    base.mode = 1;
    base.orb[0] = s->nFeatures(); base.orb[1] = s->nLevels(); base.orb[2] = s->initThFAST(); base.orb[3] = s->minThFAST(); base.orb[4] = s->scaleFactor();
    for (int k = 0; k < 4; k++) base.K[k] = c1->getParameter(k);
    base.bf = s->bf(); base.th = s->b() * s->thDepth();
    for (int k = 0; k < 8; k++) { base.cam1.push_back(c1->getParameter(k)); base.cam2.push_back(c2->getParameter(k)); }
    base.lap[0] = static_cast<KannalaBrandt8*>(c1)->mvLappingArea[0]; base.lap[1] = static_cast<KannalaBrandt8*>(c1)->mvLappingArea[1];
    base.lap[2] = static_cast<KannalaBrandt8*>(c2)->mvLappingArea[0]; base.lap[3] = static_cast<KannalaBrandt8*>(c2)->mvLappingArea[1];
    cv::FileStorage fs(settingsPath, cv::FileStorage::READ);
    cv::Mat TlrMat = fs["Stereo.T_c1_c2"].mat();
    if (TlrMat.type() != CV_32F) TlrMat.convertTo(TlrMat, CV_32F);
    for (int r = 0; r < 4; r++) for (int c = 0; c < 4; c++) base.Tlr[r * 4 + c] = TlrMat.at<float>(r, c);
    vector<string> ts = readLines(EX + "/Stereo/TUM_TimeStamps/dataset-room1_512.txt");
    string dir = DS + "/tum-vi/dataset-room1_512_16/mav0/";
    cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(3.0, cv::Size(8, 8));
    vector<FrameInput> v;
    for (int idx : spread((int)ts.size(), nPer)) {
        FrameInput in = base;
        in.left = cv::imread(dir + "cam0/data/" + ts[idx] + ".png", cv::IMREAD_GRAYSCALE);
        in.right = cv::imread(dir + "cam1/data/" + ts[idx] + ".png", cv::IMREAD_GRAYSCALE);
        if (in.left.empty() || in.right.empty()) { fprintf(stderr, "missing image %s\n", ts[idx].c_str()); exit(1); }
        clahe->apply(in.left, in.left);
        clahe->apply(in.right, in.right);
        v.push_back(in);
    }
    return v;
}
static vector<FrameInput> loadTumRgbd(int nPer) {
    Settings* s = new Settings(EX + "/RGB-D/TUM1.yaml", System::RGBD);
    GeometricCamera* cam = s->camera1();
    FrameInput base{};
    base.mode = 2;
    base.orb[0] = s->nFeatures(); base.orb[1] = s->nLevels(); base.orb[2] = s->initThFAST(); base.orb[3] = s->minThFAST(); base.orb[4] = s->scaleFactor();
    for (int k = 0; k < 4; k++) base.K[k] = cam->getParameter(k);
    base.bf = s->bf(); base.th = s->b() * s->thDepth();
    for (int k = 0; k < 4; k++) base.cam1.push_back(cam->getParameter(k));
    base.depthFactorRaw = s->depthMapFactor();
    bool rgb = s->rgb();
    vector<string> lines = readLines(EX + "/RGB-D/associations/fr1_desk.txt");
    string dir = DS + "/tum-rgbd/rgbd_dataset_freiburg1_desk/";
    vector<FrameInput> v;
    for (int idx : spread((int)lines.size(), nPer)) {
        istringstream ss(lines[idx]); string t1, rgbF, t2, dF; ss >> t1 >> rgbF >> t2 >> dF;
        cv::Mat im = cv::imread(dir + rgbF, cv::IMREAD_UNCHANGED);
        cv::Mat d = cv::imread(dir + dF, cv::IMREAD_UNCHANGED);
        if (im.empty() || d.empty() || d.type() != CV_16U) { fprintf(stderr, "bad image %s\n", lines[idx].c_str()); exit(1); }
        if (im.channels() == 3) cv::cvtColor(im, im, rgb ? cv::COLOR_RGB2GRAY : cv::COLOR_BGR2GRAY);
        else if (im.channels() == 4) cv::cvtColor(im, im, rgb ? cv::COLOR_RGBA2GRAY : cv::COLOR_BGRA2GRAY);
        FrameInput in = base;
        in.left = im; in.depth16 = d;
        v.push_back(in);
    }
    return v;
}

static string hx(float v) { return hexf(v); }

static void runSequence(int s, vector<FrameInput> frames, uint64_t seed) {
    Lcg rng(seed);
    const int mode = frames[0].mode;
    const int n = (int)frames.size();
    for (int k = 0; k < n; k++) saveFrameInput(s, k, frames[k]);
    op("SEQ " + to_string(mode));
    // used keypoint indices per keyframe (each index observes at most one map point, as in the C++)
    vector<vector<char>> used;
    vector<int> mpFirst;   // map points created by keyframe k start at mpFirst[k]
    for (int k = 0; k < n; k++) {
        // pose: random unit quaternion near identity, translation in [-1, 1]
        Eigen::Quaternionf q(1.0f, rng.uf(-0.3f, 0.3f), rng.uf(-0.3f, 0.3f), rng.uf(-0.3f, 0.3f)); q.normalize();
        Eigen::Vector3f tt(rng.uf(-1, 1), rng.uf(-1, 1), rng.uf(-1, 1));
        double ts = 1000.0 + 0.05 * k;
        op("FRAME " + to_string(s) + " " + to_string(k) + " " + hexd(ts) + " " + hx(q.w()) + " " + hx(q.x()) + " " + hx(q.y()) + " " + hx(q.z()) + " " +
           hx(tt(0)) + " " + hx(tt(1)) + " " + hx(tt(2)));
        Frame& F = *curF;
        const int N = F.N, Nl = F.Nleft, Nr = F.Nright;
        // MapPoint(Pos, Map, Frame, idx): left part, and right part where the C++ index is in range
        if (k % 2 == 0 && N > 0) {
            int nLeftPart = Nl == -1 ? N : Nl;
            for (int j = 0; j < 6; j++) {
                int idx = rng.ui(nLeftPart);
                op("FMP " + to_string(idx) + " " + hx(rng.uf(-5, 5)) + " " + hx(rng.uf(-5, 5)) + " " + hx(rng.uf(0.2f, 15)));
            }
            // right part: the C++ reads mvKeysRight[idxF] with the concatenated index, defined only for idxF < Nright
            if (Nl != -1 && Nr > Nl) {
                for (int j = 0; j < 8; j++) {
                    int idx = Nl + rng.ui(Nr - Nl);
                    op("FMP " + to_string(idx) + " " + hx(rng.uf(-5, 5)) + " " + hx(rng.uf(-5, 5)) + " " + hx(rng.uf(0.2f, 15)));
                }
            }
        }
        int mapIdx = k >= (2 * n) / 3 ? 1 : 0;
        op("KF " + to_string(mapIdx));
        KeyFrame* kf = kfs.back();
        const int kfi = (int)kfs.size() - 1;
        used.push_back(vector<char>(N, 0));
        // GetFeaturesInArea: at keypoints (left / right), random points, fixed borders
        vector<float> radii = {0.5f, 3.f, 10.f, 31.5f, 100.f};
        for (int j = 0; j < 12 && N > 0; j++) {
            int i = rng.ui(Nl == -1 ? N : Nl);
            const cv::KeyPoint& kp = Nl == -1 ? kf->mvKeysUn[i] : kf->mvKeys[i];
            op("AREA " + to_string(kfi) + " " + hx(kp.pt.x) + " " + hx(kp.pt.y) + " " + hx(radii[rng.ui(5)]) + " 0");
        }
        if (Nl != -1) {
            for (int j = 0; j < 12 && Nr > 0; j++) {
                const cv::KeyPoint& kp = kf->mvKeysRight[rng.ui(Nr)];
                op("AREA " + to_string(kfi) + " " + hx(kp.pt.x) + " " + hx(kp.pt.y) + " " + hx(radii[rng.ui(5)]) + " 1");
            }
        }
        const float fixedQ[][3] = {{320, 240, 40}, {0, 0, 15}, {kf->mnMaxX - 0.1f, kf->mnMaxY - 0.1f, 8}, {-20, -20, 25}, {(float)kf->mnMaxX + 60, 240, 30},
                                   {100.25f, 50.75f, 100}, {-200, 240, 30}, {320, 2000, 30}, {320, -300, 30}, {1000, 240, 2000}, {256, 256, 0}};
        for (auto& f : fixedQ) {
            op("AREA " + to_string(kfi) + " " + hx(f[0]) + " " + hx(f[1]) + " " + hx(f[2]) + " 0");
            if (Nl != -1) op("AREA " + to_string(kfi) + " " + hx(f[0]) + " " + hx(f[1]) + " " + hx(f[2]) + " 1");
        }
        for (int j = 0; j < 6; j++) {
            float x = rng.uf(-30, (float)kf->mnMaxX + 30), y = rng.uf(-30, (float)kf->mnMaxY + 30);
            op("AREA " + to_string(kfi) + " " + hx(x) + " " + hx(y) + " " + hx(rng.uf(1, 80)) + " 0");
            if (Nl != -1) op("AREA " + to_string(kfi) + " " + hx(x) + " " + hx(y) + " " + hx(rng.uf(1, 80)) + " 1");
        }
        op("UNPROJ " + to_string(kfi));

        // map points of this keyframe
        mpFirst.push_back((int)mps.size());
        auto newMP = [&](const Eigen::Vector3f& p) {
            op("MPK " + to_string(kfi) + " " + hx(p(0)) + " " + hx(p(1)) + " " + hx(p(2)));
            return (int)mps.size() - 1;
        };
        auto obs = [&](int m, int kk, int idx) {
            used[kk][idx] = 1;
            op("OBS " + to_string(m) + " " + to_string(kk) + " " + to_string(idx));
        };
        auto randPos = [&]() { return Eigen::Vector3f(rng.uf(-6, 6), rng.uf(-4, 4), rng.uf(0.3f, 20)); };
        if (N > 0) {
            if (Nl == -1) {
                // stereo / RGB-D: points from the stereo depth (Tracking::StereoInitialization), some without depth
                int nWith = 0, nWithout = 0;
                for (int tries = 0; tries < 400 && (nWith < 40 || nWithout < 6); tries++) {
                    int i = rng.ui(N);
                    if (used[kfi][i]) continue;
                    Eigen::Vector3f x3D;
                    if (kf->mvDepth[i] > 0 && nWith < 40) { kf->UnprojectStereo(i, x3D); int m = newMP(x3D); obs(m, kfi, i); nWith++; }
                    else if (kf->mvDepth[i] <= 0 && nWithout < 6) { int m = newMP(randPos()); obs(m, kfi, i); nWithout++; }
                }
            } else {
                // fisheye: left + right observation of a stereo match, right only, left only
                int nBoth = 0;
                for (int i = 0; i < Nl && nBoth < 30; i += 1 + rng.ui(9)) {
                    int r = kf->mvLeftToRightMatch[i];
                    if (r < 0 || used[kfi][i] || used[kfi][Nl + r]) continue;
                    Eigen::Vector3f x3D = F.UnprojectStereoFishEye(i);
                    int m = newMP(x3D);
                    obs(m, kfi, i); obs(m, kfi, Nl + r); nBoth++;
                }
                for (int j = 0; j < 10; j++) {
                    int r = rng.ui(Nr);
                    if (used[kfi][Nl + r]) continue;
                    int m = newMP(randPos()); obs(m, kfi, Nl + r);
                }
                for (int j = 0; j < 10; j++) {
                    int i = rng.ui(Nl);
                    if (used[kfi][i]) continue;
                    int m = newMP(randPos()); obs(m, kfi, i);
                }
            }
        }
        // a point whose reference keyframe does not observe it (observations elsewhere), one without any
        if (kfi > 0) {
            int m = newMP(randPos());
            int kk = kfi - 1;
            int Nk = kfs[kk]->N;
            for (int tries = 0; tries < 20 && Nk > 0; tries++) { int i = rng.ui(Nk); if (!used[kk][i]) { obs(m, kk, i); break; } }
        }
        newMP(randPos());
        // observations of earlier points in this keyframe (as the matcher would add them)
        int from = k >= 3 ? mpFirst[k - 3] : 0;
        for (int m = from; m < mpFirst[k] && N > 0; m++) {
            if (rng.ui(10) >= 4) continue;
            int choice = rng.ui(3);
            if (Nl == -1) {
                for (int tries = 0; tries < 20; tries++) { int i = rng.ui(N); if (!used[kfi][i]) { obs(m, kfi, i); break; } }
            } else {
                if (choice != 1) for (int tries = 0; tries < 20; tries++) { int i = rng.ui(Nl); if (!used[kfi][i]) { obs(m, kfi, i); break; } }
                if (choice != 0 && Nr > 0) for (int tries = 0; tries < 20; tries++) { int i = Nl + rng.ui(Nr); if (!used[kfi][i]) { obs(m, kfi, i); break; } }
            }
        }
        op("UC " + to_string(kfi));
        op("DBADD " + to_string(kfi));
    }
    for (size_t m = 0; m < mps.size(); m++) op("UPD " + to_string(m));
    op("DUMPMP built");
    for (size_t k = 0; k < kfs.size(); k++) op("UC " + to_string(k));
    op("DUMPKFG built");

    // mutations: EraseObservation (also of the reference keyframe and of right-only observations),
    // EraseMapPointMatch, Replace, KeyFrame::SetBadFlag
    for (int j = 0; j < 25; j++) {
        int m = rng.ui((int)mps.size());
        MapPoint* mp = mps[m];
        if (mp->isBad()) continue;
        map<KeyFrame*, tuple<int,int>> o = mp->GetObservations();
        if (o.empty()) continue;
        KeyFrame* target = (j % 3 == 0 && mp->GetReferenceKeyFrame() && o.count(mp->GetReferenceKeyFrame())) ? mp->GetReferenceKeyFrame() : nullptr;
        if (!target) { int c = rng.ui((int)o.size()); auto it = o.begin(); advance(it, c); target = it->first; }
        int kk = (int)(find(kfs.begin(), kfs.end(), target) - kfs.begin());
        op("ERASEOBS " + to_string(m) + " " + to_string(kk));
    }
    for (int j = 0, done = 0; j < 200 && done < 6; j++) {
        int m = rng.ui((int)mps.size());
        MapPoint* mp = mps[m];
        if (mp->isBad()) continue;
        map<KeyFrame*, tuple<int,int>> o = mp->GetObservations();
        for (auto& e : o) {
            if (mode == 1 && get<1>(e.second) == -1 && done % 2 == 0) continue;   // fisheye: prefer right observations
            int kk = (int)(find(kfs.begin(), kfs.end(), e.first) - kfs.begin());
            op("ERASEMATCH " + to_string(kk) + " " + to_string(m)); done++; break;
        }
    }
    for (int j = 0, done = 0; j < 200 && done < 8; j++) {
        int a = rng.ui((int)mps.size()), b = rng.ui((int)mps.size());
        if (a == b || mps[a]->isBad() || mps[b]->isBad()) continue;
        if (mps[a]->Observations() == 0) continue;
        op("REPLACE " + to_string(a) + " " + to_string(b)); done++;
    }
    for (int j = 0, done = 0; j < 100 && done < 2; j++) {
        int k = 1 + rng.ui(n - 1);
        KeyFrame* kf = kfs[k];
        if (kf->isBad() || !kf->GetParent() || kf->mnId == kf->GetMap()->GetInitKFid()) continue;
        op("KFBAD " + to_string(k)); done++;
    }
    for (size_t m = 0; m < mps.size(); m++) if (!mps[m]->isBad()) op("UPD " + to_string(m));
    op("DUMPMP mutated");
    for (size_t k = 0; k < kfs.size(); k++) if (!kfs[k]->isBad()) op("UC " + to_string(k));
    op("DUMPKFG mutated");

    // KeyFrameDatabase: DetectNBestCandidates. As in LoopClosing
    // the query keyframe is not in the database during its query (erase, query, add again).
    for (int k = 0; k < n; k++) {
        if (kfs[k]->isBad()) continue;
        string K = to_string(k);
        op("DBERASE " + K);
        op("RESET"); op("NBEST " + K + " 3 -");
        op("NBEST " + K + " 3 -");          // again without RESET
        op("RESET"); op("NBEST " + K + " 6 -");
        op("DBADD " + K);
    }
    // Without RESET, as in a running system: each keyframe queried once, in order, so the markers of the
    // keyframes a query does not touch are those of earlier queries.
    op("RESET");
    for (int k = 0; k < n; k++) {
        if (kfs[k]->isBad()) continue;
        string K = to_string(k);
        op("DBERASE " + K);
        op("NBEST " + K + " 3 -");
        op("DBADD " + K);
    }
    op("RESET");
    for (int k = n - 1; k >= 0; k--) {
        if (kfs[k]->isBad()) continue;
        string K = to_string(k);
        op("DBERASE " + K);
        op("NBEST " + K + " 3 -");
        op("DBADD " + K);
    }
    op("MAPBAD 1");
    for (int k = 0; k < n; k += 3) {
        if (kfs[k]->isBad()) continue;
        string K = to_string(k);
        op("DBERASE " + K);
        op("RESET"); op("NBEST " + K + " 3 -");
        op("DBADD " + K);
    }
}

int main(int argc, char** argv) {
    if (argc != 5) { fprintf(stderr, "usage: keyframe_mappoint_oracle <workdir> <framesPerSequence> <Stereo_TUM-VI.yaml> <ORBvoc.bin>\n"); return 1; }
    workdir = argv[1];
    int nPer = atoi(argv[2]);
    string tumviYaml = argv[3];
    voc = new ORBVocabulary();
    if (!voc->loadFromBinaryFile(argv[4])) { fprintf(stderr, "oracle: vocabulary load failed\n"); return 3; }
    out = fopen((workdir + "/cpp.txt").c_str(), "w");
    scr = fopen((workdir + "/script.txt").c_str(), "w");
    if (!out || !scr) return 2;
    aKF.init(sizeof(KeyFrame), 3 * nPer + 8);
    aMP.init(sizeof(MapPoint), 400 * nPer + 1000);
    Frame::nNextId = 0; KeyFrame::nNextId = 0; MapPoint::nNextId = 0; Map::nNextId = 0;
    runSequence(0, loadEuroc(nPer), 11);
    runSequence(1, loadTumVi(tumviYaml, nPer), 12);
    runSequence(2, loadTumRgbd(nPer), 13);
    fprintf(out, "END\n");
    fprintf(scr, "END\n");
    fclose(out); fclose(scr);
    printf("oracle: %d keyframes, %d map points (arena), script and dump written\n", aKF.used, aMP.used);
    return 0;
}
