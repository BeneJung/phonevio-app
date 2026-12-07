//
//  oracle.cpp  (scripts/oss_check/keyframe)
//  phonevio: C++ oracle for the verification of OrbSlamSwift unit "keyframe"
//  (KeyFrame.swift, KeyFrameDatabase.swift).
//
//  It calls the ORIGINAL classes of the C++ ORB-SLAM3 build (~/.orbslam3-upstream/src/ORB_SLAM3, linked
//  from liborbslam3.a): ORBVocabulary (loadFromBinaryFile), ORBextractor, Pinhole, IMU::Calib, Frame
//  (monocular constructor, SetPose, ComputeBoW), KeyFrame, MapPoint, Map and KeyFrameDatabase.
//  It replays the scenario that main.swift (keyframe_check, which drives this program) wrote, and
//  writes a text dump. main.swift runs the same scenario on the Swift port, writes the same dump and
//  compares the two line by line. Floats are printed as bit patterns (%08x).
//
//  Scenario (scenario.bin, little-endian; written by main.swift, see writeScenario there):
//    real frames  : img_<k>.raw (int32 w, h, w*h bytes) -> Frame -> SetPose(synthetic Tcw) ->
//                   KeyFrame(F, map, KFDB) -> Map::AddKeyFrame -> ComputeBoW
//    map points   : synthetic positions; observations (kf, keypoint index) are added incrementally,
//                   when their keyframe is inserted (MapPoint::AddObservation + KeyFrame::AddMapPoint),
//                   then KeyFrame::UpdateConnections and KeyFrameDatabase::add, as in LocalMapping.
//    phases       : geometry (poses, IMU pose, GetFeaturesInArea, IsInImage, ProjectPoint(Un)Distort,
//                   UnprojectStereo), covisibility graph dump, AddConnection, loop edge / SetNotErase /
//                   SetErase / SetBadFlag sequence (spanning-tree repair), UpdateConnections of all,
//                   KFDB DetectRelocalizationCandidates / DetectNBestCandidates / erase / clearMap / clear.
//
//  Allocation modes (argument 5): the C++ orders std::set<KeyFrame*> / std::map<KeyFrame*,...> by
//  ADDRESS, the Swift port by mnId (PORTING.md section 4). To make that order controllable, keyframes,
//  map points and maps are placement-new'ed into an arena:
//    ordered   slot = creation index  -> address order == mnId order: must equal the Swift port exactly
//    reversed  slot = reversed index  -> address order opposite to mnId: differences = tie cases only
//    heap      one calloc per object   -> whatever malloc gives (no ties in "distinct": must be equal)
//  All objects start zero-filled. The C++ KeyFrame constructor leaves mRelocScore (also mLoopScore,
//  mMergeScore, mnMergeQuery/Words) uninitialised, and DetectRelocalizationCandidates reads the
//  mRelocScore of covisible keyframes that share too few words before any query wrote it. With plain
//  `new` (Eigen's aligned operator new = malloc) that is whatever the memory held; the Swift port
//  initialises it to 0, which is what zero-filled memory gives.
//
//  Usage: oracle <ORBvoc.bin> <workdir> <scenario.bin> <ordered|reversed|heap> <out.txt>
//  Build: see build.sh in this folder. Run through main.swift (keyframe_check), not by hand.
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
#include <string>
#include <vector>
#include <set>
#include <map>
#include <algorithm>
#include <opencv2/core/core.hpp>
#include "ORBVocabulary.h"
#include "ORBextractor.h"
#include "Frame.h"
#include "KeyFrame.h"
#include "KeyFrameDatabase.h"
#include "MapPoint.h"
#include "Map.h"
#include "ImuTypes.h"
#include "CameraModels/Pinhole.h"

using namespace std;
using namespace ORB_SLAM3;

// ---------------------------------------------------------------------------------------------
// Input

struct Reader {
    vector<uint8_t> b; size_t o = 0;
    bool load(const string& p) {
        FILE* f = fopen(p.c_str(), "rb"); if (!f) return false;
        fseek(f, 0, SEEK_END); long n = ftell(f); fseek(f, 0, SEEK_SET);
        b.resize(n); size_t r = n > 0 ? fread(b.data(), 1, n, f) : 0; fclose(f); return (long)r == n;
    }
    int32_t i() { int32_t v; memcpy(&v, b.data() + o, 4); o += 4; return v; }
    float f() { float v; memcpy(&v, b.data() + o, 4); o += 4; return v; }
    double d() { double v; memcpy(&v, b.data() + o, 8); o += 8; return v; }
};

static cv::Mat loadRaw(const string& p) {
    Reader r; if (!r.load(p)) { fprintf(stderr, "oracle: cannot read %s\n", p.c_str()); exit(4); }
    int w = r.i(), h = r.i();
    cv::Mat m(h, w, CV_8U);
    memcpy(m.data, r.b.data() + 8, (size_t)w * h);
    return m;
}

struct KFSpec { int map; double ts; float q[4]; float t[3]; int frameBow; };
struct MPSpec { float p[3]; vector<pair<int,int>> obs; };

// ---------------------------------------------------------------------------------------------
// Output helpers (the same format is produced by main.swift)

static FILE* out;
static string hexf(float v) { uint32_t u; memcpy(&u, &v, 4); char s[16]; snprintf(s, sizeof s, "%08x", u); return s; }
static string hexd(double v) { uint64_t u; memcpy(&u, &v, 8); char s[24]; snprintf(s, sizeof s, "%016llx", (unsigned long long)u); return s; }
static uint64_t fnvStart() { return 1469598103934665603ULL; }
static void fnv(uint64_t& h, const void* p, size_t n) { const uint8_t* c = (const uint8_t*)p; for (size_t i = 0; i < n; i++) { h ^= c[i]; h *= 1099511628211ULL; } }
static void fnvI(uint64_t& h, int64_t v) { fnv(h, &v, 8); }
static void fnvF(uint64_t& h, float v) { fnv(h, &v, 4); }
static void fnvD(uint64_t& h, double v) { fnv(h, &v, 8); }

static string ids(const vector<KeyFrame*>& v) {
    string s = "[";
    for (size_t i = 0; i < v.size(); i++) { if (i) s += ","; s += to_string(v[i]->mnId); }
    return s + "]";
}
static vector<KeyFrame*> sortedKF(const set<KeyFrame*>& s) {
    vector<KeyFrame*> v(s.begin(), s.end());
    sort(v.begin(), v.end(), [](KeyFrame* a, KeyFrame* b) { return a->mnId < b->mnId; });
    return v;
}
static string m3(const Eigen::Matrix3f& R) {
    string s; for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) { s += hexf(R(r, c)); s += (r == 2 && c == 2) ? "" : ","; } return s;
}
static string v3(const Eigen::Vector3f& v) { return hexf(v(0)) + "," + hexf(v(1)) + "," + hexf(v(2)); }

// ---------------------------------------------------------------------------------------------
// Arena allocation (see the header)

static string gMode;
struct Arena {
    char* base = nullptr; size_t stride = 0; int n = 0;
    void init(size_t sz, int count) { stride = (sz + 63) & ~(size_t)63; n = count; if (posix_memalign((void**)&base, 64, stride * count)) exit(5); memset(base, 0, stride * count); }
    void* slot(int k) {
        if (gMode == "heap") { void* p = calloc(1, stride); if (!p) exit(5); return p; }
        int s = gMode == "reversed" ? n - 1 - k : k; return base + (size_t)s * stride;
    }
};

// ---------------------------------------------------------------------------------------------

static vector<KeyFrame*> kfs;
static vector<MapPoint*> mps;
static Map* maps[2];

static void dumpCovis(const char* phase) {
    fprintf(out, "PHASE %s\n", phase);
    static const int wq[] = {0, 14, 15, 16, 30, 60, 1000};
    for (KeyFrame* kf : kfs) {
        string s = "C " + to_string(kf->mnId) + " bad=" + to_string((int)kf->isBad());
        KeyFrame* par = kf->GetParent();
        s += " parent=" + (par ? to_string(par->mnId) : string("-1"));
        s += " childs=" + ids(sortedKF(kf->GetChilds()));
        vector<KeyFrame*> ord = kf->GetVectorCovisibleKeyFrames();
        s += " ord=[";
        for (size_t i = 0; i < ord.size(); i++) { if (i) s += ","; s += to_string(ord[i]->mnId) + ":" + to_string(kf->GetWeight(ord[i])); }
        s += "]";
        vector<KeyFrame*> conn = sortedKF(kf->GetConnectedKeyFrames());
        s += " set=[";
        for (size_t i = 0; i < conn.size(); i++) { if (i) s += ","; s += to_string(conn[i]->mnId) + ":" + to_string(kf->GetWeight(conn[i])); }
        s += "]";
        s += " b3=" + ids(kf->GetBestCovisibilityKeyFrames(3)) + " b10=" + ids(kf->GetBestCovisibilityKeyFrames(10));
        for (int w : wq) s += " w" + to_string(w) + "=" + ids(kf->GetCovisiblesByWeight(w));
        s += " loop=" + ids(sortedKF(kf->GetLoopEdges()));
        int nmp = kf->GetNumberMPs();
        s += " nmp=" + to_string(nmp) + " tr0=" + to_string(kf->TrackedMapPoints(0)) + " tr2=" + to_string(kf->TrackedMapPoints(2))
           + " tr3=" + to_string(kf->TrackedMapPoints(3));
        set<MapPoint*> smp = kf->GetMapPoints();
        vector<long> mpid; for (MapPoint* p : smp) mpid.push_back((long)p->mnId);
        sort(mpid.begin(), mpid.end());
        uint64_t h = fnvStart(); for (long x : mpid) fnvI(h, x);
        char hb[24]; snprintf(hb, sizeof hb, "%016llx", (unsigned long long)h);
        s += " mps=" + to_string(mpid.size()) + ":" + hb;
        if (nmp > 0) s += " med=" + hexf(kf->ComputeSceneMedianDepth(1)) + "," + hexf(kf->ComputeSceneMedianDepth(2)) + "," + hexf(kf->ComputeSceneMedianDepth(4));
        fprintf(out, "%s\n", s.c_str());
    }
    for (MapPoint* mp : mps) {
        map<KeyFrame*, tuple<int,int>> obs = mp->GetObservations();
        vector<pair<long,int>> o;
        for (auto& e : obs) o.push_back(make_pair((long)e.first->mnId, get<0>(e.second)));
        sort(o.begin(), o.end());
        string s = "M " + to_string(mp->mnId) + " bad=" + to_string((int)mp->isBad()) + " nobs=" + to_string(mp->Observations()) + " obs=[";
        for (size_t i = 0; i < o.size(); i++) { if (i) s += ","; s += to_string(o[i].first) + ":" + to_string(o[i].second); }
        fprintf(out, "%s]\n", s.c_str());
    }
    for (int m = 0; m < 2; m++)
        fprintf(out, "MAP %d nkf=%lu nmp=%lu lower=%u max=%lu init=%lu\n", m, maps[m]->KeyFramesInMap(), maps[m]->MapPointsInMap(),
                maps[m]->GetLowerKFID(), maps[m]->GetMaxKFid(), maps[m]->GetInitKFid());
}

static void dumpGeometry(const vector<vector<MapPoint*>>& projMPs) {
    fprintf(out, "PHASE geometry\n");
    for (size_t k = 0; k < kfs.size(); k++) {
        KeyFrame* kf = kfs[k];
        // features and BoW (inputs: shows whether Frame / extractor / vocabulary agree)
        uint64_t hk = fnvStart(), hu = fnvStart(), hd = fnvStart(), hb = fnvStart(), hf = fnvStart();
        for (const cv::KeyPoint& p : kf->mvKeys) { fnvF(hk, p.pt.x); fnvF(hk, p.pt.y); fnvF(hk, p.angle); fnvI(hk, p.octave); }
        for (const cv::KeyPoint& p : kf->mvKeysUn) { fnvF(hu, p.pt.x); fnvF(hu, p.pt.y); fnvI(hu, p.octave); }
        for (int r = 0; r < kf->mDescriptors.rows; r++) fnv(hd, kf->mDescriptors.ptr<uint8_t>(r), 32);
        for (auto& e : kf->mBowVec) { fnvI(hb, e.first); fnvD(hb, e.second); }
        for (auto& e : kf->mFeatVec) { fnvI(hf, e.first); for (unsigned x : e.second) fnvI(hf, x); }
        fprintf(out, "F %lu frame=%lu N=%d keys=%016llx keysUn=%016llx desc=%016llx bow=%zu:%016llx feat=%zu:%016llx\n", kf->mnId, kf->mnFrameId, kf->N,
                (unsigned long long)hk, (unsigned long long)hu, (unsigned long long)hd, kf->mBowVec.size(), (unsigned long long)hb,
                kf->mFeatVec.size(), (unsigned long long)hf);
        fprintf(out, "B %lu minX=%d minY=%d maxX=%d maxY=%d gw=%s gh=%s fx=%s fy=%s cx=%s cy=%s ifx=%s ify=%s ts=%s\n", kf->mnId, kf->mnMinX, kf->mnMinY,
                kf->mnMaxX, kf->mnMaxY, hexf(kf->mfGridElementWidthInv).c_str(), hexf(kf->mfGridElementHeightInv).c_str(), hexf(kf->fx).c_str(),
                hexf(kf->fy).c_str(), hexf(kf->cx).c_str(), hexf(kf->cy).c_str(), hexf(kf->invfx).c_str(), hexf(kf->invfy).c_str(), hexd(kf->mTimeStamp).c_str());
        Sophus::SE3f Tcw = kf->GetPose(), Twc = kf->GetPoseInverse(), Twb = kf->GetImuPose();
        fprintf(out, "P %lu Rcw=%s tcw=%s Rwc=%s twc=%s O=%s Owb=%s Rwb=%s twb=%s R=%s t=%s\n", kf->mnId, m3(Tcw.rotationMatrix()).c_str(),
                v3(Tcw.translation()).c_str(), m3(Twc.rotationMatrix()).c_str(), v3(Twc.translation()).c_str(), v3(kf->GetCameraCenter()).c_str(),
                v3(kf->GetImuPosition()).c_str(), m3(kf->GetImuRotation()).c_str(), v3(Twb.translation()).c_str(), m3(kf->GetRotation()).c_str(),
                v3(kf->GetTranslation()).c_str());
        // GetFeaturesInArea
        vector<float> q;
        int N = kf->N;
        for (int j : {0, N / 3, (2 * N) / 3, N - 1}) for (float r : {10.0f, 31.5f}) { q.push_back(kf->mvKeysUn[j].pt.x); q.push_back(kf->mvKeysUn[j].pt.y); q.push_back(r); }
        const float fixedQ[][3] = {{320, 240, 40}, {0, 0, 15}, {639.9f, 479.9f, 8}, {-20, -20, 25}, {700, 240, 30}, {320, 240, 0.5f},
                                   {100.25f, 50.75f, 100}, {-200, 240, 30}, {320, 900, 30}, {320, -300, 30}, {1000, 240, 400}};
        for (auto& f : fixedQ) { q.push_back(f[0]); q.push_back(f[1]); q.push_back(f[2]); }
        for (size_t i = 0; i < q.size(); i += 3) {
            vector<size_t> v = kf->GetFeaturesInArea(q[i], q[i + 1], q[i + 2]);
            string s = "A " + to_string(kf->mnId) + " " + to_string(i / 3) + " [";
            for (size_t j = 0; j < v.size(); j++) { if (j) s += ","; s += to_string(v[j]); }
            fprintf(out, "%s]\n", s.c_str());
        }
        // IsInImage
        const float x0 = (float)kf->mnMinX, y0 = (float)kf->mnMinY, x1 = (float)kf->mnMaxX, y1 = (float)kf->mnMaxY;
        const float pts[][2] = {{0, 0}, {x0, y0}, {x0 - 1e-3f, y0}, {x0, y0 - 1e-3f}, {x1 - 1e-3f, y1 - 1e-3f}, {x1, 10}, {10, y1},
                                {319.5f, 239.5f}, {-1000, 10}, {10, 1e6f}, {x1 - 0.5f, y0 + 0.25f}};
        string s = "I " + to_string(kf->mnId);
        for (auto& p : pts) s += (kf->IsInImage(p[0], p[1]) ? " 1" : " 0");
        Eigen::Vector3f x3D(7, 7, 7);
        bool us = kf->UnprojectStereo(0, x3D);
        fprintf(out, "%s us=%d %s\n", s.c_str(), (int)us, v3(x3D).c_str());
        // ProjectPointDistort / ProjectPointUnDistort
        for (MapPoint* mp : projMPs[k]) {
            cv::Point2f kp(-7.f, -7.f); float u = -7.f, v = -7.f;
            bool r1 = kf->ProjectPointDistort(mp, kp, u, v);
            string s1 = "D " + to_string(kf->mnId) + " " + to_string(mp->mnId) + " " + to_string((int)r1) + " " + hexf(u) + "," + hexf(v) + "," + hexf(kp.x) + "," + hexf(kp.y);
            kp = cv::Point2f(-7.f, -7.f); u = -7.f; v = -7.f;
            bool r2 = kf->ProjectPointUnDistort(mp, kp, u, v);
            fprintf(out, "%s U %d %s,%s,%s,%s\n", s1.c_str(), (int)r2, hexf(u).c_str(), hexf(v).c_str(), hexf(kp.x).c_str(), hexf(kp.y).c_str());
        }
    }
}

static void dumpRelocMarks(const string& tag) {
    string s = "RS " + tag;
    for (KeyFrame* kf : kfs) s += " " + to_string(kf->mnId) + ":" + to_string(kf->mnRelocQuery) + ":" + to_string(kf->mnRelocWords) + ":" + hexf(kf->mRelocScore);
    fprintf(out, "%s\n", s.c_str());
}
static void dumpPRMarks(const string& tag) {
    string s = "PS " + tag;
    for (KeyFrame* kf : kfs) s += " " + to_string(kf->mnId) + ":" + to_string(kf->mnPlaceRecognitionQuery) + ":" + to_string(kf->mnPlaceRecognitionWords) + ":" + hexf(kf->mPlaceRecognitionScore);
    fprintf(out, "%s\n", s.c_str());
}

int main(int argc, char** argv) {
    if (argc != 6) { fprintf(stderr, "usage: oracle <ORBvoc.bin> <workdir> <scenario.bin> <ordered|reversed|heap> <out.txt>\n"); return 1; }
    string vocPath = argv[1], dir = argv[2]; gMode = argv[4];
    Reader R; if (!R.load(argv[3])) { fprintf(stderr, "oracle: cannot read scenario\n"); return 2; }
    out = fopen(argv[5], "w"); if (!out) return 2;

    if (R.i() != 0x4B46434B) { fprintf(stderr, "oracle: bad scenario magic\n"); return 2; }
    float fx = R.f(), fy = R.f(), cx = R.f(), cy = R.f();
    int nDist = R.i(); cv::Mat distCoef(nDist, 1, CV_32F); for (int i = 0; i < nDist; i++) distCoef.at<float>(i) = R.f();
    float bq[4]; for (int i = 0; i < 4; i++) bq[i] = R.f();
    float bt[3]; for (int i = 0; i < 3; i++) bt[i] = R.f();
    float ng = R.f(), na = R.f(), ngw = R.f(), naw = R.f();
    int nFeatures = R.i(); float scale = R.f(); int nLevels = R.i(), iniTh = R.i(), minTh = R.i();
    int nKF = R.i(); vector<KFSpec> kspec(nKF);
    for (auto& k : kspec) { k.map = R.i(); k.ts = R.d(); for (int i = 0; i < 4; i++) k.q[i] = R.f(); for (int i = 0; i < 3; i++) k.t[i] = R.f(); k.frameBow = R.i(); }
    int nQ = R.i(); vector<double> qts(nQ); for (auto& t : qts) t = R.d();
    int nMP = R.i(); vector<MPSpec> mspec(nMP);
    for (auto& m : mspec) { for (int i = 0; i < 3; i++) m.p[i] = R.f(); int no = R.i(); for (int j = 0; j < no; j++) { int a = R.i(); int b = R.i(); m.obs.push_back(make_pair(a, b)); } }
    int loopKF = R.i(), loopTarget = R.i(), notEraseKF = R.i();
    int nBad = R.i(); vector<int> badKFs(nBad); for (auto& b : badKFs) b = R.i();
    int addKF = R.i(), addTarget = R.i(), addW = R.i();
    int nBest = R.i();
    int nProj = R.i();

    ORBVocabulary voc;
    if (!voc.loadFromBinaryFile(vocPath)) { fprintf(stderr, "oracle: vocabulary load failed\n"); return 3; }
    ORBextractor extractor(nFeatures, scale, nLevels, iniTh, minTh);
    GeometricCamera* cam = new Pinhole(vector<float>{fx, fy, cx, cy});
    Sophus::SE3f Tbc(Eigen::Quaternionf(bq[0], bq[1], bq[2], bq[3]), Eigen::Vector3f(bt[0], bt[1], bt[2]));
    IMU::Calib calib(Tbc, ng, na, ngw, naw);

    Arena aKF, aMP, aMap;
    aKF.init(sizeof(KeyFrame), nKF + nQ); aMP.init(sizeof(MapPoint), nMP); aMap.init(sizeof(Map), 2);
    for (int m = 0; m < 2; m++) maps[m] = ::new (aMap.slot(m)) Map();
    KeyFrameDatabase* db = new KeyFrameDatabase(voc);

    // first observing keyframe of each map point (observations are sorted by keyframe index)
    mps.assign(nMP, nullptr);
    int nCreatedMP = 0;   // arena slot = creation index (= MapPoint::mnId order)
    for (int k = 0; k < nKF; k++) {
        cv::Mat im = loadRaw(dir + "/img_" + to_string(k) + ".raw");
        Frame F(im, kspec[k].ts, &extractor, &voc, cam, distCoef, 0.0f, 0.0f, nullptr, calib);
        F.SetPose(Sophus::SE3f(Eigen::Quaternionf(kspec[k].q[0], kspec[k].q[1], kspec[k].q[2], kspec[k].q[3]),
                               Eigen::Vector3f(kspec[k].t[0], kspec[k].t[1], kspec[k].t[2])));
        if (kspec[k].frameBow) F.ComputeBoW();
        Map* pMap = maps[kspec[k].map];
        KeyFrame* kf = ::new (aKF.slot(k)) KeyFrame(F, pMap, db);
        kfs.push_back(kf);
        pMap->AddKeyFrame(kf);
        kf->ComputeBoW();
        for (int m = 0; m < nMP; m++) {
            for (auto& o : mspec[m].obs) {
                if (o.first != k) continue;
                if (o.second >= kf->N) { fprintf(stderr, "oracle: keypoint index %d >= N %d of KF %d\n", o.second, kf->N, k); return 6; }
                if (!mps[m]) {
                    Eigen::Vector3f pos(mspec[m].p[0], mspec[m].p[1], mspec[m].p[2]);
                    mps[m] = ::new (aMP.slot(nCreatedMP)) MapPoint(pos, kf, pMap);
                    nCreatedMP++;
                    pMap->AddMapPoint(mps[m]);
                }
                mps[m]->AddObservation(kf, o.second);
                kf->AddMapPoint(mps[m], o.second);
            }
        }
        kf->UpdateConnections();
        db->add(kf);
    }
    // map points to project, per keyframe: its first nProj map points and every 37th point
    vector<vector<MapPoint*>> projMPs(nKF);
    for (int k = 0; k < nKF; k++) {
        vector<MapPoint*> vp = kfs[k]->GetMapPointMatches();
        for (MapPoint* p : vp) if (p && (int)projMPs[k].size() < nProj) projMPs[k].push_back(p);
        for (int m = k; m < nMP; m += 37) if (mps[m]) projMPs[k].push_back(mps[m]);
    }
    dumpGeometry(projMPs);
    dumpCovis("built");

    for (KeyFrame* kf : kfs) kf->UpdateConnections();
    dumpCovis("updated");

    // AddConnection: new weight, same weight (no-op), then restore by UpdateConnections
    kfs[addKF]->AddConnection(kfs[addTarget], addW);
    kfs[addKF]->AddConnection(kfs[addTarget], addW);
    dumpCovis("addconnection");
    kfs[addKF]->UpdateConnections();

    // loop edge: SetBadFlag only marks it to be erased; SetErase keeps it (loop edges not empty)
    kfs[loopKF]->AddLoopEdge(kfs[loopTarget]);
    kfs[loopKF]->SetBadFlag();
    kfs[loopKF]->SetErase();
    // SetNotErase + SetBadFlag = to be erased; SetErase then erases it
    kfs[notEraseKF]->SetNotErase();
    kfs[notEraseKF]->SetBadFlag();
    dumpCovis("noterase");
    kfs[notEraseKF]->SetErase();
    dumpCovis("seterase");
    for (int b : badKFs) {
        kfs[b]->SetBadFlag();
        dumpCovis(("bad" + to_string(b)).c_str());
    }
    for (KeyFrame* kf : kfs) if (!kf->isBad()) kf->UpdateConnections();
    dumpCovis("reupdated");

    // KeyFrameDatabase
    fprintf(out, "PHASE kfdb\n");
    vector<Frame*> qf;
    for (int i = 0; i < nQ; i++) {
        cv::Mat im = loadRaw(dir + "/q_" + to_string(i) + ".raw");
        Frame* F = new Frame(im, qts[i], &extractor, &voc, cam, distCoef, 0.0f, 0.0f, nullptr, calib);
        F->ComputeBoW();
        qf.push_back(F);
    }
    // keyframes of the query frames (map i % 2; not in a map's keyframe set, not in the database)
    vector<KeyFrame*> qkfs;
    for (int i = 0; i < nQ; i++) {
        qkfs.push_back(::new (aKF.slot(nKF + i)) KeyFrame(*qf[i], maps[i % 2], db));
        qkfs.back()->ComputeBoW();
    }
    auto reloc = [&](const string& tag) {
        for (int i = 0; i < nQ; i++) {
            for (int m = 0; m < 2; m++) {
                vector<KeyFrame*> c = db->DetectRelocalizationCandidates(qf[i], maps[m]);
                fprintf(out, "R %s q=%d frame=%lu map=%d %s\n", tag.c_str(), i, qf[i]->mnId, m, ids(c).c_str());
                dumpRelocMarks(tag + " q=" + to_string(i) + " map=" + to_string(m));
            }
        }
    };
    // As LoopClosing::NewDetectCommonRegions: the query keyframe is not in the database during the
    // query (erase, query, add again), then the keyframes of the query frames (never added).
    auto nbest = [&](const string& tag) {
        for (KeyFrame* kf : kfs) {
            if (kf->isBad()) continue;
            vector<KeyFrame*> vl, vm;
            db->erase(kf);
            db->DetectNBestCandidates(kf, vl, vm, nBest);
            db->add(kf);
            fprintf(out, "N %s %lu loop=%s merge=%s\n", tag.c_str(), kf->mnId, ids(vl).c_str(), ids(vm).c_str());
            dumpPRMarks(tag + " " + to_string(kf->mnId));
        }
        for (KeyFrame* kf : qkfs) {
            vector<KeyFrame*> vl, vm;
            db->DetectNBestCandidates(kf, vl, vm, nBest);
            fprintf(out, "N %s q%lu loop=%s merge=%s\n", tag.c_str(), kf->mnId, ids(vl).c_str(), ids(vm).c_str());
            dumpPRMarks(tag + " q" + to_string(kf->mnId));
        }
    };
    reloc("full");
    nbest("full");
    maps[1]->SetBad();
    nbest("map1bad");
    db->clearMap(maps[1]);
    reloc("clearmap1");
    nbest("clearmap1");
    db->erase(kfs[1]);
    db->erase(kfs[2]);
    reloc("erase12");
    db->clear();
    reloc("clear");
    nbest("clear");
    fprintf(out, "END\n");
    fclose(out);
    return 0;
}
