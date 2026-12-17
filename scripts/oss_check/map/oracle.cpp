// scripts/oss_check/map/oracle.cpp  (phonevio, OrbSlamSwift verification, unit "map")
//
// C++ oracle of the "map" check: runs an operation script (spec.txt, written by map_check, see
// main.swift) on the ORIGINAL ORB-SLAM3 classes MapPoint, Map, Atlas (with real Frame / KeyFrame /
// KeyFrameDatabase / Pinhole / ORBextractor objects) of the C++ ORB-SLAM3 Mac library
// ~/.orbslam3-upstream/build/macos/liborbslam3.a, and writes the state dumps to a text file:
//
//   map_oracle <spec.txt> <out.txt>
//
// The Swift check runs the same script on OrbSlamSwift and compares the two dumps line by line.
// Float / double values are written as their bit patterns (f%08x / d%016llx), so equal lines mean
// bit-identical values.
//
// Observation order. std::map<KeyFrame*, ...> / std::set<MapPoint*> are ordered by address in the
// C++ and by mnId in the port (PORTING.md section 4). To make the two orders equal, KeyFrames and
// MapPoints are constructed with placement new in one contiguous buffer each, in id order, so
// address order == id order; the oracle checks that and prints "ADDRESS ORDER == ID ORDER".
// Maps are allocated by Atlas::CreateNewMap itself (new Map); their order only matters for
// GetAllMaps, which sorts by id.
//
// phonevio, GPLv3 (it links ORB-SLAM3). ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos,
// Richard Elvira, Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of
// Zaragoza. Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós.

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <string>
#include <vector>
#include <fstream>
#include <sstream>
#include <iostream>
#include <new>

#include "Atlas.h"
#include "Map.h"
#include "MapPoint.h"
#include "KeyFrame.h"
#include "Frame.h"
#include "KeyFrameDatabase.h"
#include "ORBextractor.h"
#include "ORBVocabulary.h"
#include "CameraModels/Pinhole.h"

using namespace ORB_SLAM3;

static FILE* gOut = nullptr;

static uint32_t fbits(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }
static float bitsf(uint32_t u) { float f; memcpy(&f, &u, 4); return f; }
static double bitsd(uint64_t u) { double d; memcpy(&d, &u, 8); return d; }
static std::string F(float f) { char b[16]; snprintf(b, sizeof b, "f%08x", fbits(f)); return b; }

static float pf(const std::string& s) { return bitsf((uint32_t)strtoul(s.c_str(), nullptr, 16)); }
static double pd(const std::string& s) { return bitsd((uint64_t)strtoull(s.c_str(), nullptr, 16)); }
static long pi(const std::string& s) { return strtol(s.c_str(), nullptr, 10); }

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

static uint64_t fnv(uint64_t h, const void* p, size_t n) {
    const unsigned char* c = (const unsigned char*)p;
    for (size_t i = 0; i < n; i++) { h ^= c[i]; h *= 1099511628211ULL; }
    return h;
}

// ---- object tables (indices as in the spec) ----
static const int MAXKF = 512, MAXMP = 8192;
static KeyFrame* kfBuf = nullptr;
static MapPoint* mpBuf = nullptr;
static std::vector<KeyFrame*> kfs;
static std::vector<MapPoint*> mps;
static std::vector<Frame*> frames;
static std::vector<Img> imgs;
static std::vector<Map*> maps;
static Atlas* atlas = nullptr;
static ORBVocabulary* voc = nullptr;
static KeyFrameDatabase* kfdb = nullptr;
static GeometricCamera* cam = nullptr;
static ORBextractor* extractor = nullptr;
static cv::Mat distCoef;

static int mapIndex(Map* m) {
    if (!m) return -1;
    for (size_t i = 0; i < maps.size(); i++) if (maps[i] == m) return (int)i;
    return -2;
}
static long mapId(Map* m) { return m ? (long)m->GetId() : -1; }

static void registerCurrent() {
    Map* m = atlas->GetCurrentMap();
    if (mapIndex(m) == -2) maps.push_back(m);
}

static std::string desc(const cv::Mat& d) {
    if (d.empty()) return "none";
    std::string s; char b[3];
    for (int i = 0; i < d.cols; i++) { snprintf(b, sizeof b, "%02x", d.at<unsigned char>(0, i)); s += b; }
    return s;
}

// MapPoint::EraseObservation sets mpRefKF = mObservations.begin()->first also when the map has just
// become empty (undefined behaviour: libc++ reads past the tree's end node, i.e. bytes of the next
// MapPoint member). The point is bad then (nObs <= 2) and never uses mpRefKF again. OrbSlamSwift
// sets nil there (MapPoint.swift). A pointer that is not one of the oracle's KeyFrames is printed
// as -1, like NULL.
static long refId(KeyFrame* ref) {
    if (!ref) return -1;
    uintptr_t a = (uintptr_t)ref, b = (uintptr_t)kfBuf, e = (uintptr_t)(kfBuf + kfs.size());
    if (a < b || a >= e || (a - b) % sizeof(KeyFrame) != 0) return -1;
    return (long)ref->mnId;
}

static void dumpMP(int m) {
    MapPoint* p = mps[m];
    Eigen::Vector3f pos = p->GetWorldPos(), nrm = p->GetNormal();
    KeyFrame* ref = p->GetReferenceKeyFrame();
    MapPoint* rep = p->GetReplaced();
    std::ostringstream o;
    o << "MP " << m << " id=" << p->mnId << " bad=" << (p->isBad() ? 1 : 0) << " nobs=" << p->Observations()
      << " ref=" << refId(ref) << " firstKF=" << p->mnFirstKFid << " firstFrame=" << p->mnFirstFrame
      << " origin=" << p->mnOriginMapId << " repl=" << (rep ? (long)rep->mnId : -1L) << " found=" << p->GetFound()
      << " ratio=" << F(p->GetFoundRatio())
      << " pos=" << F(pos.x()) << "," << F(pos.y()) << "," << F(pos.z())
      << " normal=" << F(nrm.x()) << "," << F(nrm.y()) << "," << F(nrm.z())
      << " inv=" << F(p->GetMinDistanceInvariance()) << "," << F(p->GetMaxDistanceInvariance())
      << " desc=" << desc(p->GetDescriptor()) << " map=" << mapId(p->GetMap()) << " obs=[";
    std::map<KeyFrame*, std::tuple<int,int>> obs = p->GetObservations();
    bool first = true;
    for (auto& e : obs) {
        if (!first) o << " ";
        first = false;
        o << e.first->mnId << ":" << std::get<0>(e.second) << ":" << std::get<1>(e.second);
    }
    o << "]";
    fprintf(gOut, "%s\n", o.str().c_str());
}

static void dumpKF(int k) {
    KeyFrame* kf = kfs[k];
    Sophus::SE3f T = kf->GetPose();
    Eigen::Quaternionf q = T.unit_quaternion();
    Eigen::Vector3f t = T.translation(), c = kf->GetCameraCenter(), v = kf->GetVelocity();
    Eigen::Matrix3f R = kf->GetRotation();
    std::ostringstream o;
    o << "KF " << k << " id=" << kf->mnId << " bad=" << (kf->isBad() ? 1 : 0) << " frame=" << kf->mnFrameId
      << " q=" << F(q.x()) << "," << F(q.y()) << "," << F(q.z()) << "," << F(q.w())
      << " t=" << F(t.x()) << "," << F(t.y()) << "," << F(t.z())
      << " Ow=" << F(c.x()) << "," << F(c.y()) << "," << F(c.z()) << " R=";
    for (int r = 0; r < 3; r++) for (int cc = 0; cc < 3; cc++) o << F(R(r, cc)) << (r == 2 && cc == 2 ? "" : ",");
    o << " vel=" << F(v.x()) << "," << F(v.y()) << "," << F(v.z()) << " hasvel=" << (kf->isVelocitySet() ? 1 : 0)
      << " map=" << mapId(kf->GetMap()) << " mps=[";
    std::vector<MapPoint*> v2 = kf->GetMapPointMatches();
    bool first = true;
    for (size_t i = 0; i < v2.size(); i++) {
        if (!v2[i]) continue;
        if (!first) o << " ";
        first = false;
        o << i << ":" << v2[i]->mnId;
    }
    o << "]";
    fprintf(gOut, "%s\n", o.str().c_str());
}

static void dumpKFFeat(int k) {
    KeyFrame* kf = kfs[k];
    uint64_t h = 1469598103934665603ULL;
    for (int i = 0; i < kf->N; i++) {
        const cv::KeyPoint& kp = kf->mvKeysUn[i];
        uint32_t a[4] = { fbits(kp.pt.x), fbits(kp.pt.y), fbits(kp.angle), (uint32_t)kp.octave };
        h = fnv(h, a, sizeof a);
        h = fnv(h, kf->mDescriptors.ptr<unsigned char>(i), 32);
    }
    std::ostringstream o;
    o << "KFFEAT " << k << " id=" << kf->mnId << " N=" << kf->N << " levels=" << kf->mnScaleLevels
      << " logsf=" << F(kf->mfLogScaleFactor) << " hash=" << std::hex << h;
    fprintf(gOut, "%s\n", o.str().c_str());
}

static void dumpMap(int mi) {
    Map* m = maps[mi];
    KeyFrame* o0 = m->GetOriginKF();
    std::ostringstream o;
    o << "MAP " << mi << " id=" << m->GetId() << " kfs=" << m->KeyFramesInMap() << " mps=" << m->MapPointsInMap()
      << " init=" << m->GetInitKFid() << " max=" << m->GetMaxKFid() << " lower=" << m->GetLowerKFID()
      << " origin=" << (o0 ? (long)o0->mnId : -1L) << " change=" << m->GetMapChangeIndex()
      << " big=" << m->GetLastBigChangeIdx() << " inuse=" << (m->IsInUse() ? 1 : 0) << " bad=" << (m->IsBad() ? 1 : 0)
      << " imu=" << (m->isImuInitialized() ? 1 : 0) << " allkf=[";
    std::vector<KeyFrame*> vk = m->GetAllKeyFrames();
    for (size_t i = 0; i < vk.size(); i++) o << (i ? " " : "") << vk[i]->mnId;
    o << "] allmp=[";
    std::vector<MapPoint*> vm = m->GetAllMapPoints();
    for (size_t i = 0; i < vm.size(); i++) o << (i ? " " : "") << vm[i]->mnId;
    o << "]";
    fprintf(gOut, "%s\n", o.str().c_str());
}

static void dumpAtlas() {
    std::ostringstream o;
    Map* cur = atlas->GetCurrentMap();   // the script never calls this while the current map is bad
    if (mapIndex(cur) == -2) maps.push_back(cur);
    o << "ATLAS count=" << atlas->CountMaps() << " cur=" << mapIndex(cur) << ":" << cur->GetId()
      << " lastinit=" << atlas->GetLastInitKFid() << " livedkf=" << atlas->GetNumLivedKF()
      << " livedmp=" << atlas->GetNumLivedMP() << " curkfs=" << atlas->KeyFramesInMap()
      << " curmps=" << atlas->MapPointsInMap() << " maps=[";
    std::vector<Map*> vm = atlas->GetAllMaps();
    for (size_t i = 0; i < vm.size(); i++)
        o << (i ? " " : "") << mapIndex(vm[i]) << ":" << vm[i]->GetId() << ":" << vm[i]->KeyFramesInMap() << ":"
          << vm[i]->MapPointsInMap() << ":" << (vm[i]->IsInUse() ? 1 : 0) << ":" << (vm[i]->IsBad() ? 1 : 0);
    o << "] cams=[";
    std::vector<GeometricCamera*> vc = atlas->GetAllCameras();
    for (size_t i = 0; i < vc.size(); i++) o << (i ? " " : "") << vc[i]->GetId();
    o << "] curkflist=[";
    std::vector<KeyFrame*> vk = atlas->GetAllKeyFrames();
    for (size_t i = 0; i < vk.size(); i++) o << (i ? " " : "") << vk[i]->mnId;
    o << "] curmplist=[";
    std::vector<MapPoint*> vp = atlas->GetAllMapPoints();
    for (size_t i = 0; i < vp.size(); i++) o << (i ? " " : "") << vp[i]->mnId;
    o << "]";
    fprintf(gOut, "%s\n", o.str().c_str());
}

static Sophus::SE3f readSE3(const std::vector<std::string>& t, size_t i) {
    Eigen::Quaternionf q(pf(t[i]), pf(t[i + 1]), pf(t[i + 2]), pf(t[i + 3]));   // w, x, y, z
    Eigen::Vector3f tr(pf(t[i + 4]), pf(t[i + 5]), pf(t[i + 6]));
    return Sophus::SE3f(q, tr);
}

int main(int argc, char** argv) {
    if (argc != 3) { fprintf(stderr, "usage: map_oracle <spec.txt> <out.txt>\n"); return 1; }
    std::ifstream in(argv[1]);
    std::string specDir = argv[1];
    specDir = specDir.find('/') == std::string::npos ? std::string(".") : specDir.substr(0, specDir.rfind('/'));
    if (!in) { fprintf(stderr, "cannot open %s\n", argv[1]); return 1; }
    gOut = fopen(argv[2], "w");
    if (!gOut) { fprintf(stderr, "cannot write %s\n", argv[2]); return 1; }
    // Silence ORB-SLAM3's console messages on stdout (CreateNewMap, AddKeyFrame); they go to stderr.
    std::cout.rdbuf(std::cerr.rdbuf());

    if (posix_memalign((void**)&kfBuf, 64, sizeof(KeyFrame) * MAXKF) != 0) return 3;
    if (posix_memalign((void**)&mpBuf, 64, sizeof(MapPoint) * MAXMP) != 0) return 3;

    voc = new ORBVocabulary();          // empty: Frame / KeyFrame only store the pointer
    kfdb = new KeyFrameDatabase(*voc);  // empty inverted file; KeyFrame::SetBadFlag calls erase
    atlas = new Atlas(0);
    registerCurrent();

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
        if (op == "CAM") {
            std::vector<float> p = { pf(t[1]), pf(t[2]), pf(t[3]), pf(t[4]) };
            cam = new Pinhole(p);
            distCoef = cv::Mat::zeros(4, 1, CV_32F);
            Frame::mbInitialComputations = true;
            fprintf(gOut, "CAM id=%u\n", cam->GetId());
        } else if (op == "EXT") {
            extractor = new ORBextractor((int)pi(t[1]), pf(t[2]), (int)pi(t[3]), (int)pi(t[4]), (int)pi(t[5]));
        } else if (op == "FRAME") {
            // the raw images img_<i>.raw (int32 width, int32 height, pixels) lie next to the script
            while ((long)imgs.size() <= pi(t[1])) imgs.push_back(readRaw(specDir + "/img_" + std::to_string(imgs.size()) + ".raw"));
            Img& im = imgs[pi(t[1])];
            cv::Mat m(im.h, im.w, CV_8UC1, im.px.data());
            double ts = pd(t[2]);
            float bf = pf(t[3]), th = pf(t[4]);
            Frame* f = new Frame(m, ts, extractor, voc, cam, distCoef, bf, th);
            frames.push_back(f);
            fprintf(gOut, "FRAME %zu id=%lu N=%d\n", frames.size() - 1, f->mnId, f->N);
        } else if (op == "FPOSE") {
            frames[pi(t[1])]->SetPose(readSE3(t, 2));
        } else if (op == "KF") {
            Frame* f = frames[pi(t[1])];
            Map* m = atlas->GetCurrentMap();
            if ((int)kfs.size() >= MAXKF) { fprintf(stderr, "too many KFs\n"); return 3; }
            KeyFrame* kf = new (&kfBuf[kfs.size()]) KeyFrame(*f, m, kfdb);
            kfs.push_back(kf);
            atlas->AddKeyFrame(kf);
        } else if (op == "KFPOSE") {
            kfs[pi(t[1])]->SetPose(readSE3(t, 2));
        } else if (op == "KFVEL") {
            kfs[pi(t[1])]->SetVelocity(Eigen::Vector3f(pf(t[2]), pf(t[3]), pf(t[4])));
        } else if (op == "MP") {
            KeyFrame* ref = kfs[pi(t[1])];
            Eigen::Vector3f pos(pf(t[2]), pf(t[3]), pf(t[4]));
            if ((int)mps.size() >= MAXMP) { fprintf(stderr, "too many MPs\n"); return 3; }
            MapPoint* p = new (&mpBuf[mps.size()]) MapPoint(pos, ref, atlas->GetCurrentMap());
            mps.push_back(p);
            atlas->AddMapPoint(p);
        } else if (op == "MPF") {
            Frame* f = frames[pi(t[1])];
            int idx = (int)pi(t[2]);
            Eigen::Vector3f pos(pf(t[3]), pf(t[4]), pf(t[5]));
            if ((int)mps.size() >= MAXMP) { fprintf(stderr, "too many MPs\n"); return 3; }
            MapPoint* p = new (&mpBuf[mps.size()]) MapPoint(pos, atlas->GetCurrentMap(), f, idx);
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
        } else if (op == "VIS") {
            mps[pi(t[1])]->IncreaseVisible((int)pi(t[2]));
        } else if (op == "FOUND") {
            mps[pi(t[1])]->IncreaseFound((int)pi(t[2]));
        } else if (op == "REPL") {
            mps[pi(t[1])]->Replace(mps[pi(t[2])]);
        } else if (op == "ERASEOBS") {
            MapPoint* p = mps[pi(t[1])];
            KeyFrame* kf = kfs[pi(t[2])];
            kf->EraseMapPointMatch(p);
            p->EraseObservation(kf);
        } else if (op == "MPBAD") {
            mps[pi(t[1])]->SetBadFlag();
        } else if (op == "KFBAD") {
            kfs[pi(t[1])]->SetBadFlag();
        } else if (op == "PS") {
            MapPoint* p = mps[pi(t[1])];
            float d = pf(t[3]);
            fprintf(gOut, "PS %ld %ld %s -> %d\n", pi(t[1]), pi(t[2]), F(d).c_str(), p->PredictScale(d, kfs[pi(t[2])]));
        } else if (op == "PSF") {
            MapPoint* p = mps[pi(t[1])];
            float d = pf(t[3]);
            fprintf(gOut, "PSF %ld %ld %s -> %d\n", pi(t[1]), pi(t[2]), F(d).c_str(), p->PredictScale(d, frames[pi(t[2])]));
        } else if (op == "IDX") {
            MapPoint* p = mps[pi(t[1])];
            KeyFrame* kf = kfs[pi(t[2])];
            std::tuple<int,int> ix = p->GetIndexInKeyFrame(kf);
            fprintf(gOut, "IDX %ld %ld -> %d %d in=%d\n", pi(t[1]), pi(t[2]), std::get<0>(ix), std::get<1>(ix), p->IsInKeyFrame(kf) ? 1 : 0);
        } else if (op == "DMP") {
            dumpMP((int)pi(t[1]));
        } else if (op == "DKF") {
            dumpKF((int)pi(t[1]));
        } else if (op == "DKFFEAT") {
            dumpKFFeat((int)pi(t[1]));
        } else if (op == "DMAP") {
            dumpMap((int)pi(t[1]));
        } else if (op == "DATLAS") {
            dumpAtlas();
        } else if (op == "APPLY") {
            Map* m = maps[pi(t[1])];
            Sophus::SE3f T = readSE3(t, 2);
            m->ApplyScaledRotation(T, pf(t[9]), pi(t[10]) != 0);
        } else if (op == "NEWMAP") {
            atlas->CreateNewMap();
            registerCurrent();
        } else if (op == "CHANGEMAP") {
            atlas->ChangeMap(maps[pi(t[1])]);
        } else if (op == "SETMAPBAD") {
            atlas->SetMapBad(maps[pi(t[1])]);
        } else if (op == "REMOVEBAD") {
            atlas->RemoveBadMaps();
        } else if (op == "CHANGEID") {
            maps[pi(t[1])]->ChangeId(pi(t[2]));
        } else if (op == "SETINIT") {
            maps[pi(t[1])]->SetInitKFid(pi(t[2]));
        } else if (op == "INFORMBIG") {
            atlas->InformNewBigChange();
        } else if (op == "INCCHANGE") {
            maps[pi(t[1])]->IncreaseChangeIndex();
        } else if (op == "SETIMU") {
            atlas->SetImuInitialized();
        } else if (op == "CLEARMAP") {
            atlas->clearMap();
        } else if (op == "CLEARATLAS") {
            atlas->clearAtlas();
        } else if (op == "GETCUR") {
            registerCurrent();
            fprintf(gOut, "GETCUR %d id=%lu\n", mapIndex(atlas->GetCurrentMap()), atlas->GetCurrentMap()->GetId());
        } else if (op == "ADDCAM") {
            std::vector<float> p = { pf(t[1]), pf(t[2]), pf(t[3]), pf(t[4]) };
            GeometricCamera* c = new Pinhole(p);
            GeometricCamera* r = atlas->AddCamera(c);
            fprintf(gOut, "ADDCAM new=%u -> %u\n", c->GetId(), r->GetId());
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
