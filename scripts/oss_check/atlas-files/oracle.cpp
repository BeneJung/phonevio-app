// scripts/oss_check/atlas-files/oracle.cpp
// phonevio: C++ side of the check of the OrbSlamSwift unit "atlas-files" (AtlasFile.swift,
// SystemAtlas.swift). README.md says what is compared and how to run it.
//
// The Mac build of ORB-SLAM3 cannot write or read an atlas (its Boost serialization is a shim and
// System::SaveAtlas / LoadAtlas / CalculateCheckSum are stubs), so there is no oracle of the file itself.
// Two subcommands:
//
//   oracle checksum <file>
//     A verbatim copy of upstream System::CalculateCheckSum (src/System.cc of commit 4452a3c; OpenSSL's
//     MD5_* through CommonCrypto's OpenSSL names), built against this Mac's libc++: prints the checksum and
//     the number of bytes it hashed. libc++'s basic_filebuf has no showmanyc, so readsome() returns 0 at
//     once and the C++ hashes nothing (the MD5 of the empty string for every file); libstdc++ (Linux, where
//     ORB-SLAM3 is developed) answers showmanyc with the bytes left in the file and hashes the whole file.
//
//   oracle sessions <ORBvoc.bin> <settings.yaml> <euroc folder 1> <euroc folder 2> [mono] [loc]
//     The ORIGINAL threaded System (liborbslam3.a) on two recordings in one run, as ORB-SLAM3's examples do
//     with several sequences: recording 1, System::ChangeDataset(), recording 2 (with "loc":
//     ActivateLocalizationMode() before recording 2). Frames are fed as scripts/oss_run and main.swift's
//     AFSeq do (IMU samples since the previous frame, frames with fewer than two held back). No pacing: after
//     every frame the runner waits until LocalMapping and LoopClosing are idle (the "seq" schedule of
//     oss_check/local-mapping/oracle.cpp, the port's sequential order with mapper latency 0; a stopped mapper
//     counts as idle). One "S2" line per frame of recording 2 and a SUMMARY line, in the format of
//     main.swift's sessions summary (see afSessionStats there).
//
// This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General Public
// License, version 3 or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira,
// Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
// Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>
#include <unistd.h>

#include <CoreGraphics/CoreGraphics.h>
#include <ImageIO/ImageIO.h>
#define COMMON_DIGEST_FOR_OPENSSL
#include <CommonCrypto/CommonDigest.h>
#include <opencv2/core/core.hpp>

#define protected public
#define private public
#include "System.h"
#include "Tracking.h"
#include "LocalMapping.h"
#include "LoopClosing.h"
#include "KeyFrame.h"
#include "Map.h"
#include "Atlas.h"
#undef protected
#undef private

using namespace std;
using namespace ORB_SLAM3;

// ---- checksum: upstream System::CalculateCheckSum, verbatim except for the byte counter ----
static long gHashed = 0;
static string CalculateCheckSum(string filename, int type)
{
    string checksum = "";

    unsigned char c[MD5_DIGEST_LENGTH];

    std::ios_base::openmode flags = std::ios::in;
    if(type == 1) // BINARY_FILE
        flags = std::ios::in | std::ios::binary;

    ifstream f(filename.c_str(), flags);
    if ( !f.is_open() )
    {
        cout << "[E] Unable to open the in file " << filename << " for Md5 hash." << endl;
        return checksum;
    }

    MD5_CTX md5Context;
    char buffer[1024];

    MD5_Init (&md5Context);
    while ( int count = f.readsome(buffer, sizeof(buffer)))
    {
        MD5_Update(&md5Context, buffer, count);
        gHashed += count;
    }

    f.close();

    MD5_Final(c, &md5Context );

    for(int i = 0; i < MD5_DIGEST_LENGTH; i++)
    {
        char aux[10];
        sprintf(aux,"%02x", c[i]);
        checksum = checksum + aux;
    }

    return checksum;
}

// ---- sessions ----
static cv::Mat readGray(const std::string& path) {
    CFURLRef url = CFURLCreateFromFileSystemRepresentation(nullptr, (const UInt8*)path.c_str(), path.size(), false);
    CGImageSourceRef src = CGImageSourceCreateWithURL(url, nullptr);
    CFRelease(url);
    if (!src) return cv::Mat();
    CGImageRef img = CGImageSourceCreateImageAtIndex(src, 0, nullptr);
    CFRelease(src);
    if (!img) return cv::Mat();
    cv::Mat out((int)CGImageGetHeight(img), (int)CGImageGetWidth(img), CV_8UC1);
    CGColorSpaceRef gray = CGColorSpaceCreateDeviceGray();
    CGContextRef ctx = CGBitmapContextCreate(out.data, out.cols, out.rows, 8, out.step, gray, kCGImageAlphaNone);
    CGContextSetInterpolationQuality(ctx, kCGInterpolationNone);
    CGContextDrawImage(ctx, CGRectMake(0, 0, out.cols, out.rows), img);
    CGContextRelease(ctx); CGColorSpaceRelease(gray); CGImageRelease(img);
    return out;
}

// Counts the lines ORB-SLAM3 prints for merges, loops and resets (and notices the mapper's bad-IMU message,
// as oss_check/local-mapping/oracle.cpp's BadImuWatch: the seq runner sets mbBadImu again once the mapper is
// idle, the port's mbBadImuForTracking).
struct Watch : std::streambuf {
    std::streambuf* out;
    std::string line;
    std::mutex m;
    std::atomic<bool> badImu{false};
    std::atomic<int> merges{0}, loops{0};
    explicit Watch(std::streambuf* o) : out(o) {}
    int overflow(int c) override {
        if (c == EOF) return out->sputc(c);
        std::lock_guard<std::mutex> lock(m);
        if (c == '\n') {
            if (line.find("Not enough motion for initializing") != std::string::npos) badImu = true;
            if (line.find("*Merge detected") != std::string::npos) merges++;
            if (line.find("*Loop detected") != std::string::npos) loops++;
            line.clear();
        } else line.push_back((char)c);
        return out->sputc((char)c);
    }
    int sync() override { return out->pubsync(); }
};
static Watch* gWatch = nullptr;

static void waitIdle(System* sys) {
    LocalMapping* lm = sys->mpLocalMapper;
    LoopClosing* lc = sys->mpLoopCloser;
    auto start = std::chrono::steady_clock::now();
    for (;;) {
        bool lmIdle;
        if (lm->isStopped()) lmIdle = true;
        else {
            { std::unique_lock<std::mutex> lock(lm->mMutexNewKFs); lmIdle = lm->mlNewKeyFrames.empty(); }
            lmIdle = lmIdle && lm->AcceptKeyFrames() && !lm->mbResetRequested && !lm->mbResetRequestedActiveMap;
        }
        if (lmIdle) {
            bool lcIdle;
            { std::unique_lock<std::mutex> lock(lc->mMutexLoopQueue); lcIdle = lc->mlpLoopKeyFrameQueue.empty(); }
            bool lcDone = lc->mpCurrentKF == lc->mpLastCurrentKF ||
                std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() > 0.1;
            lcIdle = lcIdle && lcDone && !lc->isRunningGBA();
            if (lcIdle) {
                std::this_thread::sleep_for(std::chrono::microseconds(4000));
                if (lm->isStopped()) return;
                bool again;
                { std::unique_lock<std::mutex> lock(lm->mMutexNewKFs); again = lm->mlNewKeyFrames.empty(); }
                if (again && lm->AcceptKeyFrames()) return;
            }
        }
        std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
}

struct Feed {
    std::string root;
    std::vector<long long> stamps;
    std::vector<std::vector<double>> imu;
    size_t next = 0;
    std::vector<IMU::Point> held;
    bool started = false;
    bool mono;
    Feed(const std::string& r, bool m) : root(r), mono(m) {
        { std::ifstream f(root + "/timestamps.txt"); long long t; while (f >> t) stamps.push_back(t); }
        std::ifstream f(root + "/mav0/imu0/data.csv");
        std::string line;
        while (std::getline(f, line)) {
            if (line.empty() || line[0] == '#') continue;
            std::replace(line.begin(), line.end(), ',', ' ');
            std::stringstream ss(line);
            double t, gx, gy, gz, ax, ay, az;
            ss >> t >> gx >> gy >> gz >> ax >> ay >> az;
            imu.push_back({t * 1e-9, ax, ay, az, gx, gy, gz});
        }
        while (next < imu.size() && imu[next][0] <= stamps[0] * 1e-9) ++next;
        if (next > 0) --next;
    }
    // frame k: false when held back (fewer than two IMU samples)
    bool frame(size_t k, std::vector<IMU::Point>& samples) {
        double t = stamps[k] * 1e-9;
        samples.clear();
        if (k > 0) while (next < imu.size() && imu[next][0] <= t) {
            const std::vector<double>& s = imu[next];
            samples.emplace_back(float(s[1]), float(s[2]), float(s[3]), float(s[4]), float(s[5]), float(s[6]), s[0]);
            ++next;
        }
        if (mono) { samples.clear(); return true; }
        held.insert(held.end(), samples.begin(), samples.end());
        if (started && held.size() < 2) return false;
        samples.swap(held); held.clear(); started = true;
        return true;
    }
};

// The map that holds the keyframe `kfId` (session 1's first keyframe), or null.
static Map* mapOfKF(System* sys, long kfId) {
    for (Map* m : sys->mpAtlas->GetAllMaps())
        for (KeyFrame* kf : m->GetAllKeyFrames())
            if (!kf->isBad() && (long)kf->mnId == kfId) return m;
    return nullptr;
}

static int sessionsMain(int argc, char** argv) {
    if (argc < 6) { std::fprintf(stderr, "usage: oracle sessions <voc> <settings.yaml> <euroc 1> <euroc 2> [mono] [loc]\n"); return 1; }
    bool mono = false, loc = false;
    for (int i = 6; i < argc; ++i) { std::string o = argv[i]; if (o == "mono") mono = true; if (o == "loc") loc = true; }
    gWatch = new Watch(std::cout.rdbuf());
    std::cout.rdbuf(gWatch);
    System* sys = new System(argv[2], argv[3], mono ? System::MONOCULAR : System::IMU_MONOCULAR, false);
    Tracking* tr = sys->mpTracker;
    // session 1
    Feed f1(argv[4], mono);
    std::vector<IMU::Point> samples;
    for (size_t k = 0; k < f1.stamps.size(); ++k) {
        if (!f1.frame(k, samples)) continue;
        cv::Mat im = readGray(f1.root + "/mav0/cam0/data/" + std::to_string(f1.stamps[k]) + ".png");
        sys->TrackMonocular(im, f1.stamps[k] * 1e-9, samples);
        waitIdle(sys);
        if (gWatch->badImu.exchange(false)) sys->mpLocalMapper->mbBadImu = true;
    }
    // session 1's map: the map with the most keyframes; its first keyframe identifies it from now on
    Map* m1 = nullptr;
    for (Map* m : sys->mpAtlas->GetAllMaps()) if (!m1 || m->KeyFramesInMap() > m1->KeyFramesInMap()) m1 = m;
    long kf1 = -1;
    for (KeyFrame* kf : m1->GetAllKeyFrames()) if (!kf->isBad() && (kf1 < 0 || (long)kf->mnId < kf1)) kf1 = kf->mnId;
    std::vector<KeyFrame*> s1kfs = m1->GetAllKeyFrames();
    std::set<KeyFrame*> s1set(s1kfs.begin(), s1kfs.end());
    int maps1 = (int)sys->mpAtlas->CountMaps();
    long m1kfs = (long)m1->KeyFramesInMap(), m1mps = (long)m1->MapPointsInMap();
    int imu1 = m1->isImuInitialized() ? 1 : 0;
    int merges0 = gWatch->merges, loops0 = gWatch->loops;
    long lastKF1 = (long)KeyFrame::nNextId;   // keyframes of session 2 have mnId >= this

    sys->ChangeDataset();
    if (loc) sys->ActivateLocalizationMode();

    // session 2
    Feed f2(argv[5], mono);
    int fed = 0, tracked = 0, inMap1 = 0, firstInMap1 = -1, relocs = 0;
    long lastReloc = (long)tr->mnLastRelocFrameId;
    // resets: the current map loses its keyframes (ResetActiveMap clears it in place); new maps: the current map changes
    int resets = 0, newMaps = 0;
    Map* cur = sys->mpAtlas->GetCurrentMap();
    long curKFs = (long)cur->KeyFramesInMap();
    for (size_t k = 0; k < f2.stamps.size(); ++k) {
        if (!f2.frame(k, samples)) continue;
        cv::Mat im = readGray(f2.root + "/mav0/cam0/data/" + std::to_string(f2.stamps[k]) + ".png");
        sys->TrackMonocular(im, f2.stamps[k] * 1e-9, samples);
        waitIdle(sys);
        if (gWatch->badImu.exchange(false)) sys->mpLocalMapper->mbBadImu = true;
        ++fed;
        Map* now = sys->mpAtlas->GetCurrentMap();
        if (now != cur) { ++newMaps; cur = now; }
        else if (curKFs > 0 && (long)now->KeyFramesInMap() == 0) ++resets;
        curKFs = (long)now->KeyFramesInMap();
        int state = tr->mState;
        KeyFrame* ref = tr->mCurrentFrame.mpReferenceKF;
        Map* mk1 = mapOfKF(sys, kf1);
        bool ok = state == Tracking::OK || state == Tracking::OK_KLT;
        // "in session 1's map": tracked, and the reference keyframe is in the map that holds session 1's first keyframe
        bool in1 = ok && ref && mk1 && ref->GetMap() == mk1;
        if ((long)tr->mnLastRelocFrameId != lastReloc) { ++relocs; lastReloc = (long)tr->mnLastRelocFrameId; }
        if (ok) ++tracked;
        if (in1) { ++inMap1; if (firstInMap1 < 0) firstInMap1 = (int)k; }
        std::printf("S2 %zu %d %d %d\n", k, state, in1 ? 1 : 0, ref ? (int)(ref->mnId >= (unsigned long)lastKF1) : -1);
    }
    sys->Shutdown();
    Map* mk1 = mapOfKF(sys, kf1);
    long s2InMap1 = 0;
    if (mk1) for (KeyFrame* kf : mk1->GetAllKeyFrames()) if (!kf->isBad() && (long)kf->mnId >= lastKF1) ++s2InMap1;
    int maps = 0;
    for (Map* m : sys->mpAtlas->GetAllMaps()) if (m->KeyFramesInMap() > 0) ++maps;
    std::printf("SUMMARY s1: maps %d, map kfs %ld mps %ld imu %d | s2: frames %d tracked %d inMap1 %d first %d relocs %d | "
                "merges %d loops %d resets %d newmaps %d | end: maps %d, map1 %s kfs %ld s2kfs %ld\n",
                maps1, m1kfs, m1mps, imu1, fed, tracked, inMap1, firstInMap1, relocs,
                gWatch->merges - merges0, gWatch->loops - loops0, resets, newMaps, maps,
                mk1 ? "alive" : "gone", mk1 ? (long)mk1->KeyFramesInMap() : 0L, s2InMap1);
    std::fflush(stdout);
    std::_Exit(0);
}

int main(int argc, char** argv) {
    if (argc >= 3 && std::string(argv[1]) == "checksum") {
        std::string s = CalculateCheckSum(argv[2], 0);
        std::printf("CHECKSUM %s bytes %ld\n", s.c_str(), gHashed);
        return 0;
    }
    if (argc >= 2 && std::string(argv[1]) == "sessions") return sessionsMain(argc, argv);
    std::fprintf(stderr, "usage: oracle checksum <file> | oracle sessions <voc> <settings.yaml> <euroc 1> <euroc 2> [mono] [loc]\n");
    return 1;
}
