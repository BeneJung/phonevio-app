//
//  oracle.cpp (scripts/oss_check/system/resize-loc)
//  phonevio: verification of the Swift port of ORB-SLAM3 (OrbSlamSwift), System.TrackMonocular's image
//  resize (Settings' Camera.newWidth / newHeight; gate of layer 2, 4 Dec 2026).
//
//  Runs the ORIGINAL ORB_SLAM3::System (liborbslam3.a, threaded, unpaced) in MONOCULAR mode on the first
//  <n> frames of an EuRoC sequence with a settings file that asks for a resize, as Examples/Monocular/mono_euroc.cc
//  feeds it (cv::imread IMREAD_UNCHANGED, the EuRoC time stamps / 1e9), and writes after every
//  System::TrackMonocular call one line:  <k> <N> <fnv>  where N = GetTrackedKeyPointsUn().size() and fnv the
//  FNV-1a 64 hash of every keypoint's pt.x, pt.y, size, angle, response (float bits) and octave (int32).
//  The keypoints depend only on the (resized) image and the extractor (the initialisation extractor until the
//  map is initialised, which the tracking thread decides alone), so the lines do not depend on the threads.
//
//  usage: oracle <ORBvoc.bin> <settings.yaml> <cam0/data folder> <timestamps.txt> <n> <out.txt>
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>
#include <opencv2/imgcodecs.hpp>
#include "System.h"

using namespace std;

static uint64_t fnv(uint64_t h, const void* p, size_t n) {
    const unsigned char* b = (const unsigned char*)p;
    for (size_t i = 0; i < n; ++i) { h ^= b[i]; h *= 1099511628211ULL; }
    return h;
}

int main(int argc, char** argv) {
    if (argc < 7) { fprintf(stderr, "usage: oracle <voc> <yaml> <cam0/data> <timestamps> <n> <out>\n"); return 1; }
    string voc = argv[1], yaml = argv[2], dir = argv[3], tsFile = argv[4], outPath = argv[6];
    int n = atoi(argv[5]);
    vector<string> names; vector<double> times;
    ifstream f(tsFile); string s;
    while (getline(f, s)) {
        if (s.empty()) continue;
        names.push_back(dir + "/" + s + ".png");
        times.push_back(stod(s) / 1e9);
        if ((int)names.size() == n) break;
    }
    ORB_SLAM3::System SLAM(voc, yaml, ORB_SLAM3::System::MONOCULAR, false);
    FILE* out = fopen(outPath.c_str(), "w");
    for (size_t k = 0; k < names.size(); ++k) {
        cv::Mat im = cv::imread(names[k], cv::IMREAD_UNCHANGED);
        if (im.empty()) { fprintf(stderr, "cannot read %s\n", names[k].c_str()); return 1; }
        SLAM.TrackMonocular(im, times[k]);
        vector<cv::KeyPoint> kps = SLAM.GetTrackedKeyPointsUn();
        uint64_t h = 1469598103934665603ULL;
        for (const cv::KeyPoint& kp : kps) {
            h = fnv(h, &kp.pt.x, 4); h = fnv(h, &kp.pt.y, 4); h = fnv(h, &kp.size, 4);
            h = fnv(h, &kp.angle, 4); h = fnv(h, &kp.response, 4);
            int32_t o = kp.octave; h = fnv(h, &o, 4);
        }
        fprintf(out, "%zu %zu %016llx\n", k, kps.size(), (unsigned long long)h);
    }
    fclose(out);
    SLAM.Shutdown();
    return 0;
}
