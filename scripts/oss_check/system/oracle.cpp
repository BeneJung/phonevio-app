// scripts/oss_check/system/oracle.cpp  (phonevio, OrbSlamSwift verification, unit "system")
//
// The input path of the C++ runner, for the bit-exact part of the system check: what
// ORB_SLAM3::System::TrackMonocular receives for each frame of a recording. The code below is
// ~/.orbslam3-upstream/linux/src/mono_inertial.cpp (main: timestamps, IMU parsing, the samples of each
// frame, readGray of the NO_IMGCODECS build, which is the Mac build) and orbslam3_track of
// ~/.orbslam3-upstream/src/api/orbslam3_c.cpp (the image copy, the float conversion into
// ORB_SLAM3::IMU::Point and the hold-back of frames with fewer than two IMU samples), copied line by
// line; only the call of TrackMonocular is replaced by a record in the dump. The runner's real-time
// pacing and timing are left out (they do not change the inputs).
//
//   system_oracle <euroc folder> <dump file> [mono]
//
// Dump (little endian), identical in layout to oss_run's OSS_RUN_DUMP_INPUTS dump:
//   "OSSIN1\0\0", then per frame k of timestamps.txt:
//   int64 k, int64 stamp[ns], uint64 bits of t = stamp*1e-9, int32 width, int32 height,
//   uint64 FNV-1a of the pixels (row by row, width bytes per row), int32 called (0: frame held back,
//   TrackMonocular not called), int32 n (samples passed), n x { 6 x float bits (a.x a.y a.z w.x w.y w.z),
//   double bits t }.
// run.sh compares this file with the Swift runner's byte for byte (system_check).
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <CoreGraphics/CoreGraphics.h>
#include <ImageIO/ImageIO.h>

#include "ImuTypes.h"

// mono_inertial.cpp, NO_IMGCODECS branch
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

template <class T> static void put(FILE* f, T v) { fwrite(&v, sizeof v, 1, f); }

// orbslam3_track's state that matters for the inputs
struct Held {
    bool inertial = false;
    std::vector<ORB_SLAM3::IMU::Point> held;
    bool started = false;
};

static void track(Held* system, FILE* dump, long long k, long long stamp, const unsigned char* gray, int width, int height,
                  int stride, double time, const double* imu, int n_imu) {
    cv::Mat image = cv::Mat(height, width, CV_8UC1, const_cast<unsigned char*>(gray), stride).clone();
    std::vector<ORB_SLAM3::IMU::Point> samples;
    if (system->inertial) {
        samples.reserve(n_imu);
        for (int i = 0; i < n_imu; ++i) {
            const double* s = imu + 7 * i;
            samples.emplace_back(float(s[1]), float(s[2]), float(s[3]), float(s[4]), float(s[5]), float(s[6]), s[0]);
        }
    }
    bool called = true;
    if (system->inertial) {
        system->held.insert(system->held.end(), samples.begin(), samples.end());
        if (system->started && system->held.size() < 2) called = false;
        else {
            samples.swap(system->held);
            system->held.clear();
            system->started = true;
        }
    }
    // record instead of system->slam->TrackMonocular(image, time, samples)
    put<int64_t>(dump, k); put<int64_t>(dump, stamp);
    uint64_t tb; std::memcpy(&tb, &time, 8); put<uint64_t>(dump, tb);
    put<int32_t>(dump, image.cols); put<int32_t>(dump, image.rows);
    uint64_t h = 14695981039346656037ull;
    for (int r = 0; r < image.rows; ++r) {
        const unsigned char* p = image.ptr<unsigned char>(r);
        for (int c = 0; c < image.cols; ++c) { h ^= p[c]; h *= 1099511628211ull; }
    }
    put<uint64_t>(dump, h);
    put<int32_t>(dump, called ? 1 : 0);
    put<int32_t>(dump, called ? (int32_t)samples.size() : 0);
    if (called) {
        for (const ORB_SLAM3::IMU::Point& p : samples) {
            float v[6] = {p.a.x(), p.a.y(), p.a.z(), p.w.x(), p.w.y(), p.w.z()};
            for (float x : v) { uint32_t b; std::memcpy(&b, &x, 4); put<uint32_t>(dump, b); }
            uint64_t b; std::memcpy(&b, &p.t, 8); put<uint64_t>(dump, b);
        }
    }
}

int main(int argc, char** argv) {
    if (argc < 3) { std::cerr << "usage: system_oracle <euroc folder> <dump file> [mono]\n"; return 1; }
    std::string root = argv[1];
    bool mono = argc > 3 && std::string(argv[3]) == "mono";

    std::vector<long long> stamps;
    { std::ifstream f(root + "/timestamps.txt"); long long t; while (f >> t) stamps.push_back(t); }
    std::vector<std::vector<double>> imu;  // t ax ay az gx gy gz
    {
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
    }
    if (stamps.empty() || imu.empty()) { std::cerr << "no frames or no IMU in " << root << "\n"; return 1; }

    FILE* dump = fopen(argv[2], "wb");
    if (!dump) { std::cerr << "cannot write " << argv[2] << "\n"; return 1; }
    fwrite("OSSIN1\0\0", 1, 8, dump);
    Held system;
    system.inertial = !mono;

    size_t next = 0;
    while (next < imu.size() && imu[next][0] <= stamps[0] * 1e-9) ++next;
    if (next > 0) --next;
    for (size_t k = 0; k < stamps.size(); ++k) {
        cv::Mat im = readGray(root + "/mav0/cam0/data/" + std::to_string(stamps[k]) + ".png");
        if (im.empty()) { std::cerr << "cannot read image " << stamps[k] << "\n"; return 1; }
        double t = stamps[k] * 1e-9;
        std::vector<double> samples;
        if (k > 0) {
            while (next < imu.size() && imu[next][0] <= t) { samples.insert(samples.end(), imu[next].begin(), imu[next].end()); ++next; }
        }
        track(&system, dump, (long long)k, stamps[k], im.data, im.cols, im.rows, int(im.step), t, samples.data(), int(samples.size() / 7));
    }
    fclose(dump);
    return 0;
}
