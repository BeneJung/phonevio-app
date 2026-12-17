// Runs ORB-SLAM3 through the C interface on a recording in EuRoC layout, the way its own
// example mono_inertial_euroc does: frames at the pace they were taken, the IMU samples
// since the previous frame with each.
//
//   mono_inertial <vocabulary> <settings.yaml> <euroc folder> <name> [mono] [fast]
//   writes f_<name>.txt and kf_<name>.txt into the current folder
//   mono_inertial --convert <ORBvoc.txt> <ORBvoc.bin>   the vocabulary in its binary form
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/imgproc.hpp>
#ifdef NO_IMGCODECS
// Built against an OpenCV without its image file module: PNG files are read by the system.
#include <CoreGraphics/CoreGraphics.h>
#include <ImageIO/ImageIO.h>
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
#else
#include <opencv2/imgcodecs.hpp>
static cv::Mat readGray(const std::string& path) { return cv::imread(path, cv::IMREAD_GRAYSCALE); }
#endif

#include "orbslam3_c.h"

#ifdef ZERO_NEW
// For experiments: every C++ allocation starts as zeros, as fresh memory does on Linux.
#include <cstdlib>
#include <new>
void* operator new(std::size_t n) { void* p = std::calloc(1, n ? n : 1); if (!p) throw std::bad_alloc(); return p; }
void* operator new[](std::size_t n) { void* p = std::calloc(1, n ? n : 1); if (!p) throw std::bad_alloc(); return p; }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
#endif

int main(int argc, char** argv) {
    if (argc == 4 && std::string(argv[1]) == "--convert") {
        // The text vocabulary into the binary form: mono_inertial --convert ORBvoc.txt ORBvoc.bin
        int r = orbslam3_convert_vocabulary(argv[2], argv[3]);
        std::cout << (r == 0 ? "written " : "failed: ") << argv[3] << "\n";
        return r;
    }
    if (argc < 5) { std::cerr << "usage: mono_inertial <vocabulary> <settings.yaml> <euroc folder> <name> [mono] [fast]\n"; return 1; }
    std::string root = argv[3], name = argv[4];
    bool mono = false, fast = false;
    for (int i = 5; i < argc; ++i) { if (std::string(argv[i]) == "mono") mono = true; if (std::string(argv[i]) == "fast") fast = true; }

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

    auto t0 = std::chrono::steady_clock::now();
    orbslam3_system* slam = orbslam3_create(argv[1], argv[2], mono ? ORBSLAM3_MONOCULAR : ORBSLAM3_IMU_MONOCULAR);
    if (!slam) { std::cerr << "vocabulary or settings not readable\n"; return 1; }
    double loadSeconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();

    size_t next = 0;
    while (next < imu.size() && imu[next][0] <= stamps[0] * 1e-9) ++next;
    if (next > 0) --next;
    std::vector<double> times;
    int located = 0;
    for (size_t k = 0; k < stamps.size(); ++k) {
        cv::Mat im = readGray(root + "/mav0/cam0/data/" + std::to_string(stamps[k]) + ".png");
        if (im.empty()) { std::cerr << "cannot read image " << stamps[k] << "\n"; return 1; }
        double t = stamps[k] * 1e-9;
        std::vector<double> samples;
        if (k > 0) {
            while (next < imu.size() && imu[next][0] <= t) { samples.insert(samples.end(), imu[next].begin(), imu[next].end()); ++next; }
        }
        auto a = std::chrono::steady_clock::now();
        float pose[7];
        int state = orbslam3_track(slam, im.data, im.cols, im.rows, int(im.step), t, samples.data(), int(samples.size() / 7), pose);
        double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - a).count();
        times.push_back(took);
        if (state == ORBSLAM3_OK) ++located;
        // The next frame when it was taken, as in ORB-SLAM3's examples.
        if (!fast && k + 1 < stamps.size()) {
            double wait = (stamps[k + 1] - stamps[k]) * 1e-9 - took;
            if (wait > 0) std::this_thread::sleep_for(std::chrono::duration<double>(wait));
        }
    }
    int points = orbslam3_map_points(slam, nullptr, 0), maps = orbslam3_map_count(slam), keyframes = orbslam3_keyframe_count(slam);
    orbslam3_shutdown(slam);
    orbslam3_save_trajectory(slam, ("f_" + name + ".txt").c_str(), ("kf_" + name + ".txt").c_str());
    std::sort(times.begin(), times.end());
    std::printf("\nframes %zu, located %d, maps %d, keyframes %d, map points %d; loading %.1f s; tracking median %.1f ms, longest %.1f ms\n",
                stamps.size(), located, maps, keyframes, points, loadSeconds, 1000 * times[times.size() / 2], 1000 * times.back());
    return 0;
}
