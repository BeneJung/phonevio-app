// inputs_oracle.cpp (phonevio, OrbSlamSwift verification, unit "savers-runner": the dataset modes of
// scripts/oss_run). C++ oracle of what each Track* call receives in the examples of ORB-SLAM3
// (Examples/Monocular*, Stereo*, RGB-D: LoadImages / LoadIMU / associations, cv::imread, CLAHE(3.0, 8x8)
// for TUM-VI, cv::cvtColor RGB2GRAY / BGR2GRAY as Tracking::GrabImage* does it). Prints the lines that
// oss_run writes for OSS_RUN_DUMP_INPUTS in dataset mode:
//   <frame> <t bits hex> <w>x<h> <fnv1a of the (grey) picture> [<w>x<h> <fnv> of the right picture or the
//   16-bit depth] <number of IMU samples> <fnv1a of their bits>
//
//   inputs_oracle <sensor> <dataset> <folder> <settings.yaml> <times file> <imu file> <assoc file> <max frames> [depth folder]
//   (a "-" stands for no file)
// The reading code is copied from upstream's example programs (Examples/*/*.cc of 4452a3c), changes: bounded IMU loop.
#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <vector>
#include <cstdint>
#include <cstring>
#include <opencv2/core/core.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/imgcodecs/imgcodecs.hpp>
using namespace std;

static uint64_t fnv(const uint8_t* p, size_t n, uint64_t h = 14695981039346656037ULL) { for (size_t i = 0; i < n; i++) { h ^= p[i]; h *= 1099511628211ULL; } return h; }
static uint64_t fnvMat(const cv::Mat& m) {
    uint64_t h = 14695981039346656037ULL;
    for (int y = 0; y < m.rows; y++) h = fnv(m.ptr<uint8_t>(y), (size_t)m.cols * m.elemSize(), h);
    return h;
}
static uint64_t bitsOf(double d) { uint64_t b; memcpy(&b, &d, 8); return b; }
static uint64_t bitsOf(float d) { uint32_t b; memcpy(&b, &d, 4); return b; }

struct Seq { vector<string> L, R, D; vector<double> T, imuT; vector<cv::Point3f> acc, gyro; };

// mono_euroc.cc writes t*1e-9, the other EuRoC examples t/1e9 (finish review, 5 Dec 2026)
static void LoadImagesEuRoC(const string& pl, const string& pr, const string& pt, Seq& s, bool monoEuRoC) {
    ifstream f(pt.c_str());
    while (!f.eof()) { string l; getline(f, l); if (!l.empty()) { stringstream ss; ss << l; s.L.push_back(pl + "/" + ss.str() + ".png"); if (!pr.empty()) s.R.push_back(pr + "/" + ss.str() + ".png"); double t; ss >> t; s.T.push_back(monoEuRoC ? t*1e-9 : t / 1e9); } }
}
static void LoadImagesTUMVI(const string& pl, const string& pr, const string& pt, Seq& s) {
    ifstream f(pt.c_str());
    while (!f.eof()) { string l; getline(f, l); if (!l.empty()) { if (l[0] == '#') continue; int pos = l.find(' '); string item = l.substr(0, pos); s.L.push_back(pl + "/" + item + ".png"); if (!pr.empty()) s.R.push_back(pr + "/" + item + ".png"); s.T.push_back(stod(item) / 1e9); } }
}
static void LoadIMU(const string& p, Seq& s) {
    ifstream f(p.c_str());
    while (!f.eof()) {
        string l; getline(f, l);
        if (l.empty()) continue;
        if (l[0] == '#') continue;
        string item; size_t pos = 0; double data[7]; int count = 0;
        while ((pos = l.find(',')) != string::npos) { item = l.substr(0, pos); data[count++] = stod(item); l.erase(0, pos + 1); }
        item = l.substr(0, pos); data[6] = stod(item);
        s.imuT.push_back(data[0] / 1e9);
        s.acc.push_back(cv::Point3f(data[4], data[5], data[6]));
        s.gyro.push_back(cv::Point3f(data[1], data[2], data[3]));
    }
}
static void LoadAssoc(const string& p, Seq& s) {
    ifstream f(p.c_str());
    while (!f.eof()) { string l; getline(f, l); if (!l.empty()) { stringstream ss; ss << l; double t; string a, d; ss >> t; s.T.push_back(t); ss >> a; s.L.push_back(a); ss >> t; ss >> d; s.D.push_back(d); } }
}
static void LoadTUMMono(const string& p, Seq& s) {
    ifstream f(p.c_str()); string s0; getline(f, s0); getline(f, s0); getline(f, s0);
    while (!f.eof()) { string l; getline(f, l); if (!l.empty()) { stringstream ss; ss << l; double t; string a; ss >> t; s.T.push_back(t); ss >> a; s.L.push_back(a); } }
}
static void LoadKITTI(const string& folder, bool stereo, Seq& s) {
    ifstream f((folder + "/times.txt").c_str());
    while (!f.eof()) { string l; getline(f, l); if (!l.empty()) { stringstream ss; ss << l; double t; ss >> t; s.T.push_back(t); } }
    for (size_t i = 0; i < s.T.size(); i++) { stringstream ss; ss << setfill('0') << setw(6) << i; s.L.push_back(folder + "/image_0/" + ss.str() + ".png"); if (stereo) s.R.push_back(folder + "/image_1/" + ss.str() + ".png"); }
}
static string hex(uint64_t v) { stringstream ss; ss << hex << v; return ss.str(); }

int main(int argc, char** argv) {
    if (argc < 9) { cerr << "usage: inputs_oracle sensor dataset folder settings times imu assoc maxframes [depthfolder]" << endl; return 1; }
    string sensor = argv[1], dataset = argv[2], root = argv[3], settings = argv[4], times = argv[5], imuf = argv[6], assoc = argv[7];
    long maxFrames = atol(argv[8]);
    string depthFolder = argc > 9 ? argv[9] : "";
    bool stereo = sensor == "stereo" || sensor == "stereo_inertial";
    bool rgbd = sensor == "rgbd" || sensor == "rgbd_inertial";
    bool inertial = sensor.find("inertial") != string::npos;
    bool rgb = false;
    { cv::FileStorage fs(settings, cv::FileStorage::READ); if (fs.isOpened()) { cv::FileNode n = fs["Camera.RGB"]; if (!n.empty()) rgb = ((int)n) != 0; } }
    Seq s;
    string cam0 = root + "/mav0/cam0/data", cam1 = root + "/mav0/cam1/data";
    if (dataset == "euroc") LoadImagesEuRoC(cam0, stereo ? cam1 : "", times, s, sensor == "mono");
    else if (dataset == "tumvi") LoadImagesTUMVI(cam0, stereo ? cam1 : "", times, s);
    else if (dataset == "tumrgbd") { if (rgbd) LoadAssoc(assoc, s); else LoadTUMMono(root + "/rgb.txt", s); }
    else LoadKITTI(root, stereo, s);
    if (inertial) LoadIMU(imuf, s);
    size_t n = min<size_t>(s.L.size(), maxFrames);
    size_t first = 0;
    if (inertial) { while (first < s.imuT.size() && s.imuT[first] <= s.T[0]) first++; first--; }
    cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(3.0, cv::Size(8, 8));
    for (size_t ni = 0; ni < n; ni++) {
        auto readOne = [&](const string& path) {
            cv::Mat im;
            if (dataset == "tumvi") { im = cv::imread(path, cv::IMREAD_GRAYSCALE); clahe->apply(im, im); }
            else {
                im = cv::imread(path, cv::IMREAD_UNCHANGED);
                if (im.channels() == 3) cv::cvtColor(im, im, rgb ? cv::COLOR_RGB2GRAY : cv::COLOR_BGR2GRAY);
                else if (im.channels() == 4) cv::cvtColor(im, im, rgb ? cv::COLOR_RGBA2GRAY : cv::COLOR_BGRA2GRAY);
            }
            if (im.empty()) { cerr << "Failed to load " << path << endl; exit(1); }
            return im;
        };
        cv::Mat l = readOne(dataset == "tumrgbd" ? root + "/" + s.L[ni] : s.L[ni]);
        cout << ni << " " << hex(bitsOf(s.T[ni])) << " " << l.cols << "x" << l.rows << " " << hex(fnvMat(l));
        if (stereo) { cv::Mat r = readOne(s.R[ni]); cout << " " << r.cols << "x" << r.rows << " " << hex(fnvMat(r)); }
        if (rgbd) {
            string dp = dataset == "tumrgbd" ? root + "/" + s.D[ni] : depthFolder + "/" + string(s.L[ni].substr(s.L[ni].find_last_of('/') + 1));
            cv::Mat d = cv::imread(dp, cv::IMREAD_UNCHANGED);
            if (d.empty() || d.type() != CV_16UC1) { cerr << "bad depth " << dp << endl; exit(1); }
            uint64_t h = 14695981039346656037ULL;
            for (int y = 0; y < d.rows; y++) for (int x = 0; x < d.cols; x++) { uint16_t v = d.at<uint16_t>(y, x); h ^= v & 0xff; h *= 1099511628211ULL; h ^= v >> 8; h *= 1099511628211ULL; }
            cout << " " << d.cols << "x" << d.rows << " " << hex(h);
        }
        uint64_t h = 14695981039346656037ULL; int cnt = 0;
        if (inertial && ni > 0) {
            while (first < s.imuT.size() && s.imuT[first] <= s.T[ni]) {
                float v[6] = {s.acc[first].x, s.acc[first].y, s.acc[first].z, s.gyro[first].x, s.gyro[first].y, s.gyro[first].z};
                for (float x : v) { uint32_t b; memcpy(&b, &x, 4); h = fnv((uint8_t*)&b, 4, h); }
                double td = s.imuT[first]; h = fnv((uint8_t*)&td, 8, h);
                first++; cnt++;
            }
        }
        cout << " " << cnt << " " << hex(h) << "\n";
    }
    return 0;
}
