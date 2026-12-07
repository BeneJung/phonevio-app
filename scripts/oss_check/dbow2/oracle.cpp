//
//  oracle.cpp  (scripts/oss_check/dbow2)
//  phonevio: C++ oracle for the verification of OrbSlamSwift unit "dbow2"
//  (DBoW2.swift, ORBVocabulary.swift, DUtilsRandom.swift).
//
//  It calls the ORIGINAL classes of the C++ ORB-SLAM3 build (~/.orbslam3-upstream/src/ORB_SLAM3,
//  linked from liborbslam3.a; TemplatedVocabulary is header-only and instantiated here from the same
//  header): DUtils::Random (linux_rand), ORB_SLAM3::ORBVocabulary (loadFromBinaryFile,
//  loadFromTextFile, transform, score), DBoW2::BowVector / FeatureVector, ORB_SLAM3::ORBextractor and
//  Converter::toDescriptorVector (as Frame::ComputeBoW). It writes binary dumps that
//  main.swift (the Swift check, which drives this program) compares bit for bit.
//
//  Modes (all little-endian binary output):
//    oracle rand A <out>            SeedRandOnce(0), then the fixed RandomInt sequence (see randSequenceA)
//    oracle rand B <out>            RandomInt before any seed, then SeedRandOnce(0), ... (randSequenceB)
//    oracle voc bin|txt <voc> <out> load the vocabulary, dump every node (canonical format, see dumpVoc)
//    oracle bow <voc.bin> <workdir> <nImages> <nSynth>
//        img_<i>.raw (int32 w, h, bytes)  -> ORBextractor(1500,1.2,8,20,7), lapping {0,1000} as the
//                                            monocular Frame -> cpp_desc_<i>.bin, then
//                                            transform(levelsup 4) -> cpp_bow_<i>.bin
//        syn_<j>.bin (int32 levelsup, n, n*32 bytes) -> cpp_synbow_<j>.bin
//        cpp_scores.bin / cpp_synscores.bin: voc.score of all ordered pairs (doubles)
//        ops.bin (BowVector / FeatureVector operation script) -> cpp_ops.bin
//
//  Build: see build.sh in this folder. Run through main.swift (dbow2_check), not by hand.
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
#include <string>
#include <vector>
#include <chrono>
#include <opencv2/core/core.hpp>
#include "ORBVocabulary.h"
#include "ORBextractor.h"
#include "Converter.h"
#include "Thirdparty/DBoW2/DUtils/Random.h"

using namespace std;

static FILE* openW(const string& p) {
    FILE* f = fopen(p.c_str(), "wb");
    if (!f) { fprintf(stderr, "oracle: cannot write %s\n", p.c_str()); exit(2); }
    return f;
}
static void w32(FILE* f, int32_t v) { fwrite(&v, 4, 1, f); }
static void wu32(FILE* f, uint32_t v) { fwrite(&v, 4, 1, f); }
static void wd(FILE* f, double v) { fwrite(&v, 8, 1, f); }
static void w8(FILE* f, uint8_t v) { fwrite(&v, 1, 1, f); }

static bool readAll(const string& p, vector<uint8_t>& out) {
    FILE* f = fopen(p.c_str(), "rb");
    if (!f) return false;
    fseek(f, 0, SEEK_END); long n = ftell(f); fseek(f, 0, SEEK_SET);
    out.resize(n);
    size_t r = n > 0 ? fread(out.data(), 1, n, f) : 0;
    fclose(f);
    return (long)r == n;
}
static int32_t r32(const vector<uint8_t>& b, size_t off) { int32_t v; memcpy(&v, b.data() + off, 4); return v; }
static uint32_t ru32(const vector<uint8_t>& b, size_t off) { uint32_t v; memcpy(&v, b.data() + off, 4); return v; }
static double rd(const vector<uint8_t>& b, size_t off) { double v; memcpy(&v, b.data() + off, 8); return v; }

// ---------------------------------------------------------------------------------------------
// Random. The same sequences are coded in main.swift.

static const int kNList[] = {0, 1, 2, 3, 5, 7, 8, 10, 99, 100, 127, 500, 1000, 1499, 4095, 65535,
                             1000000, 2147483646};
static const int kNCount = sizeof(kNList) / sizeof(kNList[0]);

static void randSequenceA(FILE* f) {
    DUtils::Random::SeedRandOnce(0);                           // TwoViewReconstruction
    for (int i = 0; i < 10000; i++) w32(f, DUtils::Random::RandomInt(0, kNList[i % kNCount]));
    DUtils::Random::SeedRandOnce(7);                           // no-op: already seeded
    for (int i = 0; i < 1000; i++) w32(f, DUtils::Random::RandomInt(-1000, 1000));
    DUtils::Random::SeedRand(42);
    for (int i = 0; i < 1000; i++) w32(f, DUtils::Random::RandomInt(0, 999));
    DUtils::Random::SeedRand(-5);
    for (int i = 0; i < 1000; i++) w32(f, DUtils::Random::RandomInt(3, 17));
    DUtils::Random::SeedRand(0);
    for (int i = 0; i < 100; i++) w32(f, DUtils::Random::RandomInt(0, -1));   // d = 0
    for (int i = 0; i < 100; i++) w32(f, DUtils::Random::RandomInt(5, 5));
    for (int i = 0; i < 1000; i++) w32(f, DUtils::Random::RandomInt(0, (int)(size_t)(i % 300 + 8) - 1));
}

static void randSequenceB(FILE* f) {
    for (int i = 0; i < 1000; i++) w32(f, DUtils::Random::RandomInt(0, 1499));  // seeds itself with 1
    DUtils::Random::SeedRand(12345);   // next() is already seeded: the sequence restarts from 12345
    for (int i = 0; i < 1000; i++) w32(f, DUtils::Random::RandomInt(0, 7));
    DUtils::Random::SeedRandOnce(0);
    for (int i = 0; i < 1000; i++) w32(f, DUtils::Random::RandomInt(0, 99));
}

// ---------------------------------------------------------------------------------------------
// Vocabulary access (m_nodes / m_words are protected).

class VocAccess : public ORB_SLAM3::ORBVocabulary {
public:
    // The single-feature transform (protected in TemplatedVocabulary).
    void transformOne(const cv::Mat& feature, DBoW2::WordId& id, DBoW2::WordValue& w, DBoW2::NodeId* nid, int levelsup) const {
        this->transform(feature, id, w, nid, levelsup);
    }
    // Canonical dump: int32 k, L, scoring, weighting, nNodes, nWords; then per node:
    // int32 parent, uint32 word_id, uint8 isWord (m_words[word_id] == &node), uint64 weight bits,
    // 32 descriptor bytes (zeros if the descriptor is empty, as for the root), int32 nChildren,
    // int32 children...; then int32 node id of every word.
    void dump(const string& path) {
        FILE* f = openW(path);
        w32(f, m_k); w32(f, m_L); w32(f, (int32_t)m_scoring); w32(f, (int32_t)m_weighting);
        w32(f, (int32_t)m_nodes.size()); w32(f, (int32_t)m_words.size());
        for (size_t i = 0; i < m_nodes.size(); i++) {
            const Node& n = m_nodes[i];
            w32(f, (int32_t)n.parent);
            wu32(f, n.word_id);
            uint8_t isWord = (n.word_id < m_words.size() && m_words[n.word_id] == &n) ? 1 : 0;
            w8(f, isWord);
            wd(f, n.weight);
            uint8_t d[32] = {0};
            if (!n.descriptor.empty()) memcpy(d, n.descriptor.ptr<unsigned char>(), 32);
            fwrite(d, 1, 32, f);
            w32(f, (int32_t)n.children.size());
            for (DBoW2::NodeId c : n.children) w32(f, (int32_t)c);
        }
        for (size_t w = 0; w < m_words.size(); w++) w32(f, (int32_t)m_words[w]->id);
        fclose(f);
    }
};

// ---------------------------------------------------------------------------------------------
// BoW dumps: int32 nWords, (uint32 id, double w)*; int32 nNodes, (uint32 nid, int32 n, uint32 f*)*;
// then int32 nFeatures, per feature (uint32 word id, double weight, uint32 nid) from the single
// feature transform (nid preset to 0xFFFFFFFF, so "not set" is visible).

static void dumpBow(FILE* f, const DBoW2::BowVector& v, const DBoW2::FeatureVector& fv) {
    w32(f, (int32_t)v.size());
    for (auto& e : v) { wu32(f, e.first); wd(f, e.second); }
    w32(f, (int32_t)fv.size());
    for (auto& e : fv) {
        wu32(f, e.first); w32(f, (int32_t)e.second.size());
        for (unsigned int x : e.second) wu32(f, x);
    }
}

static void bowOf(VocAccess& voc, const cv::Mat& desc, int levelsup, const string& out,
                  DBoW2::BowVector& v, double& ms) {
    DBoW2::FeatureVector fv;
    auto t0 = chrono::steady_clock::now();
    // Frame::ComputeBoW / KeyFrame::ComputeBoW
    vector<cv::Mat> vCurrentDesc = ORB_SLAM3::Converter::toDescriptorVector(desc);
    voc.transform(vCurrentDesc, v, fv, levelsup);
    ms += chrono::duration<double, milli>(chrono::steady_clock::now() - t0).count();
    FILE* f = openW(out);
    dumpBow(f, v, fv);
    w32(f, desc.rows);
    for (int i = 0; i < desc.rows; i++) {
        DBoW2::WordId id = 0; DBoW2::WordValue w = 0; DBoW2::NodeId nid = 0xFFFFFFFFu;
        voc.transformOne(desc.row(i), id, w, &nid, levelsup);
        wu32(f, id); wd(f, w); wu32(f, nid);
    }
    fclose(f);
}

int main(int argc, char** argv) {
    if (argc < 2) { fprintf(stderr, "usage: see header\n"); return 1; }
    string mode = argv[1];
    if (mode == "rand" && argc == 4) {
        FILE* f = openW(argv[3]);
        if (string(argv[2]) == "A") randSequenceA(f); else randSequenceB(f);
        fclose(f);
        return 0;
    }
    if (mode == "voc" && argc == 5) {
        VocAccess voc;
        auto t0 = chrono::steady_clock::now();
        bool ok = string(argv[2]) == "bin" ? voc.loadFromBinaryFile(argv[3]) : voc.loadFromTextFile(argv[3]);
        double ms = chrono::duration<double, milli>(chrono::steady_clock::now() - t0).count();
        if (!ok) { fprintf(stderr, "oracle: vocabulary load failed\n"); return 3; }
        printf("load_ms %.1f\nsize %u\n", ms, voc.size());
        voc.dump(argv[4]);
        return 0;
    }
    if (mode == "bow" && argc == 6) {
        VocAccess voc;
        auto t0 = chrono::steady_clock::now();
        if (!voc.loadFromBinaryFile(argv[2])) { fprintf(stderr, "oracle: vocabulary load failed\n"); return 3; }
        printf("load_ms %.1f\n", chrono::duration<double, milli>(chrono::steady_clock::now() - t0).count());
        string dir = argv[3];
        int nImages = atoi(argv[4]), nSynth = atoi(argv[5]);
        ORB_SLAM3::ORBextractor extractor(1500, 1.2f, 8, 20, 7);
        vector<DBoW2::BowVector> bows(nImages), synBows(nSynth);
        double msBow = 0;
        for (int i = 0; i < nImages; i++) {
            vector<uint8_t> raw;
            if (!readAll(dir + "/img_" + to_string(i) + ".raw", raw)) { fprintf(stderr, "oracle: missing image %d\n", i); return 4; }
            int w = r32(raw, 0), h = r32(raw, 4);
            cv::Mat im(h, w, CV_8U, raw.data() + 8);
            vector<cv::KeyPoint> kps; cv::Mat desc;
            vector<int> vLapping = {0, 1000};                 // Frame (monocular): ExtractORB(0,imGray,0,1000)
            extractor(im, cv::Mat(), kps, desc, vLapping);
            FILE* f = openW(dir + "/cpp_desc_" + to_string(i) + ".bin");
            w32(f, desc.rows);
            if (desc.rows > 0) fwrite(desc.ptr<unsigned char>(), 1, desc.rows * 32, f);
            fclose(f);
            bowOf(voc, desc, 4, dir + "/cpp_bow_" + to_string(i) + ".bin", bows[i], msBow);
        }
        printf("bow_ms_per_image %.3f\n", nImages > 0 ? msBow / nImages : 0.0);
        for (int j = 0; j < nSynth; j++) {
            vector<uint8_t> raw;
            if (!readAll(dir + "/syn_" + to_string(j) + ".bin", raw)) { fprintf(stderr, "oracle: missing synth %d\n", j); return 4; }
            int levelsup = r32(raw, 0), n = r32(raw, 4);
            cv::Mat desc(n, 32, CV_8U);
            if (n > 0) memcpy(desc.ptr<unsigned char>(), raw.data() + 8, n * 32);
            double dummy = 0;
            bowOf(voc, desc, levelsup, dir + "/cpp_synbow_" + to_string(j) + ".bin", synBows[j], dummy);
        }
        FILE* f = openW(dir + "/cpp_scores.bin");
        for (int a = 0; a < nImages; a++) for (int b = 0; b < nImages; b++) wd(f, voc.score(bows[a], bows[b]));
        fclose(f);
        f = openW(dir + "/cpp_synscores.bin");
        for (int a = 0; a < nSynth; a++) for (int b = 0; b < nSynth; b++) wd(f, voc.score(synBows[a], synBows[b]));
        fclose(f);
        // BowVector / FeatureVector operation script:
        // int32 nOps, per op int32 type (0 addWeight, 1 addIfNotExist, 2 normalize L1, 3 addFeature,
        // 4 dump-and-score against the previous dump), uint32 id, double v, uint32 feature.
        vector<uint8_t> ops;
        if (readAll(dir + "/ops.bin", ops)) {
            DBoW2::BowVector v, prev; DBoW2::FeatureVector fv;
            int nOps = r32(ops, 0);
            FILE* o = openW(dir + "/cpp_ops.bin");
            size_t off = 4;
            for (int k = 0; k < nOps; k++, off += 20) {
                int type = r32(ops, off); uint32_t id = ru32(ops, off + 4); double x = rd(ops, off + 8); uint32_t fe = ru32(ops, off + 16);
                switch (type) {
                    case 0: v.addWeight(id, x); break;
                    case 1: v.addIfNotExist(id, x); break;
                    case 2: v.normalize(DBoW2::L1); break;
                    case 3: fv.addFeature(id, fe); break;
                    case 4: dumpBow(o, v, fv); wd(o, voc.score(v, prev)); prev = v; v.clear(); fv.clear(); break;
                }
            }
            fclose(o);
        }
        return 0;
    }
    fprintf(stderr, "oracle: bad arguments\n");
    return 1;
}
