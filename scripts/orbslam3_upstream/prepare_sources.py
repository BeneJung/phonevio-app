#!/usr/bin/env python3
"""Copies the ORB-SLAM3 sources out of the pinned upstream checkout (4452a3c) and applies the
changes a headless Mac build needs. The upstream checkout itself is left untouched.

    scripts/orbslam3_upstream/prepare_sources.py   (work folder: $ORBSLAM3_UPSTREAM_WORK or ~/.orbslam3-upstream)

The SLAM code stays upstream's. The changes (README.md in this folder has the full list):
  - Viewer.cc and MapDrawer.cc are replaced by stubs/ (no Pangolin, no OpenGL).
  - System.cc: saving and loading the atlas to a file is removed (it needs Boost archives
    and OpenSSL's MD5); a settings file that asks for it gets a message instead.
  - LoopClosing.cc: one debugging branch reads and writes an image file; pointed at
    functions that do nothing (no highgui).
  - g2o's config.h is written out (CMake would generate it).
  - g2o's strExpandFilename (unused) no longer calls wordexp().
  - DUtils::Random draws from a generator of its own that gives the numbers of glibc's rand()
    (stubs/linux_rand.h): on macOS the process-wide rand() is also used by system code, which
    made runs differ; with it the samples are those of a Linux build.
  - Tracking: members the constructor leaves unset get the zero they have on Linux (reading them
    unset is undefined; on macOS mFastInit read as whatever was in memory).
  - ORB-SLAM3's own threads are started with a stack as large as on Linux (stubs/big_stack.h):
    a macOS thread other than the main one gets 512 kB.
Additions, used by the C interface (api/) and the checks:
  - System.h: GetAtlas(), WaitForThreads(seconds), Release().
  - DBoW2 vocabulary: a binary file form next to the text one (a third of the size, loads in a
    fraction of the time); System.cc takes it when the file name ends in ".bin".
"""
import os
import shutil
import subprocess
from pathlib import Path

here = Path(__file__).resolve().parent
work = Path(os.environ.get("ORBSLAM3_UPSTREAM_WORK", Path.home() / ".orbslam3-upstream"))
up = work / "upstream" / "ORB_SLAM3"
# Prepared in a folder of its own and then copied over what is there, file by file and only
# where the content differs: unchanged files keep their time, so they are not compiled again.
final = work / "src"
stage = work / "src.new"
if stage.exists():
    shutil.rmtree(stage)
out = stage / "ORB_SLAM3"
for part in ("src", "include", "Thirdparty/DBoW2", "Thirdparty/g2o", "Thirdparty/Sophus/sophus"):
    shutil.copytree(up / part, out / part)


def edit(path, pairs):
    p = out / path
    s = p.read_text(errors="surrogateescape")
    for a, b in pairs:
        assert s.count(a) == 1, (path, a, s.count(a))
        s = s.replace(a, b)
    p.write_text(s, errors="surrogateescape")


for name in ("Viewer.cc", "MapDrawer.cc"):
    shutil.copy(here / "stubs" / name, out / "src" / name)
shutil.copy(here / "stubs" / "highgui_stub.cc", out / "src" / "highgui_stub.cc")

s = (out / "src/System.cc").read_text()
for line in ("#include <openssl/md5.h>\n", "#include <boost/archive/text_iarchive.hpp>\n",
             "#include <boost/archive/text_oarchive.hpp>\n", "#include <boost/archive/binary_iarchive.hpp>\n",
             "#include <boost/archive/binary_oarchive.hpp>\n", "#include <boost/archive/xml_iarchive.hpp>\n",
             "#include <boost/archive/xml_oarchive.hpp>\n"):
    assert s.count(line) == 1, line
    s = s.replace(line, "")
a = s.index("void System::SaveAtlas(int type){")
b = s.rindex("} //namespace ORB_SLAM")
s = s[:a] + '''// Saving and loading the atlas to a file is not part of this build (see scripts/orbslam3_upstream/prepare_sources.py of the PhoneVIO app).
void System::SaveAtlas(int){
    if(!mStrSaveAtlasToFile.empty())
        cout << "This build of ORB-SLAM3 cannot save the atlas to a file; nothing written." << endl;
}

bool System::LoadAtlas(int)
{
    cout << "This build of ORB-SLAM3 cannot load an atlas from a file." << endl;
    return false;
}

string System::CalculateCheckSum(string, int)
{
    return string();
}

''' + s[b:]
(out / "src/System.cc").write_text(s)

edit("src/LoopClosing.cc", [
    ("cv::Mat imLeft = cv::imread(strNameFile, CV_LOAD_IMAGE_UNCHANGED);", "cv::Mat imLeft = orbslam3_stub::imread(strNameFile, CV_LOAD_IMAGE_UNCHANGED);"),
    ("cv::imwrite(namefile, imLeft);", "orbslam3_stub::imwrite(namefile, imLeft);"),
])

# ORB-SLAM3's own threads get a stack as on Linux (see stubs/big_stack.h).
shutil.copy(here / "stubs" / "big_stack.h", out / "include/big_stack.h")
edit("src/System.cc", [
    ("mptLocalMapping = new thread(&ORB_SLAM3::LocalMapping::Run,mpLocalMapper);",
     "mptLocalMapping = new thread([this]{ orbslam3_stack::run([this]{ mpLocalMapper->Run(); }); });"),
    ("mptLoopClosing = new thread(&ORB_SLAM3::LoopClosing::Run, mpLoopCloser);",
     "mptLoopClosing = new thread([this]{ orbslam3_stack::run([this]{ mpLoopCloser->Run(); }); });"),
    ('#include "System.h"\n', '#include "System.h"\n#include "big_stack.h"\n'),
])
edit("src/LoopClosing.cc", [
    ("mpThreadGBA = new thread(&LoopClosing::RunGlobalBundleAdjustment, this, pLoopMap, mpCurrentKF->mnId);",
     "mpThreadGBA = new thread([this, m = pLoopMap, id = mpCurrentKF->mnId]{ orbslam3_stack::run([=]{ RunGlobalBundleAdjustment(m, id); }); });"),
    ("mpThreadGBA = new thread(&LoopClosing::RunGlobalBundleAdjustment,this, pMergeMap, mpCurrentKF->mnId);",
     "mpThreadGBA = new thread([this, m = pMergeMap, id = mpCurrentKF->mnId]{ orbslam3_stack::run([=]{ RunGlobalBundleAdjustment(m, id); }); });"),
    ('#include "LoopClosing.h"\n', '#include "LoopClosing.h"\n#include "big_stack.h"\n'),
])

# g2o expands file names with wordexp(), which iOS does not have. ORB-SLAM3 never calls it.
edit("Thirdparty/g2o/g2o/stuff/string_tools.cpp", [
    ("#include <wordexp.h>\n", ""),
    ("""#if (defined (UNIX) || defined(CYGWIN)) && !defined(ANDROID)
  string result = filename;
  wordexp_t p;
""", """#if 0
  string result = filename;
  wordexp_t p;
"""),
    ("""  (void) filename;
  std::cerr << "WARNING: " << __PRETTY_FUNCTION__ << " not implemented" << std::endl;
  return std::string();""", "  return filename;"),
])

# A random generator of its own, with the numbers of Linux (see stubs/linux_rand.h).
shutil.copy(here / "stubs" / "linux_rand.h", out / "Thirdparty/DBoW2/DUtils/linux_rand.h")
edit("Thirdparty/DBoW2/DUtils/Random.cpp", [
    ('#include "Timestamp.h"\n', '#include "Timestamp.h"\n#include "linux_rand.h"\n'),
    ("\tsrand((unsigned)time.getFloatTime()); ", "\torbslam3_rand::seed((unsigned)time.getFloatTime()); "),
    ("\tsrand(seed); ", "\torbslam3_rand::seed(seed); "),
    ("return int(((double)rand()/((double)RAND_MAX + 1.0)) * d) + min;",
     "return int(((double)orbslam3_rand::next()/((double)orbslam3_rand::maximum + 1.0)) * d) + min;"),
])
edit("Thirdparty/DBoW2/DUtils/Random.h", [
    ("#include <cstdlib>\n", '#include <cstdlib>\n#include "linux_rand.h"\n'),
    ("return (T)rand()/(T)RAND_MAX;", "return (T)orbslam3_rand::next()/(T)orbslam3_rand::maximum;"),
])

# Tracking never gives some of its members a value. mFastInit is the one that matters: it is
# set only by the reader of the old settings format, and with the current format it is read
# unset in the monocular-inertial initialisation, where it decides whether to wait for
# enough acceleration. On Linux fresh memory is zero, so it reads as false and the wait
# applies; on macOS and iOS it reads as whatever was there, mostly true, and the map was
# started too early. Found with valgrind on the Linux build (one read of unset memory, in
# Tracking::Track). All of these get the zero they have in practice on Linux.
edit("src/Tracking.cc", [
    ("""{
    // Load camera parameters from settings file
    if(settings){""", """{
    mFastInit = false;
    mbSetInit = false;
    mnFirstImuFrameId = 0;
    mTimeStampLost = 0;
    mnMatchesInliers = 0;
    mnLastKeyFrameId = 0;
    mnLastInitFrameId = 0;
    mpReferenceKF = static_cast<KeyFrame*>(NULL);

    // Load camera parameters from settings file
    if(settings){"""),
])

edit("include/System.h", [
    ("    int GetTrackingState();\n", "    int GetTrackingState();\n    Atlas* GetAtlas() { return mpAtlas; }\n"
     "    // Added for this build, see the end of System.cc.\n"
     "    bool WaitForThreads(double seconds);\n    void Release();\n"),
])
# Shutdown() asks the two threads to finish and returns at once (the wait is commented out
# upstream), and System has no destructor. Two functions for the C interface: one waits for
# the threads, so that the map is read when nobody changes it any more, and one gives back
# the memory: the vocabulary (the largest part by far), the keyframe database, and the
# keyframes and points still in the maps.
s = (out / "src/System.cc").read_text()
end = "} //namespace ORB_SLAM"
assert s.count(end) == 1
s = s.replace(end, """bool System::WaitForThreads(double seconds)
{
    for(int i=0; i<int(seconds*200); i++)
    {
        if(mpLocalMapper->isFinished() && mpLoopCloser->isFinished() && !mpLoopCloser->isRunningGBA())
            return true;
        usleep(5000);
    }
    return false;
}

void System::Release()
{
    // Only with the threads at rest: otherwise everything stays, as upstream leaves it.
    if(!mbShutDown || !WaitForThreads(2))
        return;
    if(mptLocalMapping && mptLocalMapping->joinable()) mptLocalMapping->join();
    if(mptLoopClosing && mptLoopClosing->joinable()) mptLoopClosing->join();
    delete mptLocalMapping; mptLocalMapping = NULL;
    delete mptLoopClosing; mptLoopClosing = NULL;
    if(mpAtlas)
    {
        for(Map* pMap : mpAtlas->GetAllMaps())
        {
            for(KeyFrame* pKF : pMap->GetAllKeyFrames()) delete pKF;
            for(MapPoint* pMP : pMap->GetAllMapPoints()) delete pMP;
        }
    }
    delete mpKeyFrameDatabase; mpKeyFrameDatabase = NULL;
    delete mpVocabulary; mpVocabulary = NULL;
}

""" + end)
(out / "src/System.cc").write_text(s)

s = (out / "src/System.cc").read_text()
load = "bool bVocLoad = mpVocabulary->loadFromTextFile(strVocFile);"
assert s.count(load) == 2
s = s.replace(load, "bool bVocLoad = (strVocFile.size() > 4 && strVocFile.compare(strVocFile.size() - 4, 4, \".bin\") == 0)\n"
                    "            ? mpVocabulary->loadFromBinaryFile(strVocFile) : mpVocabulary->loadFromTextFile(strVocFile);")
(out / "src/System.cc").write_text(s)

edit("Thirdparty/DBoW2/DBoW2/TemplatedVocabulary.h", [
    ("  bool loadFromTextFile(const std::string &filename);\n",
     "  bool loadFromTextFile(const std::string &filename);\n\n"
     "  /// The same vocabulary in a binary file (added for this build): header, then per node\n"
     "  /// its parent, whether it is a word, its descriptor and its weight.\n"
     "  bool loadFromBinaryFile(const std::string &filename);\n"
     "  bool saveToBinaryFile(const std::string &filename) const;\n"),
    ("template<class TDescriptor, class F>\nvoid TemplatedVocabulary<TDescriptor,F>::saveToTextFile(const std::string &filename) const\n",
     """template<class TDescriptor, class F>
bool TemplatedVocabulary<TDescriptor,F>::saveToBinaryFile(const std::string &filename) const
{
    std::ofstream f(filename.c_str(), std::ios::binary);
    if(!f.good()) return false;
    const char magic[8] = {'D','B','O','W','B','I','N','1'};
    f.write(magic, 8);
    int32_t head[5] = {(int32_t)m_k, (int32_t)m_L, (int32_t)m_scoring, (int32_t)m_weighting, (int32_t)m_nodes.size()};
    f.write((const char*)head, sizeof(head));
    for(size_t i=1; i<m_nodes.size(); i++)
    {
        const Node& node = m_nodes[i];
        int32_t parent = (int32_t)node.parent;
        // A word exactly where the text loader made one.
        uint8_t word = (node.word_id < m_words.size() && m_words[node.word_id] == &node) ? 1 : 0;
        double weight = (double)node.weight;
        f.write((const char*)&parent, 4);
        f.write((const char*)&word, 1);
        f.write((const char*)node.descriptor.template ptr<unsigned char>(), F::L);
        f.write((const char*)&weight, 8);
    }
    return f.good();
}

// --------------------------------------------------------------------------

template<class TDescriptor, class F>
bool TemplatedVocabulary<TDescriptor,F>::loadFromBinaryFile(const std::string &filename)
{
    std::ifstream f(filename.c_str(), std::ios::binary);
    if(!f.good()) return false;
    char magic[8];
    f.read(magic, 8);
    if(std::string(magic, 8) != "DBOWBIN1") return false;
    int32_t head[5];
    f.read((char*)head, sizeof(head));
    m_k = head[0]; m_L = head[1];
    if(m_k<0 || m_k>20 || m_L<1 || m_L>10 || head[2]<0 || head[2]>5 || head[3]<0 || head[3]>3 || head[4]<1) return false;
    m_scoring = (ScoringType)head[2];
    m_weighting = (WeightingType)head[3];
    createScoringObject();

    m_words.clear();
    m_nodes.clear();
    // All nodes at once: the words point into this array, so it must not move afterwards.
    m_nodes.resize(head[4]);
    m_words.reserve(pow((double)m_k, (double)m_L + 1));
    m_nodes[0].id = 0;
    for(int nid=1; nid<head[4]; nid++)
    {
        int32_t parent; uint8_t word; double weight;
        f.read((char*)&parent, 4);
        f.read((char*)&word, 1);
        m_nodes[nid].descriptor.create(1, F::L, CV_8U);
        f.read((char*)m_nodes[nid].descriptor.template ptr<unsigned char>(), F::L);
        f.read((char*)&weight, 8);
        if(!f.good() || parent < 0 || parent >= head[4]) return false;
        m_nodes[nid].id = nid;
        m_nodes[nid].parent = parent;
        m_nodes[nid].weight = weight;
        m_nodes[parent].children.push_back(nid);
        if(word)
        {
            m_nodes[nid].word_id = m_words.size();
            m_words.push_back(&m_nodes[nid]);
        }
    }
    return true;
}

// --------------------------------------------------------------------------

template<class TDescriptor, class F>
void TemplatedVocabulary<TDescriptor,F>::saveToTextFile(const std::string &filename) const
"""),
])

# The stand-in headers and the C interface go along, so that every path the compiler sees is
# free of spaces (this repository may live in a folder whose name has some).
for part in ("shims", "api"):
    target = stage / part
    if (here / part).exists():
        shutil.copytree(here / part, target)

(out / "Thirdparty/g2o/config.h").write_text(
    "#ifndef G2O_CONFIG_H\n#define G2O_CONFIG_H\n#ifdef EIGEN_DEFAULT_TO_ROW_MAJOR\n"
    "#  error \"g2o requires column major Eigen matrices\"\n#endif\n#endif\n")

final.mkdir(parents=True, exist_ok=True)
subprocess.run(["rsync", "-rc", "--delete", f"{stage}/", f"{final}/"], check=True)
shutil.rmtree(stage)
print("sources prepared in", final)
