// A random generator of ORB-SLAM3's own, giving the numbers rand() gives on Linux (glibc).
//
// ORB-SLAM3 draws the samples of its RANSAC from the C library's rand(), seeded once with
// 0. That generator is shared by the whole process. On macOS and iOS something else in the
// process draws from it too, a varying number of times, so two runs on the same input got
// different samples and built different first maps; on Linux they do not. With a generator
// that nothing else touches the runs repeat, and with glibc's algorithm the samples are the
// ones the Linux build gets.
//
// glibc's rand(): an additive feedback generator over 34 words (TYPE_3 of random_r),
// seeded by a Lehmer step, the first 310 outputs dropped.
#pragma once
#include <cstdint>
#include <mutex>

namespace orbslam3_rand {

inline std::mutex& guard() { static std::mutex m; return m; }
inline uint32_t* state() { static uint32_t r[34]; return r; }
inline int& position() { static int i = 0; return i; }

inline uint32_t step() {
    uint32_t* r = state();
    int& i = position();
    // r[i] becomes r[i-31] + r[i-3], on a ring of 34 words.
    uint32_t v = r[(i + 3) % 34] + r[(i + 31) % 34];
    r[i] = v;
    i = (i + 1) % 34;
    return v;
}

inline void seedLocked(unsigned int seed) {
    uint32_t* r = state();
    if (seed == 0) seed = 1;
    r[0] = seed;
    for (int i = 1; i < 31; ++i) {
        long hi = (long)(int32_t)r[i - 1] / 127773, lo = (long)(int32_t)r[i - 1] % 127773;
        long word = 16807 * lo - 2836 * hi;
        if (word < 0) word += 2147483647;
        r[i] = (uint32_t)word;
    }
    for (int i = 31; i < 34; ++i) r[i] = r[i - 31];
    position() = 0;
    for (int i = 0; i < 310; ++i) step();
}

inline void seed(unsigned int s) { std::lock_guard<std::mutex> lock(guard()); seedLocked(s); }

/// 0 to 2147483647, as rand() on Linux.
inline int next() {
    std::lock_guard<std::mutex> lock(guard());
    static bool seeded = false;
    if (!seeded) { seedLocked(1); seeded = true; }
    return (int)(step() >> 1);
}

const int maximum = 2147483647;

}  // namespace orbslam3_rand
