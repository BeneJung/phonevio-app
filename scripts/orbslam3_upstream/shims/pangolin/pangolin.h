// Stand-in for Pangolin, the viewer library of ORB-SLAM3. This build has no viewer; only
// the one type that appears in ORB-SLAM3's headers is declared.
#pragma once
#include <unistd.h>

// Pangolin brings the OpenGL types along; Map.h keeps a thumbnail in one of them.
typedef unsigned char GLubyte;

namespace pangolin {
struct OpenGlMatrix {
    double m[16];
    void SetIdentity() {
        for (int i = 0; i < 16; ++i) m[i] = (i % 5 == 0) ? 1.0 : 0.0;
    }
};
}  // namespace pangolin
