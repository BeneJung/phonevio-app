//
//  lodepng_harness.mm
//  PhoneVIO: the old depth PNG encoder (CCode/PngEncoder.mm + lodepng.cpp) on the Mac
//
//  Encodes raw Float32 depth maps (metres) with Stray Scanner's PngEncoder, unchanged, so
//  that its files can be compared with depthPNG in Helpers/DepthEncoder.swift. Built by run.sh.
//    lodepng_harness list <list file>      each line: in.f32 width height out.png
//    lodepng_harness time <in.f32> <width> <height> <repeats>
//

#import <Foundation/Foundation.h>
#import "PngEncoder.h"
#include <chrono>
#include <cstdio>
#include <vector>

static std::vector<float> readFloats(const char* path, size_t count) {
    std::vector<float> v(count);
    FILE* f = fopen(path, "rb");
    if (!f || fread(v.data(), sizeof(float), count, f) != count) { fprintf(stderr, "cannot read %s\n", path); exit(1); }
    fclose(f);
    return v;
}

int main(int argc, const char* argv[]) {
    @autoreleasepool {
        if (argc == 3 && strcmp(argv[1], "list") == 0) {
            FILE* list = fopen(argv[2], "r");
            char in[4096], out[4096];
            int w, h, n = 0;
            while (fscanf(list, "%4095s %d %d %4095s", in, &w, &h, out) == 4) {
                std::vector<float> depth = readFloats(in, size_t(w) * h);
                PngEncoder* encoder = [[PngEncoder alloc] initWithDepth:depth.data() width:w height:h];
                [[encoder fileContents] writeToFile:[NSString stringWithUTF8String:out] atomically:NO];
                n++;
            }
            printf("lodepng: %d files\n", n);
        } else if (argc == 6 && strcmp(argv[1], "time") == 0) {
            int w = atoi(argv[3]), h = atoi(argv[4]), repeats = atoi(argv[5]);
            std::vector<float> depth = readFloats(argv[2], size_t(w) * h);
            size_t bytes = 0;
            auto start = std::chrono::steady_clock::now();
            for (int i = 0; i < repeats; i++) {
                @autoreleasepool {
                    PngEncoder* encoder = [[PngEncoder alloc] initWithDepth:depth.data() width:w height:h];
                    bytes = [[encoder fileContents] length];
                }
            }
            double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
            printf("lodepng: %.3f ms per frame, %zu bytes\n", ms / repeats, bytes);
        } else {
            fprintf(stderr, "usage: lodepng_harness list <file> | time <in.f32> <w> <h> <repeats>\n");
            return 2;
        }
    }
    return 0;
}
