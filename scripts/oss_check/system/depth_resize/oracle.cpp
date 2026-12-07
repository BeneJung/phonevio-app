#include <opencv2/imgproc.hpp>
#include <cstdio>
#include <cstdlib>
#include <vector>
// resize_oracle <out file>: cases (type 0 = 16U, 1 = 32F) x sizes; writes sw sh dw dh type, input, output
int main(int argc, char** argv) {
    FILE* f = fopen(argv[1], "wb");
    struct C { int sw, sh, dw, dh; };
    std::vector<C> cs = {{256,192,640,480},{640,480,256,192},{256,192,256,192},{1920,1440,480,360},{480,360,1920,1440},
        {256,192,333,251},{333,251,256,192},{100,80,99,79},{17,13,40,29},{8,6,5,3},{640,480,320,240},{320,240,640,480},{3,2,7,5}};
    unsigned long long s = 12345;
    auto rnd = [&]() { s = s * 6364136223846793005ULL + 1442695040888963407ULL; return (unsigned)(s >> 33); };
    for (auto c : cs) for (int type = 0; type < 2; type++) {
        cv::Mat src(c.sh, c.sw, type ? CV_32F : CV_16U), dst;
        for (int y = 0; y < c.sh; y++) for (int x = 0; x < c.sw; x++) {
            if (type) src.at<float>(y, x) = (rnd() % 100000) * 1e-4f * ((rnd() & 7) ? 1.f : 0.f) + (rnd() % 1000) * 1e-3f;
            else src.at<ushort>(y, x) = rnd() % 65536;
        }
        cv::resize(src, dst, cv::Size(c.dw, c.dh));
        int hdr[5] = {c.sw, c.sh, c.dw, c.dh, type};
        fwrite(hdr, 4, 5, f);
        fwrite(src.data, src.elemSize(), (size_t)c.sw * c.sh, f);
        fwrite(dst.data, dst.elemSize(), (size_t)c.dw * c.dh, f);
    }
    fclose(f);
}
