// fmt_oracle.cpp (phonevio, OrbSlamSwift verification, unit "savers-runner"): the ostream code of
// System::SaveTrajectoryTUM / SaveKeyFrameTrajectoryTUM / SaveTrajectoryEuRoC / SaveTrajectoryKITTI,
// copied from src/System.cc (f << fixed; f << setprecision(6) << t << " " << setprecision(9) << ...),
// applied to the numbers (bit patterns) in the file given as argument. Lines of the input:
//   tum <time bits> <x y z qx qy qz qw float bits>     -> TUM line, time 6 / pose 9 digits (frames)
//   euroc <time bits> <7 float bits>                     -> same with the time as given (1e9*t already)
//   kf <time bits> <7 float bits>                        -> keyframe TUM: pose 7 digits
//   kitti <12 float bits: R row-major r00 r01 r02 r10 ... r22, then tx ty tz>
// Output: the text lines the C++ writes.
#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <cstdint>
#include <cstring>
using namespace std;
static float f32(uint32_t b) { float f; memcpy(&f, &b, 4); return f; }
static double f64(uint64_t b) { double d; memcpy(&d, &b, 8); return d; }
int main(int argc, char** argv) {
    ifstream in(argv[1]);
    string kind;
    cout << fixed;
    while (in >> kind) {
        if (kind == "kitti") {
            uint32_t b[12];
            for (int i = 0; i < 12; i++) in >> hex >> b[i];
            float R[9], t[3];
            for (int i = 0; i < 9; i++) R[i] = f32(b[i]);
            for (int i = 0; i < 3; i++) t[i] = f32(b[9 + i]);
            cout << setprecision(9) << R[0] << " " << R[1] << " " << R[2] << " " << t[0] << " " <<
                    R[3] << " " << R[4] << " " << R[5] << " " << t[1] << " " <<
                    R[6] << " " << R[7] << " " << R[8] << " " << t[2] << endl;
        } else {
            uint64_t tb; uint32_t b[7];
            in >> hex >> tb;
            for (int i = 0; i < 7; i++) in >> hex >> b[i];
            double tm = f64(tb);
            float x = f32(b[0]), y = f32(b[1]), z = f32(b[2]), qx = f32(b[3]), qy = f32(b[4]), qz = f32(b[5]), qw = f32(b[6]);
            if (kind == "kf")
                cout << setprecision(6) << tm << setprecision(7) << " " << x << " " << y << " " << z << " " << qx << " " << qy << " " << qz << " " << qw << endl;
            else
                cout << setprecision(6) << tm << " " << setprecision(9) << x << " " << y << " " << z << " " << qx << " " << qy << " " << qz << " " << qw << endl;
        }
    }
    return 0;
}
