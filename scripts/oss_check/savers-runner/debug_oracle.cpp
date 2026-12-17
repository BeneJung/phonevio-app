// debug_oracle.cpp (phonevio, OrbSlamSwift verification, unit "savers-runner"): steps 1-6 of
// System::SaveDebugData (src/System.cc, 4452a3c) copied verbatim, the members of mpLocalMapper replaced by a
// struct of the same Eigen types (LocalMapping.h: MatrixXd mcovInertial, Matrix3d mRwg, Vector3d mbg / mba,
// double mScale / mInitTime / mCostTime, unsigned int mInitSect). Step 0 (SaveTrajectoryEuRoC) is not here:
// the saver's own check covers it. One SaveDebugData call per line of the input file (written by
// `saver_check debug`), in the current directory, with ios_base::app as the C++:
//   <mInitSect> <initIdx> <mScale> <mRwg 9, row-major> <mCostTime> <mbg 3> <mba 3> <rows> <cols>
//   <mcovInertial rows*cols, row-major> <mInitTime>          (doubles as 16-digit hex bit patterns)
// Note what the verbatim copy keeps: one ofstream f for all six files, so the setprecision(15) of step 5
// still holds in step 6 when step 5 wrote a number.
#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <string>
#include <cstdint>
#include <cstring>
#include <Eigen/Core>
using namespace std;

struct LM {
    Eigen::MatrixXd mcovInertial;
    Eigen::Matrix3d mRwg;
    Eigen::Vector3d mbg;
    Eigen::Vector3d mba;
    double mScale;
    double mInitTime;
    double mCostTime;
    unsigned int mInitSect;
};

static void SaveDebugData(LM* mpLocalMapper, const int &initIdx)
{
    // 1. Save scale
    ofstream f;
    f.open("init_Scale_" + to_string(mpLocalMapper->mInitSect) + ".txt", ios_base::app);
    f << fixed;
    f << mpLocalMapper->mScale << endl;
    f.close();

    // 2. Save gravity direction
    f.open("init_GDir_" +to_string(mpLocalMapper->mInitSect)+ ".txt", ios_base::app);
    f << fixed;
    f << mpLocalMapper->mRwg(0,0) << "," << mpLocalMapper->mRwg(0,1) << "," << mpLocalMapper->mRwg(0,2) << endl;
    f << mpLocalMapper->mRwg(1,0) << "," << mpLocalMapper->mRwg(1,1) << "," << mpLocalMapper->mRwg(1,2) << endl;
    f << mpLocalMapper->mRwg(2,0) << "," << mpLocalMapper->mRwg(2,1) << "," << mpLocalMapper->mRwg(2,2) << endl;
    f.close();

    // 3. Save computational cost
    f.open("init_CompCost_" +to_string(mpLocalMapper->mInitSect)+ ".txt", ios_base::app);
    f << fixed;
    f << mpLocalMapper->mCostTime << endl;
    f.close();

    // 4. Save biases
    f.open("init_Biases_" +to_string(mpLocalMapper->mInitSect)+ ".txt", ios_base::app);
    f << fixed;
    f << mpLocalMapper->mbg(0) << "," << mpLocalMapper->mbg(1) << "," << mpLocalMapper->mbg(2) << endl;
    f << mpLocalMapper->mba(0) << "," << mpLocalMapper->mba(1) << "," << mpLocalMapper->mba(2) << endl;
    f.close();

    // 5. Save covariance matrix
    f.open("init_CovMatrix_" +to_string(mpLocalMapper->mInitSect)+ "_" +to_string(initIdx)+".txt", ios_base::app);
    f << fixed;
    for(int i=0; i<mpLocalMapper->mcovInertial.rows(); i++)
    {
        for(int j=0; j<mpLocalMapper->mcovInertial.cols(); j++)
        {
            if(j!=0)
                f << ",";
            f << setprecision(15) << mpLocalMapper->mcovInertial(i,j);
        }
        f << endl;
    }
    f.close();

    // 6. Save initialization time
    f.open("init_Time_" +to_string(mpLocalMapper->mInitSect)+ ".txt", ios_base::app);
    f << fixed;
    f << mpLocalMapper->mInitTime << endl;
    f.close();
}

static double rd(istream& in) { uint64_t b; in >> hex >> b; double d; memcpy(&d, &b, 8); return d; }

int main(int argc, char** argv) {
    if (argc < 2) { cerr << "usage: debug_oracle <cases file>   (writes the init_* files into the current directory)" << endl; return 1; }
    ifstream in(argv[1]);
    string line;
    while (getline(in, line)) {
        if (line.empty()) continue;
        istringstream ss(line);
        LM lm;
        int idx, rows, cols;
        ss >> dec >> lm.mInitSect >> idx;
        lm.mScale = rd(ss);
        for (int r = 0; r < 3; r++) for (int c = 0; c < 3; c++) lm.mRwg(r, c) = rd(ss);
        lm.mCostTime = rd(ss);
        for (int k = 0; k < 3; k++) lm.mbg(k) = rd(ss);
        for (int k = 0; k < 3; k++) lm.mba(k) = rd(ss);
        ss >> dec >> rows >> cols;
        lm.mcovInertial.resize(rows, cols);
        for (int r = 0; r < rows; r++) for (int c = 0; c < cols; c++) lm.mcovInertial(r, c) = rd(ss);
        lm.mInitTime = rd(ss);
        SaveDebugData(&lm, idx);
    }
    return 0;
}
