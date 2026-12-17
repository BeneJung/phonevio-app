// Example oracle (phonevio, OrbSlamSwift verification): prints values of ORB-SLAM3 functions for
// the Swift port to compare with.  scripts/oss_oracle/build_oracle.sh <this file> <output>
#include "ImuTypes.h"
#include "G2oTypes.h"
#include "Thirdparty/g2o/g2o/types/sim3.h"
#include "Thirdparty/DBoW2/DUtils/Random.h"
#include <cstdio>
int main(){
  Eigen::Matrix3f J = ORB_SLAM3::IMU::RightJacobianSO3(0.1f,0.2f,0.3f);
  Eigen::Matrix3d E = ORB_SLAM3::ExpSO3(0.1,0.2,0.3);
  g2o::Vector7d u; u << 0.1,0.2,0.3,1,2,3,0.5; g2o::Sim3 S(u);
  DUtils::Random::SeedRandOnce(0);
  std::printf("%.9g %.17g %.17g %d\n", J(0,1), E(2,0), S.scale(), DUtils::Random::RandomInt(0,99));
}
