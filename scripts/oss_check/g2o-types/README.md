# oss_check/g2o-types

Check of the OrbSlamSwift unit "g2o-types" against the original ORB-SLAM3 C++ (the C++ ORB-SLAM3 static
library `~/.orbslam3-upstream/build/macos/liborbslam3.a` with its g2o, Eigen 3.4.0, Sophus, OpenCV 4.10):
`G2oTypes.swift`, `OptimizableTypes.swift`, `G2oStandardTypes.swift` (the stereo / two-camera types of
the former staged `G2oStereoTypes.swift` are merged into these three).

## Run

From the repository root (app/PhoneVIO):

```
scripts/oss_check/g2o-types/build.sh <OrbSlamSwift folder> <outdir> run [n_edges [n_ba]]
# or: build.sh <folder> <outdir>   and later   run.sh <outdir> [n_edges [n_ba]]
```

`<OrbSlamSwift folder>` is `StrayScanner/OrbSlamSwift` or a sandbox copy. Defaults: 3000 random cases
per stereo edge type, 50 small problems per kind. Build about 3 to 4 minutes (four C++ oracles in
parallel, three Swift programs with `-O -wmo`, the app's build mode), run under a minute. The case
files (about 80 MB) are deleted after each step; logs stay in `<outdir>/logs`.

Pass: last line `G2O-TYPES CHECK PASSED`, exit 0. Otherwise `FAILED: <steps>`, exit 1.

## Steps (run.sh)

| Step | Oracle | Swift | Compared | Exactness |
|---|---|---|---|---|
| free | oracle.cpp | main.swift `free` | SO3 helpers of G2oTypes.cc, oplus of every vertex type | bit for bit |
| rec_<r> (8 recordings of code/runs) | oracle.cpp | main.swift `rec` | real camera / IMU of the recording: ImuCamPose, VertexPose(4DoF), inertial, prior, mono, Sim3, 4DoF edges, ConstraintPoseImu | bit for bit (two LAPACK-era tolerances, see main.swift) |
| stereo_random | ../../stereo_edges_check/oracle.cpp | ../../stereo_edges_check/main.swift, built `-wmo` | CAM2 (num_cams > 1 block, VertexPose oplus with two cameras), EdgeStereo, EdgeStereoOnlyPose (+GetHessian), EdgeMono / EdgeMonoOnlyPose with cam_idx 0/1, ...ToBody edges, g2o stereo edges on random + border cases; BA6 / PO / BAI / POI, 10 iterations | edges bit for bit; PO, POI bit for bit; BA6, BAI within max(1e-10, 10 x the 1-ulp input sensitivity) |
| stereo_real | oracle_ext.cpp | same as stereo_random | the same records and problems on REAL data (below), stereo_edges_check's border cases prepended (its branch counters require every Huber / depth regime) | same |
| camf_real | oracle_ext.cpp | main.swift `camf` | Swift Frame / KeyFrame(F, Map, nil) with a real frame's stored pose, Tbc, noise, cameras, Trl, mbf: ImuCamPose(Frame), ImuCamPose(KeyFrame) with one and two cameras, Project / ProjectStereo / isDepthPositive for camera 0 and 1, VertexPose oplus | bit for bit |

### Real data (oracle_ext.cpp)

- EuRoC MH_01_easy and V1_01_easy with `Examples/Stereo-Inertial/EuRoC.yaml` (IMU_STEREO), images
  rectified with Settings' maps (as System::TrackStereo); TUM-VI room1_512 with
  `Examples/Stereo-Inertial/TUM-VI.yaml` (two KannalaBrandt8 cameras, CLAHE as
  stereo_inertial_tum_vi.cc).
- 3 windows of 5 frames (offsets 0, 3, 6, 9, 12) per sequence, built by the C++ Frame constructors
  with the IMU calibration Tracking builds; poses from the C++ reference runs
  `~/.orbslam3-upstream/reference/stereo_inertial_*/<seq>/run1` (Twb, Tcw = (Twb Tbc)^-1).
- Points: the anchor frame's stereo points (UnprojectStereo / UnprojectStereoFishEye, float);
  observations in later frames: keypoint near the projection with the smallest descriptor distance
  (<= 50). Information from mvInvLevelSigma2 of the octave, Huber deltas sqrt(5.991) / sqrt(7.815).
  Median reprojection error of the reference poses: 0.2 px (MH_01), 0.8 px (V1_01), 1.2 px (room1).
- EuRoC has no second camera in ORB-SLAM3; its CAM2 / two-camera CAMF records add the rectified right
  camera (same Pinhole, Trl = (I, (-b, 0, 0))), so EdgeMono(1) and the second camera of ImuCamPose
  also run on real right coordinates (uR, v).

## Result (4 Dec 2026, sandbox copy of the live folder after the layer-1 extensions)

`G2O-TYPES CHECK PASSED`, exit 0.

- free and the 8 recordings: all identical.
- stereo_random (3000 cases per type, 12004 two-camera poses, 50 problems per kind): every edge value
  identical; PO, POI identical; BA6 max rel 3.2e-6 (points; 1-ulp sensitivity 5.1e-6), BAI 5.7e-11
  (points; 9.6e-11).
- stereo_real (20766 real edge records: 49 frames' CAM2, 2393 VST / VSTP, 6495 VMO, 4246 VMOP, 672
  TB / TBP, 2285 SS / SSP; 9 problems per kind): every edge value identical; PO, POI identical; BA6
  max rel 7.8e-8 (points; 1-ulp sensitivity 6.1e-8), BAI 3.7e-12 (points; 2.7e-12).
- camf_real (30 one-camera, 45 two-camera records): identical.

The BA6 / BAI differences come from the solver's Schur complement products (PORTING.md section 5),
not from these types: the robust chi2 before the run, the iteration counts and every edge evaluation
are bit-identical, and the problems without a Schur complement (PO, POI) are bit-identical after 10
iterations.

Mutation test: ImuCamPose::ProjectStereo with `uv.x - bf * invZ` unfused instead of the contracted
`pc(0) - bf*invZ` of the C++ fails camf_real (29 values, 1 ulp) and stereo_real (EdgeStereo /
EdgeStereoOnlyPose errors, chi2, rho; robust chi2 before of BAI / POI).
