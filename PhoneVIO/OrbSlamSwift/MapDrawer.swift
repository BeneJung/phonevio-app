//
//  MapDrawer.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of the data part of ORB-SLAM3's MapDrawer (src/MapDrawer.cc, include/MapDrawer.h of
//  the upstream ORB-SLAM3, commit 4452a3c; README.md E13a): newParameterLoader (sizes and line widths), SetCurrentCameraPose,
//  SetReferenceKeyFrame and what DrawMapPoints / DrawKeyFrames / DrawCurrentCamera read: all and
//  reference map points of the current map, the keyframes with their colours (msOptKFs /
//  msFixedKFs of the last local BA, mnOriginMapId), the covisibility graph (weight >= 100), the
//  spanning tree, the loop edges, the inertial chain (mNextKF) and the other maps of the atlas.
//  Changes: no OpenGL (pangolin). Each Draw* becomes a function that returns value types
//  (MapDrawerSnapshot) which the app draws (E13b, not in OrbSlamSwift). The snapshot holds
//  positions and ids, never references into the map. GetCurrentOpenGLCameraMatrix returns the
//  4 x 4 column-major matrices as [Float].
//  - Order: map points, keyframes and loop edges come in mnId order (the C++ iterates std::set<MapPoint*> /
//    std::set<KeyFrame*> in pointer order, PORTING.md section 4); covisibility edges in GetCovisiblesByWeight order.
//  - Threads: as in the C++ the map is read through its locked getters. Unlike the C++ (which reads them with no
//    lock), msOptKFs / msFixedKFs are read under Map.mMutexMap and only when bDrawKF && bDrawOptLba (the only case
//    that uses them; the local BAs assign them whole under that lock), and mNextKF under
//    KeyFrame.mMutexInertialLinks (KeyFrameCulling / CreateNewKeyFrame write it under it). Map.GetAllMapPoints /
//    GetAllKeyFrames / GetReferenceMapPoints return copies with storage of their own in threads mode
//    (cppUnsharedCopy, Map.swift). Fixes of the layer-4 integration: a viewer thread calling Snapshot crashed in
//    threads mode (SIGSEGV in Snapshot / swift_release_dealloc after 64 s of mono MH_01) and Thread Sanitizer
//    (a run made while the port was written) reported Snapshot against EraseMapPoint / EraseKeyFrame,
//    KeyFrameCulling, CreateNewKeyFrame and the local BA. In the sequential mode (OrbSlamOptions.threads off) the
//    locks do nothing: call Snapshot on the thread that calls System.Track* (e.g. after it returns) or serialise
//    the two.
//  Checked while the port was written (that check is not among scripts/oss_check): upstream MapDrawer.cc compiled
//  with a recording GL, on the dumped atlas of 5 real runs plus synthetic changes (points, reference points,
//  keyframes with colours and line widths for the 16 flag combinations, the three graph categories, the inertial
//  edges, the other maps, the camera matrix): identical.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation

/// A keyframe as DrawKeyFrames draws it.
struct MapDrawerKeyFrame {
    var id: Int
    var originMapId: Int
    /// Twc of the keyframe (camera to world)
    var Twc: Matrix4f
    /// msOptKFs / msFixedKFs of the last local BA (bDrawOptLba colours)
    var optimisedInLastBA: Bool
    var fixedInLastBA: Bool
    /// The keyframe has no parent (the first keyframe of its map): DrawKeyFrames draws it red with a
    /// line width of mKeyFrameLineWidth * 5, whatever the other colour rules say.
    var isFirstKF = false
}

/// What MapDrawer's Draw* functions read, copied at the time of the call (E13a).
struct MapDrawerSnapshot {
    /// DrawMapPoints: all points of the current map that are not reference points (black) ...
    var mapPoints: [Vector3f] = []
    /// ... and the reference points (red)
    var referencePoints: [Vector3f] = []
    var keyFrames: [MapDrawerKeyFrame] = []
    /// Covisibility (weight >= 100), spanning tree, loop and inertial edges: pairs of camera centres
    var covisibilityEdges: [(Vector3f, Vector3f)] = []
    var spanningTreeEdges: [(Vector3f, Vector3f)] = []
    var loopEdges: [(Vector3f, Vector3f)] = []
    var inertialEdges: [(Vector3f, Vector3f)] = []
    /// Keyframes of the other maps of the atlas (drawn when bDrawKF)
    var otherMapKeyFrames: [MapDrawerKeyFrame] = []
    /// mCameraPose (Twc of the current frame: SetCurrentCameraPose stores Tcw.inverse(), as the C++)
    var currentCameraTwc = Sophus.SE3f()
    init() {}
}

/// MapDrawer (data only).
final class MapDrawer {
    weak var mpAtlas: Atlas?
    var mKeyFrameSize: Float = 0
    var mKeyFrameLineWidth: Float = 0
    var mGraphLineWidth: Float = 0
    var mPointSize: Float = 0
    var mCameraSize: Float = 0
    var mCameraLineWidth: Float = 0
    /// Twc of the current frame (camera to world): SetCurrentCameraPose stores the inverse of the Tcw it gets.
    var mCameraPose = Sophus.SE3f()
    /// std::mutex mMutexCamera (E9)
    let mMutexCamera = CppMutex()
    /// The mfFrameColors of MapDrawer.h (one colour per map, by mnOriginMapId % 6)
    let mfFrameColors: [[Float]] = [[0, 0, 1], [0.8, 0.4, 1], [1, 0.2, 0.4], [0.6, 0, 1], [1, 1, 0], [0, 1, 1]]

    /// MapDrawer(Atlas* pAtlas, const string &strSettingPath, Settings* settings)
    init(_ pAtlas: Atlas, _ settings: ORB_SLAM3.Settings?) {
        mpAtlas = pAtlas
        if let settings = settings { newParameterLoader(settings) }
    }

    /// MapDrawer::newParameterLoader
    func newParameterLoader(_ settings: ORB_SLAM3.Settings) {
        mKeyFrameSize = settings.keyFrameSize()
        mKeyFrameLineWidth = settings.keyFrameLineWidth()
        mGraphLineWidth = settings.graphLineWidth()
        mPointSize = settings.pointSize()
        mCameraSize = settings.cameraSize()
        mCameraLineWidth = settings.cameraLineWidth()
    }

    /// MapDrawer::SetCurrentCameraPose: stores Twc = Tcw.inverse() (upstream MapDrawer.cc; until the gate of
    /// layer 2, 4 Dec 2026, the port stored Tcw itself).
    func SetCurrentCameraPose(_ Tcw: Sophus.SE3f) {
        mMutexCamera.lock()
        defer { mMutexCamera.unlock() }
        mCameraPose = Tcw.inverse()
    }

    /// MapDrawer::SetReferenceKeyFrame (empty in the C++)
    func SetReferenceKeyFrame(_ pKF: KeyFrame?) {}

    /// MapDrawer::GetCurrentOpenGLCameraMatrix: (M, MOw) column-major 4 x 4 (pangolin::OpenGlMatrix::m):
    /// M is Twc, MOw the identity with Twc's translation.
    func GetCurrentOpenGLCameraMatrix() -> (M: [Float], MOw: [Float]) {
        let Twc: Matrix4f
        do {
            mMutexCamera.lock()
            defer { mMutexCamera.unlock() }
            Twc = mCameraPose.matrix()
        }

        var M = [Float](repeating: 0, count: 16)
        for i in 0..<4 {
            M[4 * i] = Twc[r: 0, c: i]
            M[4 * i + 1] = Twc[r: 1, c: i]
            M[4 * i + 2] = Twc[r: 2, c: i]
            M[4 * i + 3] = Twc[r: 3, c: i]
        }

        // MOw.SetIdentity()
        var MOw: [Float] = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
        MOw[12] = Twc[r: 0, c: 3]
        MOw[13] = Twc[r: 1, c: 3]
        MOw[14] = Twc[r: 2, c: 3]
        return (M, MOw)
    }

    /// The data of DrawMapPoints + DrawKeyFrames(bDrawKF, bDrawGraph, bDrawInertialGraph, bDrawOptLba), plus
    /// the current camera (DrawCurrentCamera draws mCameraPose; the camera's size is mCameraSize).
    /// The colours stay the app's: black points, red reference points, blue keyframes (green / red when
    /// optimised / fixed in the last local BA and bDrawOptLba), mfFrameColors[originMapId % 6] for the
    /// other maps' keyframes (the C++ indexes mfFrameColors with mnOriginMapId unreduced), red thick for
    /// isFirstKF. Reference points: the C++ iterates a std::set<MapPoint*> (pointer order); here by id.
    func Snapshot(_ bDrawKF: Bool = true, _ bDrawGraph: Bool = true, _ bDrawInertialGraph: Bool = false,
                  _ bDrawOptLba: Bool = false) -> MapDrawerSnapshot {
        var s = MapDrawerSnapshot()
        mMutexCamera.lock()
        s.currentCameraTwc = mCameraPose
        mMutexCamera.unlock()
        guard let atlas = mpAtlas else { return s }

        // DrawMapPoints
        let pActiveMap = atlas.GetCurrentMap()
        let vpMPs = pActiveMap.GetAllMapPoints()
        if !vpMPs.isEmpty {
            let vpRefMPs = pActiveMap.GetReferenceMapPoints()
            var refById = SortedMap<Int, MapPoint>()
            for mp in vpRefMPs { if let mp = mp { refById[mp.mnId] = mp } }
            for mp in vpMPs {
                if mp.isBad() || refById.contains(mp.mnId) { continue }
                s.mapPoints.append(mp.GetWorldPos())
            }
            for (_, mp) in refById {
                if mp.isBad() { continue }
                s.referencePoints.append(mp.GetWorldPos())
            }
        }

        // DrawKeyFrames
        // msOptKFs / msFixedKFs: read only when they are used, under mMutexMap (the local BAs assign them
        // under it; the C++ reads them unlocked, header)
        var sOptKFs = SortedSet<Int>()
        var sFixedKFs = SortedSet<Int>()
        if bDrawKF && bDrawOptLba {
            pActiveMap.mMutexMap.sync {
                sOptKFs = pActiveMap.msOptKFs
                sFixedKFs = pActiveMap.msFixedKFs
            }
        }
        let vpKFs = pActiveMap.GetAllKeyFrames()

        if bDrawKF {
            for pKF in vpKFs {
                s.keyFrames.append(MapDrawerKeyFrame(
                    id: pKF.mnId, originMapId: pKF.mnOriginMapId, Twc: pKF.GetPoseInverse().matrix(),
                    optimisedInLastBA: bDrawOptLba && sOptKFs.contains(pKF.mnId),
                    fixedInLastBA: bDrawOptLba && sFixedKFs.contains(pKF.mnId),
                    isFirstKF: pKF.GetParent() == nil))
            }
        }

        if bDrawGraph {
            for pKF in vpKFs {
                // Covisibility Graph
                let vCovKFs = pKF.GetCovisiblesByWeight(100)
                let Ow = pKF.GetCameraCenter()
                for cov in vCovKFs {
                    if cov.mnId < pKF.mnId { continue }
                    s.covisibilityEdges.append((Ow, cov.GetCameraCenter()))
                }

                // Spanning tree
                if let pParent = pKF.GetParent() {
                    s.spanningTreeEdges.append((Ow, pParent.GetCameraCenter()))
                }

                // Loops
                for loopKF in pKF.GetLoopEdges() {
                    if loopKF.mnId < pKF.mnId { continue }
                    s.loopEdges.append((Ow, loopKF.GetCameraCenter()))
                }
            }
        }

        if bDrawInertialGraph && pActiveMap.isImuInitialized() {
            // Draw inertial links
            for pKFi in vpKFs {
                let Ow = pKFi.GetCameraCenter()
                if let pNext = KeyFrame.mMutexInertialLinks.sync({ pKFi.mNextKF }) {
                    s.inertialEdges.append((Ow, pNext.GetCameraCenter()))
                }
            }
        }

        if bDrawKF {
            for pMap in atlas.GetAllMaps() {
                if pMap === pActiveMap { continue }
                for pKF in pMap.GetAllKeyFrames() {
                    s.otherMapKeyFrames.append(MapDrawerKeyFrame(
                        id: pKF.mnId, originMapId: pKF.mnOriginMapId, Twc: pKF.GetPoseInverse().matrix(),
                        optimisedInLastBA: false, fixedInLastBA: false, isFirstKF: pKF.GetParent() == nil))
                }
            }
        }
        return s
    }
}
