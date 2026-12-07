//
//  Map.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of ORB-SLAM3's Map (src/Map.cc, include/Map.h, commit 4452a3c): adding and
//  erasing keyframes and map points, reference map points, big-change / map-change counters,
//  GetAllKeyFrames / GetAllMapPoints, ids (GetId, GetInitKFid, GetMaxKFid, ChangeId), origin
//  keyframe, current / stored / bad flags, clear, IMU state flags (SetImuInitialized,
//  SetInertialSensor, SetIniertialBA1/2), ApplyScaledRotation, GetLowerKFID.
//  Changes: every unique_lock<mutex>(mMutexMap) of the C++ is kept as mMutexMap.lock() (E9: a
//  no-op unless threads mode is on, CppThreads.swift); mMutexMapUpdate / mMutexPointCreation are
//  declared, and locked by the optimisers and LoopClosing. In threads mode GetAllKeyFrames /
//  GetAllMapPoints / GetReferenceMapPoints return copies with storage of their own (cppUnsharedCopy,
//  as KeyFrame.GetMapPointMatches; the C++ copies the std::set / std::vector under the lock): a viewer
//  thread's MapDrawer.Snapshot iterated the shared storage while EraseMapPoint / EraseKeyFrame changed it
//  in place (a Thread Sanitizer run made while the port was written; that check is not among
//  scripts/oss_check). msOptKFs / msFixedKFs (the DEBUG LBA sets)
//  are assigned whole under mMutexMap by the local BAs and read under it by MapDrawer.Snapshot (the C++
//  changes and reads them with no lock; a Swift set changed in place while it is copied is memory-unsafe).
//  std::set<MapPoint*> / std::set<KeyFrame*> become RefSet ordered by mnId (C++: by address, so
//  GetAllKeyFrames / GetAllMapPoints return a different but reproducible order, PORTING.md).
//  The thumbnail and PrintEssentialGraph / CheckEssentialGraph / printReprojectionError (debug)
//  are left out; PreSave / PostLoad are in MapSerialization.swift. AddKeyFrame keeps the "First KF" console message. releaseReferences
//  is new (breaks the cycles). ApplyScaledRotation writes s * Ryw * p as (s * Ryw) * p and
//  Ryw * Vw * s as (Ryw * Vw) * s, as Eigen evaluates them.
//  Verified bit-exact against the C++ (ApplyScaledRotation poses, velocities, positions, normals,
//  distances; GetAllKeyFrames / GetAllMapPoints, EraseKeyFrame's lowest KF, clear) by
//  scripts/oss_check/map.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation
import simd

final class Map: IdKeyed {
    static var nNextId: Int = 0

    // MARK: Mutexes (E9; lock only in threads mode, CppThreads.swift)
    /// std::mutex mMutexMapUpdate (locked by the optimisers and LoopClosing while they move the map)
    let mMutexMapUpdate = CppMutex()
    /// std::mutex mMutexPointCreation
    let mMutexPointCreation = CppMutex()
    /// std::mutex mMutexMap
    let mMutexMap = CppMutex()

    // MARK: Atlas file backups (E6; Map::PreSave writes them, PostLoad reads them)
    var mvBackupKeyFrameOriginsId: [Int] = []
    var mvpBackupMapPoints: [MapPoint] = []
    var mvpBackupKeyFrames: [KeyFrame] = []
    var mnBackupKFinitialID: Int = 0
    var mnBackupKFlowerID: Int = 0

    var mvpKeyFrameOrigins: [KeyFrame] = []
    var mpFirstRegionKF: KeyFrame?
    var mbFail: Bool = false
    var msOptKFs = SortedSet<Int>()
    var msFixedKFs = SortedSet<Int>()

    // Protected in C++.
    var mnId: Int = 0
    /// The mnId given at construction. Unlike mnId it never changes (ChangeId), so RefSet<Map>
    /// orders by it (IdKeyed). The constructors set it together with mnId.
    var mnCreationId: Int = 0
    var refKey: Int { mnCreationId }
    var mspMapPoints = RefSet<MapPoint>()
    var mspKeyFrames = RefSet<KeyFrame>()
    var mpKFinitial: KeyFrame?
    var mpKFlowerID: KeyFrame?
    var mvpReferenceMapPoints: [MapPoint?] = []
    var mbImuInitialized = false
    var mnMapChange = 0
    var mnMapChangeNotified = 0
    var mnInitKFid: Int = 0
    var mnMaxKFid: Int = 0
    var mnBigChangeIdx = 0
    var mIsInUse = false
    var mHasTumbnail = false
    var mbBad = false
    var mbIsInertial = false
    var mbIMU_BA1 = false
    var mbIMU_BA2 = false

    /// Map()
    init() {
        mnMaxKFid = 0
        mnBigChangeIdx = 0
        mbImuInitialized = false
        mnMapChange = 0
        mpFirstRegionKF = nil
        mbFail = false
        mIsInUse = false
        mHasTumbnail = false
        mbBad = false
        mnMapChangeNotified = 0
        mbIsInertial = false
        mbIMU_BA1 = false
        mbIMU_BA2 = false
        mnInitKFid = 0   // uninitialised in the C++ (zero-filled memory)
        mnId = Map.nNextId
        Map.nNextId += 1
        mnCreationId = mnId
    }
    /// Map(int initKFid)
    init(_ initKFid: Int) {
        mnInitKFid = initKFid
        mnMaxKFid = initKFid
        mnBigChangeIdx = 0
        mIsInUse = false
        mHasTumbnail = false
        mbBad = false
        mbImuInitialized = false
        mpFirstRegionKF = nil
        mnMapChange = 0
        mbFail = false
        mnMapChangeNotified = 0
        mbIsInertial = false
        mbIMU_BA1 = false
        mbIMU_BA2 = false
        mnId = Map.nNextId
        Map.nNextId += 1
        mnCreationId = mnId
    }

    /// Map::AddKeyFrame
    func AddKeyFrame(_ pKF: KeyFrame) {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        if mspKeyFrames.isEmpty {
            print("First KF:\(pKF.mnId); Map init KF:\(mnInitKFid)")
            mnInitKFid = pKF.mnId
            mpKFinitial = pKF
            mpKFlowerID = pKF
        }
        mspKeyFrames.insert(pKF)
        if pKF.mnId > mnMaxKFid {
            mnMaxKFid = pKF.mnId
        }
        if pKF.mnId < mpKFlowerID!.mnId {
            mpKFlowerID = pKF
        }
    }
    func AddMapPoint(_ pMP: MapPoint) {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        mspMapPoints.insert(pMP)
    }
    func EraseMapPoint(_ pMP: MapPoint) {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        mspMapPoints.remove(pMP)
    }
    /// Map::EraseKeyFrame
    func EraseKeyFrame(_ pKF: KeyFrame) {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        mspKeyFrames.remove(pKF)
        if mspKeyFrames.count > 0 {
            if pKF.mnId == mpKFlowerID!.mnId {
                // C++: sort by KeyFrame::lId and take the first; RefSet is ordered by mnId already.
                mpKFlowerID = mspKeyFrames.first
            }
        } else {
            mpKFlowerID = nil
        }
    }
    func SetReferenceMapPoints(_ vpMPs: [MapPoint?]) {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        mvpReferenceMapPoints = vpMPs
    }
    func InformNewBigChange() {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        mnBigChangeIdx += 1
    }
    func GetLastBigChangeIdx() -> Int {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        return mnBigChangeIdx
    }

    func GetAllKeyFrames() -> [KeyFrame] {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        return cppUnsharedCopy(mspKeyFrames.array) // threads mode: storage of its own (CppThreads.swift)
    }
    func GetAllMapPoints() -> [MapPoint] {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        return cppUnsharedCopy(mspMapPoints.array) // threads mode: storage of its own (CppThreads.swift)
    }
    func GetReferenceMapPoints() -> [MapPoint?] {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        return cppUnsharedCopy(mvpReferenceMapPoints) // threads mode: storage of its own (CppThreads.swift)
    }

    func MapPointsInMap() -> Int {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        return mspMapPoints.count
    }
    func KeyFramesInMap() -> Int {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        return mspKeyFrames.count
    }

    func GetId() -> Int { mnId }
    func GetInitKFid() -> Int {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        return mnInitKFid
    }
    func SetInitKFid(_ initKFif: Int) {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        mnInitKFid = initKFif
    }
    func GetMaxKFid() -> Int {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        return mnMaxKFid
    }
    func GetOriginKF() -> KeyFrame? { mpKFinitial }

    func SetCurrentMap() { mIsInUse = true }
    func SetStoredMap() { mIsInUse = false }
    func HasThumbnail() -> Bool { mHasTumbnail }
    func IsInUse() -> Bool { mIsInUse }
    func SetBad() { mbBad = true }
    func IsBad() -> Bool { mbBad }
    /// Map::clear (frees the map points and keyframes: here it breaks their references).
    func clear() {
        for pKF in mspKeyFrames {
            pKF.UpdateMap(nil)
        }

        mspMapPoints.removeAll()
        mspKeyFrames.removeAll()
        mnMaxKFid = mnInitKFid
        mbImuInitialized = false
        mvpReferenceMapPoints.removeAll()
        mvpKeyFrameOrigins.removeAll()
        mbIMU_BA1 = false
        mbIMU_BA2 = false
    }

    /// Breaks all reference cycles of this map's keyframes and map points (Atlas.releaseAll, System.Release).
    /// Not in the C++ (the C++ leaks the objects).
    /// Also the backup lists of a loaded map (PostLoad keeps mvpBackupKeyFrames, as the C++): a loaded
    /// keyframe that was culled is only there and would keep the map alive (finish review, 5 Dec 2026).
    func releaseReferences() {
        for pKF in mspKeyFrames { pKF.releaseReferences() }
        for pMP in mspMapPoints { pMP.releaseReferences() }
        for pKF in mvpBackupKeyFrames { pKF.releaseReferences() }
        for pMP in mvpBackupMapPoints { pMP.releaseReferences() }
        mvpBackupKeyFrames.removeAll()
        mvpBackupMapPoints.removeAll()
        mspKeyFrames.removeAll()
        mspMapPoints.removeAll()
        mvpKeyFrameOrigins.removeAll()
        mvpReferenceMapPoints.removeAll()
        mpFirstRegionKF = nil
        mpKFinitial = nil
        mpKFlowerID = nil
    }

    func GetMapChangeIndex() -> Int {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        return mnMapChange
    }
    func IncreaseChangeIndex() {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        mnMapChange += 1
    }
    func GetLastMapChange() -> Int {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        return mnMapChangeNotified
    }
    func SetLastMapChange(_ currentChangeId: Int) {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        mnMapChangeNotified = currentChangeId
    }

    func SetImuInitialized() {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        mbImuInitialized = true
    }
    func isImuInitialized() -> Bool {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        return mbImuInitialized
    }
    /// Map::ApplyScaledRotation
    func ApplyScaledRotation(_ T: Sophus.SE3f, _ s: Float, _ bScaledVel: Bool = false) {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        // Body position (IMU) of first keyframe is fixed to (0,0,0)
        let Tyw = T
        let Ryw: Matrix3f = Tyw.rotationMatrix()
        let tyw: Vector3f = Tyw.translation()

        for pKF in mspKeyFrames {
            var Twc: Sophus.SE3f = pKF.GetPoseInverse()
            Twc.t = Twc.t * s
            let Tyc: Sophus.SE3f = Tyw * Twc
            let Tcy: Sophus.SE3f = Tyc.inverse()
            pKF.SetPose(Tcy)
            let Vw: Vector3f = pKF.GetVelocity()
            if !bScaledVel {
                pKF.SetVelocity(lieMatMul(Ryw, Vw))
            } else {
                pKF.SetVelocity(lieMatMul(Ryw, Vw) * s)
            }
        }
        for pMP in mspMapPoints {
            // s * Ryw * pos + tyw: Eigen evaluates (s * Ryw) * pos, then adds tyw
            pMP.SetWorldPos(lieMatMul(s * Ryw, pMP.GetWorldPos()) + tyw)
            pMP.UpdateNormalAndDepth()
        }
        mnMapChange += 1
    }
    func SetInertialSensor() {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        mbIsInertial = true
    }
    func IsInertial() -> Bool {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        return mbIsInertial
    }
    func SetIniertialBA1() {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        mbIMU_BA1 = true
    }
    func SetIniertialBA2() {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        mbIMU_BA2 = true
    }
    func GetIniertialBA1() -> Bool {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        return mbIMU_BA1
    }
    func GetIniertialBA2() -> Bool {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        return mbIMU_BA2
    }

    func ChangeId(_ nId: Int) { mnId = nId }
    func GetLowerKFID() -> Int {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        if let kf = mpKFlowerID {
            return kf.mnId
        }
        return 0
    }
}
