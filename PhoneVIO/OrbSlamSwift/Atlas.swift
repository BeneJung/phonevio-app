//
//  Atlas.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of ORB-SLAM3's Atlas (src/Atlas.cc, include/Atlas.h, commit 4452a3c):
//  CreateNewMap, ChangeMap, GetLastInitKFid, AddKeyFrame, AddMapPoint, AddCamera, GetAllCameras,
//  the current-map delegates (SetReferenceMapPoints, InformNewBigChange, GetLastBigChangeIdx,
//  MapPointsInMap, KeyFramesInMap, GetAllKeyFrames, GetAllMapPoints, GetReferenceMapPoints),
//  GetAllMaps, CountMaps, clearMap, clearAtlas, GetCurrentMap, SetMapBad, RemoveBadMaps,
//  isInertial / SetInertialSensor / SetImuInitialized / isImuInitialized, keyframe database and
//  vocabulary accessors, GetNumLivedKF / GetNumLivedMP.
//  Changes: every unique_lock<mutex>(mMutexAtlas) of the C++ is kept (E9: a no-op unless threads mode
//  is on, CppThreads.swift); in GetCurrentMap the nested CreateNewMap of the C++ would deadlock, so the
//  port runs its body directly. std::set<Map*> becomes RefSet<Map> ordered by Map::mnCreationId, the
//  id given at construction, which Map::ChangeId does not change (C++: by address; GetAllMaps
//  sorts by GetId() anyway, and the C++ order of mspMaps matters nowhere else). The console
//  messages of CreateNewMap / ChangeMap are kept (print). GetCurrentMap's wait loop on a bad map
//  becomes a precondition (no other thread). GetCurrentMap without a current map creates one; the
//  C++ deadlocks there (it holds mMutexAtlas and CreateNewMap locks it again), which ORB-SLAM3
//  never reaches: Tracking::Reset calls CreateNewMap right after clearAtlas.
//  Port guard (README.md, "Guards"):
//  MapPointsInMap / KeyFramesInMap answer 0 and isImuInitialized false when there is no current map
//  (only between clearAtlas and CreateNewMap, read from another thread: the viewer, FrameDrawer's
//  text, the app's bridge), where upstream dereferences NULL. Acts only without a current map.
//  GetAtlasKeyframes and PreSave / PostLoad (MapSerialization.swift) are in. releaseAll is new: it breaks the reference cycles (PORTING.md). The viewer is out of scope.
//  Verified bit-exact against the C++ (ids, GetAllMaps order, counters, cameras) by
//  scripts/oss_check/map.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation

final class Atlas {
    /// std::mutex mMutexAtlas (E9; locks only in threads mode)
    let mMutexAtlas = CppMutex()
    /// std::vector<Map*> mvpBackupMaps (E6; Atlas::PreSave fills it, the atlas file stores it)
    var mvpBackupMaps: [Map] = []
    var mspMaps = RefSet<Map>()
    var mspBadMaps = RefSet<Map>()
    var mpCurrentMap: Map?
    var mvpCameras: [GeometricCamera] = []
    var mnLastInitKFidMap: Int = 0
    var mpKeyFrameDB: KeyFrameDatabase?
    var mpORBVocabulary: ORBVocabulary?

    /// Atlas(int initKFid): creates the first map.
    init(_ initKFid: Int) {
        mnLastInitKFidMap = initKFid
        mpCurrentMap = nil
        CreateNewMap()
    }

    /// Atlas::CreateNewMap
    func CreateNewMap() {
        mMutexAtlas.lock(); defer { mMutexAtlas.unlock() }
        createNewMapLocked()
    }
    /// The body of Atlas::CreateNewMap after its unique_lock (GetCurrentMap calls it holding the lock).
    private func createNewMapLocked() {
        print("Creation of new map with id: \(Map.nNextId)")
        if let cur = mpCurrentMap {
            if !mspMaps.isEmpty && mnLastInitKFidMap < cur.GetMaxKFid() {
                mnLastInitKFidMap = cur.GetMaxKFid() + 1   // The init KF is the next of current maximum
            }

            cur.SetStoredMap()
            print("Stored map with ID: \(cur.GetId())")
        }
        print("Creation of new map with last KF id: \(mnLastInitKFidMap)")

        let newMap = Map(mnLastInitKFidMap)
        mpCurrentMap = newMap
        newMap.SetCurrentMap()
        mspMaps.insert(newMap)
    }
    /// Atlas::ChangeMap
    func ChangeMap(_ pMap: Map) {
        mMutexAtlas.lock(); defer { mMutexAtlas.unlock() }
        print("Change to map with id: \(pMap.GetId())")
        if let cur = mpCurrentMap {
            cur.SetStoredMap()
        }

        mpCurrentMap = pMap
        pMap.SetCurrentMap()
    }
    func GetLastInitKFid() -> Int {
        mMutexAtlas.lock(); defer { mMutexAtlas.unlock() }
        return mnLastInitKFidMap
    }

    /// Atlas::AddKeyFrame
    func AddKeyFrame(_ pKF: KeyFrame) {
        let pMapKF = pKF.GetMap()!
        pMapKF.AddKeyFrame(pKF)
    }
    /// Atlas::AddMapPoint
    func AddMapPoint(_ pMP: MapPoint) {
        let pMapMP = pMP.GetMap()!
        pMapMP.AddMapPoint(pMP)
    }
    /// AddCamera: returns the equal camera already stored, or stores pCam.
    func AddCamera(_ pCam: GeometricCamera) -> GeometricCamera {
        // Check if the camera already exists (the last equal one wins, as in the C++ loop)
        var bAlreadyInMap = false
        var index_cam = -1
        for i in 0..<mvpCameras.count {
            let pCam_i = mvpCameras[i]
            if pCam.GetType() != pCam_i.GetType() {
                continue
            }

            if pCam.GetType() == GeometricCamera.CAM_PINHOLE {
                if pCam_i.IsEqual(pCam) {
                    bAlreadyInMap = true
                    index_cam = i
                }
            }
            else if pCam.GetType() == GeometricCamera.CAM_FISHEYE {
                if pCam_i.IsEqual(pCam) {
                    bAlreadyInMap = true
                    index_cam = i
                }
            }
        }

        if bAlreadyInMap {
            return mvpCameras[index_cam]
        } else {
            mvpCameras.append(pCam)
            return pCam
        }
    }
    func GetAllCameras() -> [GeometricCamera] { mvpCameras }

    func SetReferenceMapPoints(_ vpMPs: [MapPoint?]) {
        mMutexAtlas.lock(); defer { mMutexAtlas.unlock() }
        mpCurrentMap!.SetReferenceMapPoints(vpMPs)
    }
    func InformNewBigChange() {
        mMutexAtlas.lock(); defer { mMutexAtlas.unlock() }
        mpCurrentMap!.InformNewBigChange()
    }
    func GetLastBigChangeIdx() -> Int {
        mMutexAtlas.lock(); defer { mMutexAtlas.unlock() }
        return mpCurrentMap!.GetLastBigChangeIdx()
    }
    func MapPointsInMap() -> Int {
        mMutexAtlas.lock(); defer { mMutexAtlas.unlock() }
        // Port guard (file header; acts only where the C++ dereferences NULL and the port traps). No current map only between clearAtlas and CreateNewMap (Tracking::Reset), read
        // from another thread (the C bridge's orbslam3_keyframe_count, the viewer, FrameDrawer::DrawTextInfo).
        guard let map = mpCurrentMap else { return 0 }
        return map.MapPointsInMap()
    }
    func KeyFramesInMap() -> Int {
        mMutexAtlas.lock(); defer { mMutexAtlas.unlock() }
        // Port guard (see MapPointsInMap)
        guard let map = mpCurrentMap else { return 0 }
        return map.KeyFramesInMap()
    }
    func GetAllKeyFrames() -> [KeyFrame] {
        mMutexAtlas.lock(); defer { mMutexAtlas.unlock() }
        return mpCurrentMap!.GetAllKeyFrames()
    }
    func GetAllMapPoints() -> [MapPoint] {
        mMutexAtlas.lock(); defer { mMutexAtlas.unlock() }
        return mpCurrentMap!.GetAllMapPoints()
    }
    func GetReferenceMapPoints() -> [MapPoint?] {
        mMutexAtlas.lock(); defer { mMutexAtlas.unlock() }
        return mpCurrentMap!.GetReferenceMapPoints()
    }

    /// GetAllMaps: sorted by Map::mnId (compFunctor).
    func GetAllMaps() -> [Map] {
        mMutexAtlas.lock(); defer { mMutexAtlas.unlock() }
        // sort by GetId() (a stable sort: the RefSet order, by creation id, breaks ties)
        let indexed = mspMaps.array.enumerated().sorted { a, b in
            let ia = a.element.GetId(), ib = b.element.GetId()
            return ia != ib ? ia < ib : a.offset < b.offset
        }
        return indexed.map { $0.element }
    }
    func CountMaps() -> Int {
        mMutexAtlas.lock(); defer { mMutexAtlas.unlock() }
        return mspMaps.count
    }
    /// Atlas::clearMap
    func clearMap() {
        mMutexAtlas.lock(); defer { mMutexAtlas.unlock() }
        mpCurrentMap!.clear()
    }
    /// Atlas::clearAtlas
    func clearAtlas() {
        mMutexAtlas.lock(); defer { mMutexAtlas.unlock() }
        mspMaps.removeAll()
        mpCurrentMap = nil
        mnLastInitKFidMap = 0
    }
    /// GetCurrentMap: creates a map if there is none (the C++ deadlocks in that case, see the header).
    func GetCurrentMap() -> Map {
        mMutexAtlas.lock(); defer { mMutexAtlas.unlock() }
        if mpCurrentMap == nil {
            // C++: CreateNewMap() locks mMutexAtlas again and deadlocks; the port runs its body.
            createNewMapLocked()
        }
        if cppThreadsActive {
            // waits (holding the lock, as the C++) until another thread has replaced the bad map
            while mpCurrentMap!.IsBad() {
                cppUsleep(3000)
            }
        } else {
            // C++: while(mpCurrentMap->IsBad()) usleep(3000); waits for another thread. Sequentially
            // nothing can clear the flag, so this would hang.
            precondition(!mpCurrentMap!.IsBad(), "Atlas::GetCurrentMap: current map is bad (C++ would wait for another thread)")
        }
        return mpCurrentMap!
    }
    /// Atlas::SetMapBad
    func SetMapBad(_ pMap: Map) {
        mspMaps.remove(pMap)
        pMap.SetBad()

        mspBadMaps.insert(pMap)
    }
    /// Atlas::RemoveBadMaps
    func RemoveBadMaps() {
        mspBadMaps.removeAll()
    }

    func isInertial() -> Bool {
        mMutexAtlas.lock(); defer { mMutexAtlas.unlock() }
        return mpCurrentMap!.IsInertial()
    }
    func SetInertialSensor() {
        mMutexAtlas.lock(); defer { mMutexAtlas.unlock() }
        mpCurrentMap!.SetInertialSensor()
    }
    func SetImuInitialized() {
        mMutexAtlas.lock(); defer { mMutexAtlas.unlock() }
        mpCurrentMap!.SetImuInitialized()
    }
    func isImuInitialized() -> Bool {
        mMutexAtlas.lock(); defer { mMutexAtlas.unlock() }
        // Port guard (see MapPointsInMap)
        guard let map = mpCurrentMap else { return false }
        return map.isImuInitialized()
    }

    func SetKeyFrameDababase(_ pKFDB: KeyFrameDatabase?) { mpKeyFrameDB = pKFDB }
    func GetKeyFrameDatabase() -> KeyFrameDatabase? { mpKeyFrameDB }
    func SetORBVocabulary(_ pORBVoc: ORBVocabulary?) { mpORBVocabulary = pORBVoc }
    func GetORBVocabulary() -> ORBVocabulary? { mpORBVocabulary }
    func GetNumLivedKF() -> Int {
        mMutexAtlas.lock(); defer { mMutexAtlas.unlock() }
        var num = 0
        for pMap_i in mspMaps {
            num += pMap_i.GetAllKeyFrames().count
        }
        return num
    }
    func GetNumLivedMP() -> Int {
        mMutexAtlas.lock(); defer { mMutexAtlas.unlock() }
        var num = 0
        for pMap_i in mspMaps {
            num += pMap_i.GetAllMapPoints().count
        }
        return num
    }

    /// Atlas::GetAtlasKeyframes: the keyframes of the backed-up maps by id (after PreSave).
    func GetAtlasKeyframes() -> SortedMap<Int, KeyFrame> {
        var mpIdKFs = SortedMap<Int, KeyFrame>()
        for pMap_i in mvpBackupMaps {
            let vpKFs_Mi = pMap_i.GetAllKeyFrames()

            for pKF_j_Mi in vpKFs_Mi {
                mpIdKFs[pKF_j_Mi.mnId] = pKF_j_Mi
            }
        }

        return mpIdKFs
    }

    /// Breaks all reference cycles of maps, keyframes and map points (System release).
    func releaseAll() {
        for pMap in mspMaps { pMap.releaseReferences() }
        for pMap in mspBadMaps { pMap.releaseReferences() }
        mpCurrentMap?.releaseReferences()
        for pMap in mvpBackupMaps { pMap.releaseReferences() }
        mvpBackupMaps.removeAll()
        mspMaps.removeAll()
        mspBadMaps.removeAll()
        mpCurrentMap = nil
    }
}
