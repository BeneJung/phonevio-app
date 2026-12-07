//
//  MapSerialization.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of ORB-SLAM3's preparation of the atlas for saving and its restoration after loading
//  (README.md E6, E8): Atlas::PreSave / PostLoad (Atlas.cc), Map::PreSave / PostLoad (Map.cc),
//  KeyFrame::PreSave / PostLoad (KeyFrame.cc), MapPoint::PreSave / PostLoad (MapPoint.cc),
//  KeyFrameDatabase::PreSave / PostLoad, GeometricCamera's stored id. PreSave turns every pointer
//  into an id (the mBackup... members); PostLoad turns the ids back into references and rebuilds
//  what is not stored (the covisibility order, the keyframe database, the vocabulary and database
//  pointers; mBowVec / mFeatVec are stored, not recomputed).
//  Changes: the archive itself is not Boost's: AtlasFile.swift writes and reads the members the
//  C++ serialize() templates name, in their order, into phonevio's own versioned format. Pointer
//  sets (set<KeyFrame*>) are RefSet ordered by mnId (C++: by address, so the id vectors the
//  PreSave functions write for children / loop edges / merge edges are in id order here, in address
//  order there); maps of ids are SortedMap. Unlike the Mac build of the C++ (whose Boost
//  serialization is a stub shim), this saves and loads for real.
//  Atlas::PreSave appends to mvpBackupMaps without clearing it, as the C++ does, so a second save in
//  one process lists every map twice (upstream behaviour, reproduced).
//  Other changes: a null the C++ would insert into a std::set / std::map (an id missing from
//  mpKFid, operator[] creates a null entry) is left out, as Swift containers hold no nil.
//  KeyFrameDatabase::PreSave / PostLoad are declared in KeyFrameDatabase.h but defined nowhere in
//  ORB-SLAM3 (the database is not stored; Map::PostLoad adds every keyframe back with
//  KeyFrameDatabase::add): here they are empty. KeyFrame::PostLoad points mpImuPreintegrated at
//  mBackupImuPreintegrated even for a keyframe without IMU data, as the C++ (a default object).
//  KeyFrame::PostLoad assigns mpCamera / mpCamera2 unconditionally: the C++ tests the unsigned int
//  mnBackupIdCamera(2) with ">= 0", which is always true, so a backup id of -1 gives NULL (fixed in the
//  verify of 4 Dec 2026; the port had kept the old camera and printed the C++'s dead error message).
//  Map::PreSave / MapPoint::PreSave iterate over copies of mspMapPoints / mObservations. The C++ erases
//  from the containers it iterates (MapPoint::PreSave calls EraseObservation inside its loop; erasing the
//  last observation can, through SetBadFlag, remove the point from mspMapPoints during Map::PreSave's
//  range-for): undefined behaviour, which crashed the C++ (SIGSEGV in Map::PreSave) when run in place on
//  real atlases (room1-split, 76f5cdbb01; scripts/oss_check/loop-closing with LC_NOPRECLEAN=1). A C++ oracle
//  that runs PreSave on real data first erases the observations by bad keyframes or keyframes of other maps.
//  Verified bit-exact against the C++ by scripts/oss_check/map-serialization: in-memory oracle (a
//  synthetic atlas of real EuRoC MH_01 and TUM-VI room1 keyframes, PreSave, Boost-load emulation,
//  PostLoad, twice: every backup, every restored reference, the rebuilt keyframe database identical)
//  and a round trip on real runs of the port.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation

extension Atlas {
    /// Atlas::PreSave: the maps to save (mvpBackupMaps), each map's PreSave with the atlas' cameras.
    func PreSave() {
        if let cur = mpCurrentMap {
            if !mspMaps.isEmpty && mnLastInitKFidMap < cur.GetMaxKFid() {
                mnLastInitKFidMap = cur.GetMaxKFid() + 1   // The init KF is the next of current maximum
            }
        }

        // std::copy into mvpBackupMaps (appends, as the C++: a second save in one process lists every
        // map again), then sort by GetId() (std::sort)
        mvpBackupMaps.append(contentsOf: mspMaps.array)
        mvpBackupMaps.sort { $0.GetId() < $1.GetId() }

        let spCams = mvpCameras
        for pMi in mvpBackupMaps {
            if pMi.IsBad() {
                continue
            }

            if pMi.GetAllKeyFrames().count == 0 {
                // Empty map, erase before of save it.
                SetMapBad(pMi)
                continue
            }
            pMi.PreSave(spCams)
        }
        RemoveBadMaps()
    }
    /// Atlas::PostLoad: the cameras by id, each map's PostLoad, the current map.
    func PostLoad() {
        var mpCams = SortedMap<Int, GeometricCamera>()
        for pCam in mvpCameras {
            mpCams[pCam.GetId()] = pCam
        }

        mspMaps.removeAll()
        var numKF = 0, numMP = 0
        for pMi in mvpBackupMaps {
            // The map was read with its stored mnId; RefSet orders by the creation id (Map.swift).
            pMi.mnCreationId = pMi.mnId
            mspMaps.insert(pMi)
            pMi.PostLoad(mpKeyFrameDB!, mpORBVocabulary!, mpCams)
            numKF += pMi.GetAllKeyFrames().count
            numMP += pMi.GetAllMapPoints().count
        }
        _ = (numKF, numMP)   // the C++ computes them and does not use them
        mvpBackupMaps.removeAll()
    }
}

extension Map {
    /// Map::PreSave(spCams)
    func PreSave(_ spCams: [GeometricCamera]) {
        var nMPWithoutObs = 0
        for pMPi in mspMapPoints {
            if pMPi.isBad() {
                continue
            }

            if pMPi.GetObservations().count == 0 {
                nMPWithoutObs += 1
            }
            let mpObs = pMPi.GetObservations()
            for (pKFobs, _) in mpObs {
                if pKFobs.GetMap() !== self || pKFobs.isBad() {
                    pMPi.EraseObservation(pKFobs)
                }
            }
        }
        _ = nMPWithoutObs   // the C++ counts it and does not use it

        // Saves the id of KF origins
        mvBackupKeyFrameOriginsId.removeAll()
        mvBackupKeyFrameOriginsId.reserveCapacity(mvpKeyFrameOrigins.count)
        for i in 0..<mvpKeyFrameOrigins.count {
            mvBackupKeyFrameOriginsId.append(mvpKeyFrameOrigins[i].mnId)
        }

        // Backup of MapPoints
        mvpBackupMapPoints.removeAll()
        for pMPi in mspMapPoints {
            if pMPi.isBad() {
                continue
            }

            mvpBackupMapPoints.append(pMPi)
            pMPi.PreSave(mspKeyFrames, mspMapPoints)
        }

        // Backup of KeyFrames
        mvpBackupKeyFrames.removeAll()
        for pKFi in mspKeyFrames {
            if pKFi.isBad() {
                continue
            }

            mvpBackupKeyFrames.append(pKFi)
            pKFi.PreSave(mspKeyFrames, mspMapPoints, spCams)
        }

        mnBackupKFinitialID = -1
        if let kf0 = mpKFinitial {
            mnBackupKFinitialID = kf0.mnId
        }

        mnBackupKFlowerID = -1
        if let kfl = mpKFlowerID {
            mnBackupKFlowerID = kfl.mnId
        }
    }
    /// Map::PostLoad(pKFDB, pORBVoc, mpCams)
    func PostLoad(_ pKFDB: KeyFrameDatabase, _ pORBVoc: ORBVocabulary, _ mpCams: SortedMap<Int, GeometricCamera>) {
        for pMP in mvpBackupMapPoints {
            mspMapPoints.insert(pMP)
        }
        for pKF in mvpBackupKeyFrames {
            mspKeyFrames.insert(pKF)
        }

        var mpMapPointId = SortedMap<Int, MapPoint>()
        for pMPi in mspMapPoints {
            if pMPi.isBad() {
                continue
            }

            pMPi.UpdateMap(self)
            mpMapPointId[pMPi.mnId] = pMPi
        }

        var mpKeyFrameId = SortedMap<Int, KeyFrame>()
        for pKFi in mspKeyFrames {
            if pKFi.isBad() {
                continue
            }

            pKFi.UpdateMap(self)
            pKFi.SetORBVocabulary(pORBVoc)
            pKFi.SetKeyFrameDatabase(pKFDB)
            mpKeyFrameId[pKFi.mnId] = pKFi
        }

        // References reconstruction between different instances
        for pMPi in mspMapPoints {
            if pMPi.isBad() {
                continue
            }

            pMPi.PostLoad(mpKeyFrameId, mpMapPointId)
        }

        for pKFi in mspKeyFrames {
            if pKFi.isBad() {
                continue
            }

            pKFi.PostLoad(mpKeyFrameId, mpMapPointId, mpCams)
            pKFDB.add(pKFi)
        }

        if mnBackupKFinitialID != -1 {
            mpKFinitial = mpKeyFrameId[mnBackupKFinitialID]
        }

        if mnBackupKFlowerID != -1 {
            mpKFlowerID = mpKeyFrameId[mnBackupKFlowerID]
        }

        mvpKeyFrameOrigins.removeAll()
        mvpKeyFrameOrigins.reserveCapacity(mvBackupKeyFrameOriginsId.count)
        for i in 0..<mvBackupKeyFrameOriginsId.count {
            // C++: mpKeyFrameId[id] (a null pointer for an unknown id); the vector holds no nil here.
            if let kf = mpKeyFrameId[mvBackupKeyFrameOriginsId[i]] {
                mvpKeyFrameOrigins.append(kf)
            }
        }

        mvpBackupMapPoints.removeAll()
    }
}

extension KeyFrame {
    /// KeyFrame::PreSave(spKF, spMP, spCam)
    func PreSave(_ spKF: RefSet<KeyFrame>, _ spMP: RefSet<MapPoint>, _ spCam: [GeometricCamera]) {
        // Save the id of each MapPoint in this KF, there can be null pointer in the vector
        mvBackupMapPointsId.removeAll()
        mvBackupMapPointsId.reserveCapacity(N)
        for i in 0..<N {
            if let pMP = mvpMapPoints[i], spMP.contains(pMP) {   // Checks if the element is not null
                mvBackupMapPointsId.append(pMP.mnId)
            } else {   // If the element is null his value is -1 because all the id are positives
                mvBackupMapPointsId.append(-1)
            }
        }
        // Save the id of each connected KF with it weight
        mBackupConnectedKeyFrameIdWeights = SortedMap<Int, Int>()
        for (pKFc, w) in mConnectedKeyFrameWeights {
            if spKF.contains(pKFc) {
                mBackupConnectedKeyFrameIdWeights[pKFc.mnId] = w
            }
        }

        // Save the parent id
        mBackupParentId = -1
        if let par = mpParent, spKF.contains(par) {
            mBackupParentId = par.mnId
        }

        // Save the id of the childrens KF
        mvBackupChildrensId.removeAll()
        mvBackupChildrensId.reserveCapacity(mspChildrens.count)
        for pKFi in mspChildrens {
            if spKF.contains(pKFi) {
                mvBackupChildrensId.append(pKFi.mnId)
            }
        }

        // Save the id of the loop edge KF
        mvBackupLoopEdgesId.removeAll()
        mvBackupLoopEdgesId.reserveCapacity(mspLoopEdges.count)
        for pKFi in mspLoopEdges {
            if spKF.contains(pKFi) {
                mvBackupLoopEdgesId.append(pKFi.mnId)
            }
        }

        // Save the id of the merge edge KF
        mvBackupMergeEdgesId.removeAll()
        mvBackupMergeEdgesId.reserveCapacity(mspMergeEdges.count)
        for pKFi in mspMergeEdges {
            if spKF.contains(pKFi) {
                mvBackupMergeEdgesId.append(pKFi.mnId)
            }
        }

        // Camera data
        mnBackupIdCamera = -1
        if let cam = mpCamera, spCam.contains(where: { $0 === cam }) {
            mnBackupIdCamera = cam.GetId()
        }

        mnBackupIdCamera2 = -1
        if let cam2 = mpCamera2, spCam.contains(where: { $0 === cam2 }) {
            mnBackupIdCamera2 = cam2.GetId()
        }

        // Inertial data
        mBackupPrevKFId = -1
        if let prev = mPrevKF, spKF.contains(prev) {
            mBackupPrevKFId = prev.mnId
        }

        mBackupNextKFId = -1
        if let next = mNextKF, spKF.contains(next) {
            mBackupNextKFId = next.mnId
        }

        if let pre = mpImuPreintegrated {
            // mBackupImuPreintegrated is a member object in the C++ (default constructed)
            if mBackupImuPreintegrated == nil {
                mBackupImuPreintegrated = IMU.Preintegrated()
            }
            mBackupImuPreintegrated!.CopyFrom(pre)
        }
    }
    /// KeyFrame::PostLoad(mpKFid, mpMPid, mpCamId)
    func PostLoad(_ mpKFid: SortedMap<Int, KeyFrame>, _ mpMPid: SortedMap<Int, MapPoint>,
                  _ mpCamId: SortedMap<Int, GeometricCamera>) {
        // Rebuild the empty variables

        // Pose
        SetPose(mTcw)

        mTrl = mTlr.inverse()

        // Reference reconstruction
        // Each MapPoint sight from this KeyFrame
        mvpMapPoints.removeAll()
        mvpMapPoints = [MapPoint?](repeating: nil, count: N)
        for i in 0..<N {
            if mvBackupMapPointsId[i] != -1 {
                mvpMapPoints[i] = mpMPid[mvBackupMapPointsId[i]]
            } else {
                mvpMapPoints[i] = nil
            }
        }

        // Conected KeyFrames with him weight
        mConnectedKeyFrameWeights.removeAll()
        for (id, w) in mBackupConnectedKeyFrameIdWeights {
            if let pKFi = mpKFid[id] {
                mConnectedKeyFrameWeights[pKFi] = w
            }
        }

        // Restore parent KeyFrame
        if mBackupParentId >= 0 {
            mpParent = mpKFid[mBackupParentId]
        }

        // KeyFrame childrens
        mspChildrens.removeAll()
        for id in mvBackupChildrensId {
            if let pKFi = mpKFid[id] {
                mspChildrens.insert(pKFi)
            }
        }

        // Loop edge KeyFrame
        mspLoopEdges.removeAll()
        for id in mvBackupLoopEdgesId {
            if let pKFi = mpKFid[id] {
                mspLoopEdges.insert(pKFi)
            }
        }

        // Merge edge KeyFrame
        mspMergeEdges.removeAll()
        for id in mvBackupMergeEdgesId {
            if let pKFi = mpKFid[id] {
                mspMergeEdges.insert(pKFi)
            }
        }

        // Camera data
        // C++: mnBackupIdCamera / mnBackupIdCamera2 are unsigned int, so "if(mnBackupIdCamera >= 0)" is
        // always true: the backup -1 (4294967295) is no camera id and mpCamId[...] gives NULL; the
        // "ERROR: There is not a main camera in KF" branch never runs. Both are assigned unconditionally.
        mpCamera = mpCamId[mnBackupIdCamera]
        mpCamera2 = mpCamId[mnBackupIdCamera2]

        // Inertial data
        if mBackupPrevKFId != -1 {
            mPrevKF = mpKFid[mBackupPrevKFId]
        }
        if mBackupNextKFId != -1 {
            mNextKF = mpKFid[mBackupNextKFId]
        }
        // C++: mpImuPreintegrated = &mBackupImuPreintegrated (the member object, always there)
        if mBackupImuPreintegrated == nil {
            mBackupImuPreintegrated = IMU.Preintegrated()
        }
        mpImuPreintegrated = mBackupImuPreintegrated


        // Remove all backup container
        mvBackupMapPointsId.removeAll()
        mBackupConnectedKeyFrameIdWeights = SortedMap<Int, Int>()
        mvBackupChildrensId.removeAll()
        mvBackupLoopEdgesId.removeAll()

        UpdateBestCovisibles()
    }
}

extension MapPoint {
    /// MapPoint::PreSave(spKF, spMP)
    func PreSave(_ spKF: RefSet<KeyFrame>, _ spMP: RefSet<MapPoint>) {
        mBackupReplacedId = -1
        if let rep = mpReplaced, spMP.contains(rep) {
            mBackupReplacedId = rep.mnId
        }

        mBackupObservationsId1 = SortedMap<Int, Int>()
        mBackupObservationsId2 = SortedMap<Int, Int>()
        // Save the id and position in each KF who view it (a copy: EraseObservation changes mObservations)
        let observations = mObservations
        for (pKFi, indexes) in observations {
            if spKF.contains(pKFi) {
                mBackupObservationsId1[pKFi.mnId] = indexes.0
                mBackupObservationsId2[pKFi.mnId] = indexes.1
            } else {
                EraseObservation(pKFi)
            }
        }

        // Save the id of the reference KF
        if let ref = mpRefKF, spKF.contains(ref) {
            mBackupRefKFId = ref.mnId
        }
    }
    /// MapPoint::PostLoad(mpKFid, mpMPid)
    func PostLoad(_ mpKFid: SortedMap<Int, KeyFrame>, _ mpMPid: SortedMap<Int, MapPoint>) {
        mpRefKF = mpKFid[mBackupRefKFId]
        if mpRefKF == nil {
            print("ERROR: MP without KF reference \(mBackupRefKFId); Num obs: \(nObs)")
        }
        mpReplaced = nil
        if mBackupReplacedId >= 0 {
            if let found = mpMPid[mBackupReplacedId] {
                mpReplaced = found
            }
        }

        mObservations.removeAll()

        for (id, first) in mBackupObservationsId1 {
            let pKFi = mpKFid[id]
            // C++: it2 = find(id), dereferenced unchecked (both maps are filled together)
            let second = mBackupObservationsId2[id]!
            let indexes = (first, second)
            if let pKFi = pKFi {
                mObservations[pKFi] = indexes
            }
        }

        mBackupObservationsId1 = SortedMap<Int, Int>()
        mBackupObservationsId2 = SortedMap<Int, Int>()
    }
}

extension KeyFrameDatabase {
    /// KeyFrameDatabase::PreSave: declared in KeyFrameDatabase.h, defined nowhere in ORB-SLAM3 (the
    /// inverted file is not stored; Map::PostLoad rebuilds it with add). Nothing to do.
    func PreSave() {
    }
    /// KeyFrameDatabase::PostLoad(mpKFid): declared, defined nowhere (see PreSave). Nothing to do.
    func PostLoad(_ mpKFid: SortedMap<Int, KeyFrame>) {
    }
}
