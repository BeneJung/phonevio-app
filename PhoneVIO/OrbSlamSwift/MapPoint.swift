//
//  MapPoint.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of ORB-SLAM3's MapPoint (src/MapPoint.cc, include/MapPoint.h, commit 4452a3c): the
//  constructors (from a keyframe, from a frame), SetWorldPos / GetWorldPos / normal, observations
//  (AddObservation, EraseObservation, GetObservations, Observations, GetIndexInKeyFrame,
//  IsInKeyFrame), SetBadFlag / isBad, Replace / GetReplaced, visible / found counters,
//  ComputeDistinctiveDescriptors, GetDescriptor, UpdateNormalAndDepth, distance invariance,
//  PredictScale (keyframe and frame), map access.
//  Changes: the mutexes are CppMutex members, locked where the C++ has its unique_lock (threads
//  mode only, E9; no-ops in the sequential default; the id is drawn under the map's
//  mMutexPointCreation). std::map<KeyFrame*, tuple<int,int>> becomes
//  RefMap<KeyFrame, (Int, Int)> ordered by keyframe mnId (C++: by address, PORTING.md); the
//  order matters for ComputeDistinctiveDescriptors and UpdateNormalAndDepth. The descriptor is a
//  32-byte [UInt8]. The numerical cores reuse ORBMapPoint.swift (orbDistinctiveDescriptorIndex,
//  orbNormalAndDepth, predictScale), which were checked against the C++ in step 1. The right
//  camera (E1-E5) is in: the right index (get<1>) of an observation, the Nleft != -1 branch of the
//  frame constructor, the right descriptors and camera centres of ComputeDistinctiveDescriptors /
//  UpdateNormalAndDepth. PrintObservations is in DebugPrinters.swift; serialization is in
//  MapSerialization.swift.
//  The inverse-depth constructor MapPoint(const double invDepth, cv::Point2f uv_init, KeyFrame* pRefKF,
//  KeyFrame* pHostKF, Map* pMap) is not ported: ORB-SLAM3 never calls it. Its members mInvDepth, mInitU,
//  mInitV and mpHostKF (written only by that constructor, read nowhere) are left out too.
//  The frame constructor's octave for a right keypoint reads pFrame->mvKeysRight[idxF] with the
//  index of the concatenated keypoints, as the C++ does (out of range for idxF >= Nright there: the
//  port then takes mvKeysRight[idxF - Nleft], which is what the C++ meant).
//  EraseObservation sets mpRefKF to nil where the C++ reads mObservations.begin()->first of an
//  empty map (undefined behaviour; the point is bad then and never reads mpRefKF again).
//  Verified bit-exact against the C++ (descriptors, normals, min / max distances, PredictScale,
//  observations, Replace / EraseObservation / SetBadFlag effects) by scripts/oss_check/map; the right
//  camera (frame constructor's right part where the C++ index is in range, AddObservation / EraseObservation
//  with right indices, ComputeDistinctiveDescriptors / UpdateNormalAndDepth with right observations and a
//  reference keyframe that sees the point only in the right image or not at all, Replace, SetBadFlag) by
//  scripts/oss_check/keyframe-mappoint on real stereo / fisheye / RGB-D frames (4 Dec 2026). GetFound is inline in MapPoint.h without a lock, here too.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation
import simd

final class MapPoint: IdKeyed {
    static var nNextId: Int = 0

    var mnId: Int = 0
    /// IdKeyed: ordered by mnId (never changes).
    var refKey: Int { mnId }
    var mnFirstKFid: Int = -1
    var mnFirstFrame: Int = -1
    var nObs: Int = 0

    // Variables used by the tracking.
    var mTrackProjX: Float = 0
    var mTrackProjY: Float = 0
    var mTrackDepth: Float = 0
    var mTrackDepthR: Float = 0
    var mTrackProjXR: Float = 0
    var mTrackProjYR: Float = 0
    var mbTrackInView: Bool = false
    var mbTrackInViewR: Bool = false
    var mnTrackScaleLevel: Int = 0
    var mnTrackScaleLevelR: Int = 0
    var mTrackViewCos: Float = 0
    var mTrackViewCosR: Float = 0
    var mnTrackReferenceForFrame: Int = 0
    var mnLastFrameSeen: Int = 0

    // Variables used by local mapping.
    var mnBALocalForKF: Int = 0
    var mnFuseCandidateForKF: Int = 0

    // Variables used by loop closing.
    var mnLoopPointForKF: Int = 0
    var mnCorrectedByKF: Int = 0
    var mnCorrectedReference: Int = 0
    var mPosGBA = Vector3f(repeating: 0)
    var mnBAGlobalForKF: Int = 0
    var mnBALocalForMerge: Int = 0

    // Variables used by merging.
    var mPosMerge = Vector3f(repeating: 0)
    var mNormalVectorMerge = Vector3f(repeating: 0)

    var mnOriginMapId: Int = 0

    // Protected in C++.
    var mWorldPos = Vector3f(repeating: 0)
    /// Keyframes observing the point and associated index (left, right = -1) in the keyframe.
    var mObservations = RefMap<KeyFrame, (Int, Int)>()
    var mNormalVector = Vector3f(repeating: 0)
    /// Best descriptor (32 bytes).
    var mDescriptor: [UInt8] = []
    var mpRefKF: KeyFrame?
    var mnVisible: Int = 1
    var mnFound: Int = 1
    var mbBad = false
    var mpReplaced: MapPoint?
    var mfMinDistance: Float = 0
    var mfMaxDistance: Float = 0
    var mpMap: Map?

    // MARK: Mutexes (E9; lock only in threads mode, CppThreads.swift)
    let mMutexPos = CppMutex()
    let mMutexFeatures = CppMutex()
    let mMutexMap = CppMutex()
    /// static std::mutex mGlobalMutex
    static let mGlobalMutex = CppMutex()

    // MARK: Atlas file backups (E6; MapPoint::PreSave writes them, PostLoad reads them)
    var mBackupObservationsId1 = SortedMap<Int, Int>()
    var mBackupObservationsId2 = SortedMap<Int, Int>()
    /// Uninitialised in the C++ (MapPoint::PreSave leaves it unchanged when the reference keyframe is
    /// not saved); -1, an id no keyframe has, so that PostLoad restores such a reference as nil
    /// ("ERROR: MP without KF reference") instead of keyframe 0.
    var mBackupRefKFId: Int = -1
    var mBackupReplacedId: Int = -1

    /// MapPoint::MapPoint(), the empty point Boost creates before it reads one from an atlas file
    /// (E6). The id is the stored one, not drawn from nNextId; MapPoint::PostLoad restores pointers.
    init(restoringId id: Int) {
        mnId = id
    }

    /// MapPoint(const Eigen::Vector3f &Pos, KeyFrame* pRefKF, Map* pMap)
    init(_ Pos: Vector3f, _ pRefKF: KeyFrame, _ pMap: Map?) {
        mnFirstKFid = pRefKF.mnId
        mnFirstFrame = pRefKF.mnFrameId
        nObs = 0
        mpRefKF = pRefKF
        mpMap = pMap
        mnOriginMapId = pMap!.GetId()
        mfMinDistance = 0
        mfMaxDistance = 0
        SetWorldPos(Pos)

        mNormalVector = Vector3f(repeating: 0)

        mbTrackInViewR = false
        mbTrackInView = false

        // MapPoints can be created from Tracking and Local Mapping. This mutex avoid conflicts with id.
        pMap!.mMutexPointCreation.lock(); defer { pMap!.mMutexPointCreation.unlock() }
        mnId = MapPoint.nNextId
        MapPoint.nNextId += 1
    }
    /// MapPoint(const Eigen::Vector3f &Pos, Map* pMap, Frame* pFrame, const int &idxF)
    init(_ Pos: Vector3f, _ pMap: Map?, _ pFrame: Frame, _ idxF: Int) {
        mnFirstKFid = -1
        mnFirstFrame = pFrame.mnId
        nObs = 0
        mpRefKF = nil
        mpMap = pMap
        mnOriginMapId = pMap!.GetId()
        SetWorldPos(Pos)

        var Ow: Vector3f
        if pFrame.Nleft == -1 || idxF < pFrame.Nleft {
            Ow = pFrame.GetCameraCenter()
        } else {
            let Rwl: Matrix3f = pFrame.GetRwc()
            let tlr: Vector3f = pFrame.GetRelativePoseTlr().translation()
            let twl: Vector3f = pFrame.GetOw()

            Ow = lieMatMul(Rwl, tlr) + twl
        }
        mNormalVector = mWorldPos - Ow
        let nrm0 = eigenNorm(mNormalVector)
        mNormalVector = Vector3f(mNormalVector.x / nrm0, mNormalVector.y / nrm0, mNormalVector.z / nrm0)

        let PC: Vector3f = mWorldPos - Ow
        let dist: Float = eigenNorm(PC)
        let level: Int
        if pFrame.Nleft == -1 {
            level = pFrame.mvKeysUn[idxF].octave
        } else if idxF < pFrame.Nleft {
            level = pFrame.mvKeys[idxF].octave
        } else {
            level = pFrame.mvKeysRight[idxF < pFrame.mvKeysRight.count ? idxF : idxF - pFrame.Nleft].octave
        }
        let levelScaleFactor: Float = pFrame.mvScaleFactors[level]
        let nLevels: Int = pFrame.mnScaleLevels

        mfMaxDistance = dist * levelScaleFactor
        mfMinDistance = mfMaxDistance / pFrame.mvScaleFactors[nLevels - 1]

        mDescriptor = Array(pFrame.descriptor(idxF))

        // MapPoints can be created from Tracking and Local Mapping. This mutex avoid conflicts with id.
        pMap!.mMutexPointCreation.lock(); defer { pMap!.mMutexPointCreation.unlock() }
        mnId = MapPoint.nNextId
        MapPoint.nNextId += 1
    }

    func SetWorldPos(_ Pos: Vector3f) {
        MapPoint.mGlobalMutex.lock(); defer { MapPoint.mGlobalMutex.unlock() }
        mMutexPos.lock(); defer { mMutexPos.unlock() }
        mWorldPos = Pos
    }
    func GetWorldPos() -> Vector3f {
        mMutexPos.lock(); defer { mMutexPos.unlock() }
        return mWorldPos
    }
    func GetNormal() -> Vector3f {
        mMutexPos.lock(); defer { mMutexPos.unlock() }
        return mNormalVector
    }
    func SetNormalVector(_ normal: Vector3f) {
        mMutexPos.lock(); defer { mMutexPos.unlock() }
        mNormalVector = normal
    }
    func GetReferenceKeyFrame() -> KeyFrame? {
        mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }
        return mpRefKF
    }

    func GetObservations() -> RefMap<KeyFrame, (Int, Int)> {
        mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }
        return mObservations.unsharedCopy() // threads mode: storage of its own (CppThreads.swift)
    }
    func Observations() -> Int {
        mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }
        return nObs
    }
    /// MapPoint::AddObservation
    func AddObservation(_ pKF: KeyFrame, _ idx: Int) {
        mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }
        var indexes: (Int, Int)
        if let e = mObservations[pKF] {
            indexes = e
        } else {
            indexes = (-1, -1)
        }

        if pKF.NLeft != -1 && idx >= pKF.NLeft {
            indexes.1 = idx
        } else {
            indexes.0 = idx
        }

        mObservations[pKF] = indexes

        if pKF.mpCamera2 == nil && pKF.mvuRight[idx] >= 0 {
            nObs += 2
        } else {
            nObs += 1
        }
    }
    /// MapPoint::EraseObservation
    func EraseObservation(_ pKF: KeyFrame) {
        var bBad = false
        do {
            mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }
            if let indexes = mObservations[pKF] {
                let leftIndex = indexes.0, rightIndex = indexes.1

                if leftIndex != -1 {
                    if pKF.mpCamera2 == nil && pKF.mvuRight[leftIndex] >= 0 {
                        nObs -= 2
                    } else {
                        nObs -= 1
                    }
                }
                if rightIndex != -1 {
                    nObs -= 1
                }

                mObservations[pKF] = nil

                if mpRefKF === pKF {
                    // C++: mObservations.begin()->first (undefined behaviour on an empty map).
                    mpRefKF = mObservations.keys.first
                }

                // If only 2 observations or less, discard point
                if nObs <= 2 {
                    bBad = true
                }
            }
        }

        if bBad {
            SetBadFlag()
        }
    }
    /// GetIndexInKeyFrame: (-1, -1) if not observed by pKF.
    func GetIndexInKeyFrame(_ pKF: KeyFrame) -> (Int, Int) {
        mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }
        return mObservations[pKF] ?? (-1, -1)
    }
    func IsInKeyFrame(_ pKF: KeyFrame) -> Bool {
        mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }
        return mObservations.contains(pKF)
    }

    /// MapPoint::SetBadFlag
    func SetBadFlag() {
        var obs = RefMap<KeyFrame, (Int, Int)>()
        do {
            mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }
            mMutexPos.lock(); defer { mMutexPos.unlock() }
            mbBad = true
            obs = mObservations
            mObservations.removeAll()
        }
        for (pKF, indexes) in obs {
            let leftIndex = indexes.0, rightIndex = indexes.1
            if leftIndex != -1 {
                pKF.EraseMapPointMatch(leftIndex)
            }
            if rightIndex != -1 {
                pKF.EraseMapPointMatch(rightIndex)
            }
        }

        mpMap!.EraseMapPoint(self)
    }
    func isBad() -> Bool {
        mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }
        mMutexPos.lock(); defer { mMutexPos.unlock() }
        return mbBad
    }
    /// MapPoint::Replace
    func Replace(_ pMP: MapPoint) {
        if pMP.mnId == self.mnId {
            return
        }

        var nvisible = 0, nfound = 0
        var obs = RefMap<KeyFrame, (Int, Int)>()
        do {
            mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }
            mMutexPos.lock(); defer { mMutexPos.unlock() }
            obs = mObservations
            mObservations.removeAll()
            mbBad = true
            nvisible = mnVisible
            nfound = mnFound
            mpReplaced = pMP
        }

        for (pKF, indexes) in obs {
            // Replace measurement in keyframe
            let leftIndex = indexes.0, rightIndex = indexes.1

            if !pMP.IsInKeyFrame(pKF) {
                if leftIndex != -1 {
                    pKF.ReplaceMapPointMatch(leftIndex, pMP)
                    pMP.AddObservation(pKF, leftIndex)
                }
                if rightIndex != -1 {
                    pKF.ReplaceMapPointMatch(rightIndex, pMP)
                    pMP.AddObservation(pKF, rightIndex)
                }
            } else {
                if leftIndex != -1 {
                    pKF.EraseMapPointMatch(leftIndex)
                }
                if rightIndex != -1 {
                    pKF.EraseMapPointMatch(rightIndex)
                }
            }
        }
        pMP.IncreaseFound(nfound)
        pMP.IncreaseVisible(nvisible)
        pMP.ComputeDistinctiveDescriptors()

        mpMap!.EraseMapPoint(self)
    }
    func GetReplaced() -> MapPoint? {
        mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }
        mMutexPos.lock(); defer { mMutexPos.unlock() }
        return mpReplaced
    }

    func IncreaseVisible(_ n: Int = 1) {
        mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }
        mnVisible += n
    }
    func IncreaseFound(_ n: Int = 1) {
        mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }
        mnFound += n
    }
    func GetFoundRatio() -> Float {
        mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }
        return Float(mnFound) / Float(mnVisible)
    }
    /// MapPoint::GetFound: inline in MapPoint.h, without a lock (as in the C++).
    func GetFound() -> Int {
        return mnFound
    }

    /// MapPoint::ComputeDistinctiveDescriptors
    func ComputeDistinctiveDescriptors() {
        // Retrieve all observed descriptors
        var observations = RefMap<KeyFrame, (Int, Int)>()

        do {
            mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }
            if mbBad {
                return
            }
            observations = mObservations
        }

        if observations.isEmpty {
            return
        }

        var vDescriptors: [ArraySlice<UInt8>] = []
        vDescriptors.reserveCapacity(observations.count)

        for (pKF, indexes) in observations {
            if !pKF.isBad() {
                let leftIndex = indexes.0, rightIndex = indexes.1

                if leftIndex != -1 {
                    vDescriptors.append(pKF.descriptor(leftIndex))
                }
                if rightIndex != -1 {
                    vDescriptors.append(pKF.descriptor(rightIndex))
                }
            }
        }

        if vDescriptors.isEmpty {
            return
        }

        if let BestIdx = orbDistinctiveDescriptorIndex(vDescriptors) {
            mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }
            mDescriptor = Array(vDescriptors[BestIdx])
        }
    }
    func GetDescriptor() -> [UInt8] {
        mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }
        return mDescriptor
    }
    /// MapPoint::UpdateNormalAndDepth
    func UpdateNormalAndDepth() {
        var observations = RefMap<KeyFrame, (Int, Int)>()
        var pRefKF: KeyFrame?
        var Pos = Vector3f(repeating: 0)
        do {
            mMutexFeatures.lock(); defer { mMutexFeatures.unlock() }
            mMutexPos.lock(); defer { mMutexPos.unlock() }
            if mbBad {
                return
            }
            observations = mObservations
            pRefKF = mpRefKF
            Pos = mWorldPos
        }

        if observations.isEmpty {
            return
        }

        // The camera centres of the observations in the order the C++ adds the normals (left, then right).
        var centers: [Vector3f] = []
        centers.reserveCapacity(observations.count)
        for (pKF, indexes) in observations {
            let leftIndex = indexes.0, rightIndex = indexes.1
            if leftIndex != -1 {
                centers.append(pKF.GetCameraCenter())
            }
            if rightIndex != -1 {
                centers.append(pKF.GetRightCameraCenter())
            }
        }

        // The C++ dereferences pRefKF without a check.
        guard let pRef = pRefKF else { return }

        // observations[pRefKF] inserts (0, 0) into the local copy when pRefKF is not an observer.
        let indexes = observations[pRef] ?? (0, 0)
        let leftIndex = indexes.0, rightIndex = indexes.1
        let level: Int
        if pRef.NLeft == -1 {
            level = pRef.mvKeysUn[leftIndex].octave
        } else if leftIndex != -1 {
            level = pRef.mvKeys[leftIndex].octave
        } else {
            level = pRef.mvKeysRight[rightIndex - pRef.NLeft].octave
        }

        if let g = orbNormalAndDepth(position: Pos, observerCenters: centers, referenceCenter: pRef.GetCameraCenter(),
                                     referenceOctave: level, scaleFactors: pRef.mvScaleFactors) {
            mMutexPos.lock(); defer { mMutexPos.unlock() }
            mfMaxDistance = g.maxDistance
            mfMinDistance = g.minDistance
            mNormalVector = g.normal
        }
    }
    func GetMinDistanceInvariance() -> Float {
        mMutexPos.lock(); defer { mMutexPos.unlock() }
        return 0.8 * mfMinDistance
    }
    func GetMaxDistanceInvariance() -> Float {
        mMutexPos.lock(); defer { mMutexPos.unlock() }
        return 1.2 * mfMaxDistance
    }
    /// MapPoint::PredictScale(const float&, KeyFrame*)
    func PredictScale(_ currentDist: Float, _ pKF: KeyFrame) -> Int {
        let g: ORBPointGeometry
        do {
            mMutexPos.lock(); defer { mMutexPos.unlock() }
            g = ORBPointGeometry(normal: mNormalVector, maxDistance: mfMaxDistance, minDistance: mfMinDistance)
        }
        return g.predictScale(currentDistance: currentDist, logScaleFactor: pKF.mfLogScaleFactor, nLevels: pKF.mnScaleLevels)
    }
    /// MapPoint::PredictScale(const float&, Frame*)
    func PredictScale(_ currentDist: Float, _ pF: Frame) -> Int {
        let g: ORBPointGeometry
        do {
            mMutexPos.lock(); defer { mMutexPos.unlock() }
            g = ORBPointGeometry(normal: mNormalVector, maxDistance: mfMaxDistance, minDistance: mfMinDistance)
        }
        return g.predictScale(currentDistance: currentDist, logScaleFactor: pF.mfLogScaleFactor, nLevels: pF.mnScaleLevels)
    }

    func GetMap() -> Map? {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        return mpMap
    }
    func UpdateMap(_ pMap: Map?) {
        mMutexMap.lock(); defer { mMutexMap.unlock() }
        mpMap = pMap
    }

    /// Breaks the reference cycles when the System is released (PORTING.md).
    func releaseReferences() {
        mObservations.removeAll()
        mpRefKF = nil
        mpReplaced = nil
        mpMap = nil
    }
}
