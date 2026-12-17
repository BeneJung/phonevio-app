//
//  OrbSlamProcess.swift
//  PhoneVIO: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  ORB-SLAM3 keeps some state per process, not per System: DUtils::Random is seeded once per
//  process, the ids of Frame, KeyFrame, MapPoint, Map and GeometricCamera count on from the System
//  before (and Tracking compares frame ids with mnLastRelocFrameId = 0), and Frame's intrinsics,
//  image bounds and grid factors are computed by the first frame of the process only
//  (Frame::mbInitialComputations). A second System in one process therefore differs from the same
//  System in a fresh process (found by the semi-live checks, 4 Dec 2026). The app runs one System per
//  recording, many in one process: `OrbSlamProcess.reset()` sets all of it back to the values of a
//  fresh process, so that every run equals a run in a fresh process (app phase, E20, 5 Dec 2026).
//  Call it before creating a System, never while one lives (one System per process at a time, as
//  OrbSlamOptions.current already requires). Nothing of ORB-SLAM3 itself changes.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation

enum OrbSlamProcess {
    /// Every piece of process-wide state of the port, set back to its value at the start of a process.
    static func reset() {
        DUtils.Random.mutex.lock()
        DUtils.Random.m_already_seeded = false
        DUtils.Random.seeded = false
        DUtils.Random.position = 0
        DUtils.Random.r = [UInt32](repeating: 0, count: 34)
        DUtils.Random.mutex.unlock()
        Frame.nNextId = 0
        Frame.fx = 0; Frame.fy = 0; Frame.cx = 0; Frame.cy = 0
        Frame.invfx = 0; Frame.invfy = 0
        Frame.mfGridElementWidthInv = 0
        Frame.mfGridElementHeightInv = 0
        Frame.mnMinX = 0; Frame.mnMaxX = 0; Frame.mnMinY = 0; Frame.mnMaxY = 0
        Frame.mbInitialComputations = true
        KeyFrame.nNextId = 0
        MapPoint.nNextId = 0
        Map.nNextId = 0
        GeometricCamera.nNextId = 0
        Verbose.th = .VERBOSITY_NORMAL
        OrbSlamOptions.current = OrbSlamOptions()
        cppThreadsActive = false
    }

    /// Breaks the reference cycles that `System.Release` leaves (app phase check, 5 Dec 2026). Release
    /// frees the keyframes and map points of the maps the atlas still holds, but not those of a map
    /// cleared by a reset (Map.clear only takes them out of the map, as the C++ leaves them undeleted),
    /// and the keyframe database's inverted file keeps every keyframe it holds alive (keyframe ->
    /// database -> keyframe). With them the vocabulary stays too: about 70 to 100 MB left behind per run
    /// in one process (measured on the Mac). This walks every keyframe and map point reachable from the
    /// atlas, the tracker (its frames and the reference keyframe of every frame, which also reaches the
    /// cleared maps), the mapper, the loop closer and the database, cuts their links, and empties the
    /// database's inverted file. Call it after Shutdown, when the results have been read, before Release; it does
    /// nothing unless the threads are at rest (as Release). Nothing of a run changes: it runs after it.
    static func releaseCycles(_ system: System) {
        guard system.isShutDown(), system.WaitForThreads(2) else { return }
        var kfs: [KeyFrame] = [], mps: [MapPoint] = []
        var seenKF = Set<ObjectIdentifier>(), seenMP = Set<ObjectIdentifier>()
        func kf(_ k: KeyFrame?) { if let k = k, seenKF.insert(ObjectIdentifier(k)).inserted { kfs.append(k) } }
        func mp(_ p: MapPoint?) { if let p = p, seenMP.insert(ObjectIdentifier(p)).inserted { mps.append(p) } }
        if let atlas = system.mpAtlas {
            var maps = atlas.mspMaps.array + atlas.mspBadMaps.array + atlas.mvpBackupMaps
            if let m = atlas.mpCurrentMap { maps.append(m) }
            for m in maps {
                m.mspKeyFrames.forEach(kf); m.mvpBackupKeyFrames.forEach(kf); m.mvpKeyFrameOrigins.forEach(kf)
                kf(m.mpKFinitial); kf(m.mpKFlowerID); kf(m.mpFirstRegionKF)
                m.mspMapPoints.forEach(mp); m.mvpBackupMapPoints.forEach(mp); m.mvpReferenceMapPoints.forEach(mp)
            }
        }
        var databases: [KeyFrameDatabase] = []
        if let db = system.mpKeyFrameDatabase { databases.append(db) }
        if let t = system.mpTracker {
            databases.append(t.mpKeyFrameDB)
            t.mlpReferences.forEach(kf)
            kf(t.mpReferenceKF); kf(t.mpLastKeyFrame)
            t.mvpLocalKeyFrames.forEach(kf); t.mvpLocalMapPoints.forEach(mp); t.mlpTemporalPoints.forEach(mp)
            for f in [t.mCurrentFrame, t.mLastFrame, t.mInitialFrame] {
                kf(f.mpReferenceKF); kf(f.mpLastKeyFrame); f.mvpMapPoints.forEach(mp)
            }
        }
        if let l = system.mpLocalMapper {
            l.mlNewKeyFrames.forEach(kf); kf(l.mpCurrentKeyFrame); l.mlpRecentAddedMapPoints.forEach(mp)
        }
        if let c = system.mpLoopCloser {
            c.mlpLoopKeyFrameQueue.forEach(kf)
            for k in [c.mpCurrentKF, c.mpLastCurrentKF, c.mpMatchedKF, c.mpLoopLastCurrentKF, c.mpLoopMatchedKF,
                      c.mpMergeLastCurrentKF, c.mpMergeMatchedKF] { kf(k) }
            c.mvpCurrentConnectedKFs.forEach(kf); c.mvpMergeConnectedKFs.forEach(kf)
            for list in [c.mvpCurrentMatchedPoints, c.mvpLoopMapPoints, c.mvpLoopMPs, c.mvpLoopMatchedMPs,
                         c.mvpMergeMPs, c.mvpMergeMatchedMPs] { list.forEach(mp) }
        }
        for db in databases { for list in db.mvInvertedFile { list.forEach(kf) } }
        // Everything linked to those.
        var i = 0, j = 0
        while i < kfs.count || j < mps.count {
            while i < kfs.count {
                let k = kfs[i]; i += 1
                k.mvpMapPoints.forEach(mp)
                kf(k.mpParent); k.mspChildrens.forEach(kf); k.mspLoopEdges.forEach(kf); k.mspMergeEdges.forEach(kf)
                for c in k.mConnectedKeyFrameWeights { kf(c.key) }
                k.mvpOrderedConnectedKeyFrames.forEach(kf)
                kf(k.mPrevKF); kf(k.mNextKF)
                k.mvpLoopCandKFs.forEach(kf); k.mvpMergeCandKFs.forEach(kf)
            }
            while j < mps.count {
                let p = mps[j]; j += 1
                for o in p.mObservations { kf(o.key) }
                kf(p.mpRefKF); mp(p.mpReplaced)
            }
        }
        for k in kfs { k.releaseReferences(); k.mpKeyFrameDB = nil }
        for p in mps { p.releaseReferences() }
        for db in databases { db.mvInvertedFile.removeAll() }
    }
}
