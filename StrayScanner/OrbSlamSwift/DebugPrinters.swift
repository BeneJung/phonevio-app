//
//  DebugPrinters.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  ORB-SLAM3's debug printers (README.md E17): MapPoint::PrintObservations (MapPoint.cc),
//  KeyFrame::PrintPointDistribution (KeyFrame.h) and Frame::PrintPointDistribution (Frame.h), as
//  extensions of the port's classes.
//  Changes: each printer prints what the C++ prints (cout) and also returns the text, so that the
//  app can show it without a console. Containers are iterated in the port's order (mnId, PORTING.md
//  section 4), so lines may come in another order than in a C++ run. The C++ printers read
//  mObservations / mvpMapPoints without a lock; here they take the lock of the C++ getter of the same
//  member (GetObservations / GetMapPointMatches: mMutexFeatures), because in threads mode (E9) an
//  unlocked read of a Swift dictionary or array that another thread changes can crash, not only
//  read a stale value (PORTING.md X5); in the sequential mode the lock does nothing.
//  Map::PrintEssentialGraph, Map::CheckEssentialGraph and Map::printReprojectionError are declared in
//  Map.h but defined nowhere upstream: there is no body to translate, so they are left out.
//  Checked: these three printers were compared with the C++ printers on a map from real EuRoC images
//  while the port was written (that check tool is not among scripts/oss_check).
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation

extension MapPoint {
    /// MapPoint::PrintObservations
    @discardableResult
    func PrintObservations() -> String {
        var out = "MP_OBS: MP \(mnId)\n"
        let observations = mMutexFeatures.sync { mObservations }
        for (pKFi, _) in observations {
            out += "--OBS in KF \(pKFi.mnId) in map \(pKFi.GetMap()!.GetId())\n"
        }
        print(out, terminator: "")
        return out
    }
}

extension KeyFrame {
    /// KeyFrame::PrintPointDistribution (KeyFrame.h)
    @discardableResult
    func PrintPointDistribution() -> String {
        var left = 0, right = 0
        let Nlim = (NLeft != -1) ? NLeft : N
        let vpMapPoints = mMutexFeatures.sync { mvpMapPoints }
        for i in 0..<N {
            if vpMapPoints[i] != nil {
                if i < Nlim { left += 1 } else { right += 1 }
            }
        }
        let out = "Point distribution in KeyFrame: left-> \(left) --- right-> \(right)\n"
        print(out, terminator: "")
        return out
    }
}

extension Frame {
    /// Frame::PrintPointDistribution (Frame.h)
    @discardableResult
    func PrintPointDistribution() -> String {
        var left = 0, right = 0
        let Nlim = (Nleft != -1) ? Nleft : N
        for i in 0..<N {
            if mvpMapPoints[i] != nil && !mvbOutlier[i] {
                if i < Nlim { left += 1 } else { right += 1 }
            }
        }
        let out = "Point distribution in Frame: left-> \(left) --- right-> \(right)\n"
        print(out, terminator: "")
        return out
    }
}
