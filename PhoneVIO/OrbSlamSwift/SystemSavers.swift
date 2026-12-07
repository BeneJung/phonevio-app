//
//  SystemSavers.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of ORB-SLAM3's trajectory savers that System.swift does not have (src/System.cc,
//  commit 4452a3c; README.md E12): SaveTrajectoryTUM, SaveKeyFrameTrajectoryTUM,
//  SaveTrajectoryKITTI, SaveTrajectoryEuRoC(filename, pMap), SaveKeyFrameTrajectoryEuRoC(filename,
//  pMap) and SaveDebugData. The text is what the C++ writes, number for number (setprecision and
//  fixed as there).
//  Changes: the files are written at once with Foundation (the C++ streams to ofstream); a saver
//  that finds no keyframe (or a frame whose reference keyframe chain ends in nothing) skips instead
//  of dereferencing a null pointer / vpKFs[0] of an empty vector as the C++ does. SaveDebugData
//  appends to its files like ios_base::app and, as the C++ (one ofstream for all its files keeps
//  its precision), writes init_Time with 15 digits when the covariance file got a number.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation

extension System {
    private var isInertial: Bool { mSensor == .IMU_MONOCULAR || mSensor == .IMU_STEREO || mSensor == .IMU_RGBD }

    /// "%.<p>f" of the values as an ostream with fixed and setprecision(p) writes doubles (floats are
    /// promoted to double by printf as by libc++'s operator<<(float)).
    static func fixedText(_ v: Double, _ precision: Int) -> String {
        String(format: "%.\(precision)f", v)
    }

    /// One line "t x y z qx qy qz qw\n": time with setprecision(timePrecision), the pose with posePrecision.
    static func tumLine(_ time: Double, _ timePrecision: Int, _ T: Sophus.SE3f, _ posePrecision: Int) -> String {
        let q = T.unit_quaternion()
        let t = T.translation()
        let p = posePrecision
        return fixedText(time, timePrecision) + " " + fixedText(Double(t.x), p) + " " + fixedText(Double(t.y), p) + " "
            + fixedText(Double(t.z), p) + " " + fixedText(Double(q.x), p) + " " + fixedText(Double(q.y), p) + " "
            + fixedText(Double(q.z), p) + " " + fixedText(Double(q.w), p) + "\n"
    }

    /// One KITTI line: the 3x4 [R | t] row by row, setprecision(9).
    static func kittiLine(_ R: Matrix3f, _ t: Vector3f) -> String {
        func f(_ v: Float) -> String { fixedText(Double(v), 9) }
        return f(R[r: 0, c: 0]) + " " + f(R[r: 0, c: 1]) + " " + f(R[r: 0, c: 2]) + " " + f(t.x) + " "
             + f(R[r: 1, c: 0]) + " " + f(R[r: 1, c: 1]) + " " + f(R[r: 1, c: 2]) + " " + f(t.y) + " "
             + f(R[r: 2, c: 0]) + " " + f(R[r: 2, c: 1]) + " " + f(R[r: 2, c: 2]) + " " + f(t.z) + "\n"
    }

    private static func write(_ text: String, _ filename: String) {
        FileManager.default.createFile(atPath: filename, contents: text.data(using: .utf8))
    }

    /// ofstream with ios_base::app
    private static func append(_ text: String, _ filename: String) {
        if let h = FileHandle(forWritingAtPath: filename) {
            h.seekToEndOfFile()
            h.write(text.data(using: .utf8)!)
            h.closeFile()
        } else {
            write(text, filename)
        }
    }

    /// System::SaveTrajectoryTUM (monocular sensors: the C++ refuses and returns)
    func SaveTrajectoryTUM(_ filename: String) {
        print("\nSaving camera trajectory to \(filename) ...")
        if mSensor == .MONOCULAR {
            FileHandle.standardError.write("ERROR: SaveTrajectoryTUM cannot be used for monocular.\n".data(using: .utf8)!)
            return
        }

        var vpKFs = mpAtlas!.GetAllKeyFrames()
        vpKFs.sort(by: KeyFrame.lId)   // unique ids: any sort gives the C++ order
        if vpKFs.isEmpty { return }

        // Transform all keyframes so that the first keyframe is at the origin.
        let Two = vpKFs[0].GetPoseInverse()

        var out = ""
        let tracker = mpTracker!
        for i in 0..<tracker.mlRelativeFramePoses.count {
            if tracker.mlbLost[i] { continue }

            var pKF = tracker.mlpReferences[i]
            var Trw = Sophus.SE3f()

            // If the reference keyframe was culled, traverse the spanning tree to get a suitable keyframe.
            while let k = pKF, k.isBad() {
                Trw = Trw * k.mTcp
                pKF = k.GetParent()
            }
            guard let kf = pKF else { continue }   // the C++ dereferences null here

            Trw = Trw * kf.GetPose() * Two

            let Tcw = tracker.mlRelativeFramePoses[i] * Trw
            let Twc = Tcw.inverse()
            out += System.tumLine(tracker.mlFrameTimes[i], 6, Twc, 9)
        }
        System.write(out, filename)
    }

    /// System::SaveKeyFrameTrajectoryTUM
    func SaveKeyFrameTrajectoryTUM(_ filename: String) {
        print("\nSaving keyframe trajectory to \(filename) ...")

        var vpKFs = mpAtlas!.GetAllKeyFrames()
        vpKFs.sort(by: KeyFrame.lId)

        var out = ""
        for pKF in vpKFs {
            if pKF.isBad() { continue }
            // time with setprecision(6), the pose with setprecision(7)
            out += System.tumLine(pKF.mTimeStamp, 6, pKF.GetPoseInverse(), 7)
        }
        System.write(out, filename)
    }

    /// System::SaveTrajectoryKITTI (monocular sensors: the C++ refuses and returns)
    func SaveTrajectoryKITTI(_ filename: String) {
        print("\nSaving camera trajectory to \(filename) ...")
        if mSensor == .MONOCULAR {
            FileHandle.standardError.write("ERROR: SaveTrajectoryKITTI cannot be used for monocular.\n".data(using: .utf8)!)
            return
        }

        var vpKFs = mpAtlas!.GetAllKeyFrames()
        vpKFs.sort(by: KeyFrame.lId)
        if vpKFs.isEmpty { return }

        let Tow = vpKFs[0].GetPoseInverse()

        var out = ""
        let tracker = mpTracker!
        for i in 0..<tracker.mlRelativeFramePoses.count {
            var pKF = tracker.mlpReferences[i]
            var Trw = Sophus.SE3f()

            if pKF == nil { continue }

            while let k = pKF, k.isBad() {
                Trw = Trw * k.mTcp
                pKF = k.GetParent()
            }
            guard let kf = pKF else { continue }   // the C++ dereferences null here

            Trw = Trw * kf.GetPose() * Tow

            let Tcw = tracker.mlRelativeFramePoses[i] * Trw
            let Twc = Tcw.inverse()
            let R = Twc.rotationMatrix()
            let t = Twc.translation()

            out += System.kittiLine(R, t)
        }
        System.write(out, filename)
    }

    /// System::SaveTrajectoryEuRoC(filename, pMap): the frames of one map
    func SaveTrajectoryEuRoC(_ filename: String, _ pMap: Map) {
        print("\nSaving trajectory of map \(pMap.GetId()) to \(filename) ...")

        var vpKFs = pMap.GetAllKeyFrames()
        vpKFs.sort(by: KeyFrame.lId)
        if vpKFs.isEmpty { return }   // the C++ reads vpKFs[0] of an empty vector

        // Transform all keyframes so that the first keyframe is at the origin (Twb0: world to cam0
        // or world to body depending on the IMU).
        let inertial = isInertial
        let Twb0 = inertial ? vpKFs[0].GetImuPose() : vpKFs[0].GetPoseInverse()

        var out = ""
        let tracker = mpTracker!
        for i in 0..<tracker.mlRelativeFramePoses.count {
            if tracker.mlbLost[i] { continue }

            var pKF = tracker.mlpReferences[i]
            var Trw = Sophus.SE3f()

            if pKF == nil { continue }

            // If the reference keyframe was culled, traverse the spanning tree to get a suitable keyframe.
            while let k = pKF, k.isBad() {
                Trw = Trw * k.mTcp
                pKF = k.GetParent()
            }

            guard let kf = pKF, kf.GetMap() === pMap else { continue }   // from another map

            Trw = Trw * kf.GetPose() * Twb0   // Tcp*Tpw*Twb0=Tcb0 where b0 is the new world reference

            if inertial {
                let Twb = (kf.mImuCalib.mTbc * tracker.mlRelativeFramePoses[i] * Trw).inverse()
                out += System.tumLine(1e9 * tracker.mlFrameTimes[i], 6, Twb, 9)
            } else {
                let Twc = (tracker.mlRelativeFramePoses[i] * Trw).inverse()
                out += System.tumLine(1e9 * tracker.mlFrameTimes[i], 6, Twc, 9)
            }
        }
        System.write(out, filename)
        print("\nEnd of saving trajectory to \(filename) ...")
    }

    /// System::SaveKeyFrameTrajectoryEuRoC(filename, pMap): the keyframes of one map
    func SaveKeyFrameTrajectoryEuRoC(_ filename: String, _ pMap: Map) {
        print("\nSaving keyframe trajectory of map \(pMap.GetId()) to \(filename) ...")

        var vpKFs = pMap.GetAllKeyFrames()
        vpKFs.sort(by: KeyFrame.lId)

        var out = ""
        for pKF in vpKFs {
            if pKF.isBad() { continue }
            if isInertial {
                out += System.tumLine(1e9 * pKF.mTimeStamp, 6, pKF.GetImuPose(), 9)
            } else {
                out += System.tumLine(1e9 * pKF.mTimeStamp, 6, pKF.GetPoseInverse(), 9)
            }
        }
        System.write(out, filename)
    }

    /// System::SaveDebugData(iniIdx)
    func SaveDebugData(_ iniIdx: Int) {
        let lm = mpLocalMapper!
        let sect = String(lm.mInitSect)

        // 0. Save initialization trajectory
        SaveTrajectoryEuRoC("init_FrameTrajectoy_" + sect + "_" + String(iniIdx) + ".txt")

        // 1. Save scale
        System.append(System.fixedText(lm.mScale, 6) + "\n", "init_Scale_" + sect + ".txt")

        // 2. Save gravity direction
        var g = ""
        for r in 0..<3 {
            g += System.fixedText(lm.mRwg[r: r, c: 0], 6) + "," + System.fixedText(lm.mRwg[r: r, c: 1], 6) + ","
                + System.fixedText(lm.mRwg[r: r, c: 2], 6) + "\n"
        }
        System.append(g, "init_GDir_" + sect + ".txt")

        // 3. Save computational cost
        System.append(System.fixedText(lm.mCostTime, 6) + "\n", "init_CompCost_" + sect + ".txt")

        // 4. Save biases
        let bg = lm.mbg, ba = lm.mba
        System.append(System.fixedText(bg.x, 6) + "," + System.fixedText(bg.y, 6) + "," + System.fixedText(bg.z, 6) + "\n"
                      + System.fixedText(ba.x, 6) + "," + System.fixedText(ba.y, 6) + "," + System.fixedText(ba.z, 6) + "\n",
                      "init_Biases_" + sect + ".txt")

        // 5. Save covariance matrix
        var cov = ""
        var precision = 6   // the one ofstream of the C++ keeps its precision across close / open
        for i in 0..<lm.mcovInertial.rows {
            for j in 0..<lm.mcovInertial.cols {
                if j != 0 { cov += "," }
                precision = 15
                cov += System.fixedText(lm.mcovInertial[i, j], precision)
            }
            cov += "\n"
        }
        System.append(cov, "init_CovMatrix_" + sect + "_" + String(iniIdx) + ".txt")

        // 6. Save initialization time (setprecision(15) of step 5 still holds if it ran once; mcovInertial
        // is never filled in ORB-SLAM3, so this is 6 digits there)
        System.append(System.fixedText(lm.mInitTime, precision) + "\n", "init_Time_" + sect + ".txt")
    }
}
