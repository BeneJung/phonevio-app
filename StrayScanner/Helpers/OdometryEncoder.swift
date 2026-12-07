//
//  OdometryEncoder.swift
//  StrayScanner
//
//  Created by Kenneth Blomqvist on 1/31/21.
//  Copyright © 2021 Stray Robots. All rights reserved.
//
//  PhoneVIO, 5 Dec 2026: takes the frame of either source (FrameSource.swift). A recording made
//  with ARKit has the columns and values it always had, ARKit's pose among them. One made with the
//  camera alone has no pose columns at all (there is no ARKit pose, and none is made up), and has
//  the picture's exposure, ISO and lens position instead.
//

import Foundation
import Accelerate
import AVFoundation
import simd

class OdometryEncoder {
    let path: URL
    let q_AC = simd_quatf(ix: 1.0, iy: 0.0, iz: 0.0, r: 0.0)
    let fileHandle: FileHandle
    /// ARKit's poses are written (the columns x to qw); false for the camera alone.
    let arkitPoses: Bool

    init(url: URL, arkitPoses: Bool) {
        self.path = url
        self.arkitPoses = arkitPoses
        let header = arkitPoses
            ? "timestamp, frame, x, y, z, qx, qy, qz, qw, fx, fy, cx, cy, distortion_center_x, distortion_center_y\n"
            : "timestamp, frame, fx, fy, cx, cy, distortion_center_x, distortion_center_y, exposure_s, iso, lens_position\n"
        do {
            try "".write(to: self.path, atomically: true, encoding: .utf8)
            self.fileHandle = try FileHandle(forWritingTo: self.path)
            self.fileHandle.write(header.data(using: .utf8)!)
        } catch let error {
            print("Can't create file \(self.path.absoluteString). \(error.localizedDescription)")
            preconditionFailure("Can't open odometry file for writing.")
        }
        
    }

    func add(frame: CameraFrame, currentFrame: Int) {
        let frameNumber = String(format: "%06d", currentFrame)

        let intrinsics = frame.intrinsics
        let fx = intrinsics.columns.0.x
        let fy = intrinsics.columns.1.y
        let cx = intrinsics.columns.2.x
        let cy = intrinsics.columns.2.y

        let distortionCenter = frame.lensDistortionCenter
        let dcx = distortionCenter.map { "\($0.x)" } ?? ""
        let dcy = distortionCenter.map { "\($0.y)" } ?? ""

        let line: String
        if arkitPoses {
            // The seven pose cells stay empty if a frame ever came without ARKit's pose: never a made-up one.
            var pose = ", , , , , , "
            if let transform = frame.arkitPose {
                let xyz: vector_float3 = getTranslation(T: transform)
                let q_WA = simd_quatf(transform)
                let q: vector_float4 = (q_WA * q_AC).vector
                pose = "\(xyz.x), \(xyz.y), \(xyz.z), \(q.x), \(q.y), \(q.z), \(q.w)"
            }
            line = "\(frame.timestamp), \(frameNumber), \(pose), \(fx), \(fy), \(cx), \(cy), \(dcx), \(dcy)\n"
        } else {
            let exposure = frame.exposureDuration.map { "\($0)" } ?? ""
            let iso = frame.iso.map { "\($0)" } ?? ""
            let lens = frame.lensPosition.map { "\($0)" } ?? ""
            line = "\(frame.timestamp), \(frameNumber), \(fx), \(fy), \(cx), \(cy), \(dcx), \(dcy), \(exposure), \(iso), \(lens)\n"
        }
        self.fileHandle.write(line.data(using: .utf8)!)
    }

    func done() {
        do {
            try self.fileHandle.close()
        } catch let error {
            print("Can't close odometry file \(self.path.absoluteString). \(error.localizedDescription)")
        }
    }

    private func getTranslation(T: simd_float4x4) -> vector_float3 {
        let t = T[3]
        return vector_float3(t.x, t.y, t.z)
    }
}
