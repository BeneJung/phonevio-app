//
//  selftest.swift (ros_live_replay)
//  PhoneVIO: ROS 2 bridge (ROSBridge), Mac test tool for the live part
//
//  `ros_live_replay --selftest`: checks of the live code that a replay of PNG files does not
//  reach: camera frames as pixel buffers (ARKit's 420f / 420v, 32BGRA), the JSON number and
//  string writer, the rate limiter, the thinning of /path, poses of the IMU body, and that
//  every rosbridge publish text is valid JSON. New code.
//

import CoreVideo
import Foundation
import simd

/// Keeps what the publisher sends.
final class CaptureSink: ROSLiveSink {
    private let lock = NSLock()
    private var items: [(topic: String, ns: Int64, message: ROSLiveMessage)] = []
    var topics: [ROSLiveTopic] = []
    func advertise(_ t: [ROSLiveTopic]) { topics = t }
    func publish(_ topic: ROSLiveTopic, stampNs: Int64, message: ROSLiveMessage) {
        lock.lock(); items.append((topic.name, stampNs, message)); lock.unlock()
    }
    func messages(_ topic: String) -> [(ns: Int64, message: ROSLiveMessage)] {
        lock.lock(); defer { lock.unlock() }
        return items.filter { $0.topic == topic }.map { ($0.ns, $0.message) }
    }
}

func runSelftest() -> Bool {
    var allOK = true
    func check(_ ok: Bool, _ what: String, _ detail: String = "") {
        allOK = allOK && ok
        print("[selftest] \(ok ? "PASS" : "FAIL")  \(what)\(detail.isEmpty ? "" : "  (\(detail))")")
    }
    func settle() { Thread.sleep(forTimeInterval: 0.3) }

    // JSON numbers: floats always marked as floats, and read back as the same Double.
    let values: [Double] = [1, -0.0, 0.1, 1e-5, 123456789.125, 1e300, -2.5e-300, 9.81, Double.pi]
    var jsonOK = true
    var texts: [String] = []
    for v in values {
        let t = ROSJSON.floatText(v)
        texts.append(t)
        let isFloat = t.contains(".") || t.contains("e")
        let back = (try? JSONSerialization.jsonObject(with: Data("[\(t)]".utf8))) as? [NSNumber]
        jsonOK = jsonOK && isFloat && back?.first?.doubleValue == v
    }
    check(jsonOK && ROSJSON.floatText(.nan) == "NaN" && ROSJSON.floatText(-.infinity) == "-Infinity",
          "JSON floats keep a '.' or exponent and read back exactly", texts.joined(separator: " "))
    let weird = "a\"b\\c\nd\t\u{1}é/€"
    let sText = ROSJSON.object([("s", .string(weird)), ("i", .int(-3)), ("u", .uint(UInt64.max))]).text
    let sBack = (try? JSONSerialization.jsonObject(with: Data(sText.utf8))) as? [String: Any]
    check(sBack?["s"] as? String == weird && (sBack?["i"] as? NSNumber)?.intValue == -3 && sText.contains("18446744073709551615"),
          "JSON strings escaped, integers exact", sText)

    // Rate limiter.
    func count(_ inHz: Double, _ maxHz: Double, seconds: Double) -> (n: Int, minGap: Double) {
        var l = ROSRateLimiter(maxHz: maxHz)
        var last: Int64?
        var n = 0
        var gap = Double.infinity
        let step = 1e9 / inHz
        for k in 0..<Int(seconds * inHz) {
            let ns = Int64(Double(k) * step) + 1_000_000_000_000
            if l.allow(ns) {
                n += 1
                if let p = last { gap = min(gap, Double(ns - p) / 1e9) }
                last = ns
            }
        }
        return (n, gap)
    }
    let a = count(30, 10, seconds: 10), b = count(11, 10, seconds: 100), c = count(100, 200, seconds: 10)
    var off = ROSRateLimiter(maxHz: 0)
    check(a.n == 100 && b.n <= 1001 && b.minGap >= 0.08 && c.n == 1000 && !off.allow(5),
          "rate limiter: 30 Hz -> 10 Hz, 11 Hz -> at most 10 Hz, 100 Hz under 200 Hz untouched, 0 = off",
          "30->10: \(a.n)/10 s, 11->10: \(b.n)/100 s (min gap \(String(format: "%.3f", b.minGap)) s), 100->200: \(c.n)/10 s")
    var back = ROSRateLimiter(maxHz: 10)
    _ = back.allow(100_000_000_000)
    check(back.allow(10_000_000_000), "rate limiter starts over when time jumps back")

    // Pixel buffers: ARKit-like 1920x1440 420f (luma used), 420v (luma scaled to full range), BGRA.
    let W = 1920, H = 1440
    var luma = [UInt8](repeating: 0, count: W * H)
    for y in 0..<H { for x in 0..<W { luma[y * W + x] = UInt8(truncatingIfNeeded: (x * 7 + y * 3) ^ (x >> 4)) } }
    func makeBiPlanar(_ format: OSType) -> CVPixelBuffer {
        var pb: CVPixelBuffer?
        CVPixelBufferCreate(nil, W, H, format, [kCVPixelBufferIOSurfacePropertiesKey: [:]] as CFDictionary, &pb)
        let p = pb!
        CVPixelBufferLockBaseAddress(p, [])
        let base = CVPixelBufferGetBaseAddressOfPlane(p, 0)!.assumingMemoryBound(to: UInt8.self)
        let rb = CVPixelBufferGetBytesPerRowOfPlane(p, 0)
        for y in 0..<H { for x in 0..<W { base[y * rb + x] = luma[y * W + x] } }
        let cb = CVPixelBufferGetBaseAddressOfPlane(p, 1)!.assumingMemoryBound(to: UInt8.self)
        memset(cb, 128, CVPixelBufferGetBytesPerRowOfPlane(p, 1) * CVPixelBufferGetHeightOfPlane(p, 1))
        CVPixelBufferUnlockBaseAddress(p, [])
        return p
    }
    let expected = ROSLivePublisher.shrink(luma, width: W, height: H, maxWidth: 640)
    let full = ROSLivePublisher.grayFromPixelBuffer(makeBiPlanar(kCVPixelFormatType_420YpCbCr8BiPlanarFullRange), maxWidth: 640)
    check(full != nil && full!.pixels == expected.0 && full!.width == 640 && full!.height == 480 && full!.factor == 3 && full!.sourceWidth == W,
          "420f pixel buffer: luma, shrunk 3x to 640x480 (box mean)")
    let video = ROSLivePublisher.grayFromPixelBuffer(makeBiPlanar(kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange), maxWidth: 640)
    let videoExp = expected.0.map { UInt8(max(0, min(255, (Int($0) - 16) * 255 / 219))) }
    check(video?.pixels == videoExp, "420v pixel buffer: luma 16...235 stretched to 0...255")
    var bgra: CVPixelBuffer?
    CVPixelBufferCreate(nil, 4, 2, kCVPixelFormatType_32BGRA, nil, &bgra)
    CVPixelBufferLockBaseAddress(bgra!, [])
    let bp = CVPixelBufferGetBaseAddress(bgra!)!.assumingMemoryBound(to: UInt8.self)
    let brb = CVPixelBufferGetBytesPerRow(bgra!)
    let colours: [(UInt8, UInt8, UInt8)] = [(255, 0, 0), (0, 255, 0), (0, 0, 255), (255, 255, 255)]  // B G R
    for y in 0..<2 { for x in 0..<4 { let q = bp + y * brb + 4 * x; (q[0], q[1], q[2], q[3]) = (colours[x].0, colours[x].1, colours[x].2, 255) } }
    CVPixelBufferUnlockBaseAddress(bgra!, [])
    let g = ROSLivePublisher.grayFromPixelBuffer(bgra!, maxWidth: 640)
    check(g?.pixels == [29, 149, 77, 255, 29, 149, 77, 255], "32BGRA pixel buffer: Rec. 601 grey (weights 29, 150, 77 / 256)", "\(g?.pixels ?? [])")

    // Publisher end to end with a capture sink: pixel buffer frame + CameraInfo scaling,
    // IMU-body poses, path thinning, map points.
    var o = ROSLivePublisher.Options()
    o.poseMaxHz = .infinity
    o.pathMaxHz = .infinity
    o.pathMaxPoses = 10
    o.imageMaxHz = .infinity
    o.stampOffsetNs = 1_000
    let pub = ROSLivePublisher(options: o)
    let sink = CaptureSink()
    pub.add(sink)
    pub.publishPose(ns: 5, T_world_body: .identity, body: .imu)  // no calibration yet: must be skipped
    settle()
    check(sink.messages("/pose").isEmpty, "IMU-body pose without calibration is skipped")
    let T_imu_cam = RigidTransform(rotation: simd_quatd(angle: 0.3, axis: simd_normalize(SIMD3(1, 2, 3))), translation: SIMD3(0.01, -0.02, 0.03))
    pub.setCalibration(ROSLiveCalibration(camera: ROSCameraCalibration(width: 1920, height: 1440, fx: 1500, fy: 1501, cx: 960.5, cy: 719.25,
                                                                       distortion: []),
                                          T_imu_cam: T_imu_cam), stampNs: 0)
    pub.publishCameraFrame(ns: 10, pixelBuffer: makeBiPlanar(kCVPixelFormatType_420YpCbCr8BiPlanarFullRange))
    settle()
    let info = sink.messages("/camera/camera_info").first?.message as? ROSCameraInfo
    let img = sink.messages("/camera/image/compressed").first
    let kOK = info.map { abs($0.k[0] - 500) < 1e-12 && abs($0.k[4] - 1501.0 / 3) < 1e-12 && abs($0.k[2] - ((960.5 + 0.5) / 3 - 0.5)) < 1e-12
        && abs($0.k[5] - ((719.25 + 0.5) / 3 - 0.5)) < 1e-12 && $0.width == 640 && $0.height == 480 } ?? false
    check(kOK && img?.ns == 1_010, "pixel buffer frame: image and CameraInfo scaled to 640x480, stamp offset applied",
          info.map { "fx \($0.k[0]) cx \($0.k[2]) cy \($0.k[5])" } ?? "no CameraInfo")
    let T_wb = RigidTransform(rotation: simd_quatd(angle: 1.1, axis: SIMD3(0, 0, 1)), translation: SIMD3(1, 2, 3))
    for k in 0..<100 { pub.publishPose(ns: 100 + Int64(k) * 10_000_000, T_world_body: T_wb, body: .imu) }
    settle()
    let poses = sink.messages("/pose")
    let p0 = poses.first?.message as? ROSPoseStamped
    let T_link = T_wb * T_imu_cam * ROSFrames.T_link_optical.inverse
    let posOK = p0.map { simd_length($0.pose.position - T_link.translation) < 1e-12
        && abs(abs(simd_dot($0.pose.orientation.vector, T_link.rotation.vector)) - 1) < 1e-12 } ?? false
    check(poses.count == 100 && posOK, "IMU-body poses become camera_link = T_wb * T_imu_cam * T_optical_link", "\(poses.count) poses")
    let paths = sink.messages("/path").map { $0.message as! ROSPath }
    let last = paths.last?.poses.map { $0.header.stamp.nanoseconds } ?? []
    check(paths.count == 100 && last.count <= 11 && last == last.sorted() && last.last == poses.last?.ns,
          "/path keeps at most pathMaxPoses (thinned evenly), ends at the newest pose", "last path \(last.count) poses")
    pub.publishMapPoints(ns: 2_000_000_000, points: (0..<300_000).map { SIMD3<Float>(Float($0), 0, 0) })
    settle()
    let cloud = sink.messages("/map_points").first?.message as? ROSPointCloud2
    check(cloud?.width == 200_000, "map points thinned to mapMaxPoints", "\(cloud?.width ?? 0) points")

    // Every message the publisher made becomes a valid rosbridge publish text.
    var bad = 0, n = 0
    for t in ROSLiveTopic.all {
        for m in sink.messages(t.name) {
            n += 1
            let text = ROSBridgeClient.publishText(topic: t.name, message: m.message)
            if (try? JSONSerialization.jsonObject(with: Data(text.utf8))) == nil { bad += 1 }
        }
    }
    check(n > 0 && bad == 0, "rosbridge publish texts are valid JSON", "\(n) messages")
    let stats = pub.statistics()
    check(stats["/pose"]?.sent == 100 && stats["/camera/image/compressed"]?.sent == 1, "statistics count what was sent")
    print("[selftest] \(allOK ? "ALL PASSED" : "SOME FAILED")")
    return allOK
}
