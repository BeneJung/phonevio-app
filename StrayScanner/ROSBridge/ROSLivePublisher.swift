//
//  ROSLivePublisher.swift
//  PhoneVIO: ROS 2 bridge (ROSBridge), live part
//
//  What the app calls while it runs: camera frames, IMU samples, poses, map points and the
//  calibration go in; ROS 2 messages (ROSMessages.swift) come out, thinned by rate limits so
//  that Wi-Fi is not flooded, and go to every sink: the Foxglove WebSocket server
//  (FoxgloveServer.swift) and the rosbridge client (ROSBridgeClient.swift). New code.
//
//  Topics and frames are those of the bag export (ROSBagExport.swift, ROSFrames.swift):
//    /camera/image/compressed  sensor_msgs/CompressedImage  camera_optical_frame, grey JPEG
//    /camera/camera_info       sensor_msgs/CameraInfo       camera_optical_frame, with each image
//    /imu                      sensor_msgs/Imu              imu_link
//    /pose                     geometry_msgs/PoseStamped    camera_link in map
//    /tf                       tf2_msgs/TFMessage           map -> camera_link, with each pose
//    /path                     nav_msgs/Path                the poses so far (thinned)
//    /tf_static                tf2_msgs/TFMessage           camera_link -> camera_optical_frame -> imu_link (latched)
//    /map_points               sensor_msgs/PointCloud2      map, x y z float32 (latched)
//
//  Times: every call takes the sample's time in ns in the caller's clock (ARKit and Core
//  Motion: seconds since boot × 1e9). Header stamps are that time + `stampOffsetNs`; use
//  `uptimeToUnixOffsetNs()` to get Unix time, which is what ROS 2 on a laptop expects.
//
//  Thread safety: every method may be called from any thread. The rate check runs at once
//  under a lock; work for messages that pass it (JPEG, conversions) runs on own queues, so the
//  caller never waits for the network. A camera pixel buffer is copied (and shrunk) before
//  the call returns, so ARKit's buffer pool is not held.
//

import CoreGraphics
import CoreVideo
import Foundation
import simd

/// A message both sinks can send: CDR for Foxglove, JSON for rosbridge.
typealias ROSLiveMessage = ROSMessage & ROSJSONConvertible

/// One published topic.
struct ROSLiveTopic: Hashable {
    let name: String
    /// .msg name, e.g. "sensor_msgs/Imu".
    let typeName: String
    /// Kept for late subscribers (ROS 2: transient local durability; Foxglove: sent on subscribe).
    let latched: Bool

    /// "sensor_msgs/msg/Imu", the name rosbridge, Foxglove and ROS 2 bags use.
    var schemaName: String { ROSSchemas.schemaName(typeName) }
    var schemaText: String { ROSSchemas.schemaText(typeName) }

    static let compressedImage = ROSLiveTopic(name: "/camera/image/compressed", typeName: ROSCompressedImage.typeName, latched: false)
    static let cameraInfo = ROSLiveTopic(name: "/camera/camera_info", typeName: ROSCameraInfo.typeName, latched: false)
    static let imu = ROSLiveTopic(name: "/imu", typeName: ROSImu.typeName, latched: false)
    static let pose = ROSLiveTopic(name: "/pose", typeName: ROSPoseStamped.typeName, latched: false)
    static let tf = ROSLiveTopic(name: "/tf", typeName: ROSTFMessage.typeName, latched: false)
    static let path = ROSLiveTopic(name: "/path", typeName: ROSPath.typeName, latched: false)
    static let tfStatic = ROSLiveTopic(name: "/tf_static", typeName: ROSTFMessage.typeName, latched: true)
    static let mapPoints = ROSLiveTopic(name: "/map_points", typeName: ROSPointCloud2.typeName, latched: true)

    static let all: [ROSLiveTopic] = [.compressedImage, .cameraInfo, .imu, .pose, .tf, .path, .tfStatic, .mapPoints]
}

/// Where messages go. Both calls come on the publisher's queue and must return quickly.
protocol ROSLiveSink: AnyObject {
    /// The topics that will be published. Comes once when the sink is added, before any message.
    func advertise(_ topics: [ROSLiveTopic])
    /// One message; `stampNs` is its header stamp (also the Foxglove log time).
    func publish(_ topic: ROSLiveTopic, stampNs: Int64, message: ROSLiveMessage)
}

/// Lets through at most `maxHz` messages per second of message time. Long-run rate <= maxHz;
/// the gap between two passed messages is at least 0.8 / maxHz. maxHz <= 0 turns the topic
/// off, .infinity lets everything through.
struct ROSRateLimiter {
    var maxHz: Double
    private var nextDue: Int64?

    init(maxHz: Double) { self.maxHz = maxHz }

    mutating func allow(_ ns: Int64) -> Bool {
        if maxHz <= 0 { return false }
        if !maxHz.isFinite { return true }
        let period = Int64(1e9 / maxHz)
        let tol = period / 10
        if let due = nextDue {
            if ns < due - period - 1_000_000_000 { nextDue = nil }  // time went back (new session): start over
            else if ns < due - tol { return false }
        }
        nextDue = max(nextDue ?? ns, ns - tol) + period
        return true
    }

    mutating func reset() { nextDue = nil }
}

/// Calibration the live messages need: camera intrinsics (for CameraInfo), the camera-IMU
/// extrinsics (for /tf_static) and IMU noise (for the Imu covariances).
struct ROSLiveCalibration {
    /// Intrinsics for images of camera.width × camera.height. Frames of another size (same
    /// aspect) get them scaled.
    var camera: ROSCameraCalibration
    /// The camera's (optical frame's) pose in the IMU frame.
    var T_imu_cam: RigidTransform
    /// Continuous-time noise densities (rad/s/√Hz, m/s²/√Hz) and IMU rate; variance = noise² × rate.
    var gyroNoise: Double? = nil
    var accelNoise: Double? = nil
    var imuRateHz: Double? = nil
}

final class ROSLivePublisher {
    struct Options {
        /// Most messages per second, by message time (<= 0: topic off; .infinity: no limit).
        var imageMaxHz = 10.0
        var imuMaxHz = 200.0
        /// /pose and /tf.
        var poseMaxHz = 30.0
        var pathMaxHz = 1.0
        var mapMaxHz = 0.5
        /// Images wider than this are shrunk by a whole factor (box filter) before JPEG.
        var maxImageWidth = 640
        var jpegQuality = 0.75
        /// /path keeps at most this many poses (every second one is dropped when full).
        var pathMaxPoses = 2000
        /// Clouds with more points are thinned evenly.
        var mapMaxPoints = 200_000
        /// Added to every time given to the publisher (see uptimeToUnixOffsetNs).
        var stampOffsetNs: Int64 = 0
    }

    /// sent; dropped by the rate limit; dropped because the previous image was still being
    /// encoded (images only; such a frame does not use up a rate-limit slot, the next one may go).
    struct TopicStats { var sent = 0; var dropped = 0; var busy = 0 }

    let options: Options

    private let lock = NSLock()
    private let queue = DispatchQueue(label: "phonevio.ros.publisher", qos: .utility)
    private let encodeQueue = DispatchQueue(label: "phonevio.ros.encode", qos: .utility)
    // Guarded by lock:
    private var sinks: [ROSLiveSink] = []
    private var limImage, limImu, limPose, limPath, limMap: ROSRateLimiter
    private var imageBusy = false
    private var calibration: ROSLiveCalibration?
    private var T_map_world = RigidTransform.identity
    private var stats: [String: TopicStats] = [:]
    // Only on queue:
    private var pathPoses: [ROSPoseStamped] = []
    private var pathStride = 1
    private var pathSkip = 0
    private var latched: [String: (ns: Int64, message: ROSLiveMessage)] = [:]

    init(options: Options = Options()) {
        self.options = options
        limImage = ROSRateLimiter(maxHz: options.imageMaxHz)
        limImu = ROSRateLimiter(maxHz: options.imuMaxHz)
        limPose = ROSRateLimiter(maxHz: options.poseMaxHz)
        limPath = ROSRateLimiter(maxHz: options.pathMaxHz)
        limMap = ROSRateLimiter(maxHz: options.mapMaxHz)
    }

    /// The offset from seconds-since-boot (ARKit, Core Motion, ProcessInfo.systemUptime) to
    /// Unix time, in ns.
    static func uptimeToUnixOffsetNs() -> Int64 {
        Int64((Date().timeIntervalSince1970 - ProcessInfo.processInfo.systemUptime) * 1e9)
    }

    // MARK: Sinks

    /// Adds a sink: it gets the topics, then the latched messages so far.
    func add(_ sink: ROSLiveSink) {
        queue.async {
            self.lock.lock(); self.sinks.append(sink); self.lock.unlock()
            sink.advertise(ROSLiveTopic.all)
            for t in ROSLiveTopic.all where t.latched {
                if let m = self.latched[t.name] { sink.publish(t, stampNs: m.ns, message: m.message) }
            }
        }
    }

    func remove(_ sink: ROSLiveSink) {
        queue.async {
            self.lock.lock(); self.sinks.removeAll { $0 === sink }; self.lock.unlock()
        }
    }

    /// Sent and dropped messages per topic.
    func statistics() -> [String: TopicStats] {
        lock.lock(); defer { lock.unlock() }
        return stats
    }

    // MARK: Settings

    /// Sets the calibration and publishes /tf_static (stamped `stampNs`).
    func setCalibration(_ c: ROSLiveCalibration, stampNs: Int64) {
        lock.lock(); calibration = c; lock.unlock()
        let ns = stampNs + options.stampOffsetNs
        let m = ROSTFMessage(transforms: [
            ROSFrames.T_link_optical.transformStamped(stamp: ns, parent: ROSFrames.cameraLink, child: ROSFrames.cameraOptical),
            c.T_imu_cam.inverse.transformStamped(stamp: ns, parent: ROSFrames.cameraOptical, child: ROSFrames.imu),
        ])
        queue.async { self.deliver(.tfStatic, ns, m) }
    }

    /// The turn from the SLAM world (the frame poses and map points are given in) to map.
    /// ORB-SLAM3 visual-inertial after its IMU initialisation: the live world has z up
    /// (gravity along -z), keep identity. Monocular, and inertial before the initialisation:
    /// the world is the first camera's optical frame (y down); `opticalWorldToMap` makes map
    /// the first camera_link (x forward, z up in the image). The bag export's gravity
    /// alignment (gravityAlignedMap) also gives a T_map_world. When the world jumps (IMU
    /// initialisation, SLAM reset) call reset() too, so /path starts again.
    func setMapFromWorld(_ T: RigidTransform) {
        lock.lock(); T_map_world = T; lock.unlock()
    }

    static let opticalWorldToMap = RigidTransform(rotation: ROSFrames.T_link_optical.rotation, translation: .zero)

    /// Forgets the path and the rate limiters' history (e.g. after a SLAM reset or a jump in time).
    func reset() {
        lock.lock()
        limImage.reset(); limImu.reset(); limPose.reset(); limPath.reset(); limMap.reset()
        lock.unlock()
        queue.async { self.pathPoses = []; self.pathStride = 1; self.pathSkip = 0 }
    }

    // MARK: Camera

    /// Whether a frame at `ns` would be published now, for callers that must do costly work
    /// before calling publishCameraFrame (no side effects; frames skipped so are not counted).
    func wantsImage(_ ns: Int64) -> Bool {
        lock.lock(); defer { lock.unlock() }
        var l = limImage
        return !imageBusy && l.allow(ns)
    }

    /// A camera frame as a pixel buffer (ARKit's capturedImage: 420 YpCbCr bi-planar, the
    /// luma plane is used; also 32BGRA and OneComponent8). Copied before returning.
    func publishCameraFrame(ns: Int64, pixelBuffer pb: CVPixelBuffer) {
        guard admitImage(ns) else { return }
        guard let g = ROSLivePublisher.grayFromPixelBuffer(pb, maxWidth: options.maxImageWidth) else {
            finishImage(dropped: true); return
        }
        encodeQueue.async {
            self.encodeAndSend(ns: ns, pixels: g.pixels, width: g.width, height: g.height, sourceWidth: g.sourceWidth, factor: g.factor)
        }
    }

    /// A camera frame as a CGImage (colour is turned grey).
    func publishCameraFrame(ns: Int64, image: CGImage) {
        guard admitImage(ns) else { return }
        encodeQueue.async {
            guard let full = ROSImageCoding.grayPixels(image) else { self.finishImage(dropped: true); return }
            let (px, w, h, f) = ROSLivePublisher.shrink(full, width: image.width, height: image.height, maxWidth: self.options.maxImageWidth)
            self.encodeAndSend(ns: ns, pixels: px, width: w, height: h, sourceWidth: image.width, factor: f)
        }
    }

    /// A camera frame as 8-bit grey pixels, rows packed.
    func publishCameraFrame(ns: Int64, gray: [UInt8], width: Int, height: Int) {
        guard admitImage(ns) else { return }
        encodeQueue.async {
            let (px, w, h, f) = ROSLivePublisher.shrink(gray, width: width, height: height, maxWidth: self.options.maxImageWidth)
            self.encodeAndSend(ns: ns, pixels: px, width: w, height: h, sourceWidth: width, factor: f)
        }
    }

    private func admitImage(_ ns: Int64) -> Bool {
        lock.lock(); defer { lock.unlock() }
        if imageBusy {
            stats[ROSLiveTopic.compressedImage.name, default: TopicStats()].busy += 1
            return false
        }
        if !limImage.allow(ns) {
            stats[ROSLiveTopic.compressedImage.name, default: TopicStats()].dropped += 1
            return false
        }
        imageBusy = true
        return true
    }

    private func finishImage(dropped: Bool) {
        lock.lock()
        imageBusy = false
        if dropped { stats[ROSLiveTopic.compressedImage.name, default: TopicStats()].dropped += 1 }
        lock.unlock()
    }

    private func encodeAndSend(ns: Int64, pixels: [UInt8], width w: Int, height h: Int, sourceWidth: Int, factor: Int) {
        guard let cg = ROSImageCoding.grayImage(width: w, height: h, pixels: pixels),
              let jpg = ROSImageCoding.jpeg(cg, quality: options.jpegQuality) else { finishImage(dropped: true); return }
        let stamp = ns + options.stampOffsetNs
        let header = ROSHeader(nanoseconds: stamp, frameId: ROSFrames.cameraOptical)
        let image = ROSCompressedImage(header: header, format: ROSImageCoding.jpegFormat(gray: true), data: jpg)
        lock.lock(); let calib = calibration; lock.unlock()
        var info: ROSCameraInfo?
        if let c = calib?.camera {
            // Scale to the frame's size, then to the shrunk image (pixel centres: x' = (x + 0.5) / f - 0.5).
            let s = c.width > 0 ? Double(sourceWidth) / Double(c.width) : 1
            let f = Double(factor)
            let fx = c.fx * s / f, fy = c.fy * s / f
            let cx = c.cx * s / f + (0.5 / f - 0.5), cy = c.cy * s / f + (0.5 / f - 0.5)
            info = ROSCameraInfo.pinhole(header: header, width: w, height: h, fx: fx, fy: fy, cx: cx, cy: cy, distortion: c.distortion)
        }
        finishImage(dropped: false)
        queue.async {
            self.deliver(.compressedImage, stamp, image)
            if let info = info { self.deliver(.cameraInfo, stamp, info) }
        }
    }

    // MARK: IMU

    /// One IMU sample: gyro in rad/s, accelerometer in m/s² the ROS way (at rest it reads
    /// +9.81 upwards; Core Motion's CMAccelerometerData is in g with the other sign, so pass
    /// -9.81 × acceleration), both in the IMU frame.
    func publishIMU(ns: Int64, gyro: SIMD3<Double>, accel: SIMD3<Double>) {
        lock.lock()
        let ok = limImu.allow(ns)
        if !ok { stats[ROSLiveTopic.imu.name, default: TopicStats()].dropped += 1 }
        let c = calibration
        lock.unlock()
        guard ok else { return }
        let gyroVar = c?.gyroNoise.flatMap { n in c?.imuRateHz.map { n * n * $0 } } ?? 0
        let accelVar = c?.accelNoise.flatMap { n in c?.imuRateHz.map { n * n * $0 } } ?? 0
        let stamp = ns + options.stampOffsetNs
        let m = ROSImu(header: ROSHeader(nanoseconds: stamp, frameId: ROSFrames.imu), angularVelocity: gyro,
                       linearAcceleration: accel, gyroVariance: gyroVar, accelVariance: accelVar)
        queue.async { self.deliver(.imu, stamp, m) }
    }

    // MARK: Pose and map

    enum PoseBody { case camera, imu }

    /// A pose from SLAM: the camera (OpenCV optical axes, ORB-SLAM3's Twc) or the IMU body
    /// (ORB-SLAM3's Twb) in the SLAM world. Publishes /pose and /tf, adds to /path.
    func publishPose(ns: Int64, T_world_body: RigidTransform, body: PoseBody = .camera) {
        lock.lock()
        let ok = limPose.allow(ns)
        if !ok {
            stats[ROSLiveTopic.pose.name, default: TopicStats()].dropped += 1
            stats[ROSLiveTopic.tf.name, default: TopicStats()].dropped += 1
        }
        let pathDue = ok && limPath.allow(ns)
        let T_mw = T_map_world
        let c = calibration
        lock.unlock()
        guard ok else { return }
        var T_world_cam = T_world_body
        if body == .imu {
            guard let c = c else { return }  // needs the extrinsics
            T_world_cam = T_world_body * c.T_imu_cam
        }
        let T = T_mw * T_world_cam * ROSFrames.T_link_optical.inverse
        let stamp = ns + options.stampOffsetNs
        let ps = ROSPoseStamped(header: ROSHeader(nanoseconds: stamp, frameId: ROSFrames.map), pose: T.pose())
        let tf = ROSTFMessage(transforms: [T.transformStamped(stamp: stamp, parent: ROSFrames.map, child: ROSFrames.cameraLink)])
        queue.async {
            self.deliver(.pose, stamp, ps)
            self.deliver(.tf, stamp, tf)
            self.appendToPath(ps)
            if pathDue {
                var poses = self.pathPoses
                if poses.last?.header.stamp != ps.header.stamp { poses.append(ps) }  // always end at the newest pose
                self.deliver(.path, stamp, ROSPath(header: ROSHeader(nanoseconds: stamp, frameId: ROSFrames.map), poses: poses))
            }
        }
    }

    /// Keeps every pathStride-th pose; when full, drops every second one and doubles the stride.
    private func appendToPath(_ p: ROSPoseStamped) {
        if pathSkip > 0 { pathSkip -= 1; return }
        pathPoses.append(p)
        pathSkip = pathStride - 1
        if pathPoses.count > max(2, options.pathMaxPoses) {
            pathPoses = stride(from: 0, to: pathPoses.count, by: 2).map { pathPoses[$0] }
            pathStride *= 2
        }
    }

    /// The SLAM map's points in the SLAM world (rate limited by mapMaxHz, latched).
    func publishMapPoints(ns: Int64, points: [SIMD3<Float>]) {
        lock.lock()
        let ok = limMap.allow(ns)
        if !ok { stats[ROSLiveTopic.mapPoints.name, default: TopicStats()].dropped += 1 }
        let T = T_map_world
        lock.unlock()
        guard ok else { return }
        let maxN = max(1, options.mapMaxPoints)
        encodeQueue.async {
            var pts = points
            if pts.count > maxN {
                let step = Double(pts.count) / Double(maxN)
                pts = (0..<maxN).map { points[Int(Double($0) * step)] }
            }
            let R = simd_float3x3(SIMD3<Float>(T.matrix.columns.0), SIMD3<Float>(T.matrix.columns.1), SIMD3<Float>(T.matrix.columns.2))
            let t = SIMD3<Float>(T.translation)
            let moved = pts.map { R * $0 + t }
            let stamp = ns + self.options.stampOffsetNs
            let m = ROSPointCloud2.xyz(header: ROSHeader(nanoseconds: stamp, frameId: ROSFrames.map), points: moved)
            self.queue.async { self.deliver(.mapPoints, stamp, m) }
        }
    }

    // MARK: Delivery

    /// On queue.
    private func deliver(_ topic: ROSLiveTopic, _ ns: Int64, _ m: ROSLiveMessage) {
        if topic.latched { latched[topic.name] = (ns, m) }
        lock.lock()
        let targets = sinks
        stats[topic.name, default: TopicStats()].sent += 1
        lock.unlock()
        for s in targets { s.publish(topic, stampNs: ns, message: m) }
    }

    // MARK: Pixels

    /// Shrinks by the smallest whole factor that makes the width <= maxWidth (box mean).
    static func shrink(_ px: [UInt8], width w: Int, height h: Int, maxWidth: Int) -> ([UInt8], Int, Int, Int) {
        let f = maxWidth > 0 ? max(1, (w + maxWidth - 1) / maxWidth) : 1
        if f == 1 { return (px, w, h, 1) }
        let ow = w / f, oh = h / f
        var out = [UInt8](repeating: 0, count: ow * oh)
        px.withUnsafeBufferPointer { src in
            boxShrink(src.baseAddress!, rowBytes: w, factor: f, outWidth: ow, outHeight: oh, into: &out)
        }
        return (out, ow, oh, f)
    }

    private static func boxShrink(_ src: UnsafePointer<UInt8>, rowBytes: Int, factor f: Int, outWidth ow: Int, outHeight oh: Int,
                                  into out: inout [UInt8]) {
        let n = f * f
        for y in 0..<oh {
            for x in 0..<ow {
                var sum = 0
                for dy in 0..<f {
                    let row = src + (y * f + dy) * rowBytes + x * f
                    for dx in 0..<f { sum += Int(row[dx]) }
                }
                out[y * ow + x] = UInt8((sum + n / 2) / n)
            }
        }
    }

    /// Grey pixels from a pixel buffer, shrunk like `shrink`.
    static func grayFromPixelBuffer(_ pb: CVPixelBuffer, maxWidth: Int)
        -> (pixels: [UInt8], width: Int, height: Int, factor: Int, sourceWidth: Int)? {
        let format = CVPixelBufferGetPixelFormatType(pb)
        CVPixelBufferLockBaseAddress(pb, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(pb, .readOnly) }
        switch format {
        case kCVPixelFormatType_420YpCbCr8BiPlanarFullRange, kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange,
             kCVPixelFormatType_OneComponent8:
            let planar = CVPixelBufferIsPlanar(pb)
            guard let base = planar ? CVPixelBufferGetBaseAddressOfPlane(pb, 0) : CVPixelBufferGetBaseAddress(pb) else { return nil }
            let w = planar ? CVPixelBufferGetWidthOfPlane(pb, 0) : CVPixelBufferGetWidth(pb)
            let h = planar ? CVPixelBufferGetHeightOfPlane(pb, 0) : CVPixelBufferGetHeight(pb)
            let rb = planar ? CVPixelBufferGetBytesPerRowOfPlane(pb, 0) : CVPixelBufferGetBytesPerRow(pb)
            let f = maxWidth > 0 ? max(1, (w + maxWidth - 1) / maxWidth) : 1
            let ow = w / f, oh = h / f
            var out = [UInt8](repeating: 0, count: ow * oh)
            boxShrink(base.assumingMemoryBound(to: UInt8.self), rowBytes: rb, factor: f, outWidth: ow, outHeight: oh, into: &out)
            if format == kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange {  // luma 16...235 -> 0...255
                for i in 0..<out.count { out[i] = UInt8(max(0, min(255, (Int(out[i]) - 16) * 255 / 219))) }
            }
            return (out, ow, oh, f, w)
        case kCVPixelFormatType_32BGRA:
            guard let base = CVPixelBufferGetBaseAddress(pb) else { return nil }
            let w = CVPixelBufferGetWidth(pb), h = CVPixelBufferGetHeight(pb), rb = CVPixelBufferGetBytesPerRow(pb)
            let p = base.assumingMemoryBound(to: UInt8.self)
            var grey = [UInt8](repeating: 0, count: w * h)
            for y in 0..<h {
                for x in 0..<w {
                    let q = p + y * rb + 4 * x  // B G R A, Rec. 601 weights
                    grey[y * w + x] = UInt8((29 * Int(q[0]) + 150 * Int(q[1]) + 77 * Int(q[2]) + 128) >> 8)
                }
            }
            let (out, ow, oh, f) = shrink(grey, width: w, height: h, maxWidth: maxWidth)
            return (out, ow, oh, f, w)
        default:
            return nil
        }
    }
}
