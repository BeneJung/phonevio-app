//
//  ROSMessages.swift
//  PhoneVIO: ROS 2 bridge (ROSBridge)
//
//  The ROS 2 messages the bridge sends, as Swift structs that write themselves in CDR
//  (ROSCDR.swift), and their message definitions ("ros2msg" schema text) as ROS 2 bags
//  store them: the type's own .msg text, then for every type it uses a line of 80 '=',
//  a line "MSG: package/Type" and that type's .msg text. Field layout and texts follow the
//  ROS 2 Humble packages builtin_interfaces, std_msgs, geometry_msgs, sensor_msgs, nav_msgs
//  and tf2_msgs (comments left out). New code; no ROS code is copied.
//
//  Names start with ROS so they do not clash with the app's own types.
//

import Foundation
import simd

// MARK: - Message definitions (schema texts)

/// One .msg definition: the full name ("sensor_msgs/Imu"), its text, and the types it uses.
struct ROSMsgDefinition {
    let name: String
    let text: String
    let uses: [String]
}

enum ROSSchemas {
    static let all: [String: ROSMsgDefinition] = {
        var d: [String: ROSMsgDefinition] = [:]
        func add(_ name: String, _ uses: [String], _ text: String) {
            d[name] = ROSMsgDefinition(name: name, text: text, uses: uses)
        }
        add("builtin_interfaces/Time", [], """
            int32 sec
            uint32 nanosec
            """)
        add("std_msgs/Header", ["builtin_interfaces/Time"], """
            builtin_interfaces/Time stamp
            string frame_id
            """)
        add("geometry_msgs/Vector3", [], """
            float64 x
            float64 y
            float64 z
            """)
        add("geometry_msgs/Point", [], """
            float64 x
            float64 y
            float64 z
            """)
        add("geometry_msgs/Quaternion", [], """
            float64 x 0
            float64 y 0
            float64 z 0
            float64 w 1
            """)
        add("geometry_msgs/Pose", ["geometry_msgs/Point", "geometry_msgs/Quaternion"], """
            Point position
            Quaternion orientation
            """)
        add("geometry_msgs/PoseStamped", ["std_msgs/Header", "geometry_msgs/Pose"], """
            std_msgs/Header header
            Pose pose
            """)
        add("geometry_msgs/Transform", ["geometry_msgs/Vector3", "geometry_msgs/Quaternion"], """
            Vector3 translation
            Quaternion rotation
            """)
        add("geometry_msgs/TransformStamped", ["std_msgs/Header", "geometry_msgs/Transform"], """
            std_msgs/Header header
            string child_frame_id
            Transform transform
            """)
        add("tf2_msgs/TFMessage", ["geometry_msgs/TransformStamped"], """
            geometry_msgs/TransformStamped[] transforms
            """)
        add("nav_msgs/Path", ["std_msgs/Header", "geometry_msgs/PoseStamped"], """
            std_msgs/Header header
            geometry_msgs/PoseStamped[] poses
            """)
        add("sensor_msgs/CompressedImage", ["std_msgs/Header"], """
            std_msgs/Header header
            string format
            uint8[] data
            """)
        add("sensor_msgs/Image", ["std_msgs/Header"], """
            std_msgs/Header header
            uint32 height
            uint32 width
            string encoding
            uint8 is_bigendian
            uint32 step
            uint8[] data
            """)
        add("sensor_msgs/RegionOfInterest", [], """
            uint32 x_offset
            uint32 y_offset
            uint32 height
            uint32 width
            bool do_rectify
            """)
        add("sensor_msgs/CameraInfo", ["std_msgs/Header", "sensor_msgs/RegionOfInterest"], """
            std_msgs/Header header
            uint32 height
            uint32 width
            string distortion_model
            float64[] d
            float64[9] k
            float64[9] r
            float64[12] p
            uint32 binning_x
            uint32 binning_y
            RegionOfInterest roi
            """)
        add("sensor_msgs/Imu", ["std_msgs/Header", "geometry_msgs/Quaternion", "geometry_msgs/Vector3"], """
            std_msgs/Header header
            geometry_msgs/Quaternion orientation
            float64[9] orientation_covariance
            geometry_msgs/Vector3 angular_velocity
            float64[9] angular_velocity_covariance
            geometry_msgs/Vector3 linear_acceleration
            float64[9] linear_acceleration_covariance
            """)
        add("sensor_msgs/PointField", [], """
            uint8 INT8    = 1
            uint8 UINT8   = 2
            uint8 INT16   = 3
            uint8 UINT16  = 4
            uint8 INT32   = 5
            uint8 UINT32  = 6
            uint8 FLOAT32 = 7
            uint8 FLOAT64 = 8
            string name
            uint32 offset
            uint8  datatype
            uint32 count
            """)
        add("sensor_msgs/PointCloud2", ["std_msgs/Header", "sensor_msgs/PointField"], """
            std_msgs/Header header
            uint32 height
            uint32 width
            PointField[] fields
            bool    is_bigendian
            uint32  point_step
            uint32  row_step
            uint8[] data
            bool is_dense
            """)
        return d
    }()

    /// The schema name ROS 2 bags use: "sensor_msgs/msg/Imu".
    static func schemaName(_ type: String) -> String {
        let parts = type.split(separator: "/")
        return parts.count == 2 ? "\(parts[0])/msg/\(parts[1])" : type
    }

    /// The concatenated definition of `type` and every type it uses (depth first, each once).
    static func schemaText(_ type: String) -> String {
        guard let root = all[type] else { fatalError("ROSSchemas: no definition for \(type)") }
        var seen: Set<String> = [type]
        var order: [String] = []
        func visit(_ name: String) {
            for u in all[name]!.uses where !seen.contains(u) {
                seen.insert(u)
                order.append(u)
                visit(u)
            }
        }
        visit(type)
        var out = root.text + "\n"
        for name in order {
            out += String(repeating: "=", count: 80) + "\nMSG: \(name)\n" + all[name]!.text + "\n"
        }
        return out
    }
}

// MARK: - Messages

/// A ROS 2 message that can be written in CDR.
protocol ROSMessage {
    /// Full name as in .msg files: "sensor_msgs/Imu".
    static var typeName: String { get }
    func write(_ w: inout CDRWriter)
}

extension ROSMessage {
    /// The message as CDR bytes with the encapsulation header (what a bag or a ROS 2 topic carries).
    func cdr(capacity: Int = 256) -> Data {
        var w = CDRWriter(capacity: capacity)
        write(&w)
        return w.data
    }
    static var schemaName: String { ROSSchemas.schemaName(typeName) }
    static var schemaText: String { ROSSchemas.schemaText(typeName) }
}

/// builtin_interfaces/Time.
struct ROSTime: Equatable {
    var sec: Int32
    var nanosec: UInt32

    init(sec: Int32, nanosec: UInt32) { self.sec = sec; self.nanosec = nanosec }

    /// From nanoseconds (floor division, so nanosec stays in 0..<1e9 also for negative times).
    init(nanoseconds ns: Int64) {
        var s = ns / 1_000_000_000
        var r = ns % 1_000_000_000
        if r < 0 { s -= 1; r += 1_000_000_000 }
        sec = Int32(clamping: s)
        nanosec = UInt32(r)
    }

    var nanoseconds: Int64 { Int64(sec) * 1_000_000_000 + Int64(nanosec) }

    func write(_ w: inout CDRWriter) {
        w.int32(sec)
        w.uint32(nanosec)
    }
}

/// std_msgs/Header.
struct ROSHeader {
    var stamp: ROSTime
    var frameId: String

    init(stamp: ROSTime, frameId: String) { self.stamp = stamp; self.frameId = frameId }
    init(nanoseconds: Int64, frameId: String) { self.init(stamp: ROSTime(nanoseconds: nanoseconds), frameId: frameId) }

    func write(_ w: inout CDRWriter) {
        stamp.write(&w)
        w.string(frameId)
    }
}

private func writeVector3(_ v: SIMD3<Double>, _ w: inout CDRWriter) {
    w.float64(v.x); w.float64(v.y); w.float64(v.z)
}

/// geometry_msgs/Quaternion order: x y z w.
private func writeQuaternion(_ q: simd_quatd, _ w: inout CDRWriter) {
    w.float64(q.imag.x); w.float64(q.imag.y); w.float64(q.imag.z); w.float64(q.real)
}

/// geometry_msgs/Pose (as a part of other messages).
struct ROSPose {
    var position: SIMD3<Double>
    var orientation: simd_quatd

    func write(_ w: inout CDRWriter) {
        writeVector3(position, &w)
        writeQuaternion(orientation, &w)
    }
}

/// geometry_msgs/PoseStamped.
struct ROSPoseStamped: ROSMessage {
    static let typeName = "geometry_msgs/PoseStamped"
    var header: ROSHeader
    var pose: ROSPose

    func write(_ w: inout CDRWriter) {
        header.write(&w)
        pose.write(&w)
    }
}

/// geometry_msgs/TransformStamped: the pose of `childFrameId` in `header.frameId`
/// (it maps child coordinates to parent coordinates).
struct ROSTransformStamped: ROSMessage {
    static let typeName = "geometry_msgs/TransformStamped"
    var header: ROSHeader
    var childFrameId: String
    var translation: SIMD3<Double>
    var rotation: simd_quatd

    func write(_ w: inout CDRWriter) {
        header.write(&w)
        w.string(childFrameId)
        writeVector3(translation, &w)
        writeQuaternion(rotation, &w)
    }
}

/// tf2_msgs/TFMessage (the type of /tf and /tf_static).
struct ROSTFMessage: ROSMessage {
    static let typeName = "tf2_msgs/TFMessage"
    var transforms: [ROSTransformStamped]

    func write(_ w: inout CDRWriter) {
        w.sequence(transforms) { w, t in t.write(&w) }
    }
}

/// nav_msgs/Path.
struct ROSPath: ROSMessage {
    static let typeName = "nav_msgs/Path"
    var header: ROSHeader
    var poses: [ROSPoseStamped]

    func write(_ w: inout CDRWriter) {
        header.write(&w)
        w.sequence(poses) { w, p in p.write(&w) }
    }
}

/// sensor_msgs/CompressedImage. `format` as image_transport writes it, e.g.
/// "mono8; jpeg compressed mono8"; Foxglove and RViz2 also take plain "jpeg".
struct ROSCompressedImage: ROSMessage {
    static let typeName = "sensor_msgs/CompressedImage"
    var header: ROSHeader
    var format: String
    var data: Data

    func write(_ w: inout CDRWriter) {
        header.write(&w)
        w.string(format)
        w.uint8Sequence(data)
    }
}

/// sensor_msgs/Image.
struct ROSImage: ROSMessage {
    static let typeName = "sensor_msgs/Image"
    var header: ROSHeader
    var height: UInt32
    var width: UInt32
    var encoding: String
    var isBigEndian: UInt8 = 0
    var step: UInt32
    var data: Data

    func write(_ w: inout CDRWriter) {
        header.write(&w)
        w.uint32(height)
        w.uint32(width)
        w.string(encoding)
        w.uint8(isBigEndian)
        w.uint32(step)
        w.uint8Sequence(data)
    }

    /// 8-bit grey, rows packed (`pixels.count == width * height`).
    static func mono8(header: ROSHeader, width: Int, height: Int, pixels: [UInt8]) -> ROSImage {
        precondition(pixels.count == width * height)
        return ROSImage(header: header, height: UInt32(height), width: UInt32(width), encoding: "mono8",
                        step: UInt32(width), data: Data(pixels))
    }

    /// Depth as 16UC1, little endian. ROS convention for 16-bit depth: millimetres, 0 = no data.
    static func depth16(header: ROSHeader, width: Int, height: Int, millimetres: [UInt16]) -> ROSImage {
        precondition(millimetres.count == width * height)
        var d = Data(count: millimetres.count * 2)
        d.withUnsafeMutableBytes { raw in
            let p = raw.bindMemory(to: UInt16.self)
            for i in 0..<millimetres.count { p[i] = millimetres[i].littleEndian }
        }
        return ROSImage(header: header, height: UInt32(height), width: UInt32(width), encoding: "16UC1",
                        step: UInt32(width * 2), data: d)
    }
}

/// sensor_msgs/CameraInfo.
struct ROSCameraInfo: ROSMessage {
    static let typeName = "sensor_msgs/CameraInfo"
    var header: ROSHeader
    var height: UInt32
    var width: UInt32
    var distortionModel: String
    var d: [Double]
    var k: [Double]  // 9, row major
    var r: [Double]  // 9
    var p: [Double]  // 12
    var binningX: UInt32 = 0
    var binningY: UInt32 = 0
    var roi: (xOffset: UInt32, yOffset: UInt32, height: UInt32, width: UInt32, doRectify: Bool) = (0, 0, 0, 0, false)

    func write(_ w: inout CDRWriter) {
        header.write(&w)
        w.uint32(height)
        w.uint32(width)
        w.string(distortionModel)
        w.float64Sequence(d)
        w.float64Array(k, count: 9)
        w.float64Array(r, count: 9)
        w.float64Array(p, count: 12)
        w.uint32(binningX)
        w.uint32(binningY)
        w.uint32(roi.xOffset); w.uint32(roi.yOffset); w.uint32(roi.height); w.uint32(roi.width)
        w.bool(roi.doRectify)
    }

    /// A pinhole camera with radial-tangential distortion (k1 k2 p1 p2 [k3]), not rectified:
    /// "plumb_bob" with five values, R = identity, P = [K | 0].
    static func pinhole(header: ROSHeader, width: Int, height: Int, fx: Double, fy: Double, cx: Double, cy: Double,
                        distortion: [Double]) -> ROSCameraInfo {
        var dist = Array(distortion.prefix(5))
        while dist.count < 5 { dist.append(0) }
        return ROSCameraInfo(header: header, height: UInt32(height), width: UInt32(width), distortionModel: "plumb_bob",
                             d: dist,
                             k: [fx, 0, cx, 0, fy, cy, 0, 0, 1],
                             r: [1, 0, 0, 0, 1, 0, 0, 0, 1],
                             p: [fx, 0, cx, 0, 0, fy, cy, 0, 0, 0, 1, 0])
    }
}

/// sensor_msgs/Imu. Without an orientation estimate set `orientationCovariance[0] = -1`
/// (the ROS convention, done by `init(header:angularVelocity:...)`).
struct ROSImu: ROSMessage {
    static let typeName = "sensor_msgs/Imu"
    var header: ROSHeader
    var orientation: simd_quatd
    var orientationCovariance: [Double]
    var angularVelocity: SIMD3<Double>
    var angularVelocityCovariance: [Double]
    var linearAcceleration: SIMD3<Double>
    var linearAccelerationCovariance: [Double]

    /// Gyro in rad/s and accelerometer in m/s² (gravity included), no orientation.
    /// The covariances are diagonal with the given variances (0 = unknown).
    init(header: ROSHeader, angularVelocity: SIMD3<Double>, linearAcceleration: SIMD3<Double>,
         gyroVariance: Double = 0, accelVariance: Double = 0) {
        self.header = header
        orientation = simd_quatd(ix: 0, iy: 0, iz: 0, r: 1)
        orientationCovariance = [-1, 0, 0, 0, 0, 0, 0, 0, 0]
        self.angularVelocity = angularVelocity
        angularVelocityCovariance = [gyroVariance, 0, 0, 0, gyroVariance, 0, 0, 0, gyroVariance]
        self.linearAcceleration = linearAcceleration
        linearAccelerationCovariance = [accelVariance, 0, 0, 0, accelVariance, 0, 0, 0, accelVariance]
    }

    func write(_ w: inout CDRWriter) {
        header.write(&w)
        writeQuaternion(orientation, &w)
        w.float64Array(orientationCovariance, count: 9)
        writeVector3(angularVelocity, &w)
        w.float64Array(angularVelocityCovariance, count: 9)
        writeVector3(linearAcceleration, &w)
        w.float64Array(linearAccelerationCovariance, count: 9)
    }
}

/// sensor_msgs/PointField.
struct ROSPointField {
    static let int8: UInt8 = 1, uint8: UInt8 = 2, int16: UInt8 = 3, uint16: UInt8 = 4
    static let int32: UInt8 = 5, uint32: UInt8 = 6, float32: UInt8 = 7, float64: UInt8 = 8
    var name: String
    var offset: UInt32
    var datatype: UInt8
    var count: UInt32 = 1

    func write(_ w: inout CDRWriter) {
        w.string(name)
        w.uint32(offset)
        w.uint8(datatype)
        w.uint32(count)
    }
}

/// sensor_msgs/PointCloud2.
struct ROSPointCloud2: ROSMessage {
    static let typeName = "sensor_msgs/PointCloud2"
    var header: ROSHeader
    var height: UInt32
    var width: UInt32
    var fields: [ROSPointField]
    var isBigEndian: Bool = false
    var pointStep: UInt32
    var rowStep: UInt32
    var data: Data
    var isDense: Bool

    func write(_ w: inout CDRWriter) {
        header.write(&w)
        w.uint32(height)
        w.uint32(width)
        w.sequence(fields) { w, f in f.write(&w) }
        w.bool(isBigEndian)
        w.uint32(pointStep)
        w.uint32(rowStep)
        w.uint8Sequence(data)
        w.bool(isDense)
    }

    /// An unordered cloud (height 1) of x y z float32 points, 12 bytes each, little endian.
    static func xyz(header: ROSHeader, points: [SIMD3<Float>]) -> ROSPointCloud2 {
        var d = Data(count: points.count * 12)
        d.withUnsafeMutableBytes { raw in
            let p = raw.bindMemory(to: UInt32.self)
            for (i, v) in points.enumerated() {
                p[3 * i] = v.x.bitPattern.littleEndian
                p[3 * i + 1] = v.y.bitPattern.littleEndian
                p[3 * i + 2] = v.z.bitPattern.littleEndian
            }
        }
        let dense = points.allSatisfy { $0.x.isFinite && $0.y.isFinite && $0.z.isFinite }
        return ROSPointCloud2(header: header, height: 1, width: UInt32(points.count),
                              fields: [ROSPointField(name: "x", offset: 0, datatype: ROSPointField.float32),
                                       ROSPointField(name: "y", offset: 4, datatype: ROSPointField.float32),
                                       ROSPointField(name: "z", offset: 8, datatype: ROSPointField.float32)],
                              pointStep: 12, rowStep: UInt32(points.count * 12), data: d, isDense: dense)
    }
}
