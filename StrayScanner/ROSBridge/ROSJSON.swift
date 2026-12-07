//
//  ROSJSON.swift
//  PhoneVIO: ROS 2 bridge (ROSBridge)
//
//  The ROS 2 messages of ROSMessages.swift as JSON, the way rosbridge (protocol v2,
//  rosbridge_suite for ROS 2) reads them: one JSON object per message with the ROS 2 field
//  names, builtin_interfaces/Time as {"sec", "nanosec"}, uint8[] as a base64 string, fixed
//  arrays as lists. New code.
//
//  Our own small JSON writer instead of JSONSerialization, because rclpy's message classes
//  reject an int in a float field ("The 'x' field must be of type 'float'") and
//  JSONSerialization writes 1.0 as 1. Here a float field is always written with a '.' or
//  an exponent, an integer field never.
//

import Foundation
import simd

/// A JSON value that keeps integers and floats apart.
enum ROSJSON {
    case int(Int64)
    case uint(UInt64)
    case float(Double)
    case bool(Bool)
    case string(String)
    case array([ROSJSON])
    /// Keys in the given order.
    case object([(String, ROSJSON)])

    /// The JSON text (UTF-8, no spaces).
    var text: String {
        var s = ""
        s.reserveCapacity(256)
        write(into: &s)
        return s
    }

    var data: Data { Data(text.utf8) }

    func write(into s: inout String) {
        switch self {
        case .int(let v): s += String(v)
        case .uint(let v): s += String(v)
        case .float(let v): s += ROSJSON.floatText(v)
        case .bool(let v): s += v ? "true" : "false"
        case .string(let v): ROSJSON.writeString(v, into: &s)
        case .array(let a):
            s += "["
            for (i, e) in a.enumerated() {
                if i > 0 { s += "," }
                e.write(into: &s)
            }
            s += "]"
        case .object(let kv):
            s += "{"
            for (i, (k, v)) in kv.enumerated() {
                if i > 0 { s += "," }
                ROSJSON.writeString(k, into: &s)
                s += ":"
                v.write(into: &s)
            }
            s += "}"
        }
    }

    /// Shortest text that reads back as the same Double, always marked as a float.
    /// NaN and infinities are not JSON; Python's json (which rosbridge uses) reads them as
    /// NaN, Infinity and -Infinity, so those are written.
    static func floatText(_ v: Double) -> String {
        if v.isNaN { return "NaN" }
        if v.isInfinite { return v > 0 ? "Infinity" : "-Infinity" }
        let d = "\(v)"  // Swift: "1.0", "0.1", "1e-05", "1e+20"
        if d.contains(".") || d.contains("e") || d.contains("E") { return d }
        return d + ".0"
    }

    static func writeString(_ v: String, into s: inout String) {
        s += "\""
        for u in v.unicodeScalars {
            switch u {
            case "\"": s += "\\\""
            case "\\": s += "\\\\"
            case "\n": s += "\\n"
            case "\r": s += "\\r"
            case "\t": s += "\\t"
            default:
                if u.value < 0x20 {
                    s += String(format: "\\u%04x", u.value)
                } else {
                    s.unicodeScalars.append(u)
                }
            }
        }
        s += "\""
    }

    static func floats(_ v: [Double]) -> ROSJSON { .array(v.map { .float($0) }) }
    static func floats(_ v: [Double], count n: Int) -> ROSJSON {
        .array((0..<n).map { .float($0 < v.count ? v[$0] : 0) })
    }
    static func bytes(_ d: Data) -> ROSJSON { .string(d.base64EncodedString()) }
}

/// A message rosbridge can take as JSON.
protocol ROSJSONConvertible {
    func rosJSON() -> ROSJSON
}

private func vector3JSON(_ v: SIMD3<Double>) -> ROSJSON {
    .object([("x", .float(v.x)), ("y", .float(v.y)), ("z", .float(v.z))])
}

private func quaternionJSON(_ q: simd_quatd) -> ROSJSON {
    .object([("x", .float(q.imag.x)), ("y", .float(q.imag.y)), ("z", .float(q.imag.z)), ("w", .float(q.real))])
}

extension ROSTime: ROSJSONConvertible {
    func rosJSON() -> ROSJSON { .object([("sec", .int(Int64(sec))), ("nanosec", .uint(UInt64(nanosec)))]) }
}

extension ROSHeader: ROSJSONConvertible {
    func rosJSON() -> ROSJSON { .object([("stamp", stamp.rosJSON()), ("frame_id", .string(frameId))]) }
}

extension ROSPose: ROSJSONConvertible {
    func rosJSON() -> ROSJSON { .object([("position", vector3JSON(position)), ("orientation", quaternionJSON(orientation))]) }
}

extension ROSPoseStamped: ROSJSONConvertible {
    func rosJSON() -> ROSJSON { .object([("header", header.rosJSON()), ("pose", pose.rosJSON())]) }
}

extension ROSTransformStamped: ROSJSONConvertible {
    func rosJSON() -> ROSJSON {
        .object([("header", header.rosJSON()), ("child_frame_id", .string(childFrameId)),
                 ("transform", .object([("translation", vector3JSON(translation)), ("rotation", quaternionJSON(rotation))]))])
    }
}

extension ROSTFMessage: ROSJSONConvertible {
    func rosJSON() -> ROSJSON { .object([("transforms", .array(transforms.map { $0.rosJSON() }))]) }
}

extension ROSPath: ROSJSONConvertible {
    func rosJSON() -> ROSJSON { .object([("header", header.rosJSON()), ("poses", .array(poses.map { $0.rosJSON() }))]) }
}

extension ROSCompressedImage: ROSJSONConvertible {
    func rosJSON() -> ROSJSON {
        .object([("header", header.rosJSON()), ("format", .string(format)), ("data", .bytes(data))])
    }
}

extension ROSImage: ROSJSONConvertible {
    func rosJSON() -> ROSJSON {
        .object([("header", header.rosJSON()), ("height", .uint(UInt64(height))), ("width", .uint(UInt64(width))),
                 ("encoding", .string(encoding)), ("is_bigendian", .uint(UInt64(isBigEndian))),
                 ("step", .uint(UInt64(step))), ("data", .bytes(data))])
    }
}

extension ROSCameraInfo: ROSJSONConvertible {
    func rosJSON() -> ROSJSON {
        .object([("header", header.rosJSON()), ("height", .uint(UInt64(height))), ("width", .uint(UInt64(width))),
                 ("distortion_model", .string(distortionModel)), ("d", .floats(d)),
                 ("k", .floats(k, count: 9)), ("r", .floats(r, count: 9)), ("p", .floats(p, count: 12)),
                 ("binning_x", .uint(UInt64(binningX))), ("binning_y", .uint(UInt64(binningY))),
                 ("roi", .object([("x_offset", .uint(UInt64(roi.xOffset))), ("y_offset", .uint(UInt64(roi.yOffset))),
                                  ("height", .uint(UInt64(roi.height))), ("width", .uint(UInt64(roi.width))),
                                  ("do_rectify", .bool(roi.doRectify))]))])
    }
}

extension ROSImu: ROSJSONConvertible {
    func rosJSON() -> ROSJSON {
        .object([("header", header.rosJSON()),
                 ("orientation", quaternionJSON(orientation)),
                 ("orientation_covariance", .floats(orientationCovariance, count: 9)),
                 ("angular_velocity", vector3JSON(angularVelocity)),
                 ("angular_velocity_covariance", .floats(angularVelocityCovariance, count: 9)),
                 ("linear_acceleration", vector3JSON(linearAcceleration)),
                 ("linear_acceleration_covariance", .floats(linearAccelerationCovariance, count: 9))])
    }
}

extension ROSPointField: ROSJSONConvertible {
    func rosJSON() -> ROSJSON {
        .object([("name", .string(name)), ("offset", .uint(UInt64(offset))), ("datatype", .uint(UInt64(datatype))),
                 ("count", .uint(UInt64(count)))])
    }
}

extension ROSPointCloud2: ROSJSONConvertible {
    func rosJSON() -> ROSJSON {
        .object([("header", header.rosJSON()), ("height", .uint(UInt64(height))), ("width", .uint(UInt64(width))),
                 ("fields", .array(fields.map { $0.rosJSON() })), ("is_bigendian", .bool(isBigEndian)),
                 ("point_step", .uint(UInt64(pointStep))), ("row_step", .uint(UInt64(rowStep))),
                 ("data", .bytes(data)), ("is_dense", .bool(isDense))])
    }
}
