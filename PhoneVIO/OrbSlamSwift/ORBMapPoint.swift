//
//  ORBMapPoint.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  The map-point maths of ORB-SLAM3 (commit 4452a3c), without any KeyFrame/MapPoint classes yet:
//  ORBmatcher::DescriptorDistance (ORBmatcher.cc), MapPoint::ComputeDistinctiveDescriptors,
//  MapPoint::UpdateNormalAndDepth (monocular case, left index only), GetMinDistanceInvariance,
//  GetMaxDistanceInvariance and PredictScale (MapPoint.cc).
//  Changes: inputs are passed as plain arrays instead of read from observation maps; the bit
//  counting keeps the C++ unsigned 32 bit arithmetic (wrapping operators); the stereo/right
//  camera branches are left out because phonevio is monocular; orbNormalAndDepth returns nil
//  where UpdateNormalAndDepth returns early (no observations), so the caller keeps its old values.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation
import simd

/// ORBmatcher::DescriptorDistance: Hamming distance of two 32-byte descriptors.
func orbDescriptorDistance(_ a: UnsafePointer<UInt8>, _ b: UnsafePointer<UInt8>) -> Int {
    let ra = UnsafeRawPointer(a)
    let rb = UnsafeRawPointer(b)
    var dist: UInt32 = 0
    for i in 0..<8 {
        // The C++ reads 32 bit words; byte order is the machine's (little endian), same here.
        var v: UInt32 = ra.loadUnaligned(fromByteOffset: i * 4, as: UInt32.self)
            ^ rb.loadUnaligned(fromByteOffset: i * 4, as: UInt32.self)
        v = v &- ((v >> 1) & 0x55555555)
        v = (v & 0x33333333) &+ ((v >> 2) & 0x33333333)
        dist = dist &+ ((((v &+ (v >> 4)) & 0x0F0F0F0F) &* 0x01010101) >> 24)
    }
    return Int(dist)
}

func orbDescriptorDistance(_ a: ArraySlice<UInt8>, _ b: ArraySlice<UInt8>) -> Int {
    precondition(a.count >= 32 && b.count >= 32, "descriptors must have 32 bytes")
    return a.withUnsafeBufferPointer { pa in
        b.withUnsafeBufferPointer { pb in
            orbDescriptorDistance(pa.baseAddress!, pb.baseAddress!)
        }
    }
}

/// MapPoint::ComputeDistinctiveDescriptors: index of the descriptor with the least median distance
/// to the others (descriptors in the order ORB-SLAM3 iterates the observations); nil if empty.
func orbDistinctiveDescriptorIndex(_ descriptors: [ArraySlice<UInt8>]) -> Int? {
    let n = descriptors.count
    if n == 0 { return nil }

    // N x N distance table (diagonal 0).
    var distances = [Int](repeating: 0, count: n * n)
    for i in 0..<n {
        for j in (i + 1)..<max(n, i + 1) {
            let d = orbDescriptorDistance(descriptors[i], descriptors[j])
            distances[i * n + j] = d
            distances[j * n + i] = d
        }
    }

    // Least median distance to the rest; strictly less, so the first best wins.
    let medianIndex = Int(0.5 * Double(n - 1))   // C++ indexes with a double: truncation
    var bestMedian = Int(Int32.max)
    var bestIdx = 0
    for i in 0..<n {
        var row = Array(distances[(i * n)..<(i * n + n)])
        row.sort()
        let median = row[medianIndex]
        if median < bestMedian {
            bestMedian = median
            bestIdx = i
        }
    }
    return bestIdx
}

/// Result of MapPoint::UpdateNormalAndDepth.
struct ORBPointGeometry: Equatable {
    var normal: SIMD3<Float>
    var maxDistance: Float
    var minDistance: Float
}

/// MapPoint::UpdateNormalAndDepth for a monocular point: observer camera centres, the reference
/// keyframe's centre and the octave of the point's keypoint there. nil without observers: the C++
/// then returns early and keeps the old normal and distances.
func orbNormalAndDepth(position: SIMD3<Float>, observerCenters: [SIMD3<Float>], referenceCenter: SIMD3<Float>,
                       referenceOctave: Int, scaleFactors: [Float]) -> ORBPointGeometry? {
    if observerCenters.isEmpty { return nil }

    // Eigen norm(): sqrt of the squared norm (x*x + y*y + z*z in order).
    func norm(_ v: SIMD3<Float>) -> Float {
        let s = v.x * v.x + v.y * v.y + v.z * v.z
        return s.squareRoot()
    }

    var normal = SIMD3<Float>(repeating: 0)
    var n: Int32 = 0
    for owi in observerCenters {
        let normali = position - owi
        let l = norm(normali)
        // Eigen divides each component by the scalar.
        normal = normal + SIMD3<Float>(normali.x / l, normali.y / l, normali.z / l)
        n += 1
    }

    let dist = norm(position - referenceCenter)
    let levelScaleFactor = scaleFactors[referenceOctave]
    let nLevels = scaleFactors.count

    let maxDistance = dist * levelScaleFactor
    let minDistance = maxDistance / scaleFactors[nLevels - 1]
    let nf = Float(n)
    return ORBPointGeometry(normal: SIMD3<Float>(normal.x / nf, normal.y / nf, normal.z / nf),
                            maxDistance: maxDistance, minDistance: minDistance)
}

extension ORBPointGeometry {
    /// MapPoint::GetMinDistanceInvariance
    var minDistanceInvariance: Float { 0.8 * minDistance }
    /// MapPoint::GetMaxDistanceInvariance
    var maxDistanceInvariance: Float { 1.2 * maxDistance }

    /// MapPoint::PredictScale (both overloads are the same).
    func predictScale(currentDistance: Float, logScaleFactor: Float, nLevels: Int) -> Int {
        let ratio = maxDistance / currentDistance
        let c = (log(ratio) / logScaleFactor).rounded(.up)
        var nScale: Int
        if c.isNaN {
            nScale = 0
        } else if c < 0 {
            nScale = 0
        } else if c >= Float(nLevels) {
            nScale = nLevels - 1
        } else {
            nScale = Int(c)
        }
        if nScale < 0 { nScale = 0 } else if nScale >= nLevels { nScale = nLevels - 1 }
        return nScale
    }
}
