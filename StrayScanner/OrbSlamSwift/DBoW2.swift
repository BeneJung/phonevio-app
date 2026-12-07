//
//  DBoW2.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of the DBoW2 parts ORB-SLAM3 (commit 4452a3c) uses: DBoW2::BowVector
//  (BowVector.cpp: addWeight, addIfNotExist, normalize with L1), DBoW2::FeatureVector
//  (FeatureVector.cpp: addFeature), the L1 scoring (ScoringObject.cpp: L1Scoring::score) and
//  FORB::distance (FORB.cpp, the 256-bit Hamming distance).
//  Changes: std::map<WordId, WordValue> / std::map<NodeId, std::vector<unsigned int>> become
//  sorted arrays (keys ascending, as the std::map iterates) with binary-search insertion; the
//  callers walk them with two indices where the C++ walks two map iterators (lower_bound included).
//  Only L1 scoring with TF_IDF weighting is ported (ORBvoc uses it); other scorings abort.
//  Verified bit for bit against the C++ (weights, feature lists, L1 scores including -0.0 for
//  disjoint vectors): scripts/oss_check/dbow2.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  DBoW2: BSD licence, Copyright (c) 2015 Dorian Galvez-Lopez.
//

import Foundation

/// namespace DBoW2
enum DBoW2 {
    typealias WordId = Int
    typealias WordValue = Double
    typealias NodeId = Int

    /// DBoW2::BowVector: std::map<WordId, WordValue>, ascending word ids.
    struct BowVector {
        private(set) var keys: [WordId] = []
        private(set) var values: [WordValue] = []

        init() {}
        var count: Int { keys.count }
        var isEmpty: Bool { keys.isEmpty }
        mutating func clear() { keys.removeAll(); values.removeAll() }
        /// Index of the first word id >= id (std::map::lower_bound).
        func lowerBound(_ id: WordId) -> Int {
            var lo = 0, hi = keys.count
            while lo < hi {
                let mid = (lo + hi) >> 1
                if keys[mid] < id { lo = mid + 1 } else { hi = mid }
            }
            return lo
        }
        /// BowVector::addWeight: adds v to the word's value (inserts it if missing).
        mutating func addWeight(_ id: WordId, _ v: WordValue) {
            let vit = lowerBound(id)
            if vit != keys.count && !(id < keys[vit]) {
                values[vit] += v
            } else {
                keys.insert(id, at: vit)
                values.insert(v, at: vit)
            }
        }
        /// BowVector::addIfNotExist
        mutating func addIfNotExist(_ id: WordId, _ v: WordValue) {
            let vit = lowerBound(id)
            if vit == keys.count || id < keys[vit] {
                keys.insert(id, at: vit)
                values.insert(v, at: vit)
            }
        }
        /// BowVector::normalize(L1)
        mutating func normalizeL1() {
            var norm = 0.0
            for i in 0..<values.count { norm += abs(values[i]) }
            if norm > 0.0 {
                for i in 0..<values.count { values[i] /= norm }
            }
        }
    }

    /// DBoW2::FeatureVector: std::map<NodeId, std::vector<unsigned int>>, ascending node ids.
    struct FeatureVector {
        private(set) var keys: [NodeId] = []
        private(set) var values: [[Int]] = []

        init() {}
        var count: Int { keys.count }
        var isEmpty: Bool { keys.isEmpty }
        mutating func clear() { keys.removeAll(); values.removeAll() }
        func lowerBound(_ id: NodeId) -> Int {
            var lo = 0, hi = keys.count
            while lo < hi {
                let mid = (lo + hi) >> 1
                if keys[mid] < id { lo = mid + 1 } else { hi = mid }
            }
            return lo
        }
        /// FeatureVector::addFeature: appends i_feature to the node's list (inserts it if missing).
        mutating func addFeature(_ id: NodeId, _ i_feature: Int) {
            let vit = lowerBound(id)
            if vit != keys.count && keys[vit] == id {
                values[vit].append(i_feature)
            } else {
                keys.insert(id, at: vit)
                values.insert([i_feature], at: vit)
            }
        }
    }

    /// L1Scoring::score(v1, v2) (normalised vectors).
    static func L1Score(_ v1: BowVector, _ v2: BowVector) -> Double {
        var v1_it = 0, v2_it = 0
        let v1_end = v1.keys.count, v2_end = v2.keys.count
        var score = 0.0
        while v1_it != v1_end && v2_it != v2_end {
            let vi = v1.values[v1_it]
            let wi = v2.values[v2_it]
            if v1.keys[v1_it] == v2.keys[v2_it] {
                score += abs(vi - wi) - abs(vi) - abs(wi)
                v1_it += 1
                v2_it += 1
            } else if v1.keys[v1_it] < v2.keys[v2_it] {
                v1_it = v1.lowerBound(v2.keys[v2_it])
            } else {
                v2_it = v2.lowerBound(v1.keys[v1_it])
            }
        }
        // scaled_||v - w||_{L1} = 1 - 0.5 * ||v - w||_{L1}
        score = -score / 2.0
        return score
    }

    /// FORB::distance: Hamming distance of two 32-byte descriptors.
    static func FORBdistance(_ a: UnsafePointer<UInt8>, _ b: UnsafePointer<UInt8>) -> Int {
        // The C++ sums the bit counts of 8 int32 words (bit-parallel popcount); same value.
        var dist = 0
        for i in 0..<8 {
            let pa = UnsafeRawPointer(a).loadUnaligned(fromByteOffset: i * 4, as: UInt32.self)
            let pb = UnsafeRawPointer(b).loadUnaligned(fromByteOffset: i * 4, as: UInt32.self)
            dist += (pa ^ pb).nonzeroBitCount
        }
        return dist
    }
}
