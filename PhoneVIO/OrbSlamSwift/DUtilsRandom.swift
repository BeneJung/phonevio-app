//
//  DUtilsRandom.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of DUtils::Random (Thirdparty/DBoW2/DUtils/Random.cpp) as built in the
//  Mac build of ORB-SLAM3 (commit 4452a3c, README.md "Reference"): SeedRand(int), SeedRandOnce(int), RandomInt, on
//  top of orbslam3_rand (DUtils/linux_rand.h), the generator that gives the numbers glibc's rand()
//  gives on Linux (TYPE_3 additive feedback over 34 words, Lehmer seeding, 310 outputs dropped).
//  Changes: the mutex of linux_rand.h is a CppMutex (locks only in threads mode, E9; finish review
//  5 Dec 2026: the tracker and the loop closer draw at the same time there). SeedRand() from the clock is unused (ORB-SLAM3 only
//  calls SeedRandOnce(0)) and left out; so are RandomValue / RandomGaussianValue /
//  UnrepeatedRandomizer. The state is a process-wide static, as in the C++; System.init does not
//  reset it, so a second System in the same process continues the sequence (as the C++ would).
//  Verified bit for bit against the C++ (SeedRandOnce(0) + 17200 RandomInt values over 18+ ranges, SeedRand
//  with 42 / -5 / 0, d = 0, RandomInt before any seed): scripts/oss_check/dbow2.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  DBoW2 / DUtils: BSD licence, Copyright (c) 2015 Dorian Galvez-Lopez.
//

import Foundation

/// namespace DUtils
enum DUtils {
    /// DUtils::Random
    enum Random {
        static var m_already_seeded = false

        /// orbslam3_rand state: 34 words, position, seeded flag.
        static var r = [UInt32](repeating: 0, count: 34)
        static var position = 0
        static var seeded = false
        static let maximum: Int = 2147483647
        /// orbslam3_rand::guard() (std::mutex; a no-op in the sequential mode)
        static let mutex = CppMutex()

        /// orbslam3_rand::step: r[i] = r[i-31] + r[i-3] on a ring of 34 words (wrapping add).
        static func step() -> UInt32 {
            // r[i] becomes r[i-31] + r[i-3], on a ring of 34 words (uint32_t wraps).
            let v = r[(position + 3) % 34] &+ r[(position + 31) % 34]
            r[position] = v
            position = (position + 1) % 34
            return v
        }
        /// orbslam3_rand::seedLocked
        static func seedLocked(_ seedIn: UInt32) {
            var seed = seedIn
            if seed == 0 { seed = 1 }
            r[0] = seed
            for i in 1..<31 {
                // long hi = (long)(int32_t)r[i-1] / 127773, lo = (long)(int32_t)r[i-1] % 127773
                let x = Int(Int32(bitPattern: r[i - 1]))
                let hi = x / 127773, lo = x % 127773
                var word = 16807 * lo - 2836 * hi
                if word < 0 { word += 2147483647 }
                r[i] = UInt32(truncatingIfNeeded: word)
            }
            for i in 31..<34 { r[i] = r[i - 31] }
            position = 0
            for _ in 0..<310 { _ = step() }
        }
        /// orbslam3_rand::next: 0 ... 2147483647 (seeds with 1 on first use).
        static func next() -> Int {
            // As in the C++: the `seeded` flag belongs to next() only; an explicit seed() does not
            // set it, so the first next() after seed(s) reseeds with 1 (identical for s = 0 or 1).
            mutex.lock(); defer { mutex.unlock() }
            if !seeded { seedLocked(1); seeded = true }
            return Int(step() >> 1)
        }

        /// DUtils::Random::SeedRand(int)
        static func SeedRand(_ seed: Int) {
            mutex.lock(); defer { mutex.unlock() }
            seedLocked(UInt32(truncatingIfNeeded: seed))
        }
        /// DUtils::Random::SeedRandOnce(int)
        static func SeedRandOnce(_ seed: Int) {
            if !m_already_seeded {
                SeedRand(seed)
                m_already_seeded = true
            }
        }
        /// DUtils::Random::RandomInt(min, max): int((double)next / (maximum + 1.0) * d) + min
        static func RandomInt(_ min: Int, _ max: Int) -> Int {
            let d = max - min + 1
            return Int((Double(next()) / (Double(maximum) + 1.0)) * Double(d)) + min
        }
    }
}
