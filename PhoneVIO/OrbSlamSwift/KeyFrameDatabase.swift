//
//  KeyFrameDatabase.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of ORB-SLAM3's KeyFrameDatabase (src/KeyFrameDatabase.cc, include/KeyFrameDatabase.h,
//  commit 4452a3c): add, erase, clear, clearMap, DetectNBestCandidates (place recognition of
//  LoopClosing::NewDetectCommonRegions) and DetectRelocalizationCandidates (Tracking::Relocalization).
//  Changes: the mutex goes. std::vector<std::list<KeyFrame*>> mvInvertedFile becomes [[KeyFrame]]
//  (erase by index). The std::list<KeyFrame*> / std::list<pair<float,KeyFrame*>> of the
//  detection functions become arrays; their sort (list::sort, stable, by score descending via
//  compFirst on pairs) is replaced by a stable sort with the same comparison. std::set<KeyFrame*>
//  spAlreadyAddedKF / spConnectedKF become RefSet. The infinite loop of DetectNBestCandidates on a
//  bad keyframe (C++ `if(pKFi->isBad()) continue;` without advancing; reachable with threads, when the
//  mapper culls a keyframe during the query) skips the keyframe instead: a hang guard that only acts
//  where the C++ never returns (port guard, README.md "Guards").
//  DetectLoopCandidates (ORB-SLAM2's query, dead code in ORB-SLAM3), DetectCandidates /
//  DetectBestCandidates and save/load are left out (nothing in ORB-SLAM3 calls them).
//  The mutex (E9) is locked where the C++ has its unique_lock (add, erase, clearMap, the word
//  search of the detect functions).
//  Uninitialised read in the C++: DetectRelocalizationCandidates adds the mRelocScore of covisible
//  keyframes that share some words with the frame but too few to be scored; on the first query that
//  touches such a keyframe, the C++ reads the value its (uninitialised) memory holds. The port reads 0
//  (KeyFrame.mRelocScore starts at 0), which equals the C++ on zero-filled memory.
//  Verified bit for bit against the original C++ (scripts/oss_check/keyframe): add, erase, clearMap,
//  clear, DetectRelocalizationCandidates and DetectNBestCandidates on real frames (candidates, query
//  markers, word counts and scores).
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation

final class KeyFrameDatabase {
    /// std::mutex mMutex (E9; locks only in threads mode)
    let mMutex = CppMutex()
    let mpVoc: ORBVocabulary
    /// Inverted file: for each word, the keyframes in which it appears (in insertion order).
    var mvInvertedFile: [[KeyFrame]]

    /// KeyFrameDatabase(const ORBVocabulary &voc)
    init(_ voc: ORBVocabulary) {
        mpVoc = voc
        mvInvertedFile = [[KeyFrame]](repeating: [], count: voc.size())
    }

    /// KeyFrameDatabase::add
    func add(_ pKF: KeyFrame) {
        mMutex.lock(); defer { mMutex.unlock() }
        let keys = pKF.mBowVec.keys
        for w in keys {
            mvInvertedFile[w].append(pKF)
        }
    }

    /// KeyFrameDatabase::erase: removes the first occurrence of pKF from the list of each of its words.
    func erase(_ pKF: KeyFrame) {
        mMutex.lock(); defer { mMutex.unlock() }
        for w in pKF.mBowVec.keys {
            // List of keyframes that share the word
            if let idx = mvInvertedFile[w].firstIndex(where: { $0 === pKF }) {
                mvInvertedFile[w].remove(at: idx)
            }
        }
    }

    /// KeyFrameDatabase::clear
    func clear() {
        mvInvertedFile.removeAll()
        mvInvertedFile = [[KeyFrame]](repeating: [], count: mpVoc.size())
    }

    /// KeyFrameDatabase::clearMap
    func clearMap(_ pMap: Map) {
        mMutex.lock(); defer { mMutex.unlock() }
        // Erase elements in the Inverse File for the entry
        for w in 0..<mvInvertedFile.count {
            // List of keyframes that share the word
            var lKFs = mvInvertedFile[w]
            var i = 0
            while i < lKFs.count {
                let pKFi = lKFs[i]
                if pMap === pKFi.GetMap() {
                    lKFs.remove(at: i)
                    // Dont delete the KF because the class Map clean all the KF when it is destroyed
                } else {
                    i += 1
                }
            }
            mvInvertedFile[w] = lKFs
        }
    }

    /// list<pair<float,KeyFrame*>>::sort(compFirst): stable, descending by first.
    private static func stableSortDescending(_ l: inout [(Float, KeyFrame)]) {
        let indexed = l.enumerated().map { ($0.offset, $0.element) }
        l = indexed.sorted { a, b in
            if a.1.0 > b.1.0 { return true }
            if b.1.0 > a.1.0 { return false }
            return a.0 < b.0
        }.map { $0.1 }
    }

    /// DetectNBestCandidates(pKF, vpLoopCand, vpMergeCand, nNumCandidates)
    func DetectNBestCandidates(_ pKF: KeyFrame, _ vpLoopCand: inout [KeyFrame], _ vpMergeCand: inout [KeyFrame],
                               _ nNumCandidates: Int) {
        var lKFsSharingWords: [KeyFrame] = []
        var spConnectedKF = RefSet<KeyFrame>()

        // Search all keyframes that share a word with current frame
        do {
            mMutex.lock(); defer { mMutex.unlock() }

            spConnectedKF = pKF.GetConnectedKeyFrames()

            for w in pKF.mBowVec.keys {
                let lKFs = mvInvertedFile[w]

                for pKFi in lKFs {
                    if pKFi.mnPlaceRecognitionQuery != pKF.mnId {
                        pKFi.mnPlaceRecognitionWords = 0
                        if !spConnectedKF.contains(pKFi) {
                            pKFi.mnPlaceRecognitionQuery = pKF.mnId
                            lKFsSharingWords.append(pKFi)
                        }
                    }
                    pKFi.mnPlaceRecognitionWords += 1
                }
            }
        }
        if lKFsSharingWords.isEmpty {
            return
        }

        // Only compare against those keyframes that share enough words
        var maxCommonWords = 0
        for pKFi in lKFsSharingWords {
            if pKFi.mnPlaceRecognitionWords > maxCommonWords {
                maxCommonWords = pKFi.mnPlaceRecognitionWords
            }
        }

        let minCommonWords = cppInt(Float(maxCommonWords) * 0.8)

        var lScoreAndMatch: [(Float, KeyFrame)] = []

        // Compute similarity score.
        for pKFi in lKFsSharingWords {
            if pKFi.mnPlaceRecognitionWords > minCommonWords {
                let si = Float(mpVoc.score(pKF.mBowVec, pKFi.mBowVec))
                pKFi.mPlaceRecognitionScore = si
                lScoreAndMatch.append((si, pKFi))
            }
        }

        if lScoreAndMatch.isEmpty {
            return
        }

        var lAccScoreAndMatch: [(Float, KeyFrame)] = []
        var bestAccScore: Float = 0

        // Lets now accumulate score by covisibility
        for it in lScoreAndMatch {
            let pKFi = it.1
            let vpNeighs = pKFi.GetBestCovisibilityKeyFrames(10)

            var bestScore = it.0
            var accScore = bestScore
            var pBestKF = pKFi
            for pKF2 in vpNeighs {
                if pKF2.mnPlaceRecognitionQuery != pKF.mnId {
                    continue
                }
                accScore += pKF2.mPlaceRecognitionScore
                if pKF2.mPlaceRecognitionScore > bestScore {
                    pBestKF = pKF2
                    bestScore = pKF2.mPlaceRecognitionScore
                }
            }
            lAccScoreAndMatch.append((accScore, pBestKF))
            if accScore > bestAccScore {
                bestAccScore = accScore
            }
        }

        KeyFrameDatabase.stableSortDescending(&lAccScoreAndMatch)

        vpLoopCand.reserveCapacity(nNumCandidates)
        vpMergeCand.reserveCapacity(nNumCandidates)
        var spAlreadyAddedKF = RefSet<KeyFrame>()
        var i = 0
        var it = 0
        while i < lAccScoreAndMatch.count && (vpLoopCand.count < nNumCandidates || vpMergeCand.count < nNumCandidates) {
            let pKFi = lAccScoreAndMatch[it].1
            // The C++ `continue` here advances neither i nor the iterator: an endless loop when a
            // keyframe turns bad during the query (threads mode: the mapper culls it). The port skips
            // the keyframe instead (as PR #745); this only acts where the C++ hangs.
            if pKFi.isBad() {
                i += 1
                it += 1
                continue
            }

            if !spAlreadyAddedKF.contains(pKFi) {
                if pKF.GetMap() === pKFi.GetMap() && vpLoopCand.count < nNumCandidates {
                    vpLoopCand.append(pKFi)
                } else if pKF.GetMap() !== pKFi.GetMap() && vpMergeCand.count < nNumCandidates && !pKFi.GetMap()!.IsBad() {
                    vpMergeCand.append(pKFi)
                }
                spAlreadyAddedKF.insert(pKFi)
            }
            i += 1
            it += 1
        }
    }

    /// DetectRelocalizationCandidates(F, pMap)
    func DetectRelocalizationCandidates(_ F: Frame, _ pMap: Map) -> [KeyFrame] {
        var lKFsSharingWords: [KeyFrame] = []

        // Search all keyframes that share a word with current frame
        do {
            mMutex.lock(); defer { mMutex.unlock() }

            for w in F.mBowVec.keys {
                let lKFs = mvInvertedFile[w]

                for pKFi in lKFs {
                    if pKFi.mnRelocQuery != F.mnId {
                        pKFi.mnRelocWords = 0
                        pKFi.mnRelocQuery = F.mnId
                        lKFsSharingWords.append(pKFi)
                    }
                    pKFi.mnRelocWords += 1
                }
            }
        }
        if lKFsSharingWords.isEmpty {
            return []
        }

        // Only compare against those keyframes that share enough words
        var maxCommonWords = 0
        for pKFi in lKFsSharingWords {
            if pKFi.mnRelocWords > maxCommonWords {
                maxCommonWords = pKFi.mnRelocWords
            }
        }

        let minCommonWords = cppInt(Float(maxCommonWords) * 0.8)

        var lScoreAndMatch: [(Float, KeyFrame)] = []

        // Compute similarity score.
        for pKFi in lKFsSharingWords {
            if pKFi.mnRelocWords > minCommonWords {
                let si = Float(mpVoc.score(F.mBowVec, pKFi.mBowVec))
                pKFi.mRelocScore = si
                lScoreAndMatch.append((si, pKFi))
            }
        }

        if lScoreAndMatch.isEmpty {
            return []
        }

        var lAccScoreAndMatch: [(Float, KeyFrame)] = []
        var bestAccScore: Float = 0

        // Lets now accumulate score by covisibility
        for it in lScoreAndMatch {
            let pKFi = it.1
            let vpNeighs = pKFi.GetBestCovisibilityKeyFrames(10)

            var bestScore = it.0
            var accScore = bestScore
            var pBestKF = pKFi
            for pKF2 in vpNeighs {
                if pKF2.mnRelocQuery != F.mnId {
                    continue
                }
                accScore += pKF2.mRelocScore
                if pKF2.mRelocScore > bestScore {
                    pBestKF = pKF2
                    bestScore = pKF2.mRelocScore
                }
            }
            lAccScoreAndMatch.append((accScore, pBestKF))
            if accScore > bestAccScore {
                bestAccScore = accScore
            }
        }

        // Return all those keyframes with a score higher than 0.75*bestScore
        let minScoreToRetain: Float = 0.75 * bestAccScore
        var spAlreadyAddedKF = RefSet<KeyFrame>()
        var vpRelocCandidates: [KeyFrame] = []
        vpRelocCandidates.reserveCapacity(lAccScoreAndMatch.count)
        for it in lAccScoreAndMatch {
            let si = it.0
            if si > minScoreToRetain {
                let pKFi = it.1
                if pKFi.GetMap() !== pMap {
                    continue
                }
                if !spAlreadyAddedKF.contains(pKFi) {
                    vpRelocCandidates.append(pKFi)
                    spAlreadyAddedKF.insert(pKFi)
                }
            }
        }

        return vpRelocCandidates
    }
}
