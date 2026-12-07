//
//  ORBVocabulary.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of ORB-SLAM3's ORBVocabulary (include/ORBVocabulary.h:
//  DBoW2::TemplatedVocabulary<FORB::TDescriptor, FORB>) for the calls ORB-SLAM3 (commit 4452a3c)
//  makes: loadFromBinaryFile (the binary vocabulary loader of the Mac build, README.md "Reference", reading ORBvoc.bin: "DBOWBIN1", k, L, scoring,
//  weighting, node count, then per node parent / is-word / 32-byte descriptor / weight),
//  loadFromTextFile, transform(features, BowVector, FeatureVector, levelsup) with the inner
//  transform(feature, id, weight, nid, levelsup) descending the tree by FORB distance,
//  score (L1), size.
//  Changes: nodes are stored in flat arrays (parent, children, word id, weight, descriptors
//  contiguous in one [UInt8]) instead of Node structs with cv::Mat descriptors. Descriptors are
//  passed as the contiguous 32-byte rows of Frame / KeyFrame (mDescriptors). The children lists
//  are one CSR pair (nodeChildStart / nodeChildList, children ascending as push_back gives) so
//  loading the 1M-node file is one Data read and a few flat arrays. Only TF_IDF weighting with
//  L1_NORM scoring is supported (ORBvoc's); the loaders abort on others (createScoringObject).
//  loadFromTextFile reproduces the C++ quirk of `while(!f.eof())`: the empty piece after the last
//  newline becomes one more node, with the previous line's parent and leaf flag (the C++'s
//  uninitialised loop locals keep them), a zero descriptor and weight 0. ORBvoc.bin was written
//  from such a text load, so its last node (a word under node 1081982) is that node too, and both
//  loaders give the same vocabulary (971815 words), as the C++ does (verified by
//  scripts/oss_check/dbow2). A pid out of range makes the Swift loader fail (the C++ is undefined).
//  In transform(features, v, fv, levelsup) the C++ leaves the NodeId of a feature uninitialised
//  when its leaf lies above level m_L - levelsup; the Swift uses 0 (the root) there. With ORBvoc
//  (shallowest leaf at depth 4) and ORB-SLAM3's levelsup 4 (nid level 2) this never happens.
//  Training (create / HKmeans), the database helpers and saving are left out.
//  Verified bit for bit against the C++ (vocabulary from both loaders, BowVector, FeatureVector,
//  single-feature transform, L1 scores on 64 real frames and synthetic sets): scripts/oss_check/dbow2.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  DBoW2: BSD licence, Copyright (c) 2015 Dorian Galvez-Lopez.
//

import Foundation

/// ORB_SLAM3::ORBVocabulary
final class ORBVocabulary {
    /// m_k, m_L
    private(set) var m_k: Int = 0
    private(set) var m_L: Int = 0
    /// m_scoring, m_weighting (L1_NORM = 0, TF_IDF = 0)
    private(set) var m_scoring: Int = 0
    private(set) var m_weighting: Int = 0
    /// Node arrays (index = node id; node 0 is the root).
    private(set) var nodeParent: [Int32] = []
    /// Children of node n: nodeChildList[nodeChildStart[n] ..< nodeChildStart[n + 1]] (ascending ids).
    private(set) var nodeChildStart: [Int32] = [0]
    private(set) var nodeChildList: [Int32] = []
    private(set) var nodeWordId: [Int32] = []
    private(set) var nodeWeight: [Double] = []
    /// 32 bytes per node, node id * 32.
    private(set) var nodeDescriptors: [UInt8] = []
    /// m_words: node id of each word.
    private(set) var m_words: [Int32] = []

    init() {}

    /// TemplatedVocabulary::createScoringObject (only L1_NORM) + the TF_IDF weighting check.
    private func createScoringObject() {
        if m_scoring != 0 { fatalError("ORBVocabulary: only L1_NORM scoring is ported") }
        if m_weighting != 0 { fatalError("ORBVocabulary: only TF_IDF weighting is ported") }
    }

    /// Builds the CSR children lists from nodeParent (nodes 1..<n; ascending id per parent,
    /// the order of the C++ push_back calls).
    private func buildChildren(_ n: Int) {
        var start = [Int32](repeating: 0, count: n + 1)
        for nid in 1..<max(n, 1) { start[Int(nodeParent[nid]) + 1] += 1 }
        for i in 0..<n { start[i + 1] += start[i] }
        var fill = Array(start[0..<n])
        var list = [Int32](repeating: 0, count: max(n - 1, 0))
        for nid in 1..<max(n, 1) {
            let p = Int(nodeParent[nid])
            list[Int(fill[p])] = Int32(nid)
            fill[p] += 1
        }
        nodeChildStart = start
        nodeChildList = list
    }

    /// TemplatedVocabulary::loadFromBinaryFile (the binary vocabulary loader of the Mac build).
    func loadFromBinaryFile(_ filename: String) -> Bool {
        guard let data = try? Data(contentsOf: URL(fileURLWithPath: filename), options: .alwaysMapped) else { return false }
        let total = data.count
        if total < 8 + 20 { return false }
        return data.withUnsafeBytes { (raw: UnsafeRawBufferPointer) -> Bool in
            let base = raw.baseAddress!
            // magic
            let magic: [UInt8] = Array("DBOWBIN1".utf8)
            for i in 0..<8 where base.load(fromByteOffset: i, as: UInt8.self) != magic[i] { return false }
            func i32(_ off: Int) -> Int32 { Int32(littleEndian: base.loadUnaligned(fromByteOffset: off, as: Int32.self)) }
            let head = [i32(8), i32(12), i32(16), i32(20), i32(24)]
            m_k = Int(head[0]); m_L = Int(head[1])
            if m_k < 0 || m_k > 20 || m_L < 1 || m_L > 10 || head[2] < 0 || head[2] > 5
                || head[3] < 0 || head[3] > 3 || head[4] < 1 { return false }
            m_scoring = Int(head[2])
            m_weighting = Int(head[3])
            createScoringObject()

            let n = Int(head[4])
            // the file must hold all n-1 records (the C++ fails at the first short read)
            let recordSize = 4 + 1 + 32 + 8
            if (total - 28) / recordSize < n - 1 { return false }
            nodeParent = [Int32](repeating: 0, count: n)
            nodeWordId = [Int32](repeating: 0, count: n)
            nodeWeight = [Double](repeating: 0, count: n)
            nodeDescriptors = [UInt8](repeating: 0, count: n * 32)
            m_words = []
            m_words.reserveCapacity(n)
            var ok = true
            nodeDescriptors.withUnsafeMutableBytes { desc in
                var off = 28
                for nid in 1..<max(n, 1) {
                    let parent = i32(off)
                    let word = base.load(fromByteOffset: off + 4, as: UInt8.self)
                    memcpy(desc.baseAddress! + nid * 32, base + off + 5, 32)
                    let wbits = UInt64(littleEndian: base.loadUnaligned(fromByteOffset: off + 37, as: UInt64.self))
                    off += recordSize
                    if parent < 0 || Int(parent) >= n { ok = false; return }
                    nodeParent[nid] = parent
                    nodeWeight[nid] = Double(bitPattern: wbits)
                    if word != 0 {
                        nodeWordId[nid] = Int32(m_words.count)
                        m_words.append(Int32(nid))
                    }
                }
            }
            if !ok { return false }
            buildChildren(n)
            return true
        }
    }

    /// TemplatedVocabulary::loadFromTextFile
    func loadFromTextFile(_ filename: String) -> Bool {
        guard let text = try? String(contentsOfFile: filename, encoding: .utf8) else { return false }
        var lines = text.split(separator: "\n", omittingEmptySubsequences: false).map { String($0) }
        if lines.isEmpty { return false }
        let first = lines.removeFirst().split(whereSeparator: { $0 == " " || $0 == "\t" || $0 == "\r" }).map { Int($0) }
        if first.count < 4 { return false }
        guard let k = first[0], let L = first[1], let n1 = first[2], let n2 = first[3] else { return false }
        m_k = k; m_L = L
        if m_k < 0 || m_k > 20 || m_L < 1 || m_L > 10 || n1 < 0 || n1 > 5 || n2 < 0 || n2 > 3 {
            FileHandle.standardError.write("Vocabulary loading failure: This is not a correct text file!\n".data(using: .utf8)!)
            return false
        }
        m_scoring = n1
        m_weighting = n2
        createScoringObject()

        nodeParent = [0]
        nodeWordId = [0]
        nodeWeight = [0]
        nodeDescriptors = [UInt8](repeating: 0, count: 32)
        m_words = []
        // `while(!f.eof()) { getline(f,snode); ... }`: one node per getline piece, including the
        // empty piece after the final newline (see header). `int pid; int nIsLeaf;` are declared in
        // the loop body without initialiser; a failed `>>` leaves them unchanged, so they keep the
        // previous line's values (measured: the C++ build gives exactly that, as ORBvoc.bin shows).
        var pid = 0, nIsLeaf = 0
        for line in lines {
            let tok = line.split(whereSeparator: { $0 == " " || $0 == "\t" || $0 == "\r" })
            // stream semantics: once an extraction fails, every later one fails and leaves its target
            var failed = false
            func readInt(_ i: Int) -> Int? {
                if failed || i >= tok.count { failed = true; return nil }
                guard let v = Int(tok[i]) else { failed = true; return nil }
                return v
            }
            if let v = readInt(0) { pid = v }
            if let v = readInt(1) { nIsLeaf = v }
            let nid = nodeParent.count
            if pid < 0 || pid >= nid { return false }  // guard; the C++ indexes m_nodes[pid] unchecked
            nodeParent.append(Int32(pid))
            for iD in 0..<32 {
                // FORB::fromString: (unsigned char)int; a failed read leaves the byte of
                // descriptor.create() as it is (uninitialised in the C++, zero as measured)
                let v = readInt(2 + iD) ?? 0
                nodeDescriptors.append(UInt8(truncatingIfNeeded: v))
            }
            // `ssnode >> m_nodes[nid].weight`: a failed read keeps Node()'s weight 0
            var w = 0.0
            if !failed, 34 < tok.count, let x = Double(tok[34]) { w = x }
            nodeWeight.append(w)
            if nIsLeaf > 0 {
                nodeWordId.append(Int32(m_words.count))
                m_words.append(Int32(nid))
            } else {
                nodeWordId.append(0)
            }
        }
        buildChildren(nodeParent.count)
        return true
    }

    /// size(): number of words.
    func size() -> Int { m_words.count }
    func empty() -> Bool { m_words.isEmpty }

    /// transform(features, v, fv, levelsup): descriptors are `count` rows of 32 bytes.
    func transform(_ descriptors: [UInt8], _ count: Int, _ v: inout DBoW2.BowVector,
                   _ fv: inout DBoW2.FeatureVector, _ levelsup: Int) {
        v.clear()
        fv.clear()
        if empty() { return }
        // L1 scoring: mustNormalize(norm) is true with norm = L1; weighting is TF_IDF.
        descriptors.withUnsafeBufferPointer { buf in
            for i_feature in 0..<count {
                var id: DBoW2.WordId = 0
                var nid: DBoW2.NodeId = 0
                var w: DBoW2.WordValue = 0
                // w is the idf value if TF_IDF
                transform(buf.baseAddress! + i_feature * 32, &id, &w, &nid, levelsup)
                if w > 0 {  // not stopped
                    v.addWeight(id, w)
                    fv.addFeature(nid, i_feature)
                }
            }
        }
        v.normalizeL1()
    }
    /// transform(feature, word_id, weight, nid, levelsup)
    func transform(_ feature: UnsafePointer<UInt8>, _ word_id: inout DBoW2.WordId, _ weight: inout DBoW2.WordValue,
                   _ nid: inout DBoW2.NodeId, _ levelsup: Int) {
        // level at which the node must be stored in nid
        let nid_level = m_L - levelsup
        if nid_level <= 0 { nid = 0 }  // root

        var final_id = 0  // root
        var current_level = 0
        nodeDescriptors.withUnsafeBufferPointer { desc in
            let dbase = desc.baseAddress!
            repeat {
                current_level += 1
                let cs = Int(nodeChildStart[final_id]), ce = Int(nodeChildStart[final_id + 1])
                final_id = Int(nodeChildList[cs])
                var best_d = DBoW2.FORBdistance(feature, dbase + final_id * 32)
                var c = cs + 1
                while c < ce {
                    let id = Int(nodeChildList[c])
                    let d = DBoW2.FORBdistance(feature, dbase + id * 32)
                    if d < best_d {
                        best_d = d
                        final_id = id
                    }
                    c += 1
                }
                if current_level == nid_level { nid = final_id }
            } while nodeChildStart[final_id] != nodeChildStart[final_id + 1]  // !isLeaf()
        }
        // turn node id into word id
        word_id = Int(nodeWordId[final_id])
        weight = nodeWeight[final_id]
    }
    /// score(a, b): L1 scoring.
    func score(_ a: DBoW2.BowVector, _ b: DBoW2.BowVector) -> Double { DBoW2.L1Score(a, b) }
}
