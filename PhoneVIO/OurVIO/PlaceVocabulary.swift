//
//  PlaceVocabulary.swift
//  Our VIO
//
//  A vocabulary of binary descriptors and a database of keyframes, to find the keyframes that
//  saw what a frame sees (place recognition), for relocalisation after a loss of the map.
//
//  1. The vocabulary is a tree: the training descriptors are split into k groups by k-medians
//     with Hamming distances (the centre of a group of bit strings is the majority of each bit),
//     each group again into k, down to `depth` levels. The leaves are the words. Each word has
//     the weight log(N / n), N training pictures, n those with the word (inverse document
//     frequency). Nistér & Stewénius CVPR 2006 (the tree, the L1 score); Gálvez-López &
//     Tardós T-RO 2012 (binary descriptors, majority centres, the normalised score, the
//     grouping of candidates).
//  2. A picture becomes a vector: per word, the count of its descriptors there times the
//     weight, scaled to an L1 norm of 1. Two vectors score 1 - |a - b|_1 / 2 (1: the same).
//  3. The database keeps, per word, the keyframes that have it (inverted index), so a query
//     looks only at keyframes that share words with it.
//
//  Own file format (`save`, `load`): "PVOC", version, k, depth, node count, then per node its
//  descriptor (32 bytes), parent (Int32) and weight (Float32), little endian.
//

import Foundation
import simd

public final class PlaceVocabulary {
    /// The vocabulary that comes with the app (places.pvoc, trained by scripts/vocab_train on
    /// TUM-VI corridor1 and corridor4, outside the test sequences), or the file the environment
    /// variable PHONEVIO_PLACES names (the Mac checks); nil if neither can be read.
    public static let bundled: PlaceVocabulary? = {
        let path = ProcessInfo.processInfo.environment["PHONEVIO_PLACES"]
        let url = path.map { URL(fileURLWithPath: $0) } ?? Bundle.main.url(forResource: "places", withExtension: "pvoc")
        return url.flatMap { try? PlaceVocabulary.load(from: $0) }
    }()
    public let k: Int, depth: Int
    /// Nodes, the root first; the children of a node are consecutive.
    public private(set) var centres: [Descriptor256] = []
    public private(set) var parent: [Int32] = []
    public private(set) var weight: [Float] = []
    private var children: [[Int32]] = []
    /// Word number of each leaf node (-1: not a leaf), and the node of each word.
    private var wordOf: [Int32] = []
    public private(set) var words: [Int32] = []

    public var wordCount: Int { words.count }

    init(k: Int, depth: Int) { self.k = k; self.depth = depth }

    // MARK: training

    /// Trains on `pictures` (the descriptors of each training picture). `seed` fixes the
    /// choice of the first centres (k-medians++).
    public static func train(_ pictures: [[Descriptor256]], k: Int = 10, depth: Int = 5, seed: UInt64 = 0x00C0_FFEE_2026) -> PlaceVocabulary {
        let v = PlaceVocabulary(k: k, depth: depth)
        var all: [Descriptor256] = []
        for p in pictures { all += p }
        var rng = SeededGenerator(seed: seed)
        v.centres = [Descriptor256(repeating: 0)]; v.parent = [-1]; v.children = [[]]
        var queue: [(node: Int, members: [Int], level: Int)] = [(0, Array(0..<all.count), 0)]
        while !queue.isEmpty {
            let (node, members, level) = queue.removeFirst()
            if level == depth || members.count <= k { continue }
            let groups = kMedians(all, members, k: k, rng: &rng)
            for g in groups where !g.members.isEmpty {
                let id = v.centres.count
                v.centres.append(g.centre); v.parent.append(Int32(node)); v.children.append([])
                v.children[node].append(Int32(id))
                queue.append((id, g.members, level + 1))
            }
        }
        v.indexLeaves()
        // Weights: inverse document frequency over the training pictures.
        var df = [Int](repeating: 0, count: v.words.count)
        for p in pictures {
            var has = Set<Int>()
            for d in p { has.insert(v.word(d)) }
            for w in has { df[w] += 1 }
        }
        v.weight = [Float](repeating: 0, count: v.centres.count)
        let N = Float(max(pictures.count, 1))
        for (w, node) in v.words.enumerated() { v.weight[Int(node)] = df[w] > 0 ? log(N / Float(df[w])) : log(N) }
        return v
    }

    /// k-medians on the descriptors `members` of `all`: k-means++ seeding by Hamming distance,
    /// then up to 10 rounds of assigning to the nearest centre and taking the bitwise majority.
    static func kMedians(_ all: [Descriptor256], _ members: [Int], k: Int, rng: inout SeededGenerator) -> [(centre: Descriptor256, members: [Int])] {
        var centres: [Descriptor256] = [all[members[rng.below(members.count)]]]
        var near = members.map { Brief.distance(all[$0], centres[0]) }
        while centres.count < k {
            let total = near.reduce(0) { $0 + $1 * $1 }
            if total == 0 { break }
            var r = rng.below(total)
            var pick = 0
            for (i, d) in near.enumerated() { r -= d * d; if r < 0 { pick = i; break } }
            let c = all[members[pick]]
            centres.append(c)
            for (i, m) in members.enumerated() { near[i] = min(near[i], Brief.distance(all[m], c)) }
        }
        var assign = [Int](repeating: -1, count: members.count)
        for _ in 0..<10 {
            var changed = false
            for (i, m) in members.enumerated() {
                var best = 0, bd = Int.max
                for (j, c) in centres.enumerated() { let d = Brief.distance(all[m], c); if d < bd { bd = d; best = j } }
                if assign[i] != best { assign[i] = best; changed = true }
            }
            if !changed { break }
            // Majority of each bit.
            var counts = [[Int32]](repeating: [Int32](repeating: 0, count: 256), count: centres.count)
            var sizes = [Int](repeating: 0, count: centres.count)
            for (i, m) in members.enumerated() {
                let d = all[m], j = assign[i]
                sizes[j] += 1
                for lane in 0..<4 {
                    var bits = d[lane]
                    while bits != 0 {
                        let b = bits.trailingZeroBitCount
                        counts[j][lane * 64 + b] += 1
                        bits &= bits - 1
                    }
                }
            }
            for j in 0..<centres.count where sizes[j] > 0 {
                var c = Descriptor256(repeating: 0)
                for bit in 0..<256 where 2 * Int(counts[j][bit]) > sizes[j] { c[bit / 64] |= UInt64(1) << UInt64(bit % 64) }
                centres[j] = c
            }
        }
        var groups = centres.map { (centre: $0, members: [Int]()) }
        for (i, m) in members.enumerated() { groups[assign[i]].members.append(m) }
        return groups
    }

    private func indexLeaves() {
        if children.count != centres.count {
            children = [[Int32]](repeating: [], count: centres.count)
            for (i, p) in parent.enumerated() where p >= 0 { children[Int(p)].append(Int32(i)) }
        }
        wordOf = [Int32](repeating: -1, count: centres.count)
        words = []
        for i in 0..<centres.count where children[i].isEmpty && i > 0 {
            wordOf[i] = Int32(words.count); words.append(Int32(i))
        }
    }

    // MARK: use

    /// The word of a descriptor: down the tree, always to the nearest child.
    public func word(_ d: Descriptor256) -> Int {
        word(d, stopAt: depth).word
    }

    /// The word, and the node `stopAt` levels below the root on the way (for grouping matches).
    public func word(_ d: Descriptor256, stopAt: Int) -> (word: Int, node: Int) {
        var node = 0, level = 0, at = 0
        while !children[node].isEmpty {
            var best = Int(children[node][0]), bd = Int.max
            for c in children[node] { let dist = Brief.distance(d, centres[Int(c)]); if dist < bd { bd = dist; best = Int(c) } }
            node = best; level += 1
            if level == stopAt { at = node }
        }
        if level < stopAt { at = node }
        return (Int(wordOf[node]), at)
    }

    /// The weighted word vector of a picture's descriptors, L1 norm 1.
    public func vector(_ descriptors: [Descriptor256]) -> [Int: Float] {
        var v: [Int: Float] = [:]
        for d in descriptors {
            let w = word(d)
            if w >= 0 { v[w, default: 0] += weight[Int(words[w])] }
        }
        let s = v.values.reduce(0, +)
        if s > 0 { for (w, x) in v { v[w] = x / s } }
        return v
    }

    /// 1 - |a - b|_1 / 2 for L1-normalised vectors: the sum over shared words of
    /// |a| + |b| - |a - b|, halved (Nistér & Stewénius 2006, eq. 5).
    public static func score(_ a: [Int: Float], _ b: [Int: Float]) -> Float {
        let (small, large) = a.count <= b.count ? (a, b) : (b, a)
        var s: Float = 0
        for (w, x) in small { if let y = large[w] { s += x + y - abs(x - y) } }
        return s / 2
    }

    // MARK: file

    public func save(to url: URL) throws {
        var data = Data("PVOC".utf8)
        func put<T>(_ v: T) { withUnsafeBytes(of: v) { data.append(contentsOf: $0) } }
        put(UInt32(1)); put(UInt32(k)); put(UInt32(depth)); put(UInt32(centres.count))
        for i in 0..<centres.count {
            for lane in 0..<4 { put(centres[i][lane].littleEndian) }
            put(parent[i].littleEndian); put(weight[i].bitPattern.littleEndian)
        }
        try data.write(to: url)
    }

    public static func load(from url: URL) throws -> PlaceVocabulary {
        let data = try Data(contentsOf: url)
        struct Bad: Error {}
        guard data.count >= 20, String(data: data.prefix(4), encoding: .utf8) == "PVOC" else { throw Bad() }
        var at = 4
        func get<T: FixedWidthInteger>(_: T.Type) -> T {
            var v: T = 0
            withUnsafeMutableBytes(of: &v) { $0.copyBytes(from: data[at..<(at + MemoryLayout<T>.size)]) }
            at += MemoryLayout<T>.size
            return T(littleEndian: v)
        }
        guard get(UInt32.self) == 1 else { throw Bad() }
        let k = Int(get(UInt32.self)), depth = Int(get(UInt32.self)), n = Int(get(UInt32.self))
        guard data.count == 20 + n * (32 + 4 + 4) else { throw Bad() }
        let v = PlaceVocabulary(k: k, depth: depth)
        v.centres.reserveCapacity(n)
        for _ in 0..<n {
            var c = Descriptor256(repeating: 0)
            for lane in 0..<4 { c[lane] = get(UInt64.self) }
            v.centres.append(c)
            v.parent.append(get(Int32.self))
            v.weight.append(Float(bitPattern: get(UInt32.self)))
        }
        v.indexLeaves()
        return v
    }
}

/// Keyframes by their words (an inverted index), for place recognition.
public final class PlaceDatabase {
    public struct Entry {
        public var frame: Int                 // odometry frame number
        public var segment: Int
        public var vector: [Int: Float]
        public var ids: [Int]                 // the map points it saw, with their descriptors
        public var desc: [Descriptor256]
        public var R: simd_quatd              // its orientation (camera to world)
    }
    public let vocabulary: PlaceVocabulary
    public private(set) var entries: [Entry] = []
    private var inverted: [Int: [Int32]] = [:]   // word -> entries

    public init(vocabulary: PlaceVocabulary) { self.vocabulary = vocabulary }

    public func add(_ e: Entry) {
        let n = Int32(entries.count)
        entries.append(e)
        for w in e.vector.keys { inverted[w, default: []].append(n) }
    }

    /// The entries that best match `vector`, best first: those sharing at least `minShare` of
    /// the most words any shares, scored; then each with its neighbours (entries that share
    /// map points with it) summed, and the best entry of each such group kept
    /// (Gálvez-López & Tardós 2012, Sec. V-B). `accept` filters entries before scoring.
    public func query(_ vector: [Int: Float], count: Int = 3, minShare: Float = 0.8,
                      accept: (Entry) -> Bool) -> [(entry: Int, score: Float)] {
        var shared: [Int32: Int] = [:]
        var allowed: [Int32: Bool] = [:]
        for w in vector.keys {
            for e in inverted[w] ?? [] {
                if allowed[e] == nil { allowed[e] = accept(entries[Int(e)]) }
                if allowed[e]! { shared[e, default: 0] += 1 }
            }
        }
        guard let most = shared.values.max(), most > 0 else { return [] }
        var scored: [(Int, Float)] = []
        for (e, n) in shared where Float(n) >= minShare * Float(most) {
            scored.append((Int(e), PlaceVocabulary.score(vector, entries[Int(e)].vector)))
        }
        if scored.isEmpty { return [] }
        let byEntry = Dictionary(uniqueKeysWithValues: scored)
        // Groups: an entry and the scored entries that share at least a fifth of its points.
        var groups: [(best: Int, score: Float, total: Float)] = []
        for (e, s) in scored {
            let mine = Set(entries[e].ids)
            var total = s, best = e, bestScore = s
            for (o, so) in scored where o != e {
                let common = entries[o].ids.reduce(0) { $0 + (mine.contains($1) ? 1 : 0) }
                if common * 5 >= max(mine.count, 1) {
                    total += so
                    if so > bestScore { bestScore = so; best = o }
                }
            }
            groups.append((best, byEntry[best] ?? bestScore, total))
        }
        let bestTotal = groups.map { $0.total }.max() ?? 0
        var out: [(entry: Int, score: Float)] = []
        var taken = Set<Int>()
        for g in groups.sorted(by: { $0.total > $1.total }) where g.total >= 0.75 * bestTotal && !taken.contains(g.best) {
            taken.insert(g.best); out.append((g.best, g.score))
            if out.count == count { break }
        }
        return out
    }
}
