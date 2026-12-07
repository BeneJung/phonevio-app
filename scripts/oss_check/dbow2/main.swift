//
//  main.swift  (scripts/oss_check/dbow2)
//  phonevio: verification of OrbSlamSwift unit "dbow2" (DBoW2.swift, ORBVocabulary.swift,
//  DUtilsRandom.swift) against the ORIGINAL C++ of the C++ ORB-SLAM3 build, through the oracle
//  program oracle.cpp of this folder (which this program runs).
//
//  What is compared (everything bit for bit; exit code 0 only if all is identical):
//   1. DUtils::Random (linux_rand): SeedRandOnce(0) then 10000 RandomInt(0, n) for 18 different n,
//      then SeedRandOnce no-op, SeedRand(42 / -5 / 0), negative ranges, d = 0 (sequence A, fresh
//      process state); and RandomInt before any seed, SeedRand after self-seeding (sequence B).
//   2. ORBVocabulary::loadFromBinaryFile(ORBvoc.bin): k, L, scoring, weighting, size(), and every
//      node (parent, word id, is-word, weight bits, descriptor, children in order) plus the word ->
//      node list, as one canonical byte stream (FNV-1a hash printed). Load times of both.
//      The same for loadFromTextFile(ORBvoc.txt) unless --no-txt.
//   3. Real ORB features: the frames of --frames plus --per-rec frames of every recording in --runs.
//      Both sides decode nothing themselves: this program decodes the PNG (8-bit grey as stored),
//      the C++ ORBextractor (1500, 1.2, 8, 20, 7; lapping {0,1000} as the monocular Frame) and the
//      Swift ORBExtractor extract from the same bytes; descriptors must be identical. Then
//      transform(levelsup 4) as Frame::ComputeBoW: BowVector (word ids, weight bits),
//      FeatureVector (node ids, feature lists in order), and the single-feature transform (word id,
//      weight, nid) of every descriptor. Then voc.score (L1) of all ordered frame pairs.
//   4. Synthetic descriptors (deterministic splitmix64): random rows, vocabulary node descriptors
//      with 0-3 flipped bits (distance ties), zero / 0xFF rows (the zero row reaches the extra node
//      of ORBvoc.bin), repeated rows, an empty set; levelsup 0...7. FeatureVector entries of
//      features whose nid the C++ leaves uninitialised (leaf above the nid level; never the case
//      for levelsup 4 with ORBvoc) are reported and excluded, as their C++ value is undefined.
//   5. BowVector::addWeight / addIfNotExist / normalize(L1), FeatureVector::addFeature on a random
//      operation script, with L1 scores between consecutive results.
//
//  Build:  scripts/oss_check/dbow2/build.sh <OrbSlamSwift folder> <outdir>
//  Run:    <outdir>/dbow2_check [--frames frames.txt] [--per-rec K] [--runs code/runs]
//            [--voc ORBvoc.bin] [--txt ORBvoc.txt | --no-txt] [--work dir] [--oracle path]
//
//  This program uses a translation of ORB-SLAM3 and is therefore under the GNU General Public
//  License, version 3 or later. ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira,
//  Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//  Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of
//  Zaragoza. DBoW2: BSD licence, Copyright (c) 2015 Dorian Galvez-Lopez.
//
import Foundation
import ImageIO
import CoreGraphics

// OSS_OPTIONS: OrbSlamOptions for the port by name (threads, registerTimes), comma-separated as in
// scripts/oss_run (default: every option off).
let ossEnvOptions: OrbSlamOptions = {
    var o = OrbSlamOptions()
    let unknown = o.apply(ProcessInfo.processInfo.environment["OSS_OPTIONS"] ?? "")
    if !unknown.isEmpty {
        FileHandle.standardError.write("OSS_OPTIONS: unknown option(s) \(unknown.joined(separator: ", "))\n".data(using: .utf8)!)
        exit(2)
    }
    return o
}()
OrbSlamOptions.current = ossEnvOptions

setvbuf(stdout, nil, _IOLBF, 0)  // line-buffered, so the log survives a crash

// MARK: arguments

let home = FileManager.default.homeDirectoryForCurrentUser.path
let checkDir = URL(fileURLWithPath: #filePath).deletingLastPathComponent()
var oraclePath = URL(fileURLWithPath: CommandLine.arguments[0]).deletingLastPathComponent().appendingPathComponent("dbow2_oracle").path
var vocPath = URL(fileURLWithPath: #filePath).deletingLastPathComponent().appendingPathComponent("../../../vocabulary/ORBvoc.bin").standardized.path
var txtPath: String? = (ProcessInfo.processInfo.environment["ORBSLAM3_UPSTREAM_WORK"] ?? home + "/.orbslam3-upstream") + "/upstream/ORB_SLAM3/Vocabulary/ORBvoc.txt"
var framesFile: String? = nil
var runsDir = checkDir.appendingPathComponent("../../../../../code/runs").standardized.path
var perRec = 4
var workDir = NSTemporaryDirectory() + "dbow2_check_\(getpid())"
do {
    var a = Array(CommandLine.arguments.dropFirst())
    func next() -> String { if a.isEmpty { print("missing value"); exit(2) }; return a.removeFirst() }
    while !a.isEmpty {
        switch a.removeFirst() {
        case "--oracle": oraclePath = next()
        case "--voc": vocPath = next()
        case "--txt": txtPath = next()
        case "--no-txt": txtPath = nil
        case "--frames": framesFile = next()
        case "--runs": runsDir = next()
        case "--per-rec": perRec = Int(next())!
        case "--work": workDir = next()
        default:
            print("usage: dbow2_check [--frames frames.txt] [--per-rec K] [--runs dir] [--voc ORBvoc.bin] [--txt ORBvoc.txt | --no-txt] [--work dir] [--oracle path]")
            exit(1)
        }
    }
}
try? FileManager.default.createDirectory(atPath: workDir, withIntermediateDirectories: true)

var failures = 0
func fail(_ msg: String) { failures += 1; print("  FAIL: \(msg)") }

func runOracle(_ args: [String]) -> String {
    let p = Process()
    p.executableURL = URL(fileURLWithPath: oraclePath)
    p.arguments = args
    let pipe = Pipe()
    p.standardOutput = pipe
    do { try p.run() } catch { print("cannot run oracle \(oraclePath): \(error)"); exit(3) }
    let out = pipe.fileHandleForReading.readDataToEndOfFile()
    p.waitUntilExit()
    if p.terminationStatus != 0 { print("oracle \(args.first ?? "") failed (\(p.terminationStatus))"); exit(3) }
    return String(decoding: out, as: UTF8.self)
}
func oracleValue(_ out: String, _ key: String) -> String {
    for l in out.split(separator: "\n") where l.hasPrefix(key + " ") { return String(l.dropFirst(key.count + 1)) }
    return "?"
}
func nowMs() -> Double { Double(DispatchTime.now().uptimeNanoseconds) / 1e6 }

/// Little-endian binary writer / reader.
struct Writer {
    var d = Data()
    mutating func i32(_ v: Int) { var x = Int32(truncatingIfNeeded: v).littleEndian; withUnsafeBytes(of: &x) { d.append(contentsOf: $0) } }
    mutating func u32(_ v: Int) { var x = UInt32(truncatingIfNeeded: v).littleEndian; withUnsafeBytes(of: &x) { d.append(contentsOf: $0) } }
    mutating func f64(_ v: Double) { var x = v.bitPattern.littleEndian; withUnsafeBytes(of: &x) { d.append(contentsOf: $0) } }
    mutating func u8(_ v: UInt8) { d.append(v) }
    mutating func bytes<C: Collection>(_ b: C) where C.Element == UInt8 { d.append(contentsOf: b) }
}
struct Reader {
    let d: [UInt8]
    var off = 0
    init(_ path: String) {
        guard let data = FileManager.default.contents(atPath: path) else { print("missing oracle output \(path)"); exit(3) }
        d = [UInt8](data)
    }
    var atEnd: Bool { off >= d.count }
    mutating func i32() -> Int { defer { off += 4 }; return Int(Int32(bitPattern: UInt32(d[off]) | UInt32(d[off + 1]) << 8 | UInt32(d[off + 2]) << 16 | UInt32(d[off + 3]) << 24)) }
    mutating func u32() -> Int { defer { off += 4 }; return Int(UInt32(d[off]) | UInt32(d[off + 1]) << 8 | UInt32(d[off + 2]) << 16 | UInt32(d[off + 3]) << 24) }
    mutating func u64() -> UInt64 { var v: UInt64 = 0; for i in 0..<8 { v |= UInt64(d[off + i]) << (8 * UInt64(i)) }; off += 8; return v }
    mutating func f64() -> Double { Double(bitPattern: u64()) }
    mutating func bytes(_ n: Int) -> [UInt8] { defer { off += n }; return Array(d[off..<(off + n)]) }
}
func fnv1a(_ b: Data) -> UInt64 {
    var h: UInt64 = 0xcbf29ce484222325
    b.withUnsafeBytes { p in for x in p { h = (h ^ UInt64(x)) &* 0x100000001b3 } }
    return h
}

// MARK: 1. DUtils::Random

/// Same sequences as oracle.cpp randSequenceA / randSequenceB.
let kNList = [0, 1, 2, 3, 5, 7, 8, 10, 99, 100, 127, 500, 1000, 1499, 4095, 65535, 1000000, 2147483646]
func randSequenceA() -> [Int] {
    var o: [Int] = []
    DUtils.Random.SeedRandOnce(0)
    for i in 0..<10000 { o.append(DUtils.Random.RandomInt(0, kNList[i % kNList.count])) }
    DUtils.Random.SeedRandOnce(7)
    for _ in 0..<1000 { o.append(DUtils.Random.RandomInt(-1000, 1000)) }
    DUtils.Random.SeedRand(42)
    for _ in 0..<1000 { o.append(DUtils.Random.RandomInt(0, 999)) }
    DUtils.Random.SeedRand(-5)
    for _ in 0..<1000 { o.append(DUtils.Random.RandomInt(3, 17)) }
    DUtils.Random.SeedRand(0)
    for _ in 0..<100 { o.append(DUtils.Random.RandomInt(0, -1)) }
    for _ in 0..<100 { o.append(DUtils.Random.RandomInt(5, 5)) }
    for i in 0..<1000 { o.append(DUtils.Random.RandomInt(0, (i % 300 + 8) - 1)) }
    return o
}
func randSequenceB() -> [Int] {
    var o: [Int] = []
    for _ in 0..<1000 { o.append(DUtils.Random.RandomInt(0, 1499)) }
    DUtils.Random.SeedRand(12345)
    for _ in 0..<1000 { o.append(DUtils.Random.RandomInt(0, 7)) }
    DUtils.Random.SeedRandOnce(0)
    for _ in 0..<1000 { o.append(DUtils.Random.RandomInt(0, 99)) }
    return o
}
/// The state of a fresh process (the C++ sequence B runs in its own process).
func resetRandomState() {
    DUtils.Random.m_already_seeded = false
    DUtils.Random.seeded = false
    DUtils.Random.r = [UInt32](repeating: 0, count: 34)
    DUtils.Random.position = 0
}
func compareRandom(_ name: String, _ sw: [Int]) {
    let path = workDir + "/cpp_rand_\(name).bin"
    _ = runOracle(["rand", name, path])
    var r = Reader(path)
    var cpp: [Int] = []
    while !r.atEnd { cpp.append(r.i32()) }
    var same = 0, first = -1
    for i in 0..<min(cpp.count, sw.count) { if cpp[i] == sw[i] { same += 1 } else if first < 0 { first = i } }
    print("  sequence \(name): \(sw.count) values, identical \(same)\(first >= 0 ? ", first difference at \(first): cpp \(cpp[first]) swift \(sw[first])" : "")")
    if cpp.count != sw.count || same != cpp.count { fail("random sequence \(name) differs (cpp \(cpp.count) values)") }
}

print("== DUtils::Random (linux_rand)")
// Must be the first use of DUtils.Random in this process (fresh state, as the oracle process).
let seqA = randSequenceA()
compareRandom("A", seqA)
resetRandomState()
let seqB = randSequenceB()
compareRandom("B", seqB)

// MARK: 2. vocabulary

/// The canonical dump of oracle.cpp VocAccess::dump.
func canonicalDump(_ v: ORBVocabulary) -> Data {
    var w = Writer()
    let n = v.nodeParent.count
    w.d.reserveCapacity(n * 60 + v.m_words.count * 4)
    w.i32(v.m_k); w.i32(v.m_L); w.i32(v.m_scoring); w.i32(v.m_weighting)
    w.i32(n); w.i32(v.m_words.count)
    for nid in 0..<n {
        w.i32(Int(v.nodeParent[nid]))
        let wid = Int(v.nodeWordId[nid])
        w.u32(wid)
        w.u8(wid < v.m_words.count && Int(v.m_words[wid]) == nid ? 1 : 0)
        w.f64(v.nodeWeight[nid])
        w.bytes(v.nodeDescriptors[(nid * 32)..<(nid * 32 + 32)])
        let cs = Int(v.nodeChildStart[nid]), ce = Int(v.nodeChildStart[nid + 1])
        w.i32(ce - cs)
        for c in cs..<ce { w.i32(Int(v.nodeChildList[c])) }
    }
    for x in v.m_words { w.i32(Int(x)) }
    return w.d
}
/// Locates the first difference of two canonical dumps (node index), for the report.
func firstDumpDifference(_ a: Data, _ b: Data) -> String {
    let n = min(a.count, b.count)
    var i = 0
    a.withUnsafeBytes { pa in b.withUnsafeBytes { pb in while i < n && pa[i] == pb[i] { i += 1 } } }
    if i == n { return "one is a prefix of the other (sizes cpp \(a.count), swift \(b.count))" }
    // walk the cpp dump to find the node containing byte i
    let r = [UInt8](a)
    var off = 24, nid = 0
    let nodes = Int(Int32(bitPattern: UInt32(r[16]) | UInt32(r[17]) << 8 | UInt32(r[18]) << 16 | UInt32(r[19]) << 24))
    if i < 24 { return "header byte \(i)" }
    while nid < nodes {
        let nc = Int(Int32(bitPattern: UInt32(r[off + 49]) | UInt32(r[off + 50]) << 8 | UInt32(r[off + 51]) << 16 | UInt32(r[off + 52]) << 24))
        let size = 53 + 4 * nc
        if i < off + size { return "node \(nid), byte \(i - off) of its record" }
        off += size; nid += 1
    }
    return "word list, entry \((i - off) / 4)"
}

/// Prints statistics; returns the leaves above level L (their descriptors go into the synthetic sets).
func vocStats(_ v: ORBVocabulary) -> [Int] {
    // depth of every leaf; leaves above level L - 4 leave nid unset in the C++ transform (levelsup 4)
    let n = v.nodeParent.count
    var depth = [Int](repeating: 0, count: n)
    var minLeaf = Int.max, maxLeaf = 0, leavesNotWords = 0, wordsNotLeaves = 0, zeroWeightWords = 0
    var leafDepthCount = [Int](repeating: 0, count: v.m_L + 2)
    var shallow: [Int] = []
    for nid in 1..<n { depth[nid] = depth[Int(v.nodeParent[nid])] + 1 }  // parents precede children
    for nid in 1..<n {
        let leaf = v.nodeChildStart[nid] == v.nodeChildStart[nid + 1]
        let wid = Int(v.nodeWordId[nid])
        let isWord = wid < v.m_words.count && Int(v.m_words[wid]) == nid
        if leaf {
            minLeaf = min(minLeaf, depth[nid]); maxLeaf = max(maxLeaf, depth[nid])
            leafDepthCount[min(depth[nid], v.m_L + 1)] += 1
            if depth[nid] < v.m_L { shallow.append(nid) }
            if !isWord { leavesNotWords += 1 }
        } else if isWord { wordsNotLeaves += 1 }
        if isWord && v.nodeWeight[nid] == 0 { zeroWeightWords += 1 }
    }
    print("  leaves at depth 1...\(v.m_L): \(leafDepthCount[1...v.m_L].map(String.init).joined(separator: " ")); leaves that are not words \(leavesNotWords); words that are not leaves \(wordsNotLeaves); words with weight 0 \(zeroWeightWords)")
    print("  shallowest leaf at depth \(minLeaf): levelsup 4 (nid level \(v.m_L - 4)) \(minLeaf >= v.m_L - 4 ? "always sets nid" : "can leave nid UNSET in the C++")")
    return shallow
}

func compareVocabulary(_ kind: String, _ path: String) -> ORBVocabulary? {
    let v = ORBVocabulary()
    let t0 = nowMs()
    let ok = kind == "bin" ? v.loadFromBinaryFile(path) : v.loadFromTextFile(path)
    let msSwift = nowMs() - t0
    if !ok { fail("Swift \(kind) load failed"); return nil }
    let dumpPath = workDir + "/cpp_voc_\(kind).bin"
    let out = runOracle(["voc", kind, path, dumpPath])
    guard let cppDump = FileManager.default.contents(atPath: dumpPath) else { fail("no oracle dump"); return v }
    let swDump = canonicalDump(v)
    let hc = fnv1a(cppDump), hs = fnv1a(swDump)
    print("  k \(v.m_k)  L \(v.m_L)  scoring \(v.m_scoring)  weighting \(v.m_weighting)  nodes \(v.nodeParent.count)  size() swift \(v.size()) cpp \(oracleValue(out, "size"))")
    print(String(format: "  load time: C++ %@ ms, Swift %.1f ms", oracleValue(out, "load_ms"), msSwift))
    print(String(format: "  canonical node dump: cpp %d bytes hash %016llx, swift %d bytes hash %016llx", cppDump.count, hc, swDump.count, hs))
    if cppDump != swDump { fail("\(kind) vocabulary differs: \(firstDumpDifference(cppDump, swDump))") }
    else { print("  vocabulary identical") }
    return v
}

print("== ORBVocabulary::loadFromBinaryFile \(vocPath)")
guard let voc = compareVocabulary("bin", vocPath) else { print("RESULT: FAILED"); exit(1) }
let shallowLeaves = vocStats(voc)
if let t = txtPath, FileManager.default.fileExists(atPath: t) {
    print("== ORBVocabulary::loadFromTextFile \(t)")
    if let tv = compareVocabulary("txt", t) {
        let same = canonicalDump(tv) == canonicalDump(voc)
        print("  Swift text vocabulary \(same ? "==" : "!=") Swift binary vocabulary")
    }
}

// MARK: 3. frames

/// The image as stored, 8-bit grey (no colour conversion); as scripts/orb_check.
func grayImage(_ url: URL) -> (data: [UInt8], width: Int, height: Int)? {
    guard let src = CGImageSourceCreateWithURL(url as CFURL, nil),
          let img = CGImageSourceCreateImageAtIndex(src, 0, nil) else { return nil }
    let w = img.width, h = img.height
    var buf = [UInt8](repeating: 0, count: w * h)
    let ok = buf.withUnsafeMutableBytes { p -> Bool in
        guard let ctx = CGContext(data: p.baseAddress, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w,
                                  space: CGColorSpace(name: CGColorSpace.genericGrayGamma2_2)!, bitmapInfo: CGImageAlphaInfo.none.rawValue) else { return false }
        ctx.interpolationQuality = .none
        ctx.draw(img, in: CGRect(x: 0, y: 0, width: w, height: h))
        return true
    }
    return ok ? (buf, w, h) : nil
}

// frames.txt lines that are not absolute are relative to the folder that holds app/ and code/
func framePath(_ p: String) -> String { p.hasPrefix("/") ? p : URL(fileURLWithPath: #filePath).deletingLastPathComponent().appendingPathComponent("../../../../..").standardized.path + "/" + p }
var framePaths: [String] = []
if let f = framesFile, let text = try? String(contentsOfFile: f, encoding: .utf8) {
    framePaths += text.split(separator: "\n").map { String($0).trimmingCharacters(in: .whitespaces) }.filter { !$0.isEmpty }.map(framePath)
}
let recs = ["advio-15", "iphone-lego1", "iphone-lego2", "iphone-lego3", "iphone-pots1", "iphone-pots2", "9559250e9a", "76f5cdbb01"]
if perRec > 0 {
    for rec in recs {
        let dir = runsDir + "/\(rec)/euroc/mav0/cam0/data"
        guard let names = try? FileManager.default.contentsOfDirectory(atPath: dir) else { print("  (no recording \(rec))"); continue }
        let pngs = names.filter { $0.hasSuffix(".png") }.sorted()
        if pngs.isEmpty { continue }
        for k in 0..<perRec { framePaths.append(dir + "/" + pngs[(2 * k + 1) * pngs.count / (2 * perRec)]) }
    }
}

let extractor = ORBExtractor(nFeatures: 1500, scaleFactor: 1.2, nLevels: 8, iniThFAST: 20, minThFAST: 7)
var swDescs: [[UInt8]] = []
for (i, p) in framePaths.enumerated() {
    guard let g = grayImage(URL(fileURLWithPath: p)) else { print("cannot read \(p)"); exit(3) }
    var w = Writer(); w.i32(g.width); w.i32(g.height); w.bytes(g.data)
    try! w.d.write(to: URL(fileURLWithPath: workDir + "/img_\(i).raw"))
    let r = g.data.withUnsafeBufferPointer { extractor.extract(gray: $0.baseAddress!, width: g.width, height: g.height, stride: g.width, lappingArea: (0, 1000)) }
    swDescs.append(r.descriptors)
}

// MARK: 4. synthetic descriptor sets and 5. operation script

struct SplitMix { var s: UInt64; mutating func next() -> UInt64 { s &+= 0x9E3779B97F4A7C15; var z = s; z = (z ^ (z >> 30)) &* 0xBF58476D1CE4E5B9; z = (z ^ (z >> 27)) &* 0x94D049BB133111EB; return z ^ (z >> 31) } }
var rng = SplitMix(s: 20261203)
var synSets: [(levelsup: Int, desc: [UInt8])] = []
let realPool: [UInt8] = swDescs.reduce([], +)
for j in 0..<32 {
    let levelsup = j % 8
    var d: [UInt8] = []
    let kind = j / 8
    let n = j == 31 ? 0 : 600
    for i in 0..<n {
        var row = [UInt8](repeating: 0, count: 32)
        switch (kind + i) % 4 {
        case 0:  // random
            for b in 0..<32 { row[b] = UInt8(truncatingIfNeeded: rng.next()) }
        case 1:  // a vocabulary node descriptor with 0...3 flipped bits
            // every third one a leaf above level L (reaches it at levelsup 0 / 1: nid unset in the C++)
            let nid = i % 3 == 0 && !shallowLeaves.isEmpty ? shallowLeaves[Int(rng.next() % UInt64(shallowLeaves.count))]
                : 1 + Int(rng.next() % UInt64(voc.nodeParent.count - 1))
            row = Array(voc.nodeDescriptors[(nid * 32)..<(nid * 32 + 32)])
            for _ in 0..<Int(rng.next() % 4) { let bit = Int(rng.next() % 256); row[bit / 8] ^= UInt8(1 << (bit % 8)) }
        case 2:  // special rows: zeros, 0xFF, a repeated row
            let s = rng.next() % 3
            if s == 1 { row = [UInt8](repeating: 0xFF, count: 32) }
            else if s == 2 { for b in 0..<32 { row[b] = UInt8(truncatingIfNeeded: b &* 37 &+ 11) } }
        default:  // a real descriptor with 0...8 flipped bits
            if realPool.count >= 32 {
                let k = Int(rng.next() % UInt64(realPool.count / 32))
                row = Array(realPool[(k * 32)..<(k * 32 + 32)])
                for _ in 0..<Int(rng.next() % 9) { let bit = Int(rng.next() % 256); row[bit / 8] ^= UInt8(1 << (bit % 8)) }
            }
        }
        d += row
    }
    synSets.append((levelsup, d))
    var w = Writer(); w.i32(levelsup); w.i32(n); w.bytes(d)
    try! w.d.write(to: URL(fileURLWithPath: workDir + "/syn_\(j).bin"))
}
// operation script: (type, id, value, feature) x nOps
var ops: [(Int, Int, Double, Int)] = []
for block in 0..<40 {
    let idRange = UInt64([5, 50, 2000, 100000][block % 4])
    for _ in 0..<(block % 5 == 4 ? 0 : 200) {
        let t = Int(rng.next() % 10)
        let id = Int(rng.next() % idRange)
        let val = (Double(rng.next() >> 11) / Double(1 << 53) - 0.25) * 3.0
        if t < 4 { ops.append((0, id, val, 0)) }
        else if t < 6 { ops.append((1, id, val, 0)) }
        else if t < 9 { ops.append((3, id, 0, Int(rng.next() % 3000))) }
        else if block % 3 == 0 { ops.append((2, 0, 0, 0)) }
    }
    if block % 2 == 0 { ops.append((2, 0, 0, 0)) }
    ops.append((4, 0, 0, 0))
}
do {
    var w = Writer(); w.i32(ops.count)
    for o in ops { w.i32(o.0); w.u32(o.1); w.f64(o.2); w.u32(o.3) }
    try! w.d.write(to: URL(fileURLWithPath: workDir + "/ops.bin"))
}

// MARK: run the oracle

let bowOut = runOracle(["bow", vocPath, workDir, String(framePaths.count), String(synSets.count)])

/// Compares one transform: oracle dump (BowVector, FeatureVector, per-feature results) against Swift.
func compareTransform(_ name: String, _ desc: [UInt8], _ levelsup: Int, _ cppPath: String) -> (bow: DBoW2.BowVector, ok: Bool, unset: Int) {
    let n = desc.count / 32
    var v = DBoW2.BowVector(), fv = DBoW2.FeatureVector()
    voc.transform(desc, n, &v, &fv, levelsup)
    var r = Reader(cppPath)
    var ok = true
    var notes: [String] = []
    func note(_ s: String) { ok = false; if notes.count < 4 { notes.append(s) } }
    // BowVector
    let nw = r.i32()
    if nw != v.count { note("BowVector size cpp \(nw) swift \(v.count)") }
    for i in 0..<nw {
        let id = r.u32(), w = r.u64()
        if i < v.count && (v.keys[i] != id || v.values[i].bitPattern != w) {
            note("BowVector[\(i)] cpp (\(id), \(Double(bitPattern: w))) swift (\(v.keys[i]), \(v.values[i]))")
        }
    }
    // FeatureVector (read, compared after the per-feature results tell which nids are defined)
    var cppFV: [(Int, [Int])] = []
    let nn = r.i32()
    for _ in 0..<nn { let nid = r.u32(); let c = r.i32(); cppFV.append((nid, (0..<c).map { _ in r.u32() })) }
    // per-feature transform
    let nf = r.i32()
    if nf != n { note("feature count cpp \(nf) swift \(n)") }
    var unsetFeatures = Set<Int>()   // membership only, never iterated
    desc.withUnsafeBufferPointer { buf in
        for i in 0..<min(nf, n) {
            let cid = r.u32(), cw = r.u64(), cnid = r.u32()
            var id = 0, w = 0.0, nid = 0xFFFF_FFFF
            voc.transform(buf.baseAddress! + i * 32, &id, &w, &nid, levelsup)
            if id != cid || w.bitPattern != cw || nid != cnid {
                note("feature \(i): cpp (word \(cid), w \(Double(bitPattern: cw)), nid \(cnid)) swift (word \(id), w \(w), nid \(nid))")
            }
            if cnid == 0xFFFF_FFFF && Double(bitPattern: cw) > 0 { unsetFeatures.insert(i) }
        }
    }
    // FeatureVector without the features whose C++ nid is undefined
    var swFV: [(Int, [Int])] = []
    for k in 0..<fv.count {
        let l = fv.values[k].filter { !unsetFeatures.contains($0) }
        if !l.isEmpty { swFV.append((fv.keys[k], l)) }
    }
    if !unsetFeatures.isEmpty {
        cppFV = cppFV.map { ($0.0, $0.1.filter { !unsetFeatures.contains($0) }) }.filter { !$0.1.isEmpty }
    }
    if cppFV.count != swFV.count { note("FeatureVector size cpp \(cppFV.count) swift \(swFV.count)") }
    for k in 0..<min(cppFV.count, swFV.count) where cppFV[k].0 != swFV[k].0 || cppFV[k].1 != swFV[k].1 {
        note("FeatureVector entry \(k): cpp node \(cppFV[k].0) \(cppFV[k].1.prefix(6)) swift node \(swFV[k].0) \(swFV[k].1.prefix(6))")
        break
    }
    if !ok { fail("\(name): transform differs"); notes.forEach { print("    \($0)") } }
    return (v, ok, unsetFeatures.count)
}

func compareScores(_ name: String, _ bows: [DBoW2.BowVector], _ cppPath: String) {
    var r = Reader(cppPath)
    var same = 0, total = 0, maxDiff = 0.0
    var minS = Double.infinity, maxS = -Double.infinity
    for a in 0..<bows.count {
        for b in 0..<bows.count {
            let c = r.f64(), s = voc.score(bows[a], bows[b])
            total += 1
            if c.bitPattern == s.bitPattern { same += 1 } else { maxDiff = max(maxDiff, abs(c - s)) }
            if a != b { minS = min(minS, s); maxS = max(maxS, s) }
        }
    }
    print("  \(name): \(total) ordered pairs, bit-identical \(same)" + (same != total ? String(format: ", max |diff| %.3g", maxDiff) : "")
          + (bows.count > 1 ? String(format: "; scores (a != b) in [%.6f, %.6f]", minS, maxS) : ""))
    if same != total { fail("\(name) differ") }
}

print("== real frames: \(framePaths.count) images, ORB 1500 / 1.2 / 8 / 20 / 7")
var bows: [DBoW2.BowVector] = []
var nFeatTotal = 0, nWordsTotal = 0, framesOk = 0, descOk = 0
var swBowMs = 0.0
for i in 0..<framePaths.count {
    var r = Reader(workDir + "/cpp_desc_\(i).bin")
    let n = r.i32()
    let cppDesc = r.bytes(n * 32)
    if cppDesc == swDescs[i] { descOk += 1 } else {
        fail("frame \(i): Swift ORBExtractor descriptors differ from the C++ (\(swDescs[i].count / 32) vs \(n)); BoW is compared on the C++ descriptors")
    }
    // timing of the Swift transform as Frame::ComputeBoW
    var tv = DBoW2.BowVector(), tf = DBoW2.FeatureVector()
    let t0 = nowMs(); voc.transform(cppDesc, n, &tv, &tf, 4); swBowMs += nowMs() - t0
    let res = compareTransform("frame \(i) (\(URL(fileURLWithPath: framePaths[i]).lastPathComponent))", cppDesc, 4, workDir + "/cpp_bow_\(i).bin")
    if res.unset > 0 { fail("frame \(i): \(res.unset) features with nid unset in the C++ at levelsup 4") }
    if res.ok { framesOk += 1 }
    bows.append(res.bow)
    nFeatTotal += n; nWordsTotal += res.bow.count
}
print("  descriptors identical (Swift ORBExtractor == C++ ORBextractor): \(descOk) / \(framePaths.count)")
print("  BowVector + FeatureVector + per-feature transform identical: \(framesOk) / \(framePaths.count) (\(nFeatTotal) features, \(nWordsTotal) words)")
print(String(format: "  transform time per image: C++ %@ ms, Swift %.3f ms", oracleValue(bowOut, "bow_ms_per_image"), framePaths.isEmpty ? 0 : swBowMs / Double(framePaths.count)))
compareScores("L1 scores of frame pairs", bows, workDir + "/cpp_scores.bin")

print("== synthetic descriptor sets: \(synSets.count) (levelsup 0...7)")
var synBows: [DBoW2.BowVector] = []
var synOk = 0
for (j, s) in synSets.enumerated() {
    let res = compareTransform("synthetic set \(j) (levelsup \(s.levelsup))", s.desc, s.levelsup, workDir + "/cpp_synbow_\(j).bin")
    if res.ok { synOk += 1 }
    if res.unset > 0 { print("  set \(j) (levelsup \(s.levelsup)): \(res.unset) features reach a leaf above the nid level; their C++ nid is undefined and they are excluded from the FeatureVector comparison") }
    synBows.append(res.bow)
}
print("  identical: \(synOk) / \(synSets.count)")
compareScores("L1 scores of synthetic pairs", synBows, workDir + "/cpp_synscores.bin")

print("== BowVector / FeatureVector operation script: \(ops.count) operations")
do {
    var r = Reader(workDir + "/cpp_ops.bin")
    var v = DBoW2.BowVector(), prev = DBoW2.BowVector(), fv = DBoW2.FeatureVector()
    var dumps = 0, dumpsOk = 0
    for o in ops {
        switch o.0 {
        case 0: v.addWeight(o.1, o.2)
        case 1: v.addIfNotExist(o.1, o.2)
        case 2: v.normalizeL1()
        case 3: fv.addFeature(o.1, o.3)
        default:
            dumps += 1
            var ok = true
            let nw = r.i32()
            if nw != v.count { ok = false }
            for i in 0..<nw { let id = r.u32(), w = r.u64(); if i < v.count && (v.keys[i] != id || v.values[i].bitPattern != w) { ok = false } }
            let nn = r.i32()
            if nn != fv.count { ok = false }
            for k in 0..<nn {
                let nid = r.u32(), c = r.i32()
                let l = (0..<c).map { _ in r.u32() }
                if k < fv.count && (fv.keys[k] != nid || fv.values[k] != l) { ok = false }
            }
            let cs = r.f64(), ss = voc.score(v, prev)
            if cs.bitPattern != ss.bitPattern { ok = false }
            if ok { dumpsOk += 1 } else { fail("operation script: result \(dumps) differs") }
            prev = v; v.clear(); fv.clear()
        }
    }
    print("  results identical: \(dumpsOk) / \(dumps)")
}

print(failures == 0 ? "RESULT: ALL IDENTICAL" : "RESULT: \(failures) FAILURES")
exit(failures == 0 ? 0 : 1)
