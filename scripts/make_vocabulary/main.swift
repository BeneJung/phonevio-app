//
//  main.swift (make_vocabulary)
//  PhoneVIO: makes the binary ORB vocabulary the app ships (vocabulary/ORBvoc.bin)
//
//  Reads upstream ORB-SLAM3's text vocabulary (Vocabulary/ORBvoc.txt, unpacked from
//  ORBvoc.txt.tar.gz) with the port's own text loader (ORBVocabulary.loadFromTextFile, the
//  translation of DBoW2's TemplatedVocabulary::loadFromTextFile) and writes it in the binary
//  layout ORBVocabulary.loadFromBinaryFile reads: "DBOWBIN1", five little-endian Int32 (k, L,
//  scoring, weighting, node count), then per node from 1 on: parent (Int32), is-word (UInt8),
//  32-byte descriptor, weight (Double). Loading the binary file gives the same vocabulary as
//  loading the text (0.1-0.2 s instead of about a minute on the phone).
//  After writing, the file is loaded back and compared with the text load, node for node.
//
//  Usage: make_vocabulary <ORBvoc.txt> <ORBvoc.bin>
//

import Foundation

let args = CommandLine.arguments
guard args.count == 3 else {
    FileHandle.standardError.write("usage: make_vocabulary <ORBvoc.txt> <ORBvoc.bin>\n".data(using: .utf8)!)
    exit(2)
}

let text = ORBVocabulary()
guard text.loadFromTextFile(args[1]) else {
    FileHandle.standardError.write("cannot read the text vocabulary \(args[1])\n".data(using: .utf8)!)
    exit(1)
}

var out = Data()
func put32(_ v: Int32) { withUnsafeBytes(of: v.littleEndian) { out.append(contentsOf: $0) } }
out.append(contentsOf: Array("DBOWBIN1".utf8))
let n = text.nodeParent.count
for v in [text.m_k, text.m_L, text.m_scoring, text.m_weighting, n] { put32(Int32(v)) }
for nid in 1..<n {
    put32(text.nodeParent[nid])
    let w = Int(text.nodeWordId[nid])
    let isWord: UInt8 = (w < text.m_words.count && Int(text.m_words[w]) == nid) ? 1 : 0
    out.append(isWord)
    out.append(contentsOf: text.nodeDescriptors[(nid * 32)..<(nid * 32 + 32)])
    withUnsafeBytes(of: text.nodeWeight[nid].bitPattern.littleEndian) { out.append(contentsOf: $0) }
}
do {
    try out.write(to: URL(fileURLWithPath: args[2]))
} catch {
    FileHandle.standardError.write("cannot write \(args[2]): \(error)\n".data(using: .utf8)!)
    exit(1)
}

let binary = ORBVocabulary()
guard binary.loadFromBinaryFile(args[2]),
      binary.m_k == text.m_k, binary.m_L == text.m_L,
      binary.m_scoring == text.m_scoring, binary.m_weighting == text.m_weighting,
      binary.nodeParent == text.nodeParent, binary.nodeWordId == text.nodeWordId,
      binary.nodeWeight.map(\.bitPattern) == text.nodeWeight.map(\.bitPattern),
      binary.nodeDescriptors == text.nodeDescriptors, binary.m_words == text.m_words else {
    FileHandle.standardError.write("the written file does not load back as the same vocabulary\n".data(using: .utf8)!)
    exit(1)
}
print("wrote \(args[2]): \(n) nodes, \(text.m_words.count) words; loads back identical")
