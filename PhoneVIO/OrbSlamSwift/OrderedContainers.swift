//
//  OrderedContainers.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Replacements for the ordered standard containers ORB-SLAM3 (commit 4452a3c) iterates:
//  std::set<KeyFrame*>, std::set<MapPoint*>, std::set<Map*>, std::map<KeyFrame*, T>, std::map<MapPoint*, T>
//  (RefSet / RefMap) and std::set<K>, std::map<K, T> with ordinary keys (SortedSet / SortedMap).
//  Changes: Swift's Set and Dictionary iterate in a different order in every process, so they are
//  never used where the C++ iterates. The C++ orders pointer keys by address, which differs between
//  runs too; here they are ordered by the object's mnId (a documented deviation, PORTING.md).
//  The containers are sorted arrays with binary search (keys of KeyFrames / MapPoints mostly arrive
//  in increasing id order, so inserts are cheap). Operation results and iteration order are checked
//  against std::set / std::map by scripts/oss_check/math.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation

/// An object with a unique, never changing key that orders it in RefSet / RefMap: KeyFrame and
/// MapPoint use their mnId; Map uses its creation id, because Map::ChangeId (LoopClosing::MergeLocal)
/// changes a map's mnId while the map is in Atlas::mspMaps.
protocol IdKeyed: AnyObject {
    var refKey: Int { get }
}

/// Index of the first element whose key is not less than `key` (std::lower_bound).
@inline(__always)
private func lowerBound<K: Comparable>(_ keys: [K], _ key: K) -> Int {
    var lo = 0, hi = keys.count
    while lo < hi {
        let mid = (lo + hi) >> 1
        if keys[mid] < key { lo = mid + 1 } else { hi = mid }
    }
    return lo
}

// MARK: - SortedSet (std::set<K>)

struct SortedSet<Element: Comparable>: Sequence {
    private(set) var elements: [Element] = []

    init() {}
    init<S: Sequence>(_ s: S) where S.Element == Element {
        for e in s { insert(e) }
    }

    var count: Int { elements.count }
    var isEmpty: Bool { elements.isEmpty }
    /// *begin()
    var first: Element? { elements.first }
    /// *rbegin()
    var last: Element? { elements.last }

    func contains(_ e: Element) -> Bool {
        let i = lowerBound(elements, e)
        return i < elements.count && elements[i] == e
    }
    /// std::set::insert; true if it was not there yet.
    @discardableResult
    mutating func insert(_ e: Element) -> Bool {
        if let l = elements.last, l < e { elements.append(e); return true }
        let i = lowerBound(elements, e)
        if i < elements.count && elements[i] == e { return false }
        elements.insert(e, at: i)
        return true
    }
    /// std::set::erase(key); true if it was there.
    @discardableResult
    mutating func remove(_ e: Element) -> Bool {
        let i = lowerBound(elements, e)
        if i < elements.count && elements[i] == e { elements.remove(at: i); return true }
        return false
    }
    mutating func removeAll() { elements.removeAll() }

    func makeIterator() -> IndexingIterator<[Element]> { elements.makeIterator() }
}

// MARK: - SortedMap (std::map<K, V>)

struct SortedMap<Key: Comparable, Value>: Sequence {
    private(set) var keys: [Key] = []
    private(set) var values: [Value] = []

    init() {}

    var count: Int { keys.count }
    var isEmpty: Bool { keys.isEmpty }

    func index(of key: Key) -> Int? {
        let i = lowerBound(keys, key)
        return (i < keys.count && keys[i] == key) ? i : nil
    }
    /// std::map::lower_bound as an index (count = end()).
    func lowerBoundIndex(_ key: Key) -> Int { lowerBound(keys, key) }

    func contains(_ key: Key) -> Bool { index(of: key) != nil }

    /// map.find(key) / assignment; assigning nil erases.
    subscript(_ key: Key) -> Value? {
        get { index(of: key).map { values[$0] } }
        set {
            let i = lowerBound(keys, key)
            let present = i < keys.count && keys[i] == key
            if let v = newValue {
                if present { values[i] = v } else { keys.insert(key, at: i); values.insert(v, at: i) }
            } else if present {
                keys.remove(at: i); values.remove(at: i)
            }
        }
    }
    /// std::map::operator[] for updates (`m[k, default: 0] += 1` inserts the key, as `m[k]++`). Unlike
    /// operator[], a plain read through this subscript does NOT insert the key: where the C++ reads
    /// `m[k]` of a missing key and later iterates or counts the map, insert it explicitly.
    subscript(_ key: Key, default defaultValue: @autoclosure () -> Value) -> Value {
        get { self[key] ?? defaultValue() }
        set { self[key] = newValue }
    }
    @discardableResult
    mutating func removeValue(forKey key: Key) -> Value? {
        guard let i = index(of: key) else { return nil }
        keys.remove(at: i)
        return values.remove(at: i)
    }
    mutating func removeAll() { keys.removeAll(); values.removeAll() }

    /// Element i in key order.
    func element(at i: Int) -> (key: Key, value: Value) { (keys[i], values[i]) }

    func makeIterator() -> AnyIterator<(key: Key, value: Value)> {
        var i = 0
        let k = keys, v = values
        return AnyIterator {
            guard i < k.count else { return nil }
            defer { i += 1 }
            return (k[i], v[i])
        }
    }
}

// MARK: - RefSet (std::set<T*>, ordered by refKey = mnId)

struct RefSet<T: IdKeyed>: Sequence {
    private(set) var elements: [T] = []
    private var ids: [Int] = []

    init() {}
    init<S: Sequence>(_ s: S) where S.Element == T {
        for e in s { insert(e) }
    }

    var count: Int { elements.count }
    var isEmpty: Bool { elements.isEmpty }
    var first: T? { elements.first }
    var last: T? { elements.last }

    /// std::set::count(p) > 0 / find(p) != end()
    func contains(_ e: T) -> Bool {
        let i = lowerBound(ids, e.refKey)
        return i < ids.count && ids[i] == e.refKey && elements[i] === e
    }
    @discardableResult
    mutating func insert(_ e: T) -> Bool {
        let id = e.refKey
        if let l = ids.last, l < id { ids.append(id); elements.append(e); return true }
        let i = lowerBound(ids, id)
        if i < ids.count && ids[i] == id {
            precondition(elements[i] === e, "RefSet: two objects with the same key")
            return false
        }
        ids.insert(id, at: i)
        elements.insert(e, at: i)
        return true
    }
    @discardableResult
    mutating func remove(_ e: T) -> Bool {
        let i = lowerBound(ids, e.refKey)
        if i < ids.count && ids[i] == e.refKey && elements[i] === e {
            ids.remove(at: i)
            elements.remove(at: i)
            return true
        }
        return false
    }
    mutating func removeAll() { elements.removeAll(); ids.removeAll() }
    /// The elements in order (vector<T*>(set.begin(), set.end())).
    var array: [T] { elements }

    func makeIterator() -> IndexingIterator<[T]> { elements.makeIterator() }
}

// MARK: - RefMap (std::map<K*, V>, ordered by refKey = mnId)

struct RefMap<K: IdKeyed, Value>: Sequence {
    private(set) var keys: [K] = []
    private(set) var values: [Value] = []
    private var ids: [Int] = []

    init() {}

    var count: Int { keys.count }
    var isEmpty: Bool { keys.isEmpty }

    func index(of key: K) -> Int? {
        let i = lowerBound(ids, key.refKey)
        return (i < ids.count && ids[i] == key.refKey && keys[i] === key) ? i : nil
    }
    func contains(_ key: K) -> Bool { index(of: key) != nil }

    /// map.find(key) / assignment; assigning nil erases.
    subscript(_ key: K) -> Value? {
        get { index(of: key).map { values[$0] } }
        set {
            let id = key.refKey
            let i = lowerBound(ids, id)
            let present = i < ids.count && ids[i] == id
            if present { precondition(keys[i] === key, "RefMap: two objects with the same key") }
            if let v = newValue {
                if present { values[i] = v } else { ids.insert(id, at: i); keys.insert(key, at: i); values.insert(v, at: i) }
            } else if present {
                ids.remove(at: i); keys.remove(at: i); values.remove(at: i)
            }
        }
    }
    /// std::map::operator[] for updates (`m[k, default: 0] += 1` inserts the key, as `m[k]++`). Unlike
    /// operator[], a plain read through this subscript does NOT insert the key: where the C++ reads
    /// `m[k]` of a missing key and later iterates or counts the map, insert it explicitly.
    subscript(_ key: K, default defaultValue: @autoclosure () -> Value) -> Value {
        get { self[key] ?? defaultValue() }
        set { self[key] = newValue }
    }
    @discardableResult
    mutating func removeValue(forKey key: K) -> Value? {
        guard let i = index(of: key) else { return nil }
        ids.remove(at: i)
        keys.remove(at: i)
        return values.remove(at: i)
    }
    mutating func removeAll() { keys.removeAll(); values.removeAll(); ids.removeAll() }

    func element(at i: Int) -> (key: K, value: Value) { (keys[i], values[i]) }

    /// The copy a C++ getter makes of a std::map under its lock: in threads mode with storage of its own
    /// (CppThreads.swift, cppUnsharedCopy), otherwise self.
    func unsharedCopy() -> RefMap {
        if !cppThreadsActive { return self }
        var m = RefMap()
        m.keys = cppUnsharedCopy(keys); m.values = cppUnsharedCopy(values); m.ids = cppUnsharedCopy(ids)
        return m
    }

    func makeIterator() -> AnyIterator<(key: K, value: Value)> {
        var i = 0
        let k = keys, v = values
        return AnyIterator {
            guard i < k.count else { return nil }
            defer { i += 1 }
            return (k[i], v[i])
        }
    }
}
