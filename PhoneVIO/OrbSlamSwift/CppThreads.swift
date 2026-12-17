//
//  CppThreads.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  The C++ thread primitives ORB-SLAM3 uses, for the threads mode (README.md E9,
//  OrbSlamOptions.threads): std::mutex with unique_lock (CppMutex), std::thread with join
//  (CppThread) and usleep (cppUsleep).
//  Changes: CppMutex locks only while cppThreadsActive is true. System.init sets it from
//  OrbSlamOptions.threads before any object is created and it never changes while the System
//  lives; in the default sequential mode (PORTING.md section 2) every lock is a single branch, so
//  the sequential port keeps its speed and its exact results. Each C++ mutex member is declared under
//  its C++ name (mMutexPose, mMutexFeatures ...) in the class that has it, and each unique_lock of
//  the C++ is written where the C++ has it: `m.lock(); defer { m.unlock() }` for a lock that lasts
//  to the end of the scope, `m.sync { ... }` for a block. std::mutex is not recursive, and neither is
//  CppMutex (a second lock from the same thread deadlocks, as in the C++).
//  cppUnsharedCopy (integration of layer 3): a getter that returns a copy-on-write member under its
//  lock (the C++ copies a std::vector / std::map there) shares the storage with the member in Swift;
//  the writer then decides under the lock, from the reference count alone, whether it may write in
//  place. In threads mode the getters KeyFrame.GetMapPointMatches and MapPoint.GetObservations return a
//  copy with its own storage, made under the lock, so that the reader never iterates storage a writer can
//  reuse (Thread Sanitizer reported these pairs in stereo-inertial threads runs). Sequentially the plain
//  (shared) copy is returned, as before.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation

/// True while a System runs in threads mode (OrbSlamOptions.threads). Set by System.init only.
nonisolated(unsafe) var cppThreadsActive = false

/// std::mutex. lock / unlock do nothing unless cppThreadsActive (sequential mode).
final class CppMutex: @unchecked Sendable {
    private let m: UnsafeMutablePointer<pthread_mutex_t>

    init() {
        m = UnsafeMutablePointer<pthread_mutex_t>.allocate(capacity: 1)
        pthread_mutex_init(m, nil)
    }
    deinit {
        pthread_mutex_destroy(m)
        m.deallocate()
    }

    /// unique_lock<mutex> lock(m): the lock part.
    @inline(__always) func lock() {
        if cppThreadsActive { pthread_mutex_lock(m) }
    }
    /// the end of the unique_lock's scope.
    @inline(__always) func unlock() {
        if cppThreadsActive { pthread_mutex_unlock(m) }
    }
    /// { unique_lock<mutex> lock(m); body }
    @inline(__always) func sync<T>(_ body: () throws -> T) rethrows -> T {
        lock()
        defer { unlock() }
        return try body()
    }
}

/// std::thread(&Class::Run, object) with join(). The body runs on its own Foundation thread
/// (stack 8 MB, the size of a C++ thread's stack on macOS / Linux main threads; ORB-SLAM3's
/// optimisers keep large Eigen objects on the stack).
final class CppThread: @unchecked Sendable {
    private let done = DispatchSemaphore(value: 0)
    private var thread: Thread?
    private(set) var joined = false

    init(name: String, _ body: @escaping () -> Void) {
        let d = done
        let t = Thread {
            body()
            d.signal()
        }
        t.name = name
        t.stackSize = 8 << 20
        thread = t
        t.start()
    }

    /// std::thread::join()
    func join() {
        if joined { return }
        done.wait()
        joined = true
        thread = nil
    }
}

/// usleep(us), as the C++ calls it in its polling loops.
@inline(__always) func cppUsleep(_ us: UInt32) {
    usleep(us)
}

/// The copy a C++ getter makes of a std::vector under its lock: in threads mode an array with storage of
/// its own (not shared with `a`), otherwise `a` itself (header).
@inline(__always) func cppUnsharedCopy<T>(_ a: [T]) -> [T] {
    if cppThreadsActive { return a.withUnsafeBufferPointer { Array($0) } }
    return a
}
