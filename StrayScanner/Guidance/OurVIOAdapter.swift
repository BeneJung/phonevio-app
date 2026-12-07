//
//  OurVIOAdapter.swift
//  PhoneVIO
//
//  What Our VIO (StrayScanner/OurVIO) needs to hear from the app and cannot find out
//  itself without UIKit: whether the app is in the background, where iOS refuses the GPU
//  (`ForegroundGate`, for the tracker's "Points followed on the GPU").
//

import UIKit

extension ForegroundGate {
    /// Made on the main thread before work on the GPU can start (a pass, the record button): from
    /// then on the gate follows UIKit's notifications.
    static func watch() { _ = ForegroundWatch.shared }
}

/// UIKit's notifications of going to the background and coming back, passed on to `ForegroundGate`.
private final class ForegroundWatch {
    static let shared = ForegroundWatch()
    private var observers: [NSObjectProtocol] = []

    private init() {
        let gate = ForegroundGate.shared
        let center = NotificationCenter.default
        observers.append(center.addObserver(forName: UIApplication.didEnterBackgroundNotification, object: nil, queue: nil) { _ in
            gate.set(background: true)
        })
        observers.append(center.addObserver(forName: UIApplication.willEnterForegroundNotification, object: nil, queue: nil) { _ in
            gate.set(background: false)
        })
        // The state can be read on the main thread only (`watch`).
        if Thread.isMainThread && UIApplication.shared.applicationState == .background { gate.set(background: true, counted: false) }
    }
}
