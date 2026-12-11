//
//  SceneDelegate.swift
//  Stray Scanner
//
//  Created by Kenneth Blomqvist on 11/15/20.
//  Copyright © 2020 Stray Robots. All rights reserved.
//

import UIKit
import SwiftUI

class SceneDelegate: UIResponder, UIWindowSceneDelegate {

    var window: UIWindow?

    func scene(_ scene: UIScene, willConnectTo session: UISceneSession, options connectionOptions: UIScene.ConnectionOptions) {
        // Use this method to optionally configure and attach the UIWindow `window` to the provided UIWindowScene `scene`.
        // If using a storyboard, the `window` property will automatically be initialized and attached to the scene.
        // This delegate does not imply the connecting scene or session are new (see `application:configurationForConnectingSceneSession` instead).

        // Get the managed object context from the shared persistent container.
        let context = (UIApplication.shared.delegate as! AppDelegate).persistentContainer.viewContext

        // Create the SwiftUI view and set the context as the value for the managedObjectContext environment keyPath.
        // Add `@Environment(\.managedObjectContext)` in the views that will need the context.
        let sessionList = SessionList().environment(\.managedObjectContext, context)

        // Use a UIHostingController as window root view controller.
        if let windowScene = scene as? UIWindowScene {
            let window = UIWindow(windowScene: windowScene)
            // The app's own colours: amber for what can be tapped, navy for titles (Components.swift).
            window.tintColor = .appAccent
            UINavigationBar.appearance().largeTitleTextAttributes = [.foregroundColor: UIColor.appText]
            UINavigationBar.appearance().titleTextAttributes = [.foregroundColor: UIColor.appText]
            window.rootViewController = UIHostingController(rootView: sessionList)
            #if targetEnvironment(simulator)
            // For looking at a page without a camera (xcrun simctl launch with SIMCTL_CHILD_...):
            // P2V_PREVIEW_PAGE=<recording folder> opens that recording's page,
            // P2V_PREVIEW_COMPARE=<recording folder> its Experiments, P2V_PREVIEW_VALUES=1 the values of the pipeline.
            let env = ProcessInfo.processInfo.environment
            if let path = env["P2V_PREVIEW_COMPARE"] {
                let model = ResultModel(directory: URL(fileURLWithPath: path, isDirectory: true))
                model.load()
                window.rootViewController = UIHostingController(rootView: NavigationStack { ExperimentsView(model: model, onDone: {}) })
            } else if let path = env["P2V_PREVIEW_PAGE"] {
                let url = URL(fileURLWithPath: path, isDirectory: true)
                window.rootViewController = UIHostingController(rootView: NavigationStack {
                    RecordingPage(model: ResultModel(directory: url), title: url.lastPathComponent, recorded: "preview", onDelete: {})
                })
            } else if let path = env["P2V_PREVIEW_ORBVIEW"] {
                // ORB-SLAM3's viewer on that recording; P2V_ORBVIEW: comma-separated pause=<frame>, steps=<n> (after
                // the pause, one every 1.5 s), fast=1, mode=top|side, follow=0, zoom=<x>, layers=all|<names joined by +>,
                // loc=<frame>, reset=<frame>, stop=<frame>, live=1 (the view of ORB-SLAM3 following a recording,
                // fed by the pass's frames through the same tap).
                window.rootViewController = UIHostingController(rootView: orbSlamViewerPreview(URL(fileURLWithPath: path, isDirectory: true),
                                                                                                env["P2V_ORBVIEW"] ?? ""))
            } else if env["P2V_PREVIEW_SETTINGS"] != nil {
                window.rootViewController = UIHostingController(rootView: SettingsView())
            } else if env["P2V_PREVIEW_VALUES"] != nil {
                window.rootViewController = UIHostingController(rootView: NavigationStack { AdvancedSettingsView() })
            }
            #endif
            self.window = window
            window.makeKeyAndVisible()
        }
    }

    #if targetEnvironment(simulator)
    /// ORB-SLAM3's viewer for a look in the simulator (P2V_PREVIEW_ORBVIEW, P2V_ORBVIEW).
    private func orbSlamViewerPreview(_ directory: URL, _ spec: String) -> AnyView {
        #if STORE_BUILD
        return AnyView(Text("ORB-SLAM3 is not part of this build."))
        #else
        var o: [String: String] = [:]
        for item in spec.split(separator: ",") {
            let kv = item.split(separator: "=", maxSplits: 1).map(String.init)
            if kv.count == 2 { o[kv[0]] = kv[1] }
        }
        guard let setup = OrbSlamReplay.Setup.asThePass(directory) else { return AnyView(Text("No vocabulary")) }
        let held = UprightVideo.hold(of: directory)
        let names: [String: OrbSlamMapCanvas.Layers] = ["points": .points, "keyframes": .keyFrames, "covisibility": .covisibility,
                                                        "tree": .spanningTree, "loops": .loops, "inertial": .inertial, "lba": .localBA]
        var layers = OrbSlamMapCanvas.Layers.standard
        if let l = o["layers"] {
            layers = l == "all" ? OrbSlamMapCanvas.Layers(names.values) : OrbSlamMapCanvas.Layers(l.split(separator: "+").compactMap { names[String($0)] })
        }
        let mode: OrbSlamMapCanvas.Mode = o["mode"] == "top" ? .top : o["mode"] == "side" ? .side : .camera
        let model: OrbSlamViewerModel
        if o["live"] == "1" {
            let tap = OrbSlamLiveTap()
            model = OrbSlamViewerModel(live: tap, held: held)
            let worker = Thread {
                _ = try? runOrbSlamPass(directory: directory, vocabulary: setup.vocabulary, delay: setup.delay, loopClosing: setup.loopClosing,
                                        pace: 1, earlyIntrinsics: setup.earlyIntrinsics,
                                        afterFrame: { tap.frame($0, $1, $2, $3, $4, $5) })
            }
            worker.stackSize = 16 << 20
            worker.start()
        } else {
            let replay = OrbSlamReplay(setup)
            if o["fast"] == "1" { replay.setRealTime(false) }
            model = OrbSlamViewerModel(replay: replay, held: held)
            if o["fast"] == "1" { model.realTime = false }
            model.pauseAt = o["pause"].flatMap { Int($0) }
            for (key, act) in [("loc", { (m: OrbSlamViewerModel) in m.localization = true }), ("reset", { $0.reset() }),
                               ("stop", { $0.replay?.stop() })] {
                if let n = o[key].flatMap({ Int($0) }) { model.actions.append((n, act)) }
            }
            if let n = o["steps"].flatMap({ Int($0) }), let at = model.pauseAt {
                model.actions.append((at, { m in
                    for k in 1...max(n, 1) { DispatchQueue.main.asyncAfter(deadline: .now() + 1.5 * Double(k)) { m.step() } }
                }))
            }
        }
        return AnyView(OrbSlamViewerPage(model: model, layers: layers, mode: mode, following: o["follow"] != "0",
                                         zoom: o["zoom"].flatMap { Float($0) } ?? 1, onDone: {}))
        #endif
    }
    #endif

    func sceneDidDisconnect(_ scene: UIScene) {
        // Called as the scene is being released by the system.
        // This occurs shortly after the scene enters the background, or when its session is discarded.
        // Release any resources associated with this scene that can be re-created the next time the scene connects.
        // The scene may re-connect later, as its session was not neccessarily discarded (see `application:didDiscardSceneSessions` instead).
    }

    func sceneDidBecomeActive(_ scene: UIScene) {
        // Called when the scene has moved from an inactive state to an active state.
        // Use this method to restart any tasks that were paused (or not yet started) when the scene was inactive.
    }

    func sceneWillResignActive(_ scene: UIScene) {
        // Called when the scene will move from an active state to an inactive state.
        // This may occur due to temporary interruptions (ex. an incoming phone call).
    }

    func sceneWillEnterForeground(_ scene: UIScene) {
        // Called as the scene transitions from the background to the foreground.
        // Use this method to undo the changes made on entering the background.
    }

    func sceneDidEnterBackground(_ scene: UIScene) {
        // Called as the scene transitions from the foreground to the background.
        // Use this method to save data, release shared resources, and store enough scene-specific state information
        // to restore the scene back to its current state.

        // Save changes in the application's managed object context when the application transitions to the background.
        (UIApplication.shared.delegate as? AppDelegate)?.saveContext()
    }


}

