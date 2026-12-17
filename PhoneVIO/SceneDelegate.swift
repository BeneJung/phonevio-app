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
            window.rootViewController = UIHostingController(rootView: sessionList)
            #if targetEnvironment(simulator)
            // For looking at a page without a camera (xcrun simctl launch with SIMCTL_CHILD_...):
            // P2V_PREVIEW_PAGE=<recording folder> opens that recording's page, P2V_PREVIEW_SETTINGS=1 the settings.
            let env = ProcessInfo.processInfo.environment
            if let path = env["P2V_PREVIEW_PAGE"] {
                let url = URL(fileURLWithPath: path, isDirectory: true)
                window.rootViewController = UIHostingController(rootView: NavigationStack {
                    RecordingPage(model: ResultModel(directory: url), title: url.lastPathComponent, recorded: "preview", onDelete: {})
                })
            } else if env["P2V_PREVIEW_SETTINGS"] != nil {
                window.rootViewController = UIHostingController(rootView: SettingsView())
            }
            #endif
            self.window = window
            window.makeKeyAndVisible()
        }
    }

    func sceneDidEnterBackground(_ scene: UIScene) {
        // Save changes in the application's managed object context when the application transitions to the background.
        (UIApplication.shared.delegate as? AppDelegate)?.saveContext()
    }


}

