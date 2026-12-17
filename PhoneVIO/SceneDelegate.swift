//
//  SceneDelegate.swift
//  PhoneVIO
//
//  The app's window: the list of recordings, in the app's colours. In the simulator, a
//  page can be opened directly for a look (see the environment variables below).
//

import UIKit
import SwiftUI

class SceneDelegate: UIResponder, UIWindowSceneDelegate {

    var window: UIWindow?

    func scene(_ scene: UIScene, willConnectTo session: UISceneSession, options connectionOptions: UIScene.ConnectionOptions) {
        let context = (UIApplication.shared.delegate as! AppDelegate).persistentContainer.viewContext
        let sessionList = SessionList().environment(\.managedObjectContext, context)
        if let windowScene = scene as? UIWindowScene {
            let window = UIWindow(windowScene: windowScene)
            // The app's own colours: amber for what can be tapped, navy for titles (Components.swift).
            window.tintColor = .appAccent
            UINavigationBar.appearance().largeTitleTextAttributes = [.foregroundColor: UIColor.appText]
            UINavigationBar.appearance().titleTextAttributes = [.foregroundColor: UIColor.appText]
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
                window.rootViewController = UIHostingController(rootView: NavigationStack { SettingsPage() })
            }
            #endif
            self.window = window
            window.makeKeyAndVisible()
        }
    }


    func sceneDidEnterBackground(_ scene: UIScene) {
        (UIApplication.shared.delegate as? AppDelegate)?.saveContext()
    }


}

