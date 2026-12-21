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
                        .overlay { TutorialOverlay() }   // with P2V_PREVIEW_TUTORIAL, the tutorial's callouts on it
                })
            } else if env["P2V_STORY_TIME"] != nil {   // "Inside Our VIO" at that film time, paused (StoryPage.swift)
                window.rootViewController = UIHostingController(rootView: NavigationStack { StoryPage() })
            } else if env["P2V_PREVIEW_CAMERA"] != nil {
                // The camera page, without a camera picture: for its layout (with P2V_PREVIEW_TUTORIAL, the tutorial's callouts on it).
                window.rootViewController = UIHostingController(rootView: NavigationStack { NewSessionView() })
            } else if env["P2V_PREVIEW_SETTINGS"] != nil {
                window.rootViewController = UIHostingController(rootView: NavigationStack { SettingsPage() })
            }
            #endif
            self.window = window
            window.makeKeyAndVisible()
        }
    }


    /// The system turned the screen (also half a turn, which leaves the window's size as it was,
    /// so that no layout pass need follow): said to the pages that draw the camera picture.
    func windowScene(_ windowScene: UIWindowScene, didUpdate previousCoordinateSpace: UICoordinateSpace,
                     interfaceOrientation previousInterfaceOrientation: UIInterfaceOrientation,
                     traitCollection previousTraitCollection: UITraitCollection) {
        if windowScene.currentInterfaceOrientation != previousInterfaceOrientation {
            NotificationCenter.default.post(name: .interfaceOrientationChanged, object: windowScene)
        }
    }

    @available(iOS 26.0, *)
    func windowScene(_ windowScene: UIWindowScene, didUpdateEffectiveGeometry previousEffectiveGeometry: UIWindowScene.Geometry) {
        if windowScene.effectiveGeometry.interfaceOrientation != previousEffectiveGeometry.interfaceOrientation {
            NotificationCenter.default.post(name: .interfaceOrientationChanged, object: windowScene)
        }
    }

    func sceneDidEnterBackground(_ scene: UIScene) {
        (UIApplication.shared.delegate as? AppDelegate)?.saveContext()
    }


}


extension Notification.Name {
    /// The system turned a window scene's screen (SceneDelegate).
    static let interfaceOrientationChanged = Notification.Name("PhoneVIOInterfaceOrientationChanged")
}

extension UIWindowScene {
    /// How the system has turned this scene's screen. The one place the app asks: the camera
    /// picture and what is drawn on it follow it; all layout follows the window's size instead.
    var currentInterfaceOrientation: UIInterfaceOrientation {
        if #available(iOS 26.0, *) { return effectiveGeometry.interfaceOrientation }
        return interfaceOrientation
    }
}
