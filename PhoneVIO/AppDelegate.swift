//
//  AppDelegate.swift
//  PhoneVIO
//
//  Starts the app: the stored list of recordings (Core Data) and the clean-up of that list.
//  The window and its pages are set up in SceneDelegate.
//

import UIKit
import CoreData

@main
class AppDelegate: UIResponder, UIApplicationDelegate {
    /// Keeps the list in step with the recording folders on the phone.
    private(set) var appDaemon: AppDaemon?

    func application(_ application: UIApplication, didFinishLaunchingWithOptions launchOptions: [UIApplication.LaunchOptionsKey: Any]?) -> Bool {
        appDaemon = AppDaemon(context: persistentContainer.viewContext)
        return true
    }

    func application(_ application: UIApplication, configurationForConnecting connectingSceneSession: UISceneSession,
                     options: UIScene.ConnectionOptions) -> UISceneConfiguration {
        UISceneConfiguration(name: "Default Configuration", sessionRole: connectingSceneSession.role)
    }

    /// The list of recordings. The model keeps the name "Stray_Scanner" it was first given (the
    /// app began as a fork of Stray Scanner): the store file carries that name, and with another
    /// one the recordings already on a phone would no longer be found.
    lazy var persistentContainer: NSPersistentContainer = {
        let container = NSPersistentContainer(name: "Stray_Scanner")
        container.loadPersistentStores { _, error in
            // Without its store the app has nothing to show; there is no sensible way on.
            if let error = error as NSError? { fatalError("Could not open the list of recordings: \(error), \(error.userInfo)") }
        }
        return container
    }()

    func saveContext() {
        let context = persistentContainer.viewContext
        guard context.hasChanges else { return }
        do {
            try context.save()
        } catch let error as NSError {
            print("Could not save the list of recordings. \(error), \(error.userInfo)")
        }
    }
}
