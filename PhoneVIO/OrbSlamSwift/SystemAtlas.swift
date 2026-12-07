//
//  SystemAtlas.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of ORB-SLAM3's System::SaveAtlas, System::LoadAtlas (src/System.cc of the upstream
//  ORB-SLAM3, commit 4452a3c; README.md E6) and the atlas part of the System constructor and of
//  Shutdown (System.LoadAtlas from System.atlasLoadFile and mpAtlas->CreateNewMap() after loading, a
//  new session in the loaded atlas, E8; SaveAtlas on Shutdown when System.SavingAtlas is set).
//  Changes: the files are AtlasFile's format, not Boost's (AtlasFile.swift). The file name is used
//  as given (the C++ prepends "./" and appends ".osa"; atlasFileName does that for the settings'
//  System.LoadAtlasFromFile / SaveAtlasToFile). Errors are thrown instead of printed and ignored
//  (the C++ prints and returns false, and the constructor then exits). LoadAtlas on a System whose
//  tracker, mapper and loop closer exist already points them (and the drawers) at the loaded atlas and
//  puts the tracker's cameras through Atlas::AddCamera again (newParameterLoader does that in the C++,
//  where the load happens before the tracker exists); on an error the System, its atlas and the static
//  id counters are as before. Finish review (5 Dec 2026): a tracker camera that matches no loaded camera
//  gets a fresh id from the restored GeometricCamera.nNextId (the C++ creates it after the load, so its
//  id never repeats a loaded camera's), the shared KeyFrameDatabase is cleared before PostLoad, and
//  LoadAtlas on a System that has tracked a frame throws systemHasTracked (the C++ cannot do that: its
//  tracker, mapper and loop closer state would belong to the old atlas). SaveAtlas calls Atlas::PreSave, which erases observations of keyframes
//  that are not saved, as the C++ does. The caller of LoadAtlas starts the new session: CreateNewMap,
//  then SetInertialSensor for an inertial sensor (System::System's order).
//  Verified by scripts/oss_check/atlas-files (README there): LoadAtlas / SaveAtlas round trips, errors
//  that leave the System as it was, exact continuation after System.LoadAtlasFromFile, a second session
//  against the C++ (merge into the loaded map with mapping; in localisation-only mode the C++ and the
//  port initialise a new map and do not relocalise in the loaded one; the C++ deadlocks there with IMU).
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation

extension System {
    /// "./" + name + ".osa", as SaveAtlas / LoadAtlas build the path from the settings' file name.
    static func atlasFileName(_ name: String) -> String { "./" + name + ".osa" }

    /// System::SaveAtlas(type): Atlas::PreSave, the vocabulary checksum, AtlasFile.write.
    /// `path` is the file as given (atlasFileName builds the C++ name from the settings' name).
    func SaveAtlas(_ path: String) throws {
        guard let atlas = mpAtlas else { return }
        // Save the current session
        atlas.PreSave()

        let strVocabularyChecksum = atlasFileMD5(ofFile: mStrVocabularyFilePath)
        // substr(find_last_of("/\\") + 1); npos + 1 = 0 gives the whole string
        let strVocabularyName: String
        if let found = mStrVocabularyFilePath.lastIndex(where: { $0 == "/" || $0 == "\\" }) {
            strVocabularyName = String(mStrVocabularyFilePath[mStrVocabularyFilePath.index(after: found)...])
        } else {
            strVocabularyName = mStrVocabularyFilePath
        }

        print("Starting to write the save binary file")
        try AtlasFile.write(atlas, vocabularyName: strVocabularyName, vocabularyChecksum: strVocabularyChecksum,
                            to: path)
        print("End to write save binary file")
    }

    /// System::LoadAtlas(type): AtlasFile.read, the checksum check, SetKeyFrameDababase,
    /// SetORBVocabulary, Atlas::PostLoad, and the atlas replaces this System's (the tracker, mapper
    /// and loop closer are pointed at it). The caller then starts a new map (CreateNewMap).
    /// On an error the System keeps its atlas and the static id counters are as before.
    func LoadAtlas(_ path: String) throws {
        if let t = mpTracker, t.mState != .NO_IMAGES_YET {
            throw AtlasFileError.systemHasTracked
        }
        let counters = AtlasFile.IdCounters.current()
        do {
            print("Starting to read the save binary file")
            let loaded = try AtlasFile.read(from: path)
            print("End to load the save binary file")

            // Check if the vocabulary is the same
            let strInputVocabularyChecksum = atlasFileMD5(ofFile: mStrVocabularyFilePath)
            if strInputVocabularyChecksum != loaded.vocabularyChecksum {
                print("The vocabulary load isn't the same which the load session was created ")
                print("-Vocabulary name: \(loaded.vocabularyName)")
                throw AtlasFileError.vocabularyMismatch(expected: strInputVocabularyChecksum,
                                                        found: loaded.vocabularyChecksum)
            }

            let atlas = loaded.atlas
            // The C++ loads into a new, empty database; the System's may hold the old atlas's keyframes
            mpKeyFrameDatabase?.clear()
            atlas.SetKeyFrameDababase(mpKeyFrameDatabase)
            atlas.SetORBVocabulary(mpVocabulary)
            atlas.PostLoad()

            // The loaded atlas replaces the System's (the C++ loads into mpAtlas before the tracker, the
            // local mapper and the loop closer exist).
            mpAtlas = atlas
            if let t = mpTracker {
                t.mpAtlas = atlas
                // newParameterLoader's AddCamera, against the loaded cameras
                // A camera the atlas appends (no loaded camera is equal) takes a fresh id from the file's
                // counter, as the C++ camera created after the load does; an equal one is replaced.
                func addCamera(_ cam: GeometricCamera) -> GeometricCamera {
                    let c = atlas.AddCamera(cam)
                    if c === cam {
                        cam.mnId = GeometricCamera.nNextId
                        GeometricCamera.nNextId += 1
                    }
                    return c
                }
                if let cam = t.mpCamera { t.mpCamera = addCamera(cam) }
                if let cam2 = t.mpCamera2 { t.mpCamera2 = addCamera(cam2) }
            }
            mpLocalMapper?.mpAtlas = atlas
            mpLoopCloser?.mpAtlas = atlas
            mpFrameDrawer?.mpAtlas = atlas
            mpMapDrawer?.mpAtlas = atlas
        } catch {
            counters.apply()
            throw error
        }
    }
}
