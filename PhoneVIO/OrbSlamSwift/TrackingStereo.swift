//
//  TrackingStereo.swift
//  phonevio: Swift port of ORB-SLAM3 (OrbSlamSwift)
//
//  Translation of the stereo and RGB-D parts of ORB-SLAM3's Tracking (src/Tracking.cc, commit
//  4452a3c; README.md E1-E5): GrabImageStereo, GrabImageRGBD, StereoInitialization (used by
//  STEREO, IMU_STEREO, RGBD and IMU_RGBD), the stereo / RGB-D part of newParameterLoader (mpCamera2,
//  mTlr, mbf, mThDepth, mDepthMapFactor, mpORBextractorRight) and the localisation-only mode's
//  helpers (E7). The branches inside Track, CreateNewKeyFrame (close points with depth),
//  UpdateLastFrame (visual-odometry points), NeedNewKeyFrame (nTrackedClose / nNonTrackedClose) and
//  TrackLocalMap stay in Tracking.swift, where the C++ has them.
//  Order: newParameterLoader calls newParameterLoaderStereo after the left extractor (the C++ builds
//  mpCamera2 / mbf before it, mpORBextractorRight after it; nothing between those steps depends on
//  the order). The right extractor is built here, after mpCamera2 / mbf, the same relative order.
//  Changes: the images arrive grey (OrbGrayImage); the colour conversions of the C++ are the runner's
//  or the app's. The depth image is DepthImage (CV_16U or CV_32F) and is converted as the C++
//  convertTo does (trackingConvertDepth, FrameStereo.swift). REGISTER_TIMES (E10): the extraction
//  and stereo-matching times of the frame are appended to vdORBExtract_ms / vdStereoMatch_ms only
//  with OrbSlamOptions.registerTimes. mpFrameDrawer->both = true is applied through the didSet of
//  Tracking.mpFrameDrawer (System creates the drawer after Tracking). StereoInitialization: the
//  IMU case reads mpImuPreintegratedFrame of both frames, which the C++ dereferences without a null
//  check (null only if PreintegrateIMU left early, which also leaves mpImuPreintegrated null and
//  returns above); the port returns "not IMU meas" for a null instead of crashing.
//
//  This file is part of a translation of ORB-SLAM3 and is therefore under the GNU General
//  Public License, version 3 or later.
//  ORB-SLAM3: Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez,
//  José M.M. Montiel and Juan D. Tardós, University of Zaragoza. Copyright (C) 2014-2016
//  Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
//

import Foundation

extension Tracking {
    /// Tracking::newParameterLoader, the part for STEREO / IMU_STEREO / RGBD / IMU_RGBD and two-camera
    /// rigs: mpCamera2 (added to the atlas), mTlr, mbf, mThDepth, mDepthMapFactor, mpORBextractorRight.
    /// Called by newParameterLoader for sensors other than the monocular ones.
    func newParameterLoaderStereo(_ settings: ORB_SLAM3.Settings) {
        let stereo = System.eSensor.STEREO.rawValue
        let imuStereo = System.eSensor.IMU_STEREO.rawValue
        let rgbd = System.eSensor.RGBD.rawValue
        let imuRgbd = System.eSensor.IMU_RGBD.rawValue

        if (mSensor == stereo || mSensor == imuStereo || mSensor == imuRgbd)
            && settings.cameraType() == .KannalaBrandt {
            mpCamera2 = settings.camera2()
            mpCamera2 = mpAtlas.AddCamera(mpCamera2!)

            mTlr = settings.Tlr()

            mbDrawerBoth = true
            mpFrameDrawer?.both = true
        }

        if mSensor == stereo || mSensor == rgbd || mSensor == imuStereo || mSensor == imuRgbd {
            mbf = settings.bf()
            mThDepth = settings.b() * settings.thDepth()
        }

        if mSensor == rgbd || mSensor == imuRgbd {
            mDepthMapFactor = settings.depthMapFactor()
            if Double(abs(mDepthMapFactor)) < 1e-5 {
                mDepthMapFactor = 1
            } else {
                mDepthMapFactor = Float(1.0) / mDepthMapFactor
            }
        }

        if mSensor == stereo || mSensor == imuStereo {
            mpORBextractorRight = ORBExtractor(nFeatures: settings.nFeatures(), scaleFactor: settings.scaleFactor(),
                                               nLevels: settings.nLevels(),
                                               iniThFAST: cppInt(Double(settings.initThFAST())),
                                               minThFAST: cppInt(Double(settings.minThFAST())))
        }
    }

    /// Tracking::GrabImageStereo(imRectLeft, imRectRight, timestamp, filename): Tcw of the frame.
    /// The images are grey and already rectified / resized by System.TrackStereo.
    func GrabImageStereo(_ imRectLeft: OrbGrayImage, _ imRectRight: OrbGrayImage, _ timestamp: Double,
                         _ filename: String) -> Sophus.SE3f {
        mImGray = imRectLeft
        let imGrayRight = imRectRight
        mImRight = imRectRight
        // (the colour conversions of the C++ are the runner's or the app's: the images arrive grey)

        if mSensor == System.eSensor.STEREO.rawValue && mpCamera2 == nil {
            setCurrentFrame(Frame(mImGray, imGrayRight, timestamp, mpORBextractorLeft!, mpORBextractorRight!,
                                  mpORBVocabulary, mK_, mDistCoef, mbf, mThDepth, mpCamera!, nil, IMU.Calib()))
        } else if mSensor == System.eSensor.STEREO.rawValue && mpCamera2 != nil {
            setCurrentFrame(Frame(mImGray, imGrayRight, timestamp, mpORBextractorLeft!, mpORBextractorRight!,
                                  mpORBVocabulary, mK_, mDistCoef, mbf, mThDepth, mpCamera!, mpCamera2!, mTlr,
                                  nil, IMU.Calib()))
        } else if mSensor == System.eSensor.IMU_STEREO.rawValue && mpCamera2 == nil {
            setCurrentFrame(Frame(mImGray, imGrayRight, timestamp, mpORBextractorLeft!, mpORBextractorRight!,
                                  mpORBVocabulary, mK_, mDistCoef, mbf, mThDepth, mpCamera!, mLastFrame, mpImuCalib!))
        } else if mSensor == System.eSensor.IMU_STEREO.rawValue && mpCamera2 != nil {
            setCurrentFrame(Frame(mImGray, imGrayRight, timestamp, mpORBextractorLeft!, mpORBextractorRight!,
                                  mpORBVocabulary, mK_, mDistCoef, mbf, mThDepth, mpCamera!, mpCamera2!, mTlr,
                                  mLastFrame, mpImuCalib!))
        }

        mCurrentFrame.mNameFile = filename
        mCurrentFrame.mnDataset = mnNumDataset

        if OrbSlamOptions.current.registerTimes {
            cppTimingAppend(mCurrentFrame.mTimeORB_Ext) { vdORBExtract_ms.append($0) }
            cppTimingAppend(mCurrentFrame.mTimeStereoMatch) { vdStereoMatch_ms.append($0) }
        }

        Track()

        return mCurrentFrame.GetPose()
    }

    /// Tracking::GrabImageRGBD(imRGB, imD, timestamp, filename): Tcw of the frame.
    func GrabImageRGBD(_ imGray: OrbGrayImage, _ imD: DepthImage, _ timestamp: Double, _ filename: String) -> Sophus.SE3f {
        mImGray = imGray

        // if((fabs(mDepthMapFactor-1.0f)>1e-5) || imDepth.type()!=CV_32F) imDepth.convertTo(imDepth,CV_32F,mDepthMapFactor)
        let imDepth: FloatImage
        switch imD {
        case .u16(let w, let h, let raw):
            imDepth = FloatImage(width: w, height: h, pixels: trackingConvertDepth(raw, mDepthMapFactor))
        case .f32(let f):
            if Double(abs(mDepthMapFactor - 1.0)) > 1e-5 {
                let factor = mDepthMapFactor
                imDepth = FloatImage(width: f.width, height: f.height, pixels: f.pixels.map { $0 * factor })
            } else {
                imDepth = f
            }
        }

        if mSensor == System.eSensor.RGBD.rawValue {
            setCurrentFrame(Frame(mImGray, imDepth, timestamp, mpORBextractorLeft!, mpORBVocabulary, mK_, mDistCoef,
                                  mbf, mThDepth, mpCamera!, nil, IMU.Calib()))
        } else if mSensor == System.eSensor.IMU_RGBD.rawValue {
            setCurrentFrame(Frame(mImGray, imDepth, timestamp, mpORBextractorLeft!, mpORBVocabulary, mK_, mDistCoef,
                                  mbf, mThDepth, mpCamera!, mLastFrame, mpImuCalib!))
        }

        mCurrentFrame.mNameFile = filename
        mCurrentFrame.mnDataset = mnNumDataset

        if OrbSlamOptions.current.registerTimes {
            cppTimingAppend(mCurrentFrame.mTimeORB_Ext) { vdORBExtract_ms.append($0) }
        }

        Track()

        return mCurrentFrame.GetPose()
    }

    /// Tracking::StereoInitialization
    func StereoInitialization() {
        if mCurrentFrame.N > 500 {
            if mSensor == System.eSensor.IMU_STEREO.rawValue || mSensor == System.eSensor.IMU_RGBD.rawValue {
                if mCurrentFrame.mpImuPreintegrated == nil || mLastFrame.mpImuPreintegrated == nil {
                    print("not IMU meas")
                    return
                }

                guard let curPre = mCurrentFrame.mpImuPreintegratedFrame,
                      let lastPre = mLastFrame.mpImuPreintegratedFrame else {
                    print("not IMU meas")
                    return
                }

                if !mFastInit && eigenNorm(curPre.avgA - lastPre.avgA) < 0.5 {
                    print("not enough acceleration")
                    return
                }

                mpImuPreintegratedFromLastKF = IMU.Preintegrated(IMU.Bias(), mpImuCalib!)
                mCurrentFrame.mpImuPreintegrated = mpImuPreintegratedFromLastKF
            }

            // Set Frame pose to the origin (In case of inertial SLAM to imu)
            if mSensor == System.eSensor.IMU_STEREO.rawValue || mSensor == System.eSensor.IMU_RGBD.rawValue {
                let Rwb0 = mCurrentFrame.mImuCalib.mTcb.rotationMatrix()
                let twb0 = mCurrentFrame.mImuCalib.mTcb.translation()
                let Vwb0 = Vector3f(repeating: 0)
                mCurrentFrame.SetImuPoseVelocity(Rwb0, twb0, Vwb0)
            } else {
                mCurrentFrame.SetPose(Sophus.SE3f())
            }

            // Create KeyFrame
            let pKFini = KeyFrame(mCurrentFrame, mpAtlas.GetCurrentMap(), mpKeyFrameDB)

            // Insert KeyFrame in the map
            mpAtlas.AddKeyFrame(pKFini)

            // Create MapPoints and asscoiate to KeyFrame
            if mpCamera2 == nil {
                for i in 0..<mCurrentFrame.N {
                    let z = mCurrentFrame.mvDepth[i]
                    if z > 0 {
                        var x3D = Vector3f(repeating: 0)
                        _ = mCurrentFrame.UnprojectStereo(i, &x3D)
                        let pNewMP = MapPoint(x3D, pKFini, mpAtlas.GetCurrentMap())
                        pNewMP.AddObservation(pKFini, i)
                        pKFini.AddMapPoint(pNewMP, i)
                        pNewMP.ComputeDistinctiveDescriptors()
                        pNewMP.UpdateNormalAndDepth()
                        mpAtlas.AddMapPoint(pNewMP)

                        mCurrentFrame.mvpMapPoints[i] = pNewMP
                    }
                }
            } else {
                for i in 0..<mCurrentFrame.Nleft {
                    let rightIndex = mCurrentFrame.mvLeftToRightMatch[i]
                    if rightIndex != -1 {
                        let x3D = mCurrentFrame.mvStereo3Dpoints[i]

                        let pNewMP = MapPoint(x3D, pKFini, mpAtlas.GetCurrentMap())

                        pNewMP.AddObservation(pKFini, i)
                        pNewMP.AddObservation(pKFini, rightIndex + mCurrentFrame.Nleft)

                        pKFini.AddMapPoint(pNewMP, i)
                        pKFini.AddMapPoint(pNewMP, rightIndex + mCurrentFrame.Nleft)

                        pNewMP.ComputeDistinctiveDescriptors()
                        pNewMP.UpdateNormalAndDepth()
                        mpAtlas.AddMapPoint(pNewMP)

                        mCurrentFrame.mvpMapPoints[i] = pNewMP
                        mCurrentFrame.mvpMapPoints[rightIndex + mCurrentFrame.Nleft] = pNewMP
                    }
                }
            }

            Verbose.PrintMess("New Map created with " + String(mpAtlas.MapPointsInMap()) + " points", .VERBOSITY_QUIET)

            mpLocalMapper!.InsertKeyFrame(pKFini)

            assignLastFrame(mCurrentFrame.copy())
            mnLastKeyFrameId = mCurrentFrame.mnId
            mpLastKeyFrame = pKFini
            // mnLastRelocFrameId = mCurrentFrame.mnId;

            mvpLocalKeyFrames.append(pKFini)
            mvpLocalMapPoints = mpAtlas.GetAllMapPoints()
            mpReferenceKF = pKFini
            mCurrentFrame.mpReferenceKF = pKFini

            mpAtlas.SetReferenceMapPoints(mvpLocalMapPoints.map { Optional($0) })

            mpAtlas.GetCurrentMap().mvpKeyFrameOrigins.append(pKFini)

            mpMapDrawer?.SetCurrentCameraPose(mCurrentFrame.GetPose())

            mState = .OK
        }
    }
}
