//
//  DirectCameraSettings.swift
//  PhoneVIO
//
//  The camera settings of a recording made with the camera alone (DirectFrameSource.swift,
//  5 Dec 2026): focus, exposure, white balance, the format and its frame rate, and LiDAR depth.
//  ARKit chooses all of these itself; without ARKit the app has to, and every choice is written
//  into the recording (capture.json, "settings"), next to what the camera was actually set to
//  ("applied").
//
//  The keys are new (a recording made with ARKit reads none of them), and a missing key means
//  the default, which is as close to what ARKit does as the camera allows: the format closest to
//  ARKit's 1920 x 1440 at 60 frames per second, automatic exposure and white balance, autofocus
//  held at the record button.
//
//  The depth switch (LidarDepthUserDefaultsKey) and the longest exposure (MaxExposureUserDefaultsKey)
//  are the settings both modes share; they are read here with their meaning unchanged.
//

import Foundation
import AVFoundation
import CoreMedia

let DirectFocusModeUserDefaultsKey: String = "DirectFocusMode"
let DirectLensPositionUserDefaultsKey: String = "DirectLensPosition"
let DirectExposureModeUserDefaultsKey: String = "DirectExposureMode"
let DirectExposureDurationUserDefaultsKey: String = "DirectExposureDuration"
let DirectISOUserDefaultsKey: String = "DirectISO"
let DirectExposureBiasUserDefaultsKey: String = "DirectExposureBias"
let DirectWhiteBalanceModeUserDefaultsKey: String = "DirectWhiteBalanceMode"
let DirectFormatWidthUserDefaultsKey: String = "DirectFormatWidth"
let DirectFormatHeightUserDefaultsKey: String = "DirectFormatHeight"
let DirectFrameRateUserDefaultsKey: String = "DirectFrameRate"

enum DirectFocusMode: Int, CaseIterable, Identifiable {
    case lockedAtRecordStart = 0   // autofocus until the record button, then held (CameraControl): default
    case auto = 1                  // continuous autofocus throughout
    case manual = 2                // locked at DirectLensPosition from the start

    var id: Int { rawValue }

    var title: String {
        switch self {
        case .lockedAtRecordStart: return "Held at the record button"
        case .auto: return "Automatic"
        case .manual: return "Fixed lens position"
        }
    }

    var jsonName: String {
        switch self {
        case .lockedAtRecordStart: return "locked_at_record_start"
        case .auto: return "auto"
        case .manual: return "manual"
        }
    }
}

enum DirectExposureMode: Int, CaseIterable, Identifiable {
    case auto = 0                  // continuous auto exposure, the bias applies: default
    case autoCapped = 1            // continuous auto, longest exposure 1/MaxExposure s (none if 0), the bias applies
    case manual = 2                // fixed shutter time and ISO

    var id: Int { rawValue }

    var title: String {
        switch self {
        case .auto: return "Automatic"
        case .autoCapped: return "Automatic, limited"
        case .manual: return "Manual"
        }
    }

    var jsonName: String {
        switch self {
        case .auto: return "auto"
        case .autoCapped: return "auto_capped"
        case .manual: return "manual"
        }
    }
}

enum DirectWhiteBalanceMode: Int, CaseIterable, Identifiable {
    case auto = 0                  // default
    case lockedAtRecordStart = 1   // automatic until the record button, then held (CameraControl)

    var id: Int { rawValue }

    var title: String {
        switch self {
        case .auto: return "Automatic"
        case .lockedAtRecordStart: return "Held at the record button"
        }
    }

    var jsonName: String {
        switch self {
        case .auto: return "auto"
        case .lockedAtRecordStart: return "locked_at_record_start"
        }
    }
}

/// One picture size the camera offers, for the settings' format picker.
struct DirectFormatChoice: Hashable, Identifiable {
    let width: Int                 // sensor orientation (landscape)
    let height: Int
    let frameRates: [Int]          // whole rates the format offers, ascending (e.g. [24, 25, 30, 60])
    let depth: Bool                // has a depth format (LiDAR camera)
    var id: String { "\(width)x\(height)" }
    var title: String { "\(width) x \(height)" }
}

/// What the camera allows in one format, for the settings' sliders.
struct DirectCameraLimits: Equatable {
    let exposureRange: ClosedRange<Double>   // s, of the format
    let isoRange: ClosedRange<Double>
    let biasRange: ClosedRange<Double>       // EV, of the device
    let customLensPosition: Bool             // isLockingFocusWithCustomLensPositionSupported
    let fieldOfView: Double                  // deg, across the picture's width
    let frameRate: Int                       // the rate the source records at in this format (frameRate(of:wanted:))
}

struct DirectCameraSettings: Equatable {
    var focus: DirectFocusMode
    var lensPosition: Double       // 0...1, for .manual focus
    var exposure: DirectExposureMode
    var maxExposureFraction: Int   // MaxExposureUserDefaultsKey: 1/this many s for .autoCapped; 0 none
    var exposureDuration: Double   // s, for .manual exposure
    var iso: Double                // for .manual exposure
    var exposureBias: Double       // EV, in the automatic exposure modes
    var whiteBalance: DirectWhiteBalanceMode
    var width: Int                 // 0, 0: the default format
    var height: Int
    var frameRate: Int             // 0: 60
    var depth: Bool                // LidarDepthUserDefaultsKey

    static let defaultWidth = 1920, defaultHeight = 1440, defaultFrameRate = 60
    static let defaultLensPosition = 0.8, defaultExposureDuration = 1.0 / 250, defaultISO = 400.0

    /// The settings as stored; a missing key gives the default. The numbers are stored as Double
    /// (the settings bind them with @AppStorage), the modes and sizes as Int.
    static func current(_ defaults: UserDefaults = .standard) -> DirectCameraSettings {
        func double(_ key: String, _ fallback: Double) -> Double {
            defaults.object(forKey: key) == nil ? fallback : defaults.double(forKey: key)
        }
        let lens = double(DirectLensPositionUserDefaultsKey, defaultLensPosition)
        let duration = double(DirectExposureDurationUserDefaultsKey, defaultExposureDuration)
        let iso = double(DirectISOUserDefaultsKey, defaultISO)
        let bias = double(DirectExposureBiasUserDefaultsKey, 0)
        var width = defaults.integer(forKey: DirectFormatWidthUserDefaultsKey)
        var height = defaults.integer(forKey: DirectFormatHeightUserDefaultsKey)
        if width <= 0 || height <= 0 {
            // Half a size is no size: both 0 means the default format.
            width = 0
            height = 0
        }
        return DirectCameraSettings(
            focus: DirectFocusMode(rawValue: defaults.integer(forKey: DirectFocusModeUserDefaultsKey)) ?? .lockedAtRecordStart,
            lensPosition: lens.isFinite ? min(max(lens, 0), 1) : defaultLensPosition,
            exposure: DirectExposureMode(rawValue: defaults.integer(forKey: DirectExposureModeUserDefaultsKey)) ?? .auto,
            maxExposureFraction: max(0, defaults.integer(forKey: MaxExposureUserDefaultsKey)),
            exposureDuration: duration.isFinite && duration > 0 ? duration : defaultExposureDuration,
            iso: iso.isFinite && iso > 0 ? iso : defaultISO,
            exposureBias: bias.isFinite ? bias : 0,
            whiteBalance: DirectWhiteBalanceMode(rawValue: defaults.integer(forKey: DirectWhiteBalanceModeUserDefaultsKey)) ?? .auto,
            width: width,
            height: height,
            frameRate: max(0, defaults.integer(forKey: DirectFrameRateUserDefaultsKey)),
            depth: defaults.bool(forKey: LidarDepthUserDefaultsKey))
    }

    /// The size asked for: the setting, or 1920 x 1440 (ARKit's) when none is set.
    var wantedSize: (width: Int, height: Int) {
        width > 0 && height > 0 ? (width, height) : (Self.defaultWidth, Self.defaultHeight)
    }

    /// The frame rate asked for: the setting, or 60 (ARKit's) when none is set.
    var wantedFrameRate: Int { frameRate > 0 ? frameRate : Self.defaultFrameRate }

    /// Whether this phone has a rear LiDAR camera (AVCaptureDevice's .builtInLiDARDepthCamera,
    /// which gives the wide camera's pictures together with the LiDAR's depth). Asked once: the
    /// hardware does not change while the app runs, and the settings ask at every redraw.
    static let lidarAvailable: Bool =
        AVCaptureDevice.default(.builtInLiDARDepthCamera, for: .video, position: .back) != nil

    /// The camera the camera alone records from: with depth the LiDAR camera (the rear wide
    /// camera with the LiDAR's depth), else the rear wide camera. nil in the simulator.
    static func device(depth: Bool) -> AVCaptureDevice? {
        if depth, let lidar = AVCaptureDevice.default(.builtInLiDARDepthCamera, for: .video, position: .back) {
            return lidar
        }
        return AVCaptureDevice.default(.builtInWideAngleCamera, for: .video, position: .back)
    }

    /// The camera recorded from and the format and rate chosen on it (`chooseFormat`). With depth
    /// the LiDAR camera; should none of its formats be a candidate (no 420f format with depth),
    /// the rear wide camera without depth, as when the phone has no LiDAR camera, rather than no
    /// recording at all (`lidarWithoutFormat` true; the source says so in capture.json). nil
    /// without a camera (the simulator); `chosen` nil if the camera has no candidate.
    static func camera(for settings: DirectCameraSettings)
        -> (device: AVCaptureDevice, chosen: (format: AVCaptureDevice.Format, frameRate: Int)?, lidarWithoutFormat: Bool)? {
        guard let device = device(depth: settings.depth) else { return nil }
        let chosen = chooseFormat(for: device, settings: settings)
        if chosen == nil, needsDepth(device, settings.depth), let wide = self.device(depth: false) {
            var without = settings
            without.depth = false
            return (wide, chooseFormat(for: wide, settings: without), true)
        }
        return (device, chosen, false)
    }

    /// Whether a format can be recorded from: 8-bit YCbCr 4:2:0 bi-planar full range (as ARKit's
    /// capturedImage) and, when depth is wanted from the LiDAR camera, a depth format with it.
    private static func isCandidate(_ format: AVCaptureDevice.Format, needsDepth: Bool) -> Bool {
        CMFormatDescriptionGetMediaSubType(format.formatDescription) == kCVPixelFormatType_420YpCbCr8BiPlanarFullRange
            && (!needsDepth || !format.supportedDepthDataFormats.isEmpty)
    }

    /// Depth is asked of a format only when it is wanted and the camera is the LiDAR camera (the
    /// wide camera alone has no depth formats; the source then records without depth and says so).
    private static func needsDepth(_ device: AVCaptureDevice, _ depth: Bool) -> Bool {
        depth && device.deviceType == .builtInLiDARDepthCamera
    }

    /// The common rates a picker offers, kept where a format's ranges contain them.
    private static let commonFrameRates = [15, 24, 25, 30, 48, 50, 60, 100, 120, 240]

    /// The whole frame rates a format offers: the common rates its ranges contain and the top of
    /// each range (floored), ascending. The ranges are usually wide (e.g. 1 to 60), so not every
    /// whole number in them is listed.
    static func wholeFrameRates(of format: AVCaptureDevice.Format) -> [Int] {
        var rates = Set<Int>()
        for range in format.videoSupportedFrameRateRanges {
            for rate in commonFrameRates where Double(rate) >= range.minFrameRate && Double(rate) <= range.maxFrameRate {
                rates.insert(rate)
            }
            let top = Int(range.maxFrameRate.rounded(.down))
            if top >= 1 && Double(top) >= range.minFrameRate { rates.insert(top) }
        }
        return rates.sorted()
    }

    /// The picture sizes of the camera (device(depth:)), 420f only, one per size (the frame
    /// rates of every format of that size together), smallest first. Empty in the simulator.
    static func availableFormats(depth: Bool) -> [DirectFormatChoice] {
        guard let device = device(depth: depth) else { return [] }
        let needs = needsDepth(device, depth)
        // The LiDAR camera without a 420f format with depth: the wide camera records (`camera(for:)`).
        if needs && !device.formats.contains(where: { isCandidate($0, needsDepth: true) }) {
            return availableFormats(depth: false)
        }
        var bySize: [String: (width: Int, height: Int, rates: Set<Int>, depth: Bool)] = [:]
        for format in device.formats where isCandidate(format, needsDepth: needs) {
            let dims = CMVideoFormatDescriptionGetDimensions(format.formatDescription)
            let key = "\(dims.width)x\(dims.height)"
            var entry = bySize[key] ?? (Int(dims.width), Int(dims.height), [], false)
            entry.rates.formUnion(wholeFrameRates(of: format))
            entry.depth = entry.depth || !format.supportedDepthDataFormats.isEmpty
            bySize[key] = entry
        }
        return bySize.values
            .map { DirectFormatChoice(width: $0.width, height: $0.height, frameRates: $0.rates.sorted(), depth: $0.depth) }
            .sorted { ($0.width * $0.height, $0.width) < ($1.width * $1.height, $1.width) }
    }

    /// What the camera allows in the format the source would choose for this size (0, 0: the
    /// default format), with the other settings as stored. nil without a camera (the simulator).
    static func limits(depth: Bool, width: Int, height: Int) -> DirectCameraLimits? {
        var settings = current()
        settings.depth = depth
        settings.width = width > 0 && height > 0 ? width : 0
        settings.height = width > 0 && height > 0 ? height : 0
        guard let camera = camera(for: settings), let chosen = camera.chosen else { return nil }
        let device = camera.device
        let format = chosen.format
        let shortest = CMTimeGetSeconds(format.minExposureDuration), longest = CMTimeGetSeconds(format.maxExposureDuration)
        let lowISO = Double(format.minISO), highISO = Double(format.maxISO)
        let lowBias = Double(device.minExposureTargetBias), highBias = Double(device.maxExposureTargetBias)
        return DirectCameraLimits(
            exposureRange: min(shortest, longest)...max(shortest, longest),
            isoRange: min(lowISO, highISO)...max(lowISO, highISO),
            biasRange: min(lowBias, highBias)...max(lowBias, highBias),
            customLensPosition: device.isLockingFocusWithCustomLensPositionSupported,
            fieldOfView: Double(format.videoFieldOfView),
            frameRate: chosen.frameRate)
    }

    /// The format and frame rate the source sets the camera to, by a fixed rule so that the same
    /// settings on the same phone always give the same format:
    /// - candidates: 420f formats (with depth from the LiDAR camera: those with a depth format);
    /// - the wanted size (the setting, or 1920 x 1440) exactly if offered; else the same aspect
    ///   ratio as wanted, then the smallest difference in pixel count;
    /// - among equals: frame-rate ranges that contain the wanted rate, then not binned, then the
    ///   higher maximum rate, then the camera's own order of formats. The rate comes before
    ///   binning so that the rate chosen in the settings (which lists the rates of every format
    ///   of a size) decides the format; "not binned" only breaks ties.
    /// The rate is the wanted one (0: 60) if a range contains it, else the highest whole rate at
    /// or below it, else the format's maximum (floored). nil if the camera has no candidate.
    static func chooseFormat(for device: AVCaptureDevice, settings: DirectCameraSettings)
        -> (format: AVCaptureDevice.Format, frameRate: Int)? {
        let needs = needsDepth(device, settings.depth)
        let wanted = settings.wantedSize
        let wantedRate = settings.wantedFrameRate
        let wantedPixels = wanted.width * wanted.height

        // Compared in this order, smaller first: not the exact size, another aspect ratio, the
        // difference in pixel count, no range with the wanted rate, binned, minus the maximum
        // rate, the camera's own order.
        var best: (format: AVCaptureDevice.Format, rank: [Double])?
        for (index, format) in device.formats.enumerated() where isCandidate(format, needsDepth: needs) {
            let dims = CMVideoFormatDescriptionGetDimensions(format.formatDescription)
            let w = Int(dims.width), h = Int(dims.height)
            let ranges = format.videoSupportedFrameRateRanges
            let containsRate = ranges.contains { $0.minFrameRate <= Double(wantedRate) && Double(wantedRate) <= $0.maxFrameRate }
            let maxRate = ranges.map(\.maxFrameRate).max() ?? 0
            let rank: [Double] = [
                w == wanted.width && h == wanted.height ? 0 : 1,
                w * wanted.height == h * wanted.width ? 0 : 1,
                Double(abs(w * h - wantedPixels)),
                containsRate ? 0 : 1,
                format.isVideoBinned ? 1 : 0,
                -maxRate,
                Double(index),
            ]
            if let current = best, !rank.lexicographicallyPrecedes(current.rank) { continue }
            best = (format, rank)
        }
        guard let format = best?.format else { return nil }
        return (format, frameRate(of: format, wanted: wantedRate))
    }

    /// The wanted rate if a range of the format contains it, else the highest whole rate at or
    /// below it that a range contains, else the format's maximum (floored).
    static func frameRate(of format: AVCaptureDevice.Format, wanted: Int) -> Int {
        var best: Int?
        for range in format.videoSupportedFrameRateRanges {
            let top = min(Double(wanted), range.maxFrameRate).rounded(.down)
            if top >= 1 && top >= range.minFrameRate {
                best = max(best ?? 0, Int(top))
            }
        }
        if let best = best { return best }
        let maxRate = format.videoSupportedFrameRateRanges.map(\.maxFrameRate).max() ?? Double(defaultFrameRate)
        return max(1, Int(maxRate.rounded(.down)))
    }

    /// capture.json's "settings": what was chosen, before the camera's limits (see "applied").
    func json() -> [String: Any] {
        [
            "focus": focus.jsonName,
            "lens_position": lensPosition,
            "exposure": exposure.jsonName,
            "max_exposure_s": maxExposureFraction > 0 ? 1.0 / Double(maxExposureFraction) as Any : NSNull(),
            "exposure_duration_s": exposureDuration,
            "iso": iso,
            "exposure_bias_ev": exposureBias,
            "white_balance": whiteBalance.jsonName,
            "width": width,
            "height": height,
            "frame_rate": frameRate,
            "depth": depth,
        ]
    }
}
