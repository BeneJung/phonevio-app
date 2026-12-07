//
//  CameraProbeView.swift
//  PhoneVIO
//
//  "Cameras of this phone" (Settings > Experiments, 5 Dec 2026): every camera the phone has,
//  each with its formats, which cameras can run together and at what hardware cost, the factory
//  extrinsics between cameras, the video formats ARKit offers, and what recording with the camera
//  only would choose now. All of it can be shared or copied as one JSON file.
//
//  It is the first step towards recording with several cameras at once (code/docs/OPEN_ITEMS.md,
//  "Recording with several cameras"): what this phone offers is read here before anything is built
//  on it. It records nothing, and only "Measure hardware cost" configures the cameras (without
//  starting them).
//
//  The simulator has no camera and no ARKit: there the lists are empty, so what the page reads
//  from AVFoundation and ARKit can only be checked on a phone.
//

import SwiftUI
import UIKit
import AVFoundation
import ARKit
import simd

struct CameraProbeView: View {
    @State private var report: CameraProbeReport?
    /// Hardware cost per set of cameras (CameraProbe.setKey), once measured.
    @State private var costs: [String: [String: Any]] = [:]
    @State private var measuring = false
    @State private var costMessage: String?
    @State private var copied = false

    /// The raw JSON is shown up to this many characters; Share and Copy always take all of it.
    private static let shownCharacters = 30_000

    var body: some View {
        List {
            if let report = report {
                ForEach(report.groups) { group in
                    Section(header: Text(group.title), footer: group.footer.map { Text($0) }) {
                        ForEach(group.rows) { row in
                            HStack(alignment: .firstTextBaseline) {
                                VStack(alignment: .leading, spacing: 2) {
                                    Text(row.label)
                                    if let detail = row.detail {
                                        Text(detail).font(.footnote).foregroundStyle(.secondary)
                                    }
                                }
                                Spacer()
                                Text(row.value).foregroundStyle(.secondary).multilineTextAlignment(.trailing)
                            }
                        }
                        if group.offersCost {
                            Button(measuring ? "Measuring ..." : "Measure hardware cost", action: measure)
                                .disabled(measuring || !report.multiCamSupported)
                            if let message = costMessage {
                                Text(message).font(.footnote).foregroundStyle(.secondary)
                            }
                        }
                    }
                }
                Section {
                    DisclosureGroup("Raw JSON") {
                        let shortened = report.text.count > CameraProbeView.shownCharacters
                        Text(shortened ? String(report.text.prefix(CameraProbeView.shownCharacters)) : report.text)
                            .font(.system(.caption2, design: .monospaced))
                            .textSelection(.enabled)
                        if shortened {
                            Text("Shortened here; Share and Copy take all \(report.text.count) characters.")
                                .font(.footnote).foregroundStyle(.secondary)
                        }
                    }
                }
            } else {
                HStack(spacing: 10) {
                    ProgressView()
                    Text("Asking the cameras ...").foregroundStyle(.secondary)
                }
            }
        }
        .navigationTitle("Cameras of this phone")
        .navigationBarTitleDisplayMode(.inline)
        .toolbar {
            ToolbarItemGroup(placement: .primaryAction) {
                if let url = report?.fileURL {
                    ShareLink(item: url) { Image(systemName: "square.and.arrow.up") }
                        .accessibilityLabel("Share as JSON")
                }
                Button {
                    UIPasteboard.general.string = report?.text
                    copied = true
                } label: {
                    Image(systemName: copied ? "checkmark" : "doc.on.doc")
                }
                .disabled(report == nil)
                .accessibilityLabel("Copy the JSON")
            }
        }
        .task {
            if report == nil { await load() }
        }
    }

    /// Gathers everything on a background queue (the formats of every camera are many).
    private func load() async {
        let system = UIDevice.current.systemVersion
        let known = costs
        let gathered: CameraProbeReport = await withCheckedContinuation { continuation in
            DispatchQueue.global(qos: .userInitiated).async {
                continuation.resume(returning: CameraProbe.gather(systemVersion: system, costs: known))
            }
        }
        report = gathered
        copied = false
    }

    /// Configures one multi-camera session per supported set of cameras to read its cost. Needs
    /// camera access, which is asked for first.
    private func measure() {
        measuring = true
        costMessage = nil
        let run = {
            DispatchQueue.global(qos: .userInitiated).async {
                let measured = CameraProbe.measureCosts()
                DispatchQueue.main.async {
                    costs = measured
                    measuring = false
                    costMessage = measured.isEmpty ? "No set of cameras to measure." : nil
                    Task { await load() }
                }
            }
        }
        switch AVCaptureDevice.authorizationStatus(for: .video) {
        case .authorized:
            run()
        case .notDetermined:
            AVCaptureDevice.requestAccess(for: .video) { granted in
                DispatchQueue.main.async {
                    if granted {
                        run()
                    } else {
                        measuring = false
                        costMessage = CameraProbe.accessOff
                    }
                }
            }
        default:
            measuring = false
            costMessage = CameraProbe.accessOff
        }
    }
}

/// What the page shows: the JSON, the file it was written to, and the summary.
struct CameraProbeReport {
    let text: String
    let fileURL: URL?
    let multiCamSupported: Bool
    let groups: [CameraProbeGroup]
}

struct CameraProbeGroup: Identifiable {
    let title: String
    let rows: [CameraProbeRow]
    var footer: String? = nil
    /// The group of the multi-camera sets, under which "Measure hardware cost" is offered.
    var offersCost = false
    var id: String { title }
}

struct CameraProbeRow: Identifiable {
    let id: Int
    let label: String
    var detail: String? = nil
    let value: String
}

/// Reads what the cameras, AVFoundation and ARKit say. Everything here may run off the main thread.
enum CameraProbe {
    static let accessOff = "Camera access is off for this app (Settings > Privacy & Security > Camera)."
    static let costNote = "The hardware cost and the system pressure cost depend on the formats and frame rates: these are with each camera's default active format and rate, the session configured but not started. Above 1 the set cannot run (hardware) or not for long (pressure)."
    static let extrinsicsNote = "AVCaptureDevice.extrinsicMatrix(from:to:): a 3 x 4 matrix [R | t], X_to = R X_from + t; R without unit, t in millimetres (as Apple documents it). Rows of the matrix as written. Given only for physical cameras with a factory calibration."

    static let deviceTypes: [AVCaptureDevice.DeviceType] = [
        .builtInWideAngleCamera, .builtInUltraWideCamera, .builtInTelephotoCamera, .builtInDualCamera,
        .builtInDualWideCamera, .builtInTripleCamera, .builtInTrueDepthCamera, .builtInLiDARDepthCamera,
        .continuityCamera, .external,
    ]

    static func discovery() -> AVCaptureDevice.DiscoverySession {
        AVCaptureDevice.DiscoverySession(deviceTypes: deviceTypes, mediaType: nil, position: .unspecified)
    }

    // MARK: Gathering

    static func gather(systemVersion: String, costs: [String: [String: Any]]) -> CameraProbeReport {
        let now = Date()
        let model = modelIdentifier()
        let info = Bundle.main.infoDictionary
        let phone: [String: Any] = [
            "model": model,
            "system_version": systemVersion,
            "app_version": orNull(info?["CFBundleShortVersionString"] as? String),
            "app_build": orNull(info?["CFBundleVersion"] as? String),
            "date": ISO8601DateFormatter().string(from: now),
        ]

        let rearLidar = AVCaptureDevice.default(.builtInLiDARDepthCamera, for: .video, position: .back) != nil
        let sceneDepth = ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth)
        let smoothedSceneDepth = ARWorldTrackingConfiguration.supportsFrameSemantics(.smoothedSceneDepth)
        let lidar: [String: Any] = [
            "rear_lidar_depth_camera": rearLidar,
            "arkit_scene_depth": sceneDepth,
            "arkit_smoothed_scene_depth": smoothedSceneDepth,
        ]

        let session = discovery()
        let devices = session.devices
        let devicesJSON = devices.map(deviceJSON)

        // Which cameras can run together.
        let multiCamSupported = AVCaptureMultiCamSession.isMultiCamSupported
        let sets = session.supportedMultiCamDeviceSets.map(sortedDevices)
        let setsJSON: [[String: Any]] = sets.map { set in
            var entry: [String: Any] = ["devices": set.map(deviceReference)]
            if let cost = costs[setKey(set)] {
                entry["cost"] = cost
            } else {
                entry["cost"] = NSNull()
            }
            return entry
        }
        let multiCamera: [String: Any] = [
            "is_multi_cam_supported": multiCamSupported,
            "supported_multi_cam_device_sets": setsJSON,
            "cost_measured": !costs.isEmpty,
            "cost_note": costNote,
        ]

        // Factory extrinsics between every two physical cameras on the same side.
        let physical = devices.filter { !$0.isVirtualDevice }
        var extrinsicsJSON: [[String: Any]] = []
        var extrinsicRows: [CameraProbeRow] = []
        for from in physical {
            for to in physical where to.uniqueID != from.uniqueID && to.position == from.position {
                var entry: [String: Any] = ["from": deviceReference(from), "to": deviceReference(to)]
                let rows = AVCaptureDevice.extrinsicMatrix(from: from, to: to).flatMap(matrixRows)
                if let rows = rows {
                    entry["matrix_rows"] = rows
                } else {
                    entry["matrix_rows"] = "not given"
                }
                extrinsicsJSON.append(entry)
                let value: String
                if let rows = rows {
                    value = String(format: "t = (%.2f, %.2f, %.2f) mm", rows[0][3], rows[1][3], rows[2][3])
                } else {
                    value = "not given"
                }
                extrinsicRows.append(CameraProbeRow(id: extrinsicRows.count, label: "\(from.localizedName) to \(to.localizedName)",
                                                    detail: position(from.position), value: value))
            }
        }
        let extrinsics: [String: Any] = ["note": extrinsicsNote, "pairs": extrinsicsJSON]

        // What ARKit offers (nothing where world tracking is not supported, as in the simulator).
        let arkitSupported = ARWorldTrackingConfiguration.isSupported
        let arkitFormats = arkitSupported ? ARWorldTrackingConfiguration.supportedVideoFormats : []
        let arkit: [String: Any] = [
            "is_supported": arkitSupported,
            "supported_video_formats": arkitFormats.map(arFormatJSON),
            "recommended_video_format_for_4k_resolution":
                orNull((arkitSupported ? ARWorldTrackingConfiguration.recommendedVideoFormatFor4KResolution : nil).map(arFormatJSON)),
            "recommended_video_format_for_high_resolution_frame_capturing":
                orNull((arkitSupported ? ARWorldTrackingConfiguration.recommendedVideoFormatForHighResolutionFrameCapturing : nil).map(arFormatJSON)),
            "configurable_capture_device_for_primary_camera":
                orNull((arkitSupported ? ARWorldTrackingConfiguration.configurableCaptureDeviceForPrimaryCamera : nil).map { $0.deviceType.rawValue }),
        ]

        // What recording with the camera only would choose now (its init does no session work).
        let source = DirectFrameSource(settings: DirectCameraSettings.current())
        let cameraOnlyInfo = source.captureInfo()
        let cameraOnly: [String: Any] = [
            "is_available": source.isAvailable,
            "capture_info": orNull(cameraOnlyInfo),
        ]

        let json: [String: Any] = [
            "probe_version": 1,
            "phone": phone,
            "lidar": lidar,
            "devices": devicesJSON,
            "multi_camera": multiCamera,
            "extrinsics": extrinsics,
            "arkit": arkit,
            "camera_only": cameraOnly,
        ]
        let text = jsonText(json)

        // The file to share: camera_probe_<model>_<yyyyMMdd-HHmmss>.json in the temporary directory.
        let stamp = DateFormatter()
        stamp.locale = Locale(identifier: "en_US_POSIX")
        stamp.dateFormat = "yyyyMMdd-HHmmss"
        let safeModel = model.map { $0.isLetter || $0.isNumber || $0 == "," || $0 == "-" ? $0 : "_" }
        let url = FileManager.default.temporaryDirectory
            .appendingPathComponent("camera_probe_\(String(safeModel))_\(stamp.string(from: now)).json")
        let written = (try? Data(text.utf8).write(to: url, options: .atomic)) != nil

        // The summary.
        var groups: [CameraProbeGroup] = []
        groups.append(CameraProbeGroup(title: "Phone", rows: [
            CameraProbeRow(id: 0, label: "Model", value: model),
            CameraProbeRow(id: 1, label: "System", value: systemVersion),
            CameraProbeRow(id: 2, label: "Rear LiDAR camera", value: rearLidar ? "yes" : "no"),
            CameraProbeRow(id: 3, label: "ARKit scene depth", value: sceneDepth ? (smoothedSceneDepth ? "yes, smoothed too" : "yes") : "no"),
        ]))
        groups.append(CameraProbeGroup(title: "Cameras", rows: devices.isEmpty
            ? [CameraProbeRow(id: 0, label: "No cameras (simulator)", value: "")]
            : devices.enumerated().map { index, device in
                let withDepth = device.formats.filter { !$0.supportedDepthDataFormats.isEmpty }.count
                let depthFormats = device.formats.reduce(0) { $0 + $1.supportedDepthDataFormats.count }
                return CameraProbeRow(id: index, label: device.localizedName,
                                      detail: "\(position(device.position)), \(typeName(device.deviceType))\(device.isVirtualDevice ? ", virtual" : "")",
                                      value: "\(device.formats.count) formats" + (depthFormats > 0 ? ", \(withDepth) with depth (\(depthFormats) depth formats)" : ""))
            },
            footer: "The formats of each, with frame rates, field of view, exposure and ISO ranges, depth formats and HDR, are in the JSON."))
        var setRows: [CameraProbeRow] = [CameraProbeRow(id: 0, label: "Several cameras at once", value: multiCamSupported ? "supported" : "not supported")]
        for (index, set) in sets.enumerated() {
            setRows.append(CameraProbeRow(id: index + 1, label: set.map { $0.localizedName }.joined(separator: " + "),
                                          value: costText(costs[setKey(set)])))
        }
        groups.append(CameraProbeGroup(title: "Multi-camera sets", rows: setRows, footer: costNote, offersCost: true))
        groups.append(CameraProbeGroup(title: "Between cameras", rows: extrinsicRows.isEmpty
            ? [CameraProbeRow(id: 0, label: devices.isEmpty ? "No cameras (simulator)" : "No two physical cameras on one side", value: "")]
            : extrinsicRows, footer: extrinsicsNote))
        var arkitRows: [CameraProbeRow] = [CameraProbeRow(id: 0, label: "World tracking", value: arkitSupported ? "supported" : "not supported")]
        for (index, format) in arkitFormats.enumerated() {
            arkitRows.append(CameraProbeRow(id: index + 1,
                                            label: "\(Int(format.imageResolution.width)) x \(Int(format.imageResolution.height)) at \(format.framesPerSecond)",
                                            value: "\(typeName(format.captureDeviceType)), \(position(format.captureDevicePosition))\(format.isVideoHDRSupported ? ", HDR" : "")"))
        }
        groups.append(CameraProbeGroup(title: "ARKit", rows: arkitRows))
        groups.append(CameraProbeGroup(title: "Camera only (as set now)", rows: cameraOnlyRows(cameraOnlyInfo, available: source.isAvailable),
                                       footer: "What a recording with \"\(CaptureSourceKind.direct.title)\" would take with the settings as they are; the full choice is in the JSON."))

        return CameraProbeReport(text: text, fileURL: written ? url : nil, multiCamSupported: multiCamSupported, groups: groups)
    }

    /// Per supported set of cameras: one AVCaptureMultiCamSession with each camera's input added
    /// without connections and one video data output per input, connected explicitly; after
    /// commitConfiguration its hardwareCost and systemPressureCost, with the default active
    /// formats. The session is never started. Needs camera access.
    static func measureCosts() -> [String: [String: Any]] {
        guard AVCaptureMultiCamSession.isMultiCamSupported else { return [:] }
        var costs: [String: [String: Any]] = [:]
        for set in discovery().supportedMultiCamDeviceSets.map(sortedDevices) {
            let session = AVCaptureMultiCamSession()
            var problems: [String] = []
            session.beginConfiguration()
            for device in set {
                do {
                    let input = try AVCaptureDeviceInput(device: device)
                    guard session.canAddInput(input) else {
                        problems.append("\(device.localizedName): its input cannot be added")
                        continue
                    }
                    session.addInputWithNoConnections(input)
                    let output = AVCaptureVideoDataOutput()
                    guard session.canAddOutput(output) else {
                        problems.append("\(device.localizedName): a video output cannot be added")
                        continue
                    }
                    session.addOutputWithNoConnections(output)
                    let ports = input.ports(for: .video, sourceDeviceType: device.deviceType, sourceDevicePosition: device.position)
                    guard let port = ports.first ?? input.ports.first(where: { $0.mediaType == .video }) else {
                        problems.append("\(device.localizedName): no video port")
                        continue
                    }
                    let connection = AVCaptureConnection(inputPorts: [port], output: output)
                    guard session.canAddConnection(connection) else {
                        problems.append("\(device.localizedName): the connection cannot be added")
                        continue
                    }
                    session.addConnection(connection)
                } catch {
                    problems.append("\(device.localizedName): \(error.localizedDescription)")
                }
            }
            session.commitConfiguration()
            costs[setKey(set)] = [
                "hardware_cost": clean(session.hardwareCost),
                "system_pressure_cost": clean(session.systemPressureCost),
                "active_formats": set.map { device -> [String: Any] in
                    let size = CMVideoFormatDescriptionGetDimensions(device.activeFormat.formatDescription)
                    let rate = device.activeVideoMinFrameDuration.seconds > 0 ? 1 / device.activeVideoMinFrameDuration.seconds : 0
                    return ["unique_id": device.uniqueID, "width": Int(size.width), "height": Int(size.height),
                            "media_subtype": fourCharacters(CMFormatDescriptionGetMediaSubType(device.activeFormat.formatDescription)),
                            "max_frame_rate": clean(rate)]
                },
                "problems": problems,
            ]
        }
        return costs
    }

    // MARK: JSON of one camera

    static func deviceJSON(_ device: AVCaptureDevice) -> [String: Any] {
        let focusModes: [(AVCaptureDevice.FocusMode, String)] = [(.locked, "locked"), (.autoFocus, "auto_focus"), (.continuousAutoFocus, "continuous_auto_focus")]
        let exposureModes: [(AVCaptureDevice.ExposureMode, String)] = [(.locked, "locked"), (.autoExpose, "auto_expose"),
                                                                       (.continuousAutoExposure, "continuous_auto_exposure"), (.custom, "custom")]
        let whiteBalanceModes: [(AVCaptureDevice.WhiteBalanceMode, String)] = [(.locked, "locked"), (.autoWhiteBalance, "auto_white_balance"),
                                                                               (.continuousAutoWhiteBalance, "continuous_auto_white_balance")]
        return [
            "type": device.deviceType.rawValue,
            "position": position(device.position),
            "name": device.localizedName,
            "unique_id": device.uniqueID,
            "is_virtual_device": device.isVirtualDevice,
            "constituent_device_types": device.constituentDevices.map { $0.deviceType.rawValue },
            "virtual_device_switch_over_video_zoom_factors": device.virtualDeviceSwitchOverVideoZoomFactors.map { clean($0.doubleValue) },
            "minimum_focus_distance_mm": device.minimumFocusDistance,
            "is_locking_focus_with_custom_lens_position_supported": device.isLockingFocusWithCustomLensPositionSupported,
            "is_geometric_distortion_correction_supported": device.isGeometricDistortionCorrectionSupported,
            "lens_aperture": clean(device.lensAperture),
            "min_exposure_target_bias": clean(device.minExposureTargetBias),
            "max_exposure_target_bias": clean(device.maxExposureTargetBias),
            "focus_modes": focusModes.filter { device.isFocusModeSupported($0.0) }.map { $0.1 },
            "exposure_modes": exposureModes.filter { device.isExposureModeSupported($0.0) }.map { $0.1 },
            "white_balance_modes": whiteBalanceModes.filter { device.isWhiteBalanceModeSupported($0.0) }.map { $0.1 },
            "formats": device.formats.map(formatJSON),
        ]
    }

    static func formatJSON(_ format: AVCaptureDevice.Format) -> [String: Any] {
        let size = CMVideoFormatDescriptionGetDimensions(format.formatDescription)
        var stabilisation: [(AVCaptureVideoStabilizationMode, String)] = [
            (.standard, "standard"), (.cinematic, "cinematic"), (.cinematicExtended, "cinematic_extended"),
            (.previewOptimized, "preview_optimized"),
        ]
        // iOS 18 and later; "PhoneVIO debug" deploys to an earlier iOS. Same order as before where it exists.
        if #available(iOS 18.0, *) {
            stabilisation.append((.cinematicExtendedEnhanced, "cinematic_extended_enhanced"))
        }
        stabilisation.append((.auto, "auto"))
        if #available(iOS 26.0, *), let lowLatency = AVCaptureVideoStabilizationMode(rawValue: 6) {
            stabilisation.append((lowLatency, "low_latency"))
        }
        return [
            "width": Int(size.width),
            "height": Int(size.height),
            "media_subtype": fourCharacters(CMFormatDescriptionGetMediaSubType(format.formatDescription)),
            "frame_rate_ranges": format.videoSupportedFrameRateRanges.map { [clean($0.minFrameRate), clean($0.maxFrameRate)] },
            "video_field_of_view_deg": clean(format.videoFieldOfView),
            "is_video_binned": format.isVideoBinned,
            "is_video_hdr_supported": format.isVideoHDRSupported,
            "min_exposure_duration_s": clean(format.minExposureDuration.seconds),
            "max_exposure_duration_s": clean(format.maxExposureDuration.seconds),
            "min_iso": clean(format.minISO),
            "max_iso": clean(format.maxISO),
            "supported_depth_data_formats": format.supportedDepthDataFormats.map { depth -> [String: Any] in
                let depthSize = CMVideoFormatDescriptionGetDimensions(depth.formatDescription)
                return ["width": Int(depthSize.width), "height": Int(depthSize.height),
                        "media_subtype": fourCharacters(CMFormatDescriptionGetMediaSubType(depth.formatDescription))]
            },
            "is_multi_cam_supported": format.isMultiCamSupported,
            "supported_color_spaces": format.supportedColorSpaces.map(colorSpaceName),
            "video_stabilization_modes": stabilisation.filter { format.isVideoStabilizationModeSupported($0.0) }.map { $0.1 },
            "video_max_zoom_factor": clean(format.videoMaxZoomFactor),
        ]
    }

    static func arFormatJSON(_ format: ARConfiguration.VideoFormat) -> [String: Any] {
        [
            "width": Int(format.imageResolution.width),
            "height": Int(format.imageResolution.height),
            "frames_per_second": format.framesPerSecond,
            "capture_device_type": format.captureDeviceType.rawValue,
            "capture_device_position": position(format.captureDevicePosition),
            "is_video_hdr_supported": format.isVideoHDRSupported,
        ]
    }

    /// Enough to find a camera again in "devices".
    static func deviceReference(_ device: AVCaptureDevice) -> [String: Any] {
        ["type": device.deviceType.rawValue, "position": position(device.position),
         "name": device.localizedName, "unique_id": device.uniqueID]
    }

    // MARK: Helpers

    /// The rows of the extrinsic matrix: AVFoundation gives a matrix_float4x3 (column major,
    /// columns 0-2 the rotation, column 3 the translation), each column a simd_float3 padded to 16
    /// bytes; 12 packed floats are read too, in case.
    static func matrixRows(_ data: Data) -> [[Double]]? {
        let columns: [[Float]]
        if data.count >= MemoryLayout<matrix_float4x3>.size {
            let m = data.withUnsafeBytes { $0.loadUnaligned(as: matrix_float4x3.self) }
            columns = [m.columns.0, m.columns.1, m.columns.2, m.columns.3].map { [$0.x, $0.y, $0.z] }
        } else if data.count >= 12 * MemoryLayout<Float>.size {
            let floats = data.withUnsafeBytes { raw in (0..<12).map { raw.loadUnaligned(fromByteOffset: $0 * 4, as: Float.self) } }
            columns = (0..<4).map { Array(floats[(3 * $0)..<(3 * $0 + 3)]) }
        } else {
            return nil
        }
        return (0..<3).map { row in columns.map { Double("\($0[row])") ?? Double($0[row]) } }
    }

    static func sortedDevices(_ set: Set<AVCaptureDevice>) -> [AVCaptureDevice] {
        set.sorted { $0.uniqueID < $1.uniqueID }
    }

    static func setKey(_ set: [AVCaptureDevice]) -> String {
        set.map { $0.uniqueID }.sorted().joined(separator: "+")
    }

    static func costText(_ cost: [String: Any]?) -> String {
        guard let cost = cost else { return "cost not measured" }
        let hardware = cost["hardware_cost"] as? Double
        let pressure = cost["system_pressure_cost"] as? Double
        let problems = (cost["problems"] as? [String]) ?? []
        var text = String(format: "cost %.2f, pressure %.2f", hardware ?? .nan, pressure ?? .nan)
        if !problems.isEmpty { text += " (\(problems.count) failed)" }
        return text
    }

    static func cameraOnlyRows(_ info: [String: Any]?, available: Bool) -> [CameraProbeRow] {
        guard available, let info = info else {
            return [CameraProbeRow(id: 0, label: "No rear camera found (the simulator has none)", value: "")]
        }
        let device = info["device"] as? [String: Any]
        let format = info["format"] as? [String: Any]
        let number = { (value: Any?) -> String in (value as? NSNumber).map { "\($0)" } ?? "?" }
        var rows = [CameraProbeRow(id: 0, label: "Camera", value: device?["name"] as? String ?? "?")]
        rows.append(CameraProbeRow(id: 1, label: "Format",
                                   value: "\(number(format?["width"])) x \(number(format?["height"])) at \(number(format?["frame_rate"]))"))
        let depth = format?["depth_format"] as? [String: Any]
        rows.append(CameraProbeRow(id: 2, label: "Depth", value: depth.map { "\(number($0["width"])) x \(number($0["height"]))" } ?? "none"))
        return rows
    }

    static func typeName(_ type: AVCaptureDevice.DeviceType) -> String {
        var name = type.rawValue
        for prefix in ["AVCaptureDeviceType", "BuiltIn"] where name.hasPrefix(prefix) {
            name.removeFirst(prefix.count)
        }
        return name
    }

    static func position(_ position: AVCaptureDevice.Position) -> String {
        switch position {
        case .back: return "back"
        case .front: return "front"
        case .unspecified: return "unspecified"
        @unknown default: return "unknown"
        }
    }

    static func colorSpaceName(_ space: AVCaptureColorSpace) -> String {
        switch space.rawValue {
        case 0: return "sRGB"
        case 1: return "P3_D65"
        case 2: return "HLG_BT2020"
        case 3: return "AppleLog"
        case 4: return "AppleLog2"
        default: return "\(space.rawValue)"
        }
    }

    /// A media subtype as its four characters ("420f", "fdep"), else as a number.
    static func fourCharacters(_ code: FourCharCode) -> String {
        let bytes = [24, 16, 8, 0].map { UInt8((code >> $0) & 0xff) }
        guard bytes.allSatisfy({ $0 >= 32 && $0 < 127 }) else { return "\(code)" }
        return String(decoding: bytes, as: UTF8.self)
    }

    /// A Float as the short decimal Swift prints for it (69.65, not 69.6500015258789); not finite: null.
    static func clean(_ value: Float) -> Any {
        value.isFinite ? (Double("\(value)") ?? Double(value)) : NSNull()
    }

    static func orNull(_ value: Any?) -> Any {
        value ?? NSNull()
    }

    static func clean(_ value: Double) -> Any {
        value.isFinite ? value : NSNull()
    }

    static func clean(_ value: CGFloat) -> Any {
        clean(Double(value))
    }

    /// The model's identifier, as "iPhone17,1" (in the simulator the Mac's processor).
    static func modelIdentifier() -> String {
        var info = utsname()
        uname(&info)
        return withUnsafeBytes(of: &info.machine) { String(decoding: $0.prefix { $0 != 0 }, as: UTF8.self) }
    }

    /// Pretty-printed with sorted keys. Numbers that JSON cannot hold (not finite) become null
    /// first, also in what the camera-only source reports.
    static func jsonText(_ object: [String: Any]) -> String {
        let safe = jsonSafe(object)
        guard JSONSerialization.isValidJSONObject(safe),
              let data = try? JSONSerialization.data(withJSONObject: safe, options: [.prettyPrinted, .sortedKeys, .withoutEscapingSlashes]),
              let text = String(data: data, encoding: .utf8) else {
            return "{\"error\": \"could not be written as JSON\"}"
        }
        return text
    }

    static func jsonSafe(_ value: Any) -> Any {
        switch value {
        case let dictionary as [String: Any]:
            return dictionary.mapValues(jsonSafe)
        case let array as [Any]:
            return array.map(jsonSafe)
        case is String, is NSNull:
            return value
        case let number as NSNumber:
            // Swift's numbers and Bools arrive as NSNumber; only a number that is not finite is replaced.
            return number.doubleValue.isFinite ? value : NSNull()
        default:
            return "\(value)"
        }
    }
}
