//
//  The tracker's options of 21 Dec 2026 (LiveTrackerConfig) as name=value settings of the Mac
//  checks (final_check, live_check): tiles=<columns>x<rows>, tileFloor, tileMinimum, tileBelow, adaptiveWindow,
//  adaptiveGate, adaptiveQuality, adaptive (all three), wideWindow, darkBelow, wideAfter,
//  qualityLeast, quality, maxPoints, window, levels, outlier, fineRows, fineIterations, fineLimit, fineFeed.
//  Returns false for a name that is not one of them.
//
import Foundation

func setTrackerOption(_ c: inout LiveTrackerConfig, _ name: String, _ value: String) -> Bool {
    if name == "tiles" {
        let p = value.split(separator: "x").compactMap { Int($0) }
        guard p.count == 2 else { print("tiles=<columns>x<rows>"); exit(1) }
        c.tileColumns = p[0]; c.tileRows = p[1]
        return true
    }
    guard let v = Double(value) else { return false }
    switch name {
    case "tileFloor": c.tileFloor = Float(v)
    case "tileMinimum": c.tileMinimum = Int(v)
    case "tileBelow": c.tileBelow = Float(v)
    case "adaptiveWindow": c.adaptiveWindow = v > 0
    case "adaptiveGate": c.adaptiveGate = v > 0
    case "adaptiveQuality": c.adaptiveQuality = v > 0
    case "adaptive": c.adaptiveWindow = v > 0; c.adaptiveGate = v > 0; c.adaptiveQuality = v > 0
    case "wideWindow": c.wideWindow = Int(v)
    case "darkBelow": c.darkBelow = Float(v)
    case "wideAfter": c.wideAfter = Float(v)
    case "qualityLeast": c.qualityLeast = Float(v)
    case "quality": c.quality = Float(v)
    case "maxPoints": c.maxPoints = Int(v)
    case "window": c.window = Int(v)
    case "levels": c.levels = Int(v)
    case "outlier": c.outlier = Float(v)
    case "fineRows": c.fineRows = Int(v)
    case "fineIterations": c.fineIterations = Int(v)
    case "fineLimit": c.fineLimit = Float(v)
    case "fineFeed": c.fineFeed = v > 0
    default: return false
    }
    return true
}
