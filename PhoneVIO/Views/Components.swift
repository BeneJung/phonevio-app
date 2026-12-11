//
//  Components.swift
//  PhoneVIO
//
//  The pieces the pages share, so that a card, a number tile or a warning looks the same
//  on a recording's page, in Experiments and in the settings.
//

import SwiftUI

/// The app's colours, taken from its icon (navy, amber, light blue); each has a light and a dark
/// form in Resources/Colors.xcassets.
extension Color {
    static let appBackground = Color("AppBackground")
    static let appSurface = Color("AppSurface")
    static let appText = Color("AppText")
    static let appSecondaryText = Color("AppSecondaryText")
    /// For tinted text and symbols.
    static let appAccent = Color("AppAccent")
    /// For filled buttons and the record disc; text on it is `appOnAccent`.
    static let appAccentFill = Color("AppAccentFill")
    static let appOnAccent = Color("AppOnAccent")
    static let appInfo = Color("AppInfo")
    static let appDanger = Color("AppDanger")
    /// The icon's navy in both appearances, for the camera page.
    static let appNavy = Color(red: 11 / 255, green: 30 / 255, blue: 63 / 255)
}

extension UIColor {
    static let appBackground = UIColor(named: "AppBackground")!
    static let appSurface = UIColor(named: "AppSurface")!
    static let appText = UIColor(named: "AppText")!
    static let appAccent = UIColor(named: "AppAccent")!
    static let appAccentFill = UIColor(named: "AppAccentFill")!
    static let appOnAccent = UIColor(named: "AppOnAccent")!
    static let appDanger = UIColor(named: "AppDanger")!
    /// The see-through navy of the small panels over the camera picture.
    static let appGlass = UIColor(red: 11 / 255, green: 30 / 255, blue: 63 / 255, alpha: 0.72)
}

extension UIView {
    fileprivate static let glassTag = 0x61A55

    /// Liquid Glass behind a small control over the camera picture (iOS 26 and later); before,
    /// the see-through navy `appGlass`. Not for labels: their text would lie under the glass.
    func useGlass(cornerRadius: CGFloat) {
        layer.cornerRadius = cornerRadius
        if #available(iOS 26.0, *) {
            backgroundColor = .clear
            layer.masksToBounds = false
            let glass = UIVisualEffectView(effect: UIGlassEffect(style: .regular))
            glass.isUserInteractionEnabled = false
            glass.frame = bounds
            glass.autoresizingMask = [.flexibleWidth, .flexibleHeight]
            glass.cornerConfiguration = .uniformCorners(radius: .fixed(cornerRadius))
            glass.tag = UIView.glassTag
            insertSubview(glass, at: 0)
        } else {
            backgroundColor = .appGlass
            layer.masksToBounds = true
        }
    }
}

extension UIImage {
    /// A symbol struck through, for a switch that is off (SF Symbols has no slashed form of most).
    static func struckThrough(systemName: String, configuration: UIImage.SymbolConfiguration? = nil) -> UIImage? {
        guard let base = UIImage(systemName: systemName, withConfiguration: configuration) else { return nil }
        let size = base.size
        let image = UIGraphicsImageRenderer(size: size).image { context in
            base.withTintColor(.black).draw(at: .zero)
            let c = context.cgContext
            let from = CGPoint(x: size.width * 0.1, y: size.height * 0.1)
            let to = CGPoint(x: size.width * 0.9, y: size.height * 0.9)
            c.setLineCap(.round)
            // A gap round the bar, then the bar.
            c.setBlendMode(.clear)
            c.setLineWidth(size.width * 0.24)
            c.move(to: from); c.addLine(to: to); c.strokePath()
            c.setBlendMode(.normal)
            c.setStrokeColor(UIColor.black.cgColor)
            c.setLineWidth(size.width * 0.09)
            c.move(to: from); c.addLine(to: to); c.strokePath()
        }
        return image.withRenderingMode(.alwaysTemplate)
    }
}

/// A button for `useGlass`: a button adds its picture when it is first laid out, at the
/// bottom, where the glass would cover it; this one keeps the glass underneath.
class GlassButton: UIButton {
    override func layoutSubviews() {
        super.layoutSubviews()
        if let glass = viewWithTag(UIView.glassTag), glass.superview === self { sendSubviewToBack(glass) }
    }
}

extension View {
    /// The quiet grey card everything that belongs together sits on.
    func card(padding: CGFloat = 12) -> some View {
        self.padding(padding).background(Color.primary.opacity(0.06), in: RoundedRectangle(cornerRadius: 10))
    }
}

/// A heading inside a page.
struct PageHeading: View {
    let text: String
    init(_ text: String) { self.text = text }
    var body: some View { Text(text).font(.headline).padding(.top, 10) }
}

/// One number with what it is, and optionally a word on how to read it.
struct NumberTile: View {
    let value: String
    let label: String
    var hint: String?

    var body: some View {
        VStack(spacing: 2) {
            Text(value).font(.headline).monospacedDigit().lineLimit(1).minimumScaleFactor(0.6)
            Text(label).font(.caption2).foregroundStyle(.secondary).lineLimit(1).minimumScaleFactor(0.8)
            if let hint = hint {
                Text(hint).font(.caption2).foregroundStyle(.tertiary).lineLimit(1).minimumScaleFactor(0.7)
            }
        }
        .frame(maxWidth: .infinity, maxHeight: .infinity, alignment: .top)
        .padding(.vertical, 10)
        .padding(.horizontal, 4)
        .background(Color.primary.opacity(0.06), in: RoundedRectangle(cornerRadius: 10))
        .accessibilityElement(children: .combine)
    }
}

/// A row of a details card: what, how much, and a sentence under it where one is needed.
struct DetailRow: Identifiable {
    let label: String
    var value = ""
    var note: String?
    var id: String { label + value }
}

/// Rows of name and value, divided by lines.
struct KeyValueCard: View {
    let rows: [DetailRow]

    var body: some View {
        VStack(spacing: 0) {
            ForEach(Array(rows.enumerated()), id: \.offset) { index, row in
                if index > 0 { Divider() }
                VStack(alignment: .leading, spacing: 3) {
                    HStack(alignment: .firstTextBaseline) {
                        Text(row.label)
                        Spacer(minLength: 12)
                        Text(row.value).foregroundStyle(.secondary).monospacedDigit().multilineTextAlignment(.trailing)
                    }
                    .font(.subheadline)
                    if let note = row.note {
                        Text(note).font(.footnote).foregroundStyle(.secondary).fixedSize(horizontal: false, vertical: true)
                    }
                }
                .padding(.vertical, 9)
                .accessibilityElement(children: .combine)
            }
        }
        .padding(.horizontal, 12)
        .background(Color.primary.opacity(0.06), in: RoundedRectangle(cornerRadius: 10))
    }
}

/// Something known to make a result worse, said in orange.
struct WarningLabel: View {
    let text: String
    init(_ text: String) { self.text = text }
    var body: some View {
        Label(text, systemImage: "exclamationmark.triangle").font(.footnote).foregroundStyle(.orange)
            .fixedSize(horizontal: false, vertical: true)
    }
}

/// What the measurements found about a value of the pipeline, as one or two words.
struct FindingBadge: View {
    let finding: Tuning.Finding

    var body: some View {
        Text(finding.label)
            .font(.caption2.weight(.medium))
            .padding(.horizontal, 6).padding(.vertical, 2)
            .foregroundStyle(finding.colour)
            .background(finding.colour.opacity(0.14), in: Capsule())
            .lineLimit(1)
            .fixedSize()
            .accessibilityLabel(finding.words)
    }
}

extension Tuning.Finding {
    var colour: Color {
        switch self {
        case .helps: return .green
        case .standardBest, .level: return .secondary
        case .depends, .untested: return .blue
        case .failed: return .orange
        case .compare: return .purple
        }
    }
}

/// Everything known about a result, group by group; a group opens on a tap.
struct ResultDetails: View {
    let sections: [MapSummary.Section]
    @State private var open: Set<String> = ProcessInfo.processInfo.environment["P2V_PREVIEW_BOTTOM"] != nil ? ["Path", "Camera and computation", "Against ARKit"] : []

    var body: some View {
        VStack(alignment: .leading, spacing: 6) {
            ForEach(sections) { section in
                DisclosureGroup(isExpanded: Binding(get: { open.contains(section.title) },
                                                    set: { if $0 { open.insert(section.title) } else { open.remove(section.title) } })) {
                    KeyValueCard(rows: section.rows).padding(.top, 6)
                } label: {
                    Text(section.title).font(.subheadline.weight(.semibold)).foregroundStyle(Color.primary)
                }
            }
        }
    }
}

/// The verdict on a result: a mark, a title, the reason that weighs most, the rest behind "Why".
struct VerdictView: View {
    let summary: MapSummary
    let quality: RecordingQuality?
    @State private var showingAll = false

    var body: some View {
        let verdict = Verdict(summary, quality)
        let symbol: String = {
            if verdict.reference && verdict.grade == .good { return "arkit" }
            switch verdict.grade {
            case .good: return "checkmark.circle.fill"
            case .fair: return "exclamationmark.triangle.fill"
            case .poor: return "xmark.octagon.fill"
            }
        }()
        let main = verdict.first ?? (summary.assist != nil ? "Enough light, the map held, and the path agrees with ARKit's."
                                                           : "Enough light, the map held, and the path is in metres.")
        let rest = verdict.others
        return VStack(alignment: .leading, spacing: 6) {
            HStack(alignment: .firstTextBaseline, spacing: 8) {
                Image(systemName: symbol).foregroundStyle(Color(verdict.colour))
                Text(verdict.title + (summary.preview ? " (preview)" : "") + (summary.assist != nil ? " · ARKit-assisted" : ""))
            }
            .font(.title3.weight(.bold))
            Text(main).font(.subheadline).fixedSize(horizontal: false, vertical: true)
            if !rest.isEmpty {
                if showingAll {
                    ForEach(Array(rest.enumerated()), id: \.offset) { _, reason in
                        HStack(alignment: .firstTextBaseline, spacing: 6) {
                            Text("•")
                            Text(reason).frame(maxWidth: .infinity, alignment: .leading).fixedSize(horizontal: false, vertical: true)
                        }
                        .font(.subheadline)
                    }
                }
                Button(showingAll ? "Less" : "\(rest.count) more reason\(rest.count == 1 ? "" : "s")") { showingAll.toggle() }
                    .font(.subheadline)
            }
        }
        .frame(maxWidth: .infinity, alignment: .leading)
    }
}

/// The four numbers of a result, the same wherever a result is shown.
struct ResultTiles: View {
    let summary: MapSummary

    var body: some View {
        var all: [(value: String, label: String, hint: String?)] = []
        if summary.metric { all.append((String(format: "%.1f m", summary.pathLength), "Path", nil)) }
        all.append((clockTime(summary.duration), "Duration", nil))
        if let gap = summary.startToEnd { all.append((String(format: "%.2f m", gap), "Start to end", "drift on a loop")) }
        if !summary.reference, let cm = summary.assist?.rmseAfter ?? summary.arkit?.rmse {
            all.append((String(format: "%.0f cm", 100 * cm), "From ARKit", "not the truth"))
        }
        return HStack(alignment: .top, spacing: 8) {
            ForEach(all, id: \.label) { NumberTile(value: $0.value, label: $0.label, hint: $0.hint) }
        }
        .fixedSize(horizontal: false, vertical: true)
    }
}

/// A switch over the camera picture (map points, hints): one size for every such switch, on or
/// off, its symbol filled while on and struck through while off.
class GlassToggleButton: GlassButton {
    static let size = CGSize(width: 50, height: 40)
    private static let symbol = UIImage.SymbolConfiguration(pointSize: 18, weight: .medium)

    /// Set up once, after it is made: glass, white symbol, the fixed size.
    func setUp() {
        translatesAutoresizingMaskIntoConstraints = false
        tintColor = .white
        useGlass(cornerRadius: 12)
        imageView?.contentMode = .center
        NSLayoutConstraint.activate([
            widthAnchor.constraint(equalToConstant: GlassToggleButton.size.width),
            heightAnchor.constraint(equalToConstant: GlassToggleButton.size.height),
        ])
    }

    /// `on`: the symbol as it is (or `onSymbol`); off: `symbol` struck through.
    func show(on: Bool, symbol: String, onSymbol: String? = nil) {
        let image = on ? UIImage(systemName: onSymbol ?? symbol, withConfiguration: GlassToggleButton.symbol)
                       : UIImage.struckThrough(systemName: symbol, configuration: GlassToggleButton.symbol)
        setImage(image, for: .normal)
    }
}
