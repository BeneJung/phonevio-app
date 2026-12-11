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
    static let appSecondaryText = UIColor(named: "AppSecondaryText")!
    static let appInfo = UIColor(named: "AppInfo")!
    static let appAccentFill = UIColor(named: "AppAccentFill")!
    static let appOnAccent = UIColor(named: "AppOnAccent")!
    static let appDanger = UIColor(named: "AppDanger")!
    /// The see-through navy of the small panels over the camera picture.
    static let appGlass = UIColor(red: 11 / 255, green: 30 / 255, blue: 63 / 255, alpha: 0.72)
}

/// The app's text styles: every text takes its size and weight from here (`textFont`), its
/// colour from `TextTone` (`textTone`), or both (`textStyle`). Built on the system's text
/// styles, so Dynamic Type works; the colours follow light and dark mode. A change of a style
/// changes it everywhere.
enum TextStyle {
    case pageTitle      // a page's own title in its content (title 2, bold)
    case title          // a big call to action, a verdict (title 3, semibold)
    case heading        // a heading inside a page
    case body
    case bodyStrong     // a list row's name
    case label          // a row's label or value
    case labelStrong    // a row's title
    case detail         // the line of explanation under a row or control
    case detailStrong   // small symbols beside a row (chevrons)
    case caption        // dates, legends
    case captionStrong
    case tiny           // the small print of a tile
    case badge          // a pill's word
    case code           // raw values, monospaced
    case symbol         // a symbol leading a row
    case hero           // a large symbol of an empty state
    // On the recording screen (UIKit): the time, the marks and the message over the picture.
    case timer
    case control
    case message
    // Written into a map (dark in both modes): small, and larger on the full-size map.
    case mapLabel, mapLabelLarge

    var font: Font {
        switch self {
        case .pageTitle: return .title2.weight(.bold)
        case .title: return .title3.weight(.semibold)
        case .heading: return .headline
        case .body: return .body
        case .bodyStrong: return .body.weight(.semibold)
        case .label: return .subheadline
        case .labelStrong: return .subheadline.weight(.semibold)
        case .detail: return .footnote
        case .detailStrong: return .footnote.weight(.semibold)
        case .caption: return .caption
        case .captionStrong: return .caption.weight(.semibold)
        case .tiny: return .caption2
        case .badge: return .caption2.weight(.medium)
        case .code: return .system(.caption2, design: .monospaced)
        case .symbol: return .title3
        case .hero: return .largeTitle
        case .timer: return .system(size: 22, weight: .medium).monospacedDigit()
        case .control: return .system(size: 15, weight: .medium).monospacedDigit()
        case .message: return .system(size: 15, weight: .semibold)
        case .mapLabel: return .system(size: 11, weight: .semibold)
        case .mapLabelLarge: return .system(size: 15, weight: .semibold)
        }
    }

    /// For UIKit labels and buttons.
    var uiFont: UIFont {
        switch self {
        case .timer: return .monospacedDigitSystemFont(ofSize: 22, weight: .medium)
        case .control: return .monospacedDigitSystemFont(ofSize: 15, weight: .medium)
        case .message: return .systemFont(ofSize: 15, weight: .semibold)
        case .mapLabel: return .systemFont(ofSize: 11, weight: .semibold)
        case .mapLabelLarge: return .systemFont(ofSize: 15, weight: .semibold)
        case .detail: return .preferredFont(forTextStyle: .footnote)
        case .caption: return .preferredFont(forTextStyle: .caption1)
        default: return .preferredFont(forTextStyle: .body)
        }
    }
}

/// The app's text colours. `onDark`: on the camera picture, a map or a video, which are dark
/// whatever the mode; `onAccent`: on an amber fill.
enum TextTone {
    case primary, secondary, tertiary, accent, info, positive, warning, danger, onAccent, onDark, onDarkSecondary

    var color: Color {
        switch self {
        case .primary: return .appText
        case .secondary: return .appSecondaryText
        case .tertiary: return .appSecondaryText.opacity(0.6)
        case .accent: return .appAccent
        case .info: return .appInfo
        case .positive: return .green
        case .warning: return .orange
        case .danger: return .appDanger
        case .onAccent: return .appOnAccent
        case .onDark: return .white
        case .onDarkSecondary: return .white.opacity(0.6)
        }
    }

    var uiColor: UIColor {
        switch self {
        case .primary: return .appText
        case .secondary: return .appSecondaryText
        case .tertiary: return UIColor.appSecondaryText.withAlphaComponent(0.6)
        case .accent: return .appAccent
        case .info: return .appInfo
        case .positive: return .systemGreen
        case .warning: return .systemOrange
        case .danger: return .appDanger
        case .onAccent: return .appOnAccent
        case .onDark: return .white
        case .onDarkSecondary: return UIColor.white.withAlphaComponent(0.6)
        }
    }
}

extension View {
    func textFont(_ style: TextStyle) -> some View { font(style.font) }
    func textTone(_ tone: TextTone) -> some View { foregroundStyle(tone.color) }
    func textStyle(_ style: TextStyle, _ tone: TextTone = .primary) -> some View {
        font(style.font).foregroundStyle(tone.color)
    }
}

extension Text {
    /// The same for a Text drawn into a Canvas, which takes a Text, not a View.
    func textStyle(_ style: TextStyle, _ tone: TextTone) -> Text { font(style.font).foregroundColor(tone.color) }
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
    var body: some View { Text(text).textFont(.heading).padding(.top, 10) }
}

/// One number with what it is, and optionally a word on how to read it.
struct NumberTile: View {
    let value: String
    let label: String
    var hint: String?

    var body: some View {
        VStack(spacing: 2) {
            Text(value).textFont(.heading).monospacedDigit().lineLimit(1).minimumScaleFactor(0.6)
            Text(label).textStyle(.tiny, .secondary).lineLimit(1).minimumScaleFactor(0.8)
            if let hint = hint {
                Text(hint).textStyle(.tiny, .tertiary).lineLimit(1).minimumScaleFactor(0.7)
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
                        Text(row.value).textTone(.secondary).monospacedDigit().multilineTextAlignment(.trailing)
                    }
                    .textFont(.label)
                    if let note = row.note {
                        Text(note).textStyle(.detail, .secondary).fixedSize(horizontal: false, vertical: true)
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
        Label(text, systemImage: "exclamationmark.triangle").textStyle(.detail, .warning)
            .fixedSize(horizontal: false, vertical: true)
    }
}

/// What the measurements found about a value of the pipeline, as one or two words.
struct FindingBadge: View {
    let finding: Tuning.Finding

    var body: some View {
        Text(finding.label)
            .textFont(.badge)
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
                    Text(section.title).textStyle(.labelStrong, .primary)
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
            .textFont(.title)
            Text(main).textFont(.label).fixedSize(horizontal: false, vertical: true)
            if !rest.isEmpty {
                if showingAll {
                    ForEach(Array(rest.enumerated()), id: \.offset) { _, reason in
                        HStack(alignment: .firstTextBaseline, spacing: 6) {
                            Text("•")
                            Text(reason).frame(maxWidth: .infinity, alignment: .leading).fixedSize(horizontal: false, vertical: true)
                        }
                        .textFont(.label)
                    }
                }
                Button(showingAll ? "Less" : "\(rest.count) more reason\(rest.count == 1 ? "" : "s")") { showingAll.toggle() }
                    .textFont(.label)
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
