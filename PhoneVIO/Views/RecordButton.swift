//
//  RecordButton.swift
//  PhoneVIO
//
//  The record button of the camera page: a white ring around an amber disc. While recording,
//  the disc becomes a rounded square and an amber arc runs once around the ring each minute.
//  Before the odometry is ready it is dimmed: a tap does nothing then, a long press records
//  anyway. Stopping always takes a tap.
//

import UIKit

class RecordButton: UIView {
    private let ringWidth: CGFloat = 4
    private let gap: CGFloat = 4
    private let squareSide: CGFloat = 0.42      // of the disc's diameter
    private let squareRadius: CGFloat = 0.22     // of the square's side

    private let ring = CAShapeLayer()
    private let progress = CAShapeLayer()
    private let disc = CALayer()
    private var recording = false
    private var callback: ((Bool) -> Void)?

    /// Whether a tap starts a recording.
    var ready = true { didSet { showState(animated: true) } }

    override init(frame: CGRect) {
        super.init(frame: frame)
        setUp()
    }

    required init?(coder: NSCoder) {
        super.init(coder: coder)
        setUp()
    }

    func setCallback(callback: @escaping (Bool) -> Void) {
        self.callback = callback
    }

    private func setUp() {
        backgroundColor = .clear
        ring.fillColor = UIColor.clear.cgColor
        ring.lineWidth = ringWidth
        progress.fillColor = UIColor.clear.cgColor
        progress.lineWidth = ringWidth
        progress.lineCap = .round
        progress.strokeEnd = 0
        layer.addSublayer(ring)
        layer.addSublayer(disc)
        layer.addSublayer(progress)

        addGestureRecognizer(UITapGestureRecognizer(target: self, action: #selector(tapped)))
        let hold = UILongPressGestureRecognizer(target: self, action: #selector(held(_:)))
        hold.minimumPressDuration = 0.8
        addGestureRecognizer(hold)
        isAccessibilityElement = true
        accessibilityTraits = .button
        applyColours()
    }

    /// The same in light and dark: the button sits on the camera picture.
    private func applyColours() {
        ring.strokeColor = UIColor.white.cgColor
        progress.strokeColor = UIColor.appAccentFill.cgColor
        disc.backgroundColor = UIColor.appAccentFill.cgColor
    }

    override func layoutSubviews() {
        super.layoutSubviews()
        let side = min(bounds.width, bounds.height)
        let centre = CGPoint(x: bounds.midX, y: bounds.midY)
        let radius = side / 2 - ringWidth / 2
        // From the top, clockwise.
        let circle = UIBezierPath(arcCenter: centre, radius: radius, startAngle: -.pi / 2, endAngle: 1.5 * .pi, clockwise: true).cgPath
        ring.path = circle
        progress.path = circle
        CATransaction.begin()
        CATransaction.setDisableActions(true)
        disc.position = centre
        showState(animated: false)
        CATransaction.commit()
    }

    private var discDiameter: CGFloat { min(bounds.width, bounds.height) - 2 * (ringWidth + gap) }

    @objc private func tapped() {
        if !recording && !ready { return }
        toggle()
    }

    /// Held down while not ready: the person wants the recording anyway.
    @objc private func held(_ press: UILongPressGestureRecognizer) {
        if press.state == .began && !recording && !ready { toggle() }
    }

    /// Puts the button back without telling the page, for a recording that could not start.
    func showStopped() {
        guard recording else { return }
        recording = false
        showState(animated: true)
    }

    private func toggle() {
        recording.toggle()
        UIImpactFeedbackGenerator(style: .medium).impactOccurred()
        showState(animated: true)
        callback?(recording)
    }

    private func showState(animated: Bool) {
        let diameter = discDiameter
        guard diameter > 0 else { return }
        let side = recording ? diameter * squareSide : diameter
        let corner = recording ? side * squareRadius : side / 2
        let dimmed = !ready && !recording

        CATransaction.begin()
        CATransaction.setAnimationDuration(animated ? 0.18 : 0)
        CATransaction.setDisableActions(!animated)
        CATransaction.setAnimationTimingFunction(CAMediaTimingFunction(name: .easeInEaseOut))
        disc.bounds = CGRect(x: 0, y: 0, width: side, height: side)
        disc.cornerRadius = corner
        disc.opacity = dimmed ? 0.35 : 1
        ring.opacity = recording ? 0.35 : (dimmed ? 0.6 : 1)
        CATransaction.commit()

        if recording {
            if progress.animation(forKey: "minute") == nil {
                let minute = CABasicAnimation(keyPath: "strokeEnd")
                minute.fromValue = 0
                minute.toValue = 1
                minute.duration = 60
                minute.repeatCount = .infinity
                progress.add(minute, forKey: "minute")
            }
            progress.opacity = 1
        } else {
            progress.removeAnimation(forKey: "minute")
            progress.opacity = 0
        }

        accessibilityLabel = recording ? "Stop recording" : "Record"
        accessibilityHint = dimmed ? "Not ready yet. Hold to record anyway." : nil
    }
}
