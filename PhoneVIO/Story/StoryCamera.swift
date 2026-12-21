//
//  StoryCamera.swift
//  PhoneVIO
//
//  The 3D view of "How Our VIO works": an orbit camera around a target, projected by hand with
//  simd, the film's own camera per chapter, and the turn and zoom the person adds with a finger.
//

import CoreGraphics
import simd

/// What a finger adds to the film's own camera (chapters 4 to 7 and 9).
struct StoryViewOffset: Equatable {
    var turn = 0.0        // degrees
    var tilt = 0.0        // degrees
    var zoom = 1.0        // 0.6 ... 2

    static let none = StoryViewOffset()
}

struct StoryCamera {
    var turn: Double          // degrees about the up axis; 0: looking along -z
    var tilt: Double          // degrees above the floor
    var distance: Double      // m
    var target: SIMD3<Double>
    var fov: Double = 36      // degrees, across the shorter side of the stage
    var lift = 0.0            // share of the stage's height the picture is moved up (room for a panel under it)

    static func mix(_ a: StoryCamera, _ b: StoryCamera, _ s: Double) -> StoryCamera {
        StoryCamera(turn: a.turn + (b.turn - a.turn) * s, tilt: a.tilt + (b.tilt - a.tilt) * s,
                    distance: a.distance + (b.distance - a.distance) * s, target: a.target + (b.target - a.target) * s,
                    fov: a.fov + (b.fov - a.fov) * s, lift: a.lift + (b.lift - a.lift) * s)
    }

    /// With what a finger added: turn and tilt added (tilt held within 5 to 85 degrees), distance divided by the zoom.
    func adding(_ o: StoryViewOffset) -> StoryCamera {
        var c = self
        c.turn += o.turn
        c.tilt = min(85, max(5, c.tilt + o.tilt))
        c.distance /= o.zoom
        return c
    }

    func projector(in size: CGSize, origin: CGPoint = .zero) -> StoryProjector {
        let r = turn * .pi / 180, e = tilt * .pi / 180
        let back = SIMD3(cos(e) * sin(r), sin(e), cos(e) * cos(r))
        let eye = target + distance * back
        let forward = -back
        let right = simd_normalize(simd_cross(forward, SIMD3(0, 1, 0)))
        let up = simd_cross(right, forward)
        let short = Double(min(size.width, size.height * 1.25))
        let f = 0.5 * short / tan(fov * .pi / 360)
        return StoryProjector(eye: eye, right: right, up: up, forward: forward, focal: f,
                              centre: CGPoint(x: origin.x + size.width / 2, y: origin.y + size.height * (0.5 - lift)))
    }
}

struct StoryProjector {
    let eye, right, up, forward: SIMD3<Double>
    let focal: Double
    let centre: CGPoint

    /// Where X is drawn, and its depth (m in front of the eye); nil behind the eye.
    func project(_ X: SIMD3<Double>) -> (point: CGPoint, depth: Double)? {
        let d = X - eye
        let z = simd_dot(d, forward)
        guard z > 0.05 else { return nil }
        let x = simd_dot(d, right), y = simd_dot(d, up)
        return (CGPoint(x: centre.x + focal * x / z, y: centre.y - focal * y / z), z)
    }

    func point(_ X: SIMD3<Double>) -> CGPoint? { project(X)?.point }

    /// Points per metre at depth z.
    func scale(at z: Double) -> Double { focal / max(z, 0.05) }
}

extension StoryCamera {
    static let room = StoryWorld.centre.with(y: 1.0)

    /// The film's own camera at film time t, the last 0.6 s of a chapter blending into the next.
    static func film(_ t: Double, world: StoryWorld?) -> StoryCamera {
        let c = StoryScript.beatChapter(at: t)
        let timing = StoryScript.beats[c]
        let own = chapterCamera(c, t - timing.start, world: world)
        let blend = 0.6
        let end = timing.start + timing.duration
        if c + 1 < StoryScript.beats.count && t > end - blend {
            let next = chapterCamera(c + 1, 0, world: world)
            return mix(own, next, StoryDraw.ease((t - (end - blend)) / blend))
        }
        return own
    }

    /// Chapter c's camera, `tau` seconds into it.
    static func chapterCamera(_ c: Int, _ tau: Double, world: StoryWorld?) -> StoryCamera {
        switch c {
        case 0, 1, 2:
            return StoryCamera(turn: 35, tilt: 30, distance: 9, target: room)
        case 3:
            // Close to the first two pictures for the start of the map, then out; tilting up while the path grows.
            let s = StoryDraw.ease((tau - 10) / 4.5)
            let wide = StoryCamera(turn: 40, tilt: 35 + 25 * s, distance: 9, target: room)
            guard let w = world else { return wide }
            let p0 = StoryStage.odometryPlace(w.position[0], scale: StoryWorld.unitScale)
            let close = StoryCamera(turn: 100, tilt: 58, distance: 1.3, target: p0 + 0.22 * (StoryWorld.centre - p0) + SIMD3(0, 0, 0.04))
            return mix(close, wide, StoryDraw.ease((tau - 6) / 2.5))
        case 4:
            return StoryCamera(turn: 40, tilt: 45, distance: 9, target: room, lift: 0.13)
        case 5:
            // A little low on the stage, so the matrix at the top left sits clear of the path.
            return StoryCamera(turn: 25, tilt: 50, distance: 9.5, target: room, lift: -0.07)
        case 6, 7:
            let start = StoryCamera(turn: 25, tilt: 50, distance: 9.5, target: room, lift: -0.07)
            let seam = seamCamera(world)
            if c == 7 { return seam }
            return mix(start, seam, StoryDraw.ease((tau - 0.5) / 3))
        default:
            // The whole room while the colours come in, then lower and closer, turning to a view
            // across the table at about 35 degrees from its long side by the still (6 s), where
            // the table and chairs read best; turning on slowly after that.
            let last = seamCamera(world)
            let wide = StoryCamera(turn: last.turn, tilt: 35, distance: 8.5, target: room)
            let near = StoryCamera(turn: 35, tilt: 40, distance: 6.4, target: SIMD3(0, 0.5, 0.1))
            var cam = mix(wide, near, StoryDraw.ease((tau - 1.8) / 4))
            let x = tau - 6
            cam.turn += x <= 0 ? 0 : x < 1 ? 8 * x * x / 2 : 8 * (x - 0.5)
            return cam
        }
    }

    /// Looking at the loop's seam (the first pair of pictures seen twice) from 6 m.
    static func seamCamera(_ world: StoryWorld?) -> StoryCamera {
        guard let w = world, let pair = w.loopPairs.first else {
            return StoryCamera(turn: 70, tilt: 45, distance: 6, target: room)
        }
        let seam = 0.5 * (w.pathPoint(pair.a, .fitted) + w.pathPoint(pair.b, .fitted))
        let turn = atan2(seam.x, seam.z) * 180 / .pi
        return StoryCamera(turn: turn, tilt: 42, distance: 6, target: SIMD3(seam.x * 0.6, 1.0, seam.z * 0.6))
    }
}

extension SIMD3 where Scalar == Double {
    func with(y: Double) -> SIMD3<Double> { SIMD3(x, y, z) }
}
