//
//  PrerollRecorder.swift
//  PhoneVIO
//
//  What the camera and the IMU deliver before the recording starts, kept so that the pass
//  over a finished recording can start where the live odometry started: the live one runs
//  from the moment the recording screen opens, and the full pass must not have less to
//  work from than the preview had.
//
//  Written in pieces of `pieceSeconds`, each a folder like a recording (rgb.mp4 at the
//  size the passes track at, odometry.csv with the camera's own intrinsics, imu.csv; no
//  depth). Pieces flow out at the back: whatever lies more than
//  `longest` seconds back, and whatever lies before the frame the live odometry still
//  builds on (`LiveOdometry.neededSince`: where the current map started, or without a map
//  the oldest frame a new one could start from). When the recording starts, the pieces
//  left are moved into the recording's folder as preroll/000, preroll/001, ...
//
//  Frames come in on the main thread, IMU samples on the motion queue.
//
import Foundation
import CoreGraphics
import CoreMotion

final class PrerollRecorder {
    let pieceSeconds = 5.0
    let longest = 60.0            // s; older pieces always flow out
    // s kept while the live odometry has no map before the recording: the live map starts with
    // the recording in this app (LiveGuidance.startLog), so before it there is nothing that says
    // which frames a map would build on. 10 s: two pieces and the one being written, about what
    // recordings made with a live map before the record button kept (8.7 s, ae44866562).
    let withoutMap = 10.0
    let margin = 2.0              // s kept before the frame the odometry still needs: for the full pass's tracker to start
    // The video is stored smaller: the camera image made smaller by a whole factor to about
    // `workingRows` rows. The pass works at 240 rows (since 1 Dec 2026); a full-size second
    // encoding would cost the main thread and memory that the recording needs.
    let workingRows = 480
    private var videoRows = 480

    private struct Piece {
        let directory: URL
        let encoder: DatasetEncoder
        var first: Double         // camera time stamps of its first and last frame
        var last: Double
        var closed = false
        let written = DispatchGroup()   // left once its video is complete
    }

    private let staging: URL
    private var pieces: [Piece] = []      // main thread; the last one is being written while `active`
    private var active = false            // main thread
    private var imageSize: CGSize?
    private var fpsDivider = 2
    private var count = 0
    private let imuLock = NSLock()
    private var imuTarget: DatasetEncoder?   // under imuLock
    private let files = DispatchQueue(label: "prerollFiles", qos: .utility)

    init() {
        staging = FileManager.default.urls(for: .cachesDirectory, in: .userDomainMask)[0]
            .appendingPathComponent("preroll", isDirectory: true)
    }

    /// Starts keeping frames. At most 30 frames a second are kept: the full pass takes no more.
    func start(imageSize: CGSize, fpsDivider: Int) {
        discard()
        try? FileManager.default.removeItem(at: staging)   // left over from a screen that ended abruptly
        self.imageSize = imageSize
        self.fpsDivider = max(fpsDivider, 2)
        let rows = Int(imageSize.height)
        videoRows = rows / max(1, rows / workingRows)
        active = true
    }

    /// Every camera frame before the recording; `neededSince` from the live odometry.
    func add(frame: CameraFrame, neededSince: Double?) {
        guard active, let imageSize = imageSize else { return }
        let t = frame.timestamp
        if pieces.isEmpty || t - pieces[pieces.count - 1].first >= pieceSeconds {
            closeCurrent()
            let directory = staging.appendingPathComponent(String(format: "%06d", count), isDirectory: true)
            count += 1
            let piece = Piece(directory: directory,
                              encoder: DatasetEncoder(imageSize: imageSize, directory: directory, videoRows: videoRows,
                                                      fpsDivider: fpsDivider),
                              first: t, last: t)
            piece.written.enter()
            pieces.append(piece)
            imuLock.lock()
            imuTarget = piece.encoder
            imuLock.unlock()
            dropUnneeded(now: t, neededSince: neededSince)
        }
        pieces[pieces.count - 1].encoder.add(frame: frame)
        pieces[pieces.count - 1].last = t
    }

    func add(accelerometer data: CMAccelerometerData) {
        imuLock.lock()
        imuTarget?.addRawAccelerometer(data: data)
        imuLock.unlock()
    }

    func add(gyro data: CMGyroData) {
        imuLock.lock()
        imuTarget?.addRawGyroscope(data: data)
        imuLock.unlock()
    }

    /// The recording starts: no more frames are kept, and the pieces still needed go into
    /// `recording`/preroll once they are written (preroll.partial until then). Returns the
    /// time stamp of the first frame kept, nil if none.
    @discardableResult
    func handOver(to recording: URL, neededSince: Double?) -> Double? {
        guard active else { return nil }
        active = false
        closeCurrent()
        dropUnneeded(now: pieces.last?.last ?? 0, neededSince: neededSince)
        let kept = pieces
        pieces = []
        guard !kept.isEmpty else { return nil }
        let partial = recording.appendingPathComponent("preroll.partial", isDirectory: true)
        let final = recording.appendingPathComponent("preroll", isDirectory: true)
        files.async {
            let fm = FileManager.default
            try? fm.createDirectory(at: partial, withIntermediateDirectories: true)
            for (i, piece) in kept.enumerated() {
                _ = piece.written.wait(timeout: .now() + 10)
                try? fm.moveItem(at: piece.directory, to: partial.appendingPathComponent(String(format: "%03d", i)))
            }
            try? fm.moveItem(at: partial, to: final)
            try? fm.removeItem(at: self.staging)
        }
        return kept.first?.first
    }

    /// The screen closes without a recording (or after one): nothing is kept.
    func discard() {
        active = false
        closeCurrent()
        let old = pieces
        pieces = []
        let staging = self.staging
        files.async {
            for piece in old { _ = piece.written.wait(timeout: .now() + 10) }
            try? FileManager.default.removeItem(at: staging)
        }
    }

    /// The piece being written is closed: no more frames or IMU samples go into it.
    private func closeCurrent() {
        imuLock.lock()
        imuTarget = nil
        imuLock.unlock()
        guard let piece = pieces.last, !piece.closed else { return }
        pieces[pieces.count - 1].closed = true
        let encoder = piece.encoder, written = piece.written
        // Off the main thread: closing waits for the frames still being encoded.
        files.async { encoder.wrapUp { written.leave() } }
    }

    /// Pieces that end before what is still needed flow out (all but the one being written).
    private func dropUnneeded(now: Double, neededSince: Double?) {
        var cut = now - longest
        if let needed = neededSince { cut = max(cut, needed - margin) } else { cut = max(cut, now - withoutMap) }
        while pieces.count > 1 && pieces[0].last < cut {
            let piece = pieces.removeFirst()
            files.async {
                _ = piece.written.wait(timeout: .now() + 10)
                try? FileManager.default.removeItem(at: piece.directory)
            }
        }
    }
}
