//
//  ROSBridgeClient.swift
//  PhoneVIO: ROS 2 bridge (ROSBridge), live part
//
//  A rosbridge client (rosbridge protocol v2: JSON over WebSocket) that connects to
//  rosbridge_server on a laptop (`ros2 launch rosbridge_server rosbridge_websocket_launch.xml`,
//  port 9090) and publishes the live topics there, so they are real ROS 2 topics on the
//  laptop (ros2 topic echo, RViz2, rosbag2). Built on URLSessionWebSocketTask. New code,
//  written from the rosbridge protocol spec.
//
//  Ops sent:  advertise {topic, type "pkg/msg/Type", latch (true for /tf_static and
//             /map_points: rosbridge then offers them transient local), queue_size}, publish
//             {topic, msg} with the message as JSON (ROSJSON.swift; uint8[] as base64).
//  Ops read:  status (logged); everything else from the server is ignored.
//  After a lost connection it reconnects every reconnectDelayS and advertises again, then
//  sends the latched messages again. While more than maxQueuedBytes wait to be sent,
//  messages are dropped (/tf_static never). disconnect() also ends the URLSession, which
//  holds its delegate (this object) strongly until then.
//

import Foundation

final class ROSBridgeClient: NSObject, ROSLiveSink, URLSessionWebSocketDelegate {
    struct Options {
        var reconnectDelayS = 2.0
        var maxQueuedBytes = 4 << 20
        var pingIntervalS = 5.0
        var queueSize = 10
    }

    enum State: Equatable { case disconnected, connecting, connected }

    let url: URL
    let options: Options
    /// Log lines. Called on the client's queue.
    var onLog: ((String) -> Void)?
    var onStateChanged: ((State) -> Void)?

    private let queue = DispatchQueue(label: "phonevio.rosbridge", qos: .utility)
    /// Made on connect, ended on disconnect (a URLSession keeps its delegate alive).
    private var session: URLSession?
    private var task: URLSessionWebSocketTask?
    private var wanted = false
    private var state = State.disconnected
    private var topics: [ROSLiveTopic] = []
    private var latchedJSON: [String: String] = [:]
    private var queuedBytes = 0
    private var pingTimer: DispatchSourceTimer?
    private(set) var sentCount = 0
    private(set) var droppedCount = 0

    /// `url`: e.g. ws://192.168.1.20:9090
    init(url: URL, options: Options = Options()) {
        self.url = url
        self.options = options
        super.init()
    }

    func connect() {
        queue.async {
            self.wanted = true
            if self.task == nil { self.open() }
        }
    }

    func disconnect() {
        queue.async {
            self.wanted = false
            self.close(reason: "disconnect")
            self.session?.finishTasksAndInvalidate()
            self.session = nil
        }
    }

    var currentState: State { queue.sync { state } }
    func statistics() -> (sent: Int, dropped: Int) { queue.sync { (sentCount, droppedCount) } }

    // MARK: ROSLiveSink

    func advertise(_ topics: [ROSLiveTopic]) {
        queue.async {
            for t in topics where !self.topics.contains(t) {
                self.topics.append(t)
                if self.state == .connected { self.sendAdvertise(t) }
            }
        }
    }

    func publish(_ topic: ROSLiveTopic, stampNs: Int64, message: ROSLiveMessage) {
        queue.async {
            if !topic.latched && self.state != .connected { return }
            if topic != .tfStatic && self.queuedBytes > self.options.maxQueuedBytes { self.droppedCount += 1; return }
            let text = ROSBridgeClient.publishText(topic: topic.name, message: message)
            if topic.latched { self.latchedJSON[topic.name] = text }
            if self.state == .connected { self.send(text) }
        }
    }

    /// {"op":"publish","topic":...,"msg":{...}}
    static func publishText(topic: String, message: ROSLiveMessage) -> String {
        var s = "{\"op\":\"publish\",\"topic\":"
        ROSJSON.writeString(topic, into: &s)
        s += ",\"msg\":"
        message.rosJSON().write(into: &s)
        s += "}"
        return s
    }

    // MARK: Connection

    private func log(_ s: String) { onLog?("rosbridge: " + s) }

    private func setState(_ s: State) {
        guard s != state else { return }
        state = s
        onStateChanged?(s)
    }

    private func open() {
        if session == nil {
            let oq = OperationQueue()
            oq.maxConcurrentOperationCount = 1
            oq.underlyingQueue = queue
            session = URLSession(configuration: .default, delegate: self, delegateQueue: oq)
        }
        let t = session!.webSocketTask(with: url)
        t.maximumMessageSize = 16 << 20
        task = t
        setState(.connecting)
        t.resume()
        receive(t)
    }

    private func close(reason: String) {
        pingTimer?.cancel(); pingTimer = nil
        if let t = task {
            t.cancel(with: .normalClosure, reason: nil)
            task = nil
        }
        queuedBytes = 0
        if state != .disconnected { log("closed (\(reason))") }
        setState(.disconnected)
    }

    private func lost(_ t: URLSessionTask, _ reason: String) {
        guard t === task else { return }
        close(reason: reason)
        guard wanted else { return }
        queue.asyncAfter(deadline: .now() + options.reconnectDelayS) {
            if self.wanted && self.task == nil { self.open() }
        }
    }

    func urlSession(_ session: URLSession, webSocketTask: URLSessionWebSocketTask, didOpenWithProtocol protocol: String?) {
        guard webSocketTask === task else { return }
        log("connected to \(url.absoluteString)")
        setState(.connected)
        for t in topics { sendAdvertise(t) }
        for t in topics where t.latched { if let j = latchedJSON[t.name] { send(j) } }
        let timer = DispatchSource.makeTimerSource(queue: queue)
        timer.schedule(deadline: .now() + options.pingIntervalS, repeating: options.pingIntervalS)
        timer.setEventHandler { [weak self, weak webSocketTask] in
            guard let self = self, let ws = webSocketTask else { return }
            ws.sendPing { error in
                if let error = error { self.queue.async { self.lost(ws, "ping: \(error.localizedDescription)") } }
            }
        }
        timer.resume()
        pingTimer = timer
    }

    func urlSession(_ session: URLSession, webSocketTask: URLSessionWebSocketTask, didCloseWith closeCode: URLSessionWebSocketTask.CloseCode,
                    reason: Data?) {
        lost(webSocketTask, "closed by the server, code \(closeCode.rawValue)")
    }

    func urlSession(_ session: URLSession, task: URLSessionTask, didCompleteWithError error: Error?) {
        lost(task, error.map { $0.localizedDescription } ?? "ended")
    }

    private func receive(_ t: URLSessionWebSocketTask) {
        t.receive { [weak self] result in
            guard let self = self else { return }
            self.queue.async {
                guard t === self.task else { return }
                switch result {
                case .failure(let e):
                    self.lost(t, e.localizedDescription)
                case .success(let m):
                    if case .string(let s) = m { self.handle(s) }
                    self.receive(t)
                }
            }
        }
    }

    private func handle(_ s: String) {
        guard let obj = (try? JSONSerialization.jsonObject(with: Data(s.utf8))) as? [String: Any] else { return }
        if obj["op"] as? String == "status" {
            log("server \(obj["level"] as? String ?? "status"): \(obj["msg"] as? String ?? "")")
        }
    }

    // MARK: Sending

    private func sendAdvertise(_ t: ROSLiveTopic) {
        var s = "{\"op\":\"advertise\",\"id\":"
        ROSJSON.writeString("advertise:" + t.name, into: &s)
        s += ",\"topic\":"
        ROSJSON.writeString(t.name, into: &s)
        s += ",\"type\":"
        ROSJSON.writeString(t.schemaName, into: &s)
        s += ",\"latch\":\(t.latched ? "true" : "false"),\"queue_size\":\(options.queueSize)}"
        send(s)
    }

    private func send(_ text: String) {
        guard let t = task else { return }
        let n = text.utf8.count
        queuedBytes += n
        sentCount += 1
        t.send(.string(text)) { [weak self] error in
            guard let self = self else { return }
            self.queue.async {
                guard t === self.task else { return }
                self.queuedBytes -= n
                if let error = error { self.lost(t, "send: \(error.localizedDescription)") }
            }
        }
    }
}
