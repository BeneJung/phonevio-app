//
//  FoxgloveServer.swift
//  PhoneVIO: ROS 2 bridge (ROSBridge), live part
//
//  A Foxglove WebSocket server on the phone (protocol "foxglove.websocket.v1",
//  https://github.com/foxglove/ws-protocol), so that Foxglove on a laptop in the same Wi-Fi
//  opens ws://<phone>:8765 and shows the live topics. Messages go as ROS 2 CDR with their
//  ros2msg definitions, so no ROS is needed on either side. Built on Network.framework
//  (NWListener with NWProtocolWebSocket). New code, written from the protocol spec.
//
//  What it does:
//    server -> client  serverInfo (capability "time"), advertise (one channel per topic,
//                      encoding cdr, schemaEncoding ros2msg), status, binary messageData
//                      (opcode 1) and time (opcode 2)
//    client -> server  subscribe, unsubscribe; anything else gets a warning status
//  Several clients at once; each gets only what it subscribed to. Latched topics
//  (/tf_static, /map_points) are sent at once on subscribe. A client that cannot keep up
//  (more than maxQueuedBytes not yet handed to the network) misses messages until it has
//  caught up; /tf_static is never dropped. One subscription per channel and client (spec).
//  A connection without a finished handshake after handshakeTimeoutS is closed, and one
//  whose handshake was refused (no foxglove.websocket.v1 subprotocol) is closed at once.
//
//  All state lives on one serial queue; the ROSLiveSink calls hop onto it.
//

import Foundation
import Network

final class FoxgloveServer: ROSLiveSink {
    struct Options {
        var port: UInt16 = 8765
        var name = "PhoneVIO"
        /// Per client: bytes queued for sending above which messages are dropped.
        var maxQueuedBytes = 8 << 20
        /// Send "time" (opcode 2) with the latest message time, at most every timeInterval s of message time.
        var sendTime = true
        var timeIntervalS = 0.1
        /// A connection that has not finished the WebSocket handshake by then is closed
        /// (e.g. a TCP connect without a request; otherwise it would be kept forever).
        var handshakeTimeoutS = 10.0
    }

    static let subprotocol = "foxglove.websocket.v1"

    let options: Options
    /// Log lines (connections, errors). Called on the server's queue.
    var onLog: ((String) -> Void)?
    /// Number of connected clients, after every change. Called on the server's queue.
    var onClientsChanged: ((Int) -> Void)?
    /// The listener failed (e.g. the port is in use); the server is stopped. On the server's queue.
    var onFailure: ((Error) -> Void)?

    private let queue = DispatchQueue(label: "phonevio.foxglove", qos: .utility)
    private var listener: NWListener?
    private let sessionId = UUID().uuidString

    private struct Channel {
        let id: UInt32
        let topic: ROSLiveTopic
    }
    private var channels: [Channel] = []
    private var channelByTopic: [String: UInt32] = [:]
    /// Last CDR of latched topics, by channel id.
    private var latest: [UInt32: (ns: Int64, cdr: Data)] = [:]
    private var lastTimeNs: Int64?

    private final class Client {
        let id: Int
        let conn: NWConnection
        var ready = false
        /// subscription id -> channel id
        var subs: [UInt32: UInt32] = [:]
        var queuedBytes = 0
        var dropped = 0
        var sent = 0
        init(id: Int, conn: NWConnection) { self.id = id; self.conn = conn }
        var name: String { "client \(id) (\(conn.endpoint))" }
    }
    private var clients: [Int: Client] = [:]
    private var nextClientId = 1

    init(options: Options = Options()) {
        self.options = options
    }

    // MARK: Start and stop

    func start() throws {
        let ws = NWProtocolWebSocket.Options()
        ws.autoReplyPing = true
        ws.maximumMessageSize = 1 << 20  // incoming (client ops are small)
        ws.setClientRequestHandler(queue) { subprotocols, _ in
            if subprotocols.contains(FoxgloveServer.subprotocol) {
                return NWProtocolWebSocket.Response(status: .accept, subprotocol: FoxgloveServer.subprotocol)
            }
            return NWProtocolWebSocket.Response(status: .reject, subprotocol: nil)
        }
        let params = NWParameters(tls: nil)
        params.allowLocalEndpointReuse = true
        params.defaultProtocolStack.applicationProtocols.insert(ws, at: 0)
        guard let port = NWEndpoint.Port(rawValue: options.port) else { throw NWError.posix(.EINVAL) }
        let l = try NWListener(using: params, on: port)
        l.stateUpdateHandler = { [weak self] state in
            guard let self = self else { return }
            switch state {
            case .ready: self.log("listening on port \(self.options.port) (\(FoxgloveServer.localAddresses().joined(separator: ", ")))")
            case .failed(let e):
                self.log("listener failed: \(e)")
                l.cancel()
                self.listener = nil
                self.onFailure?(e)
            default: break
            }
        }
        l.newConnectionHandler = { [weak self] conn in self?.accept(conn) }
        l.start(queue: queue)
        listener = l
    }

    func stop() {
        queue.async {
            self.listener?.cancel()
            self.listener = nil
            for c in self.clients.values {  // close frame, then cancel
                let meta = NWProtocolWebSocket.Metadata(opcode: .close)
                meta.closeCode = .protocolCode(.goingAway)
                let ctx = NWConnection.ContentContext(identifier: "close", metadata: [meta])
                c.conn.send(content: nil, contentContext: ctx, isComplete: true,
                            completion: .contentProcessed { [conn = c.conn] _ in conn.cancel() })
            }
            self.clients = [:]
            self.onClientsChanged?(0)
        }
    }

    /// Connected clients (read on any thread; a snapshot). Not from onLog/onClientsChanged
    /// (they run on the server's queue).
    var clientCount: Int { queue.sync { readyCount } }

    private var readyCount: Int { clients.values.filter { $0.ready }.count }

    /// Clients with at least one subscription.
    var subscribedClientCount: Int { queue.sync { clients.values.filter { !$0.subs.isEmpty }.count } }

    /// Per client: messages sent and dropped (a snapshot).
    func clientStatistics() -> [(name: String, sent: Int, dropped: Int)] {
        queue.sync { clients.values.sorted { $0.id < $1.id }.map { ($0.name, $0.sent, $0.dropped) } }
    }

    /// The device's IPv4 addresses on Wi-Fi / Ethernet (en*), for showing "ws://<address>:8765".
    static func localAddresses() -> [String] {
        var out: [String] = []
        var ifaddr: UnsafeMutablePointer<ifaddrs>?
        guard getifaddrs(&ifaddr) == 0, let first = ifaddr else { return out }
        defer { freeifaddrs(ifaddr) }
        for p in sequence(first: first, next: { $0.pointee.ifa_next }) {
            let ifa = p.pointee
            guard let sa = ifa.ifa_addr, sa.pointee.sa_family == UInt8(AF_INET),
                  (ifa.ifa_flags & UInt32(IFF_UP)) != 0, (ifa.ifa_flags & UInt32(IFF_LOOPBACK)) == 0 else { continue }
            let name = String(cString: ifa.ifa_name)
            guard name.hasPrefix("en") else { continue }
            var host = [CChar](repeating: 0, count: Int(NI_MAXHOST))
            if getnameinfo(sa, socklen_t(sa.pointee.sa_len), &host, socklen_t(host.count), nil, 0, NI_NUMERICHOST) == 0 {
                out.append(String(cString: host))
            }
        }
        return out
    }

    // MARK: ROSLiveSink

    func advertise(_ topics: [ROSLiveTopic]) {
        queue.async {
            var added: [Channel] = []
            for t in topics where self.channelByTopic[t.name] == nil {
                let ch = Channel(id: UInt32(self.channels.count + 1), topic: t)
                self.channels.append(ch)
                self.channelByTopic[t.name] = ch.id
                added.append(ch)
            }
            if !added.isEmpty {
                for c in self.clients.values where c.ready { self.sendAdvertise(c, added) }
            }
        }
    }

    func publish(_ topic: ROSLiveTopic, stampNs: Int64, message: ROSLiveMessage) {
        queue.async {
            guard let chId = self.channelByTopic[topic.name] else { return }
            if self.options.sendTime { self.maybeSendTime(stampNs) }
            let targets = self.clients.values.filter { c in c.ready && c.subs.values.contains(chId) }
            if targets.isEmpty && !topic.latched { return }  // nobody listens: skip the encoding
            let cdr = message.cdr(capacity: 512)
            if topic.latched { self.latest[chId] = (stampNs, cdr) }
            for c in targets {
                for (subId, ch) in c.subs where ch == chId {
                    self.sendMessage(c, subId: subId, ns: stampNs, cdr: cdr, droppable: topic != .tfStatic)
                }
            }
        }
    }

    // MARK: Connections

    private func log(_ s: String) { onLog?("foxglove: " + s) }

    private func accept(_ conn: NWConnection) {
        let c = Client(id: nextClientId, conn: conn)
        nextClientId += 1
        clients[c.id] = c
        conn.stateUpdateHandler = { [weak self, weak c] state in
            guard let self = self, let c = c else { return }
            switch state {
            case .ready:
                // A refused handshake (wrong or no subprotocol) still ends in .ready: close it.
                let ws = c.conn.metadata(definition: NWProtocolWebSocket.definition) as? NWProtocolWebSocket.Metadata
                guard ws?.selectedSubprotocol == FoxgloveServer.subprotocol else {
                    self.log("\(c.name) refused: no \(FoxgloveServer.subprotocol) subprotocol")
                    self.drop(c)
                    return
                }
                c.ready = true
                self.log("\(c.name) connected")
                self.onClientsChanged?(self.readyCount)
                self.sendServerInfo(c)
                self.sendAdvertise(c, self.channels)
                self.receive(c)
            case .failed(let e):
                self.log("\(c.name) failed: \(e)")
                self.drop(c)
            case .cancelled:
                self.drop(c)
            default: break
            }
        }
        conn.start(queue: queue)
        queue.asyncAfter(deadline: .now() + options.handshakeTimeoutS) { [weak self, weak c] in
            guard let self = self, let c = c, !c.ready, self.clients[c.id] != nil else { return }
            self.log("\(c.name) closed: no WebSocket handshake within \(self.options.handshakeTimeoutS) s")
            self.drop(c)
        }
    }

    private func drop(_ c: Client) {
        guard clients.removeValue(forKey: c.id) != nil else { return }
        c.conn.cancel()
        guard c.ready else { return }  // never was a client
        c.ready = false
        log("\(c.name) gone (sent \(c.sent), dropped \(c.dropped))")
        onClientsChanged?(readyCount)
    }

    private func receive(_ c: Client) {
        c.conn.receiveMessage { [weak self, weak c] data, context, _, error in
            guard let self = self, let c = c else { return }
            if let error = error { self.log("\(c.name) receive: \(error)"); self.drop(c); return }
            let meta = context?.protocolMetadata(definition: NWProtocolWebSocket.definition) as? NWProtocolWebSocket.Metadata
            switch meta?.opcode {
            case .text?:
                if let data = data { self.handle(c, data) }
            case .close?:
                self.drop(c); return
            case .binary?:
                self.status(c, level: 1, "binary client messages are not supported")
            default: break
            }
            if self.clients[c.id] != nil { self.receive(c) }
        }
    }

    private func handle(_ c: Client, _ data: Data) {
        guard let obj = (try? JSONSerialization.jsonObject(with: data)) as? [String: Any], let op = obj["op"] as? String else {
            status(c, level: 2, "not a JSON object with \"op\""); return
        }
        switch op {
        case "subscribe":
            guard let subs = obj["subscriptions"] as? [[String: Any]] else { status(c, level: 2, "subscribe: no subscriptions"); return }
            for s in subs {
                guard let id = (s["id"] as? NSNumber)?.uint32Value, let ch = (s["channelId"] as? NSNumber)?.uint32Value else {
                    status(c, level: 2, "subscribe: id and channelId must be numbers"); continue
                }
                guard let channel = channels.first(where: { $0.id == ch }) else {
                    status(c, level: 2, "subscribe: no channel \(ch)"); continue
                }
                if c.subs[id] != nil { status(c, level: 2, "subscribe: subscription id \(id) is in use"); continue }
                if c.subs.values.contains(ch) { status(c, level: 2, "subscribe: already subscribed to channel \(ch)"); continue }
                c.subs[id] = ch
                log("\(c.name) subscribed to \(channel.topic.name)")
                if let l = latest[ch] { sendMessage(c, subId: id, ns: l.ns, cdr: l.cdr, droppable: false) }
            }
        case "unsubscribe":
            guard let ids = obj["subscriptionIds"] as? [NSNumber] else { status(c, level: 2, "unsubscribe: no subscriptionIds"); return }
            for n in ids {
                if let ch = c.subs.removeValue(forKey: n.uint32Value),
                   let channel = channels.first(where: { $0.id == ch }) {
                    log("\(c.name) unsubscribed from \(channel.topic.name)")
                }
            }
        default:
            status(c, level: 1, "op \"\(op)\" is not supported by this server")
        }
    }

    // MARK: Sending

    private func sendText(_ c: Client, _ obj: [String: Any]) {
        guard let data = try? JSONSerialization.data(withJSONObject: obj, options: [.withoutEscapingSlashes]) else { return }
        send(c, data, opcode: .text)
    }

    private func send(_ c: Client, _ data: Data, opcode: NWProtocolWebSocket.Opcode) {
        let meta = NWProtocolWebSocket.Metadata(opcode: opcode)
        let ctx = NWConnection.ContentContext(identifier: "foxglove", metadata: [meta])
        let n = data.count
        c.queuedBytes += n
        c.conn.send(content: data, contentContext: ctx, isComplete: true, completion: .contentProcessed { [weak self, weak c] error in
            guard let self = self, let c = c else { return }
            c.queuedBytes -= n
            if let error = error { self.log("\(c.name) send: \(error)"); self.drop(c) }
        })
    }

    private func sendServerInfo(_ c: Client) {
        sendText(c, ["op": "serverInfo", "name": options.name,
                     "capabilities": options.sendTime ? ["time"] : [String](),
                     "supportedEncodings": [String](),
                     "metadata": ["ROS_DISTRO": "humble", "source": "PhoneVIO"],
                     "sessionId": sessionId])
    }

    private func sendAdvertise(_ c: Client, _ chs: [Channel]) {
        guard !chs.isEmpty else { return }
        let list: [[String: Any]] = chs.map { ch in
            ["id": ch.id, "topic": ch.topic.name, "encoding": "cdr", "schemaName": ch.topic.schemaName,
             "schema": ch.topic.schemaText, "schemaEncoding": "ros2msg"]
        }
        sendText(c, ["op": "advertise", "channels": list])
    }

    private func status(_ c: Client, level: Int, _ message: String) {
        sendText(c, ["op": "status", "level": level, "message": message])
    }

    /// Binary messageData: opcode 1, uint32 subscription id, uint64 log time (ns), payload; little endian.
    private func sendMessage(_ c: Client, subId: UInt32, ns: Int64, cdr: Data, droppable: Bool) {
        if droppable && c.queuedBytes > options.maxQueuedBytes { c.dropped += 1; return }
        var d = Data(capacity: 13 + cdr.count)
        d.append(1)
        withUnsafeBytes(of: subId.littleEndian) { d.append(contentsOf: $0) }
        withUnsafeBytes(of: UInt64(max(0, ns)).littleEndian) { d.append(contentsOf: $0) }
        d.append(cdr)
        c.sent += 1
        send(c, d, opcode: .binary)
    }

    private func maybeSendTime(_ ns: Int64) {
        if let last = lastTimeNs, ns >= last, Double(ns - last) < options.timeIntervalS * 1e9 { return }
        if let last = lastTimeNs, ns < last, last - ns < 1_000_000_000 { return }  // keep time from going back a little
        lastTimeNs = ns
        var d = Data(capacity: 9)
        d.append(2)
        withUnsafeBytes(of: UInt64(max(0, ns)).littleEndian) { d.append(contentsOf: $0) }
        for c in clients.values where c.ready && c.queuedBytes <= options.maxQueuedBytes { send(c, d, opcode: .binary) }
    }
}
