import Darwin
import Foundation
import Network

/// Zero-dependency native Apple Network.framework LAN HTTP + MJPEG + REST Server (port 8088).
/// Lets any desktop/tablet browser on the same Wi-Fi control & visualize iPhone 15 Pro OpenVINS live.
final class LANWebServer {
    private let port: UInt16
    private weak var controller: VIOSessionController?
    private var listener: NWListener?
    private let queue = DispatchQueue(label: "com.openvinspro.webserver", qos: .utility, attributes: .concurrent)
    private lazy var htmlData: Data = {
        if let url = Bundle.main.url(forResource: "web_ui", withExtension: "html"),
           let data = try? Data(contentsOf: url) {
            return data
        }
        return Data("<h1>OpenVINSPro web_ui.html missing</h1>".utf8)
    }()

    init(port: UInt16 = 8088, controller: VIOSessionController) {
        self.port = port
        self.controller = controller
    }

    func start() {
        guard listener == nil else { return }
        do {
            let params = NWParameters.tcp
            params.allowLocalEndpointReuse = true
            let nwPort = NWEndpoint.Port(rawValue: port)!
            let l = try NWListener(using: params, on: nwPort)
            l.newConnectionHandler = { [weak self] conn in
                self?.handleConnection(conn)
            }
            l.start(queue: queue)
            listener = l
        } catch {
            print("[LANWebServer] Failed to start: \(error)")
        }
    }

    func stop() {
        listener?.cancel()
        listener = nil
    }

    private func handleConnection(_ conn: NWConnection) {
        conn.start(queue: queue)
        receiveRequest(on: conn, buffer: Data())
    }

    private func receiveRequest(on conn: NWConnection, buffer: Data) {
        conn.receive(minimumIncompleteLength: 1, maximumLength: 16384) { [weak self] data, _, isComplete, error in
            guard let self = self else { return }
            if error != nil {
                conn.cancel()
                return
            }
            var acc = buffer
            if let d = data { acc.append(d) }
            if let range = acc.range(of: Data("\r\n\r\n".utf8)) {
                let headerText = String(data: acc[..<range.lowerBound], encoding: .utf8) ?? ""
                let expectedLen = self.parseContentLength(headerText)
                let bodyLen = acc.count - range.upperBound
                if bodyLen >= expectedLen || isComplete {
                    self.dispatchHTTP(raw: acc, headerEnd: range.upperBound, conn: conn)
                } else {
                    self.receiveRequest(on: conn, buffer: acc)
                }
            } else if isComplete || acc.count > 65536 {
                conn.cancel()
            } else {
                self.receiveRequest(on: conn, buffer: acc)
            }
        }
    }

    private func dispatchHTTP(raw: Data, headerEnd: Data.Index, conn: NWConnection) {
        guard let headStr = String(data: raw[..<headerEnd], encoding: .utf8) else {
            conn.cancel(); return
        }
        let lines = headStr.components(separatedBy: "\r\n")
        guard let reqLine = lines.first else { conn.cancel(); return }
        let parts = reqLine.split(separator: " ")
        guard parts.count >= 2 else { conn.cancel(); return }
        let method = String(parts[0])
        let fullTarget = String(parts[1])
        let urlParts = fullTarget.split(separator: "?", maxSplits: 1)
        let path = String(urlParts[0])
        let query = urlParts.count > 1 ? String(urlParts[1]) : ""
        let bodyData = raw[headerEnd...]

        if method == "GET" && (path == "/" || path == "/index.html") {
            sendResponse(conn: conn, status: "200 OK", contentType: "text/html; charset=utf-8", body: htmlData)
            return
        }

        if method == "GET" && path == "/api/status" {
            let since = parseQueryInt(query, key: "since") ?? 0
            let payload = controller?.webStatusPayload(since: max(0, since)) ?? ["running": false]
            sendJSON(conn: conn, obj: payload)
            return
        }

        if method == "GET" && path == "/api/frame.jpg" {
            if let (jpg, _) = controller?.webLatestJpeg() {
                sendResponse(conn: conn, status: "200 OK", contentType: "image/jpeg", body: jpg)
            } else {
                sendResponse(conn: conn, status: "204 No Content", contentType: "text/plain", body: Data())
            }
            return
        }

        if method == "GET" && path == "/api/mjpeg" {
            let hdr = "HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=frame\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n"
            conn.send(content: Data(hdr.utf8), completion: .contentProcessed { [weak self] err in
                if err != nil { conn.cancel(); return }
                self?.streamMjpegLoop(conn: conn, lastSeq: 0)
            })
            return
        }

        if method == "GET" && path == "/api/calib" {
            Task { @MainActor in
                let payload = self.controller?.webCalibPayload() ?? [:]
                self.sendJSON(conn: conn, obj: payload)
            }
            return
        }

        if method == "GET" && path == "/api/trajs" {
            Task { @MainActor in
                self.controller?.refreshSavedTrajs()
                let items: [[String: Any]] = (self.controller?.savedTrajs ?? []).map {
                    ["name": $0.name, "poses": $0.poseCount, "mtime": $0.mtimeText]
                }
                self.sendJSON(conn: conn, obj: ["trajs": items])
            }
            return
        }

        if method == "GET" && path.hasPrefix("/api/traj/") {
            let name = String(path.dropFirst("/api/traj/".count)).removingPercentEncoding ?? ""
            if name.contains("/") || name.contains("..") {
                sendJSON(conn: conn, obj: ["error": "invalid"], status: "400 Bad Request")
                return
            }
            Task { @MainActor in
                let poses = self.controller?.loadTumTrajectory(name: name) ?? []
                let rows = poses.map { [$0.tRel, $0.x, $0.y, $0.z, $0.qx, $0.qy, $0.qz, $0.qw, $0.speed] }
                self.sendJSON(conn: conn, obj: ["name": name, "pts": rows])
            }
            return
        }

        if method == "POST" && path == "/api/start" {
            var fps: Int? = nil
            var record: Bool? = nil
            if let json = try? JSONSerialization.jsonObject(with: bodyData) as? [String: Any] {
                if let f = json["fps"] as? Int { fps = f }
                if let r = json["record"] as? Bool { record = r }
            }
            Task { @MainActor in
                self.controller?.startLiveVIO(fpsOverride: fps, recordOverride: record)
                self.sendJSON(conn: conn, obj: ["ok": true])
            }
            return
        }

        if method == "POST" && path == "/api/stop" {
            Task { @MainActor in
                self.controller?.stopCurrentOperation()
                self.sendJSON(conn: conn, obj: ["ok": true])
            }
            return
        }

        sendJSON(conn: conn, obj: ["error": "not found"], status: "404 Not Found")
    }

    private func streamMjpegLoop(conn: NWConnection, lastSeq: UInt64) {
        switch conn.state {
        case .cancelled, .failed:
            return
        default:
            break
        }
        if let (jpg, seq) = controller?.webLatestJpeg(), seq != lastSeq {
            var chunk = Data()
            chunk.append(Data("--frame\r\nContent-Type: image/jpeg\r\nContent-Length: \(jpg.count)\r\n\r\n".utf8))
            chunk.append(jpg)
            chunk.append(Data("\r\n".utf8))
            conn.send(content: chunk, completion: .contentProcessed { [weak self] err in
                if err != nil { conn.cancel(); return }
                self?.queue.asyncAfter(deadline: .now() + 0.05) {
                    self?.streamMjpegLoop(conn: conn, lastSeq: seq)
                }
            })
        } else {
            queue.asyncAfter(deadline: .now() + 0.06) { [weak self] in
                self?.streamMjpegLoop(conn: conn, lastSeq: lastSeq)
            }
        }
    }

    private func sendJSON(conn: NWConnection, obj: [String: Any], status: String = "200 OK") {
        let data = (try? JSONSerialization.data(withJSONObject: obj)) ?? Data("{}".utf8)
        sendResponse(conn: conn, status: status, contentType: "application/json; charset=utf-8", body: data)
    }

    private func sendResponse(conn: NWConnection, status: String, contentType: String, body: Data) {
        var resp = Data()
        let hdr = "HTTP/1.1 \(status)\r\nContent-Type: \(contentType)\r\nContent-Length: \(body.count)\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n"
        resp.append(Data(hdr.utf8))
        resp.append(body)
        conn.send(content: resp, completion: .contentProcessed { _ in
            conn.cancel()
        })
    }

    private func parseContentLength(_ headers: String) -> Int {
        for line in headers.components(separatedBy: "\r\n") {
            let low = line.lowercased()
            if low.hasPrefix("content-length:") {
                let val = line.dropFirst("content-length:".count).trimmingCharacters(in: .whitespaces)
                return Int(val) ?? 0
            }
        }
        return 0
    }

    private func parseQueryInt(_ query: String, key: String) -> Int? {
        for pair in query.split(separator: "&") {
            let kv = pair.split(separator: "=", maxSplits: 1)
            if kv.count == 2 && kv[0] == key {
                return Int(kv[1])
            }
        }
        return nil
    }

    /// Return iPhone Wi-Fi (`en0`) IPv4 address for display in app header.
    static func wifiIPAddress() -> String? {
        var address: String?
        var ifaddr: UnsafeMutablePointer<ifaddrs>?
        guard getifaddrs(&ifaddr) == 0, let firstAddr = ifaddr else { return nil }
        defer { freeifaddrs(ifaddr) }

        var ptr: UnsafeMutablePointer<ifaddrs>? = firstAddr
        while let cur = ptr {
            let flags = Int32(cur.pointee.ifa_flags)
            let isUp = (flags & (IFF_UP | IFF_RUNNING | IFF_LOOPBACK)) == (IFF_UP | IFF_RUNNING)
            if isUp, let addr = cur.pointee.ifa_addr, addr.pointee.sa_family == UInt8(AF_INET) {
                let name = String(cString: cur.pointee.ifa_name)
                if name == "en0" {
                    var hostname = [CChar](repeating: 0, count: Int(NI_MAXHOST))
                    if getnameinfo(addr, socklen_t(addr.pointee.sa_len),
                                   &hostname, socklen_t(hostname.count),
                                   nil, 0, NI_NUMERICHOST) == 0 {
                        address = String(cString: hostname)
                        break
                    }
                }
            }
            ptr = cur.pointee.ifa_next
        }
        return address
    }
}
