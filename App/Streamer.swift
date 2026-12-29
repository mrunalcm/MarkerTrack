import Foundation
import Network

/// Sends each frame to the ROS 2 node as one UDP packet. Late data is useless to a robot, so nothing is queued or resent.
final class Streamer {
    /// Nil while everything works.
    private(set) var problem: String? = "Connecting"
    private let host: NWEndpoint.Host, port: NWEndpoint.Port, queue: DispatchQueue
    private var connection: NWConnection?
    private var inFlight = 0
    private var retryAt = Date.distantPast

    /// Everything, including `send`, happens on `queue`.
    init?(host: String, port: Int, queue: DispatchQueue) {
        let name = host.trimmingCharacters(in: .whitespaces)
        guard !name.isEmpty, (1...65535).contains(port), let p = NWEndpoint.Port(rawValue: UInt16(port)) else { return nil }
        self.host = NWEndpoint.Host(name); self.port = p; self.queue = queue
    }

    deinit { connection?.cancel() }

    func send(_ data: Data) {
        if connection == nil {
            guard Date() >= retryAt else { return }
            connect()
        }
        guard let c = connection, inFlight < 4 else { return }
        inFlight += 1
        c.send(content: data, completion: .contentProcessed { [weak self, weak c] error in
            guard let self, let c, c === self.connection else { return }
            self.inFlight -= 1
            if let error { self.fail(error) } else if c.state == .ready { self.problem = nil }
        })
    }

    private func connect() {
        let c = NWConnection(host: host, port: port, using: .udp)
        inFlight = 0
        connection = c
        c.stateUpdateHandler = { [weak self, weak c] state in
            guard let self, let c, c === self.connection else { return }
            switch state {
            case .ready: self.problem = nil
            // Also the state while local-network access has not been allowed.
            case .waiting(let e): self.problem = "No route to the PC: \(e.localizedDescription)"
            case .failed(let e): self.fail(e)
            default: break
            }
        }
        c.start(queue: queue)
    }

    private func fail(_ e: NWError) {
        problem = "PC not answering: \(e.localizedDescription)"
        connection?.cancel()
        connection = nil
        retryAt = Date().addingTimeInterval(1)
    }
}
