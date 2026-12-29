import Foundation

/// One frame as sent over the network: a single JSON object per UDP packet. The ROS 2 node in `ros2/` reads this.
/// World axes are the app's own (y up); positions are relative to the "Set zero" point. Metres, seconds, radians.
public struct StreamMessage: Codable, Equatable {
    public struct Transform: Codable, Equatable {
        public var p: [Double] // x, y, z
        public var q: [Double] // w, x, y, z
    }
    public struct Marker: Codable, Equatable {
        public var id: Int
        public var color: String
        public var status: String
        public var uncertain: Bool
        public var p: [Double]? // world
        public var sigma: Double?
    }
    public struct Body: Codable, Equatable {
        public var name: String
        public var status: String
        public var seen: Int
        public var pose: Transform? // body → world
        public var v: [Double]? // m/s, world
        public var w: [Double]? // rad/s, world
        public var sigma: Double?
        public var angleSigma: Double?
    }
    public static let version = 1

    public var version = StreamMessage.version
    /// Phone clock, seconds. It has nothing to do with the receiver's clock.
    public var t: Double
    public var camera: Transform // camera (x right, y down, z forward) → world
    public var markers: [Marker]
    public var bodies: [Body]

    public init(_ r: FrameResult, origin: Vec3) {
        // Tenths of a millimetre are far below the measurement noise and keep a packet small.
        func round(_ v: Double) -> Double { (v * 1e4).rounded() / 1e4 }
        func list(_ v: Vec3) -> [Double] { [round(v.x), round(v.y), round(v.z)] }
        func transform(_ p: Pose) -> Transform {
            let q = p.R.quaternion
            return Transform(p: list(p.t - origin), q: [q.x, q.y, q.z, q.w].map { ($0 * 1e6).rounded() / 1e6 })
        }
        func finite(_ v: Double) -> Double? { v.isFinite ? round(v) : nil }
        t = r.time
        camera = transform(r.cameraPose)
        markers = r.markers.map {
            Marker(id: $0.id, color: $0.color, status: $0.status.rawValue, uncertain: $0.idUncertain,
                   p: $0.worldPosition.map { list($0 - origin) }, sigma: finite($0.sigma))
        }
        bodies = r.bodies.map {
            Body(name: $0.name, status: $0.status.rawValue, seen: $0.visibleMarkers, pose: $0.worldPose.map(transform),
                 v: $0.worldPose == nil ? nil : list($0.velocity), w: $0.worldPose == nil ? nil : list($0.angularVelocity),
                 sigma: finite($0.sigma), angleSigma: finite($0.angleSigma))
        }
    }

    public func json() throws -> Data { try JSONEncoder().encode(self) }
}
