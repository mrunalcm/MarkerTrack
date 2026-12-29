import Foundation

/// Writes tracking results as CSV text. World positions are relative to `origin`.
public struct CSVLog {
    public static let markerHeader = "time_s,marker_id,color,status,id_uncertain,distance_m,cam_x_m,cam_y_m,cam_z_m,world_x_m,world_y_m,world_z_m,vel_x_mps,vel_y_mps,vel_z_mps,sigma_m,pixel_x,pixel_y,range_from_size_m,range_from_lidar_m\n"
    public static let bodyHeader = "time_s,body,status,visible_markers,distance_m,cam_x_m,cam_y_m,cam_z_m,world_x_m,world_y_m,world_z_m,qw,qx,qy,qz,vel_x_mps,vel_y_mps,vel_z_mps,sigma_m,rms_px\n"

    public var startTime: Double
    public var origin: Vec3
    private let diameters: [Int: Double]

    public init(startTime: Double, origin: Vec3 = .zero, markers: [MarkerSpec]) {
        self.startTime = startTime; self.origin = origin
        diameters = Dictionary(markers.map { ($0.id, $0.diameter) }, uniquingKeysWith: { a, _ in a })
    }

    private func f(_ v: Double?, _ digits: Int = 5) -> String {
        guard let v, v.isFinite else { return "" }
        return String(format: "%.\(digits)f", v)
    }
    private func f(_ v: Vec3?) -> String { v.map { "\(f($0.x)),\(f($0.y)),\(f($0.z))" } ?? ",," }

    public func markerRows(_ r: FrameResult, camera: Camera) -> String {
        var s = ""
        for m in r.markers {
            let range = m.detection?.range(diameter: diameters[m.id] ?? 0.04, camera: camera)
            s += "\(f(r.time - startTime)),\(m.id),\(m.color),\(m.status.rawValue),\(m.idUncertain ? 1 : 0),\(f(m.distance)),"
            s += "\(f(m.cameraPosition)),\(f(m.worldPosition.map { $0 - origin })),\(f(m.worldPosition == nil ? nil : m.velocity)),\(f(m.sigma)),"
            s += "\(f(m.detection?.pixel.x, 2)),\(f(m.detection?.pixel.y, 2)),\(f(range?.fromSize)),\(f(range?.fromLidar))\n"
        }
        return s
    }

    public func bodyRows(_ r: FrameResult) -> String {
        var s = ""
        for b in r.bodies {
            let q = b.worldPose?.R.quaternion
            s += "\(f(r.time - startTime)),\(b.name.replacingOccurrences(of: ",", with: " ")),\(b.status.rawValue),\(b.visibleMarkers),\(f(b.distance)),"
            s += "\(f(b.cameraPose?.t)),\(f(b.worldPose.map { $0.t - origin })),"
            s += (q.map { "\(f($0.x)),\(f($0.y)),\(f($0.z)),\(f($0.w))" } ?? ",,,") + ","
            s += "\(f(b.worldPose == nil ? nil : b.velocity)),\(f(b.sigma)),\(b.worldPose == nil ? "" : f(b.rmsPx, 2))\n"
        }
        return s
    }
}
