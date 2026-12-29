import Foundation

public typealias Vec2 = SIMD2<Double>
public typealias Vec3 = SIMD3<Double>

public extension SIMD2 where Scalar == Double {
    var length: Double { (x * x + y * y).squareRoot() }
}

public extension SIMD3 where Scalar == Double {
    func dot(_ o: Vec3) -> Double { x * o.x + y * o.y + z * o.z }
    func cross(_ o: Vec3) -> Vec3 {
        Vec3(y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x)
    }
    var length: Double { dot(self).squareRoot() }
    var unit: Vec3 { self / length }
    /// Any unit vector perpendicular to this one.
    var anyPerpendicular: Vec3 {
        (abs(x) < 0.7 * length ? cross(Vec3(1, 0, 0)) : cross(Vec3(0, 1, 0))).unit
    }
}

/// 3x3 matrix stored as rows.
public struct Mat3: Equatable {
    public var r0, r1, r2: Vec3
    public init(rows r0: Vec3, _ r1: Vec3, _ r2: Vec3) { self.r0 = r0; self.r1 = r1; self.r2 = r2 }
    public init(columns c0: Vec3, _ c1: Vec3, _ c2: Vec3) {
        self.init(rows: Vec3(c0.x, c1.x, c2.x), Vec3(c0.y, c1.y, c2.y), Vec3(c0.z, c1.z, c2.z))
    }
    public static let identity = Mat3(rows: Vec3(1, 0, 0), Vec3(0, 1, 0), Vec3(0, 0, 1))

    public var transpose: Mat3 { Mat3(columns: r0, r1, r2) }
    public var trace: Double { r0.x + r1.y + r2.z }

    public static func * (m: Mat3, v: Vec3) -> Vec3 { Vec3(m.r0.dot(v), m.r1.dot(v), m.r2.dot(v)) }
    public static func * (a: Mat3, b: Mat3) -> Mat3 {
        let t = b.transpose
        return Mat3(rows: Vec3(a.r0.dot(t.r0), a.r0.dot(t.r1), a.r0.dot(t.r2)),
                    Vec3(a.r1.dot(t.r0), a.r1.dot(t.r1), a.r1.dot(t.r2)),
                    Vec3(a.r2.dot(t.r0), a.r2.dot(t.r1), a.r2.dot(t.r2)))
    }

    public static func skew(_ v: Vec3) -> Mat3 {
        Mat3(rows: Vec3(0, -v.z, v.y), Vec3(v.z, 0, -v.x), Vec3(-v.y, v.x, 0))
    }

    /// Rotation by |w| radians about the axis w.
    public static func rotation(_ w: Vec3) -> Mat3 {
        let a = w.length
        guard a > 1e-12 else { return .identity }
        let k = w / a, s = sin(a), c = 1 - cos(a)
        return Mat3(rows: Vec3(1 - c * (k.y * k.y + k.z * k.z), c * k.x * k.y - s * k.z, c * k.x * k.z + s * k.y),
                    Vec3(c * k.x * k.y + s * k.z, 1 - c * (k.x * k.x + k.z * k.z), c * k.y * k.z - s * k.x),
                    Vec3(c * k.x * k.z - s * k.y, c * k.y * k.z + s * k.x, 1 - c * (k.x * k.x + k.y * k.y)))
    }

    /// Removes the rounding drift that builds up when many small rotations are multiplied.
    public var orthonormalized: Mat3 {
        let a = r0.unit
        let b = (r1 - a * a.dot(r1)).unit
        return Mat3(rows: a, b, a.cross(b))
    }

    /// Angle in radians between two rotations.
    public func angle(to o: Mat3) -> Double {
        acos(max(-1, min(1, ((transpose * o).trace - 1) / 2)))
    }

    /// (w, x, y, z)
    public var quaternion: SIMD4<Double> {
        let t = trace
        if t > 0 {
            let s = (t + 1).squareRoot() * 2
            return SIMD4(s / 4, (r2.y - r1.z) / s, (r0.z - r2.x) / s, (r1.x - r0.y) / s)
        } else if r0.x > r1.y && r0.x > r2.z {
            let s = (1 + r0.x - r1.y - r2.z).squareRoot() * 2
            return SIMD4((r2.y - r1.z) / s, s / 4, (r0.y + r1.x) / s, (r0.z + r2.x) / s)
        } else if r1.y > r2.z {
            let s = (1 + r1.y - r0.x - r2.z).squareRoot() * 2
            return SIMD4((r0.z - r2.x) / s, (r0.y + r1.x) / s, s / 4, (r1.z + r2.y) / s)
        }
        let s = (1 + r2.z - r0.x - r1.y).squareRoot() * 2
        return SIMD4((r1.x - r0.y) / s, (r0.z + r2.x) / s, (r1.z + r2.y) / s, s / 4)
    }

    public init(quaternion q: SIMD4<Double>) {
        let (w, x, y, z) = (q.x, q.y, q.z, q.w) // SIMD4 stores (w, x, y, z) in its x, y, z, w slots
        self.init(rows: Vec3(1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)),
                  Vec3(2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)),
                  Vec3(2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)))
    }
}

/// Rigid transform: p ↦ R p + t.
public struct Pose: Equatable {
    public var R: Mat3
    public var t: Vec3
    public init(R: Mat3 = .identity, t: Vec3 = .zero) { self.R = R; self.t = t }
    public static let identity = Pose()
    public func apply(_ p: Vec3) -> Vec3 { R * p + t }
    public var inverse: Pose { let q = R.transpose; return Pose(R: q, t: -(q * t)) }
    public static func * (a: Pose, b: Pose) -> Pose { Pose(R: a.R * b.R, t: a.apply(b.t)) }
}

/// Pinhole camera. Vision axes: x right, y down, z forward.
public struct Camera: Equatable {
    public var fx, fy, cx, cy: Double
    public var width, height: Int
    public init(fx: Double, fy: Double, cx: Double, cy: Double, width: Int, height: Int) {
        self.fx = fx; self.fy = fy; self.cx = cx; self.cy = cy; self.width = width; self.height = height
    }
    public var f: Double { (fx + fy) / 2 }
    public func project(_ p: Vec3) -> Vec2 { Vec2(fx * p.x / p.z + cx, fy * p.y / p.z + cy) }
    public func ray(_ px: Vec2) -> Vec3 { Vec3((px.x - cx) / fx, (px.y - cy) / fy, 1).unit }
    public func contains(_ px: Vec2) -> Bool {
        px.x >= 0 && px.y >= 0 && px.x < Double(width) && px.y < Double(height)
    }
}
