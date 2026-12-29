import Foundation

/// How hard the robot can change its motion. Larger values follow faster but bridge occlusions less well.
public struct MotionModel: Codable, Hashable {
    public var acceleration: Double // m/s²
    public var angularAcceleration: Double // rad/s²
    public init(acceleration: Double, angularAcceleration: Double) {
        self.acceleration = acceleration; self.angularAcceleration = angularAcceleration
    }
    public static let slow = MotionModel(acceleration: 0.5, angularAcceleration: 1.5)
    public static let normal = MotionModel(acceleration: 1.5, angularAcceleration: 4)
    public static let fast = MotionModel(acceleration: 8, angularAcceleration: 40)

    // White-noise spectral densities, assuming an acceleration lasts about 0.2 s.
    var linearDensity: Double { 0.4 * acceleration * acceleration }
    var angularDensity: Double { 0.4 * angularAcceleration * angularAcceleration }
}

/// Covariance with scalar measurement updates, shared by both filters.
struct Covariance {
    let n: Int
    var p: [Double]
    init(diagonal: [Double]) {
        n = diagonal.count
        p = [Double](repeating: 0, count: n * n)
        for i in 0..<n { p[i * n + i] = diagonal[i] }
    }

    /// Constant-velocity step for the 3-vector at `x`, whose rate is the 3-vector at `v`.
    mutating func integrate(x: Int, v: Int, dt: Double, density q: Double) {
        for i in 0..<3 { for k in 0..<n { p[(x + i) * n + k] += dt * p[(v + i) * n + k] } }
        for i in 0..<3 { for k in 0..<n { p[k * n + x + i] += dt * p[k * n + v + i] } }
        for i in 0..<3 {
            p[(x + i) * n + x + i] += q * dt * dt * dt / 3
            p[(x + i) * n + v + i] += q * dt * dt / 2
            p[(v + i) * n + x + i] += q * dt * dt / 2
            p[(v + i) * n + v + i] += q * dt
        }
    }

    func variance(_ h: [Double]) -> Double {
        var s = 0.0
        for i in 0..<n where h[i] != 0 { for j in 0..<n { s += h[i] * p[i * n + j] * h[j] } }
        return s
    }

    /// Applies z = h·x + noise and returns the state correction.
    mutating func update(_ h: [Double], residual: Double, variance r: Double) -> [Double] {
        var ph = [Double](repeating: 0, count: n)
        for i in 0..<n { for j in 0..<n where h[j] != 0 { ph[i] += p[i * n + j] * h[j] } }
        var s = r
        for j in 0..<n { s += h[j] * ph[j] }
        for i in 0..<n { for j in i..<n {
            let v = p[i * n + j] - ph[i] * ph[j] / s
            p[i * n + j] = v; p[j * n + i] = v
        } }
        return ph.map { $0 * residual / s }
    }
}

/// Constant-velocity Kalman filter for a single marker, in the tracking (world) frame.
struct PointFilter {
    var position: Vec3
    var velocity = Vec3.zero
    var cov: Covariance

    init(position: Vec3, sigma: Double) {
        self.position = position
        cov = Covariance(diagonal: Array(repeating: sigma * sigma, count: 3) + Array(repeating: 1, count: 3))
    }

    var sigma: Double { (cov.p[0] + cov.p[7] + cov.p[14]).squareRoot() }

    mutating func predict(_ dt: Double, _ m: MotionModel) {
        position += velocity * dt
        cov.integrate(x: 0, v: 3, dt: dt, density: m.linearDensity)
    }

    /// `ray` is the viewing direction. Sideways position is known far better than distance,
    /// so the three directions are weighted separately.
    mutating func update(measured z: Vec3, ray: Vec3, lateralSigma: Double, rangeSigma: Double) {
        let a = ray.anyPerpendicular, b = ray.cross(a)
        for (d, s) in [(a, lateralSigma), (b, lateralSigma), (ray, rangeSigma)] {
            let k = cov.update([d.x, d.y, d.z, 0, 0, 0], residual: d.dot(z - position), variance: s * s)
            position += Vec3(k[0], k[1], k[2])
            velocity += Vec3(k[3], k[4], k[5])
        }
    }
}

/// Extended Kalman filter for a full rigid-body pose. Every visible marker corrects the pose directly from its
/// pixel position and distance, so the body keeps being corrected even when only one or two markers are in view.
struct BodyFilter {
    var pose: Pose // body → world
    var velocity = Vec3.zero
    var spin = Vec3.zero // rad/s, world axes
    var cov: Covariance // position, velocity, orientation error, spin

    init(pose: Pose, positionSigma: Double, angleSigma: Double) {
        self.pose = pose
        func three(_ s: Double) -> [Double] { Array(repeating: s * s, count: 3) }
        cov = Covariance(diagonal: three(positionSigma) + three(1) + three(angleSigma) + three(3))
    }

    var positionSigma: Double { (cov.p[0] + cov.p[13] + cov.p[26]).squareRoot() }
    var angleSigma: Double { (cov.p[78] + cov.p[91] + cov.p[104]).squareRoot() }

    mutating func predict(_ dt: Double, _ m: MotionModel) {
        pose.t += velocity * dt
        pose.R = (Mat3.rotation(spin * dt) * pose.R).orthonormalized
        cov.integrate(x: 0, v: 3, dt: dt, density: m.linearDensity)
        cov.integrate(x: 6, v: 9, dt: dt, density: m.angularDensity)
    }

    private func row(_ gWorld: Vec3, _ rb: Vec3) -> [Double] {
        let a = rb.cross(gWorld)
        return [gWorld.x, gWorld.y, gWorld.z, 0, 0, 0, a.x, a.y, a.z, 0, 0, 0]
    }

    /// Expected pixel of a body point and the uncertainty of that prediction, in pixels.
    func predictPixel(_ b: Vec3, _ worldToCam: Pose, _ cam: Camera) -> (Vec2, Double)? {
        let rb = pose.R * b, p = worldToCam.apply(rb + pose.t)
        guard p.z > 0.05 else { return nil }
        let (ju, jv) = PoseSolver.projectionJacobian(p, cam), Rt = worldToCam.R.transpose
        return (cam.project(p), ((cov.variance(row(Rt * ju, rb)) + cov.variance(row(Rt * jv, rb))) / 2).squareRoot())
    }

    mutating func update(_ o: BodyObservation, bodyPoint b: Vec3, _ worldToCam: Pose, _ cam: Camera) {
        let Rt = worldToCam.R.transpose
        for axis in 0..<3 {
            let rb = pose.R * b, p = worldToCam.apply(rb + pose.t)
            guard p.z > 0.05 else { return }
            let (r, g) = PoseSolver.residuals(o, p, cam)[axis]
            let k = cov.update(row(Rt * g, rb), residual: r, variance: 1)
            pose.t += Vec3(k[0], k[1], k[2])
            velocity += Vec3(k[3], k[4], k[5])
            pose.R = (Mat3.rotation(Vec3(k[6], k[7], k[8])) * pose.R).orthonormalized
            spin += Vec3(k[9], k[10], k[11])
        }
    }
}
