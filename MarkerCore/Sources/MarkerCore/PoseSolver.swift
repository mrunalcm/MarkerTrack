import Foundation

/// One marker of a rigid body as seen in one frame.
struct BodyObservation {
    var marker: Int // index into the body's marker list
    var pixel: Vec2
    var pixelSigma: Double
    var range: Double
    var rangeSigma: Double
    func point(_ cam: Camera) -> Vec3 { cam.ray(pixel) * range }
}

enum PoseSolver {
    /// Best rotation and translation taking `from` onto `to` (Horn's quaternion method).
    static func align(_ from: [Vec3], _ to: [Vec3], weights: [Double]? = nil) -> Pose {
        let w = weights ?? Array(repeating: 1, count: from.count)
        let total = w.reduce(0, +)
        var a = Vec3.zero, b = Vec3.zero
        for i in from.indices { a += from[i] * w[i]; b += to[i] * w[i] }
        a /= total; b /= total
        var s = [Double](repeating: 0, count: 9)
        for i in from.indices {
            let p = (from[i] - a) * w[i], q = to[i] - b
            for r in 0..<3 { for c in 0..<3 { s[r * 3 + c] += p[r] * q[c] } }
        }
        let (xx, xy, xz, yx, yy, yz, zx, zy, zz) = (s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7], s[8])
        let n = [xx + yy + zz, yz - zy, zx - xz, xy - yx,
                 yz - zy, xx - yy - zz, xy + yx, zx + xz,
                 zx - xz, xy + yx, yy - xx - zz, yz + zy,
                 xy - yx, zx + xz, yz + zy, zz - xx - yy]
        let R = Mat3(quaternion: LinearAlgebra.largestEigenvector4(n))
        return Pose(R: R, t: b - R * a)
    }

    /// d(u, v)/d(point) for a point in camera coordinates.
    static func projectionJacobian(_ p: Vec3, _ cam: Camera) -> (Vec3, Vec3) {
        let iz = 1 / p.z
        return (Vec3(cam.fx * iz, 0, -cam.fx * p.x * iz * iz), Vec3(0, cam.fy * iz, -cam.fy * p.y * iz * iz))
    }

    /// Whitened residuals of one observation and their gradients with respect to the camera-frame point.
    static func residuals(_ o: BodyObservation, _ p: Vec3, _ cam: Camera) -> [(r: Double, g: Vec3)] {
        let uv = cam.project(p), (ju, jv) = projectionJacobian(p, cam)
        let d = p.length
        return [((o.pixel.x - uv.x) / o.pixelSigma, ju / o.pixelSigma),
                ((o.pixel.y - uv.y) / o.pixelSigma, jv / o.pixelSigma),
                ((o.range - d) / o.rangeSigma, p / d / o.rangeSigma)]
    }

    static func cost(_ pose: Pose, _ body: [Vec3], _ obs: [BodyObservation], _ cam: Camera) -> Double {
        var c = 0.0
        for o in obs {
            let p = pose.apply(body[o.marker])
            guard p.z > 0.02 else { return .infinity }
            for (r, _) in residuals(o, p, cam) { c += r * r }
        }
        return c
    }

    /// Levenberg–Marquardt pose refinement on pixel positions and distances. Returns pose and χ².
    static func refine(_ start: Pose, _ body: [Vec3], _ obs: [BodyObservation], _ cam: Camera,
                       iterations: Int = 15) -> (Pose, Double) {
        var pose = start, best = cost(start, body, obs, cam), lambda = 1e-3
        for _ in 0..<iterations {
            var h = [Double](repeating: 0, count: 36), g = [Double](repeating: 0, count: 6)
            for o in obs {
                let rb = pose.R * body[o.marker], p = rb + pose.t
                guard p.z > 0.02 else { return (pose, .infinity) }
                for (r, d) in residuals(o, p, cam) {
                    let a = rb.cross(d) // dr/dθ for R ← exp(θ) R
                    let j = [d.x, d.y, d.z, a.x, a.y, a.z]
                    for m in 0..<6 {
                        g[m] += j[m] * r
                        for n in 0..<6 { h[m * 6 + n] += j[m] * j[n] }
                    }
                }
            }
            var improved = false
            for _ in 0..<6 {
                var a = h
                for i in 0..<6 { a[i * 7] += lambda * h[i * 7] + 1e-9 }
                guard let x = LinearAlgebra.solveSPD(a, 6, g) else { lambda *= 10; continue }
                let next = Pose(R: (Mat3.rotation(Vec3(x[3], x[4], x[5])) * pose.R).orthonormalized,
                                t: pose.t + Vec3(x[0], x[1], x[2]))
                let c = cost(next, body, obs, cam)
                if c < best {
                    improved = best - c > 1e-6 * best
                    pose = next; best = c; lambda = max(1e-9, lambda / 10)
                    break
                }
                lambda *= 10
            }
            if !improved { break }
        }
        return (pose, best)
    }

    /// The "mirror" pose that looks almost the same to a single camera: near and far markers swap depth.
    /// Every single-camera solver has this trap, so both versions are always tested.
    static func mirrored(_ pose: Pose, _ body: [Vec3], _ obs: [BodyObservation]) -> Pose {
        let from = obs.map { body[$0.marker] }
        let pts = from.map { pose.apply($0) }
        let c = pts.reduce(.zero, +) / Double(pts.count), d = c.unit
        return align(from, pts.map { p in p - d * (2 * (p - c).dot(d)) })
    }

    /// Solves from 3D points, tries the mirrored pose too, and returns candidates, best first.
    static func solve(_ body: [Vec3], _ obs: [BodyObservation], _ cam: Camera) -> [(pose: Pose, cost: Double)] {
        let w = obs.map { 1 / ($0.rangeSigma * $0.rangeSigma) }
        let start = align(obs.map { body[$0.marker] }, obs.map { $0.point(cam) }, weights: w)
        let a = refine(start, body, obs, cam)
        let b = refine(mirrored(a.0, body, obs), body, obs, cam)
        var out = [(pose: a.0, cost: a.1)]
        if a.0.R.angle(to: b.0.R) > 0.05 { out.append((pose: b.0, cost: b.1)) }
        return out.filter { $0.cost.isFinite }.sorted { $0.cost < $1.cost }
    }
}
