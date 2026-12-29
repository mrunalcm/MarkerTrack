import Foundation

public struct MarkerSpec: Codable, Equatable, Identifiable {
    public var id: Int
    public var color: String
    public var diameter: Double // metres
    public init(id: Int, color: String, diameter: Double = 0.040) {
        self.id = id; self.color = color; self.diameter = diameter
    }
}

/// Fixed arrangement of markers. The origin is the centroid of all of them.
public struct RigidBodySpec: Codable, Equatable {
    public struct Point: Codable, Equatable {
        public var marker: Int
        public var x, y, z: Double
        public var position: Vec3 { Vec3(x, y, z) }
        public init(marker: Int, position p: Vec3) { self.marker = marker; x = p.x; y = p.y; z = p.z }
    }
    public var name: String
    public private(set) var points: [Point]

    public init(name: String, points: [(marker: Int, position: Vec3)]) {
        self.name = name
        let c = points.map(\.position).reduce(.zero, +) / Double(max(1, points.count))
        self.points = points.map { Point(marker: $0.marker, position: $0.position - c) }
    }

    public func distance(_ a: Int, _ b: Int) -> Double? {
        guard let p = points.first(where: { $0.marker == a }), let q = points.first(where: { $0.marker == b }) else { return nil }
        return (p.position - q.position).length
    }

    /// Scales the whole body so that markers a and b are exactly `metres` apart. One ruler measurement
    /// removes the scale error of the learned geometry, which otherwise becomes a distance error.
    public func rescaled(_ a: Int, _ b: Int, to metres: Double) -> RigidBodySpec {
        guard let d = distance(a, b), d > 1e-6, metres > 0 else { return self }
        return RigidBodySpec(name: name, points: points.map { ($0.marker, $0.position * (metres / d)) })
    }

    /// Plain-language problems that would make tracking unreliable. Empty means the layout is good.
    public func problems(markers: [MarkerSpec]) -> [String] {
        var out = [String]()
        if points.count < 3 { return ["A rigid body needs at least 3 markers; use 4 to 6."] }
        if points.count == 3 { out.append("With 3 markers, hiding just one leaves too few. Use 4 to 6.") }
        for i in points.indices { for j in points.indices where j > i {
            let d = (points[i].position - points[j].position).length
            if d < 0.08 { out.append("Markers \(points[i].marker) and \(points[j].marker) are only \(Int(d * 100)) cm apart; 15 cm or more is better.") }
        } }
        // Flatness: smallest spread of the points in any direction.
        var flat = Double.infinity
        for i in points.indices { for j in points.indices where j > i { for k in points.indices where k > j {
            let n = (points[j].position - points[i].position).cross(points[k].position - points[i].position)
            guard n.length > 1e-5 else { continue }
            let h = points.map { $0.position.dot(n.unit) }
            flat = min(flat, h.max()! - h.min()!)
        } } }
        if points.count > 3 && flat < 0.04 { out.append("All markers lie almost in one plane. Raise at least one by 5 cm or more, or the tilt can flip.") }
        // Same-colour markers that could be swapped without changing the shape.
        let color = Dictionary(markers.map { ($0.id, $0.color) }, uniquingKeysWith: { a, _ in a })
        for i in points.indices { for j in points.indices where j > i && color[points[i].marker] == color[points[j].marker] {
            var worst = 0.0
            for k in points.indices where k != i && k != j {
                worst = max(worst, abs((points[k].position - points[i].position).length - (points[k].position - points[j].position).length))
            }
            if worst < 0.03 { out.append("Markers \(points[i].marker) and \(points[j].marker) have the same colour and are placed symmetrically, so their IDs could swap. Move one by 3 cm or more.") }
        } }
        return out
    }
}

/// Learns where the markers sit on the robot from ordinary tracking frames, by bundle adjustment.
public struct BodyLearner {
    public struct Result {
        public var body: RigidBodySpec
        /// Average pixel error left over. Under about 1.5 px is good.
        public var rmsPx: Double
        /// How far the robot was turned while learning, degrees. More is better.
        public var rotationDegrees: Double
    }

    public let markerIDs: [Int]
    public let maxFrames: Int
    public var frameCount: Int { frames.count }
    public private(set) var visibleNow = 0
    private let markers: [MarkerSpec]
    private let colors: [ColorModel]
    private var frames: [[BodyObservation]] = []
    private var cameras: [Camera] = []
    private var lastPoints: [Int: Vec3] = [:]
    /// Follows the markers with the geometry learned so far, so that same-colour markers keep their IDs when they cross.
    private var tracker: MarkerTracker?
    private var nextSolve = 3

    public init(markers: [MarkerSpec], colors: [ColorModel], maxFrames: Int = 60) {
        self.markers = markers; self.colors = colors; self.maxFrames = maxFrames
        markerIDs = markers.map(\.id)
    }

    /// Offers one frame. It is kept if at most one marker is hidden and the view has changed enough to add information.
    /// The first kept frame needs all markers; same-colour markers get their IDs from left to right in it.
    public mutating func add(detections: [Detection], camera: Camera, time: Double) {
        guard frames.count < maxFrames else { return }
        var seen = [Int: Detection]() // by marker index
        if let tracker {
            let r = tracker.process(detections: detections, camera: camera, time: time)
            visibleNow = r.markers.filter { $0.status == .visible }.count
            guard r.bodies.first?.cameraPose != nil else { return }
            for (i, m) in r.markers.enumerated() { seen[i] = m.detection }
        } else {
            for (c, color) in colors.enumerated() {
                let mine = markers.indices.filter { markers[$0].color == color.name }
                let found = detections.filter { $0.colorIndex == c }.sorted { $0.outlineSeen * $0.radiusPx > $1.outlineSeen * $1.radiusPx }
                    .prefix(mine.count).sorted { $0.pixel.x < $1.pixel.x }
                for (i, d) in zip(mine, found) { seen[i] = d }
            }
            visibleNow = seen.count
            guard seen.count == markers.count else { return }
        }
        guard seen.count >= max(3, markers.count - 1) else { return }

        var points = [Int: Vec3](), obs = [BodyObservation]()
        for (i, d) in seen.sorted(by: { $0.key < $1.key }) {
            let r = d.range(diameter: markers[i].diameter, camera: camera)
            // Size-based distance errors repeat from frame to frame, so they get less weight than their sigma suggests.
            let o = BodyObservation(marker: i, pixel: d.pixel, pixelSigma: max(0.3, d.pixelSigma), range: r.range, rangeSigma: 2 * r.sigma)
            obs.append(o)
            points[i] = o.point(camera)
        }
        let moved = points.compactMap { i, p in lastPoints[i].map { (p - $0).length } }.max() ?? 1
        guard moved > 0.02 else { return }
        lastPoints = points
        frames.append(obs); cameras.append(camera)

        if frames.count == 1 || frames.count >= nextSolve, let r = solve(name: "learning") {
            nextSolve = frames.count * 2
            // The first shapes are rough, so markers may sit several pixels from where they are expected.
            tracker = MarkerTracker(config: TrackerConfig(colors: colors, markers: markers, bodies: [r.body]),
                                    bodyPixelTolerance: frames.count < 12 ? 6 : 2)
        }
    }

    public func solve(name: String) -> Result? {
        let m = markerIDs.count, nf = frames.count
        guard m >= 3, nf >= 1 else { return nil }
        var body = frames[0].map { $0.point(cameras[0]) }
        func fit(_ f: Int) -> Pose { PoseSolver.align(frames[f].map { body[$0.marker] }, frames[f].map { $0.point(cameras[f]) }) }
        var poses = (0..<nf).map(fit)

        // Averaging all frames in the first frame's axes gives a good starting shape.
        for _ in 0..<5 {
            var sum = [Vec3](repeating: .zero, count: m), n = [Double](repeating: 0, count: m)
            for f in 0..<nf { for o in frames[f] { sum[o.marker] += poses[f].inverse.apply(o.point(cameras[f])); n[o.marker] += 1 } }
            body = (0..<m).map { sum[$0] / n[$0] }
            poses = (0..<nf).map(fit)
        }
        func total(_ b: [Vec3], _ p: [Pose]) -> Double {
            (0..<nf).reduce(0) { $0 + PoseSolver.cost(p[$1], b, frames[$1], cameras[$1]) }
        }

        var best = total(body, poses), lambda = 1e-3
        let n = 3 * m
        for _ in 0..<60 {
            var hll = [Double](repeating: 0, count: n * n), gl = [Double](repeating: 0, count: n)
            var hpp = [[Double]](), gp = [[Double]](), hpl = [[Double]]()
            for f in 0..<nf {
                var A = [Double](repeating: 0, count: 36), g = [Double](repeating: 0, count: 6)
                var B = [Double](repeating: 0, count: 6 * n)
                let Rt = poses[f].R.transpose
                for o in frames[f] {
                    let rb = poses[f].R * body[o.marker], k = 3 * o.marker
                    for (r, d) in PoseSolver.residuals(o, rb + poses[f].t, cameras[f]) {
                        let a = rb.cross(d), l = Rt * d
                        let j = [d.x, d.y, d.z, a.x, a.y, a.z]
                        for x in 0..<6 {
                            g[x] += j[x] * r
                            for y in 0..<6 { A[x * 6 + y] += j[x] * j[y] }
                            for y in 0..<3 { B[x * n + k + y] += j[x] * l[y] }
                        }
                        for x in 0..<3 {
                            gl[k + x] += l[x] * r
                            for y in 0..<3 { hll[(k + x) * n + k + y] += l[x] * l[y] }
                        }
                    }
                }
                hpp.append(A); gp.append(g); hpl.append(B)
            }
            var improved = false
            for _ in 0..<8 {
                // Eliminate the poses (Schur complement) and solve for the marker positions first.
                var S = hll, rhs = gl
                for i in 0..<n { S[i * n + i] += lambda * hll[i * n + i] + 1e-6 }
                var inverses = [[Double]]()
                for f in 0..<nf {
                    var A = hpp[f]
                    for i in 0..<6 { A[i * 7] += lambda * A[i * 7] + 1e-6 }
                    guard let inv = LinearAlgebra.inverseSPD(A, 6) else { return nil }
                    inverses.append(inv)
                    var W = [Double](repeating: 0, count: 6 * n) // A⁻¹ B
                    for x in 0..<6 { for y in 0..<6 { for c in 0..<n { W[x * n + c] += inv[x * 6 + y] * hpl[f][y * n + c] } } }
                    for x in 0..<6 { for r in 0..<n {
                        let b = hpl[f][x * n + r]
                        for c in 0..<n { S[r * n + c] -= b * W[x * n + c] }
                        rhs[r] -= W[x * n + r] * gp[f][x]
                    } }
                }
                guard let dl = LinearAlgebra.solveSPD(S, n, rhs) else { lambda *= 10; continue }
                let nextBody = (0..<m).map { body[$0] + Vec3(dl[3 * $0], dl[3 * $0 + 1], dl[3 * $0 + 2]) }
                var nextPoses = poses
                for f in 0..<nf {
                    var g = gp[f]
                    for x in 0..<6 { for c in 0..<n { g[x] -= hpl[f][x * n + c] * dl[c] } }
                    var d = [Double](repeating: 0, count: 6)
                    for x in 0..<6 { for y in 0..<6 { d[x] += inverses[f][x * 6 + y] * g[y] } }
                    nextPoses[f] = Pose(R: (Mat3.rotation(Vec3(d[3], d[4], d[5])) * poses[f].R).orthonormalized,
                                        t: poses[f].t + Vec3(d[0], d[1], d[2]))
                }
                let c = total(nextBody, nextPoses)
                if c < best {
                    improved = best - c > 1e-5 * best
                    body = nextBody; poses = nextPoses; best = c; lambda = max(1e-9, lambda / 5)
                    break
                }
                lambda *= 5
            }
            if !improved { break }
        }

        var ss = 0.0, turn = 0.0
        for f in 0..<nf {
            for o in frames[f] {
                let e = cameras[f].project(poses[f].apply(body[o.marker])) - o.pixel
                ss += e.x * e.x + e.y * e.y
            }
            turn = max(turn, poses[0].R.angle(to: poses[f].R))
        }
        // Tidy axes: x points from the centroid to the first marker, z is normal to the first two.
        let c = body.reduce(.zero, +) / Double(m)
        let x = (body[0] - c).unit
        var up = x.cross(body[1] - c)
        if up.length < 1e-4 { up = x.anyPerpendicular }
        let z = up.unit, axes = Mat3(rows: x, z.cross(x), z)
        let points = zip(markerIDs, body).map { (marker: $0, position: axes * ($1 - c)) }
        return Result(body: RigidBodySpec(name: name, points: points),
                      rmsPx: (ss / Double(frames.reduce(0) { $0 + $1.count })).squareRoot(), rotationDegrees: turn * 180 / .pi)
    }
}
