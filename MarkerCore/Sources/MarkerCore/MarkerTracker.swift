import Foundation

public struct TrackerConfig: Codable, Equatable {
    public var colors: [ColorModel]
    public var markers: [MarkerSpec]
    public var bodies: [RigidBodySpec]
    public var motion: MotionModel
    /// How long a hidden marker's position is predicted before it is reported as lost, seconds.
    public var coastTime: Double

    public init(colors: [ColorModel] = ColorModel.defaults, markers: [MarkerSpec], bodies: [RigidBodySpec] = [],
                motion: MotionModel = .normal, coastTime: Double = 0.5) {
        self.colors = colors; self.markers = markers; self.bodies = bodies
        self.motion = motion; self.coastTime = coastTime
    }
}

public enum TrackStatus: String, Codable {
    /// Seen by the camera in this frame.
    case visible
    /// Hidden, but its position follows from other markers of its rigid body.
    case fromBody
    /// Hidden, position extrapolated from its last motion. Trust it only briefly.
    case predicted
    case lost
}

public struct MarkerState {
    public var id: Int
    public var color: String
    public var status: TrackStatus
    /// Camera axes: x right, y down, z forward, metres. Nil when lost.
    public var cameraPosition: Vec3?
    public var worldPosition: Vec3?
    public var velocity: Vec3
    /// One-sigma position uncertainty the filter believes it has, metres.
    public var sigma: Double
    /// Set when same-colour markers crossed or disappeared together, so their IDs may have swapped.
    public var idUncertain: Bool
    public var detection: Detection?
    public var distance: Double? { cameraPosition?.length }
}

public struct BodyState {
    public var name: String
    public var status: TrackStatus
    public var visibleMarkers: Int
    /// Body → camera and body → world. The origin is the centroid of all markers, including hidden ones.
    public var cameraPose: Pose?
    public var worldPose: Pose?
    public var velocity: Vec3
    /// rad/s, world axes.
    public var angularVelocity: Vec3
    public var sigma: Double
    public var angleSigma: Double
    /// Average distance between seen and expected marker pixels.
    public var rmsPx: Double
    public var distance: Double? { cameraPose?.t.length }
}

public struct FrameResult {
    public var time: Double
    public var markers: [MarkerState]
    public var bodies: [BodyState]
    public var detections: [Detection]
    /// Camera → world.
    public var cameraPose: Pose
}

/// Turns camera frames into marker positions with stable IDs. Not thread-safe: call from one queue.
public final class MarkerTracker {
    public let config: TrackerConfig
    private let detector: BallDetector
    private let colorOf: [Int] // colour index per marker
    private var points: [PointTrack]
    private var bodies: [BodyTrack]
    private var lastTime: Double?

    /// `bodyPixelTolerance` is how far marker pixels may sit from where the body geometry puts them, one sigma. The
    /// default covers what the per-ball fit cannot know about: lens calibration and geometry a millimetre or so wrong.
    public init(config: TrackerConfig, bodyPixelTolerance: Double = 0.7) {
        self.config = config
        detector = BallDetector(colors: config.colors)
        colorOf = config.markers.map { m in config.colors.firstIndex { $0.name == m.color } ?? -1 }
        points = config.markers.map { _ in PointTrack() }
        bodies = config.bodies.compactMap { b in
            let idx = b.points.compactMap { p in config.markers.firstIndex { $0.id == p.marker } }
            return idx.count == b.points.count && idx.count >= 3 ? BodyTrack(spec: b, markerIndex: idx, pixelFloor: bodyPixelTolerance) : nil
        }
    }

    public func reset() {
        points = points.map { _ in PointTrack() }
        for b in bodies { b.filter = nil }
        lastTime = nil
    }

    /// `cameraPose` maps camera axes (x right, y down, z forward) into the world frame.
    public func process(image: YCbCrImage, depth: DepthImage?, camera: Camera, cameraPose: Pose = .identity,
                        time: Double) -> FrameResult {
        var found = detector.detect(image, camera: camera)
        if let depth {
            for i in found.indices {
                found[i].surfaceDepth = depth.surfaceDepth(at: found[i].pixel, radiusPx: found[i].radiusPx, camera: camera)
            }
        }
        return process(detections: found, camera: camera, cameraPose: cameraPose, time: time)
    }

    public func process(detections: [Detection], camera cam: Camera, cameraPose: Pose = .identity,
                        time: Double) -> FrameResult {
        let dt = lastTime.map { max(0, time - $0) } ?? 0
        if dt > 1 { reset() } // the app was paused
        lastTime = time
        let worldToCam = cameraPose.inverse
        let frame = Frame(detections: detections, cam: cam, camToWorld: cameraPose, worldToCam: worldToCam, dt: dt)

        for i in points.indices { points[i].filter?.predict(dt, config.motion) }

        var used = Set<Int>()
        var match = [Int?](repeating: nil, count: points.count)
        var owner = [BodyTrack?](repeating: nil, count: points.count)
        for b in bodies {
            b.step(frame, config, colorOf, &used, &match)
            if b.filter != nil { for i in b.markerIndex { owner[i] = b } }
        }
        trackPoints(frame, owner, &used, &match)

        // Report.
        var states = [MarkerState]()
        for (i, m) in config.markers.enumerated() {
            let det = match[i].map { detections[$0] }
            if let b = owner[i], let f = b.filter {
                let rb = f.pose.R * b.position(ofMarker: i)
                let world = rb + f.pose.t, vel = f.velocity + f.spin.cross(rb)
                let sigma = (pow(f.positionSigma, 2) + pow(f.angleSigma * rb.length, 2)).squareRoot()
                states.append(MarkerState(id: m.id, color: m.color, status: det != nil ? .visible : (b.visible > 0 ? .fromBody : .predicted),
                                          cameraPosition: worldToCam.apply(world), worldPosition: world, velocity: vel,
                                          sigma: sigma, idUncertain: false, detection: det))
                // Keep the single-marker filter in step, so it can take over smoothly if the body is lost.
                points[i].follow(position: world, velocity: vel, sigma: max(0.005, sigma), seen: det != nil, dt: dt)
            } else {
                let p = points[i], live = p.confirmed ? p.filter : nil
                states.append(MarkerState(id: m.id, color: m.color, status: live == nil ? .lost : (det != nil ? .visible : .predicted),
                                          cameraPosition: live.map { worldToCam.apply($0.position) }, worldPosition: live?.position,
                                          velocity: live?.velocity ?? .zero, sigma: live?.sigma ?? .infinity,
                                          idUncertain: p.uncertain, detection: det))
            }
        }
        let bodyStates = bodies.map { b -> BodyState in
            guard let f = b.filter else {
                return BodyState(name: b.spec.name, status: .lost, visibleMarkers: b.visible, cameraPose: nil, worldPose: nil,
                                 velocity: .zero, angularVelocity: .zero, sigma: .infinity, angleSigma: .infinity, rmsPx: 0)
            }
            return BodyState(name: b.spec.name, status: b.visible > 0 ? .visible : .predicted, visibleMarkers: b.visible,
                             cameraPose: worldToCam * f.pose, worldPose: f.pose, velocity: f.velocity, angularVelocity: f.spin,
                             sigma: f.positionSigma, angleSigma: f.angleSigma, rmsPx: b.rmsPx)
        }
        return FrameResult(time: time, markers: states, bodies: bodyStates, detections: detections, cameraPose: cameraPose)
    }

    // MARK: Markers tracked on their own

    private func trackPoints(_ f: Frame, _ owner: [BodyTrack?], _ used: inout Set<Int>, _ match: inout [Int?]) {
        for color in config.colors.indices {
            let mine = points.indices.filter { colorOf[$0] == color && owner[$0] == nil }
            guard !mine.isEmpty else { continue }
            func free() -> [Int] { f.detections.indices.filter { f.detections[$0].colorIndex == color && !used.contains($0) } }

            // 1. Markers with a live track take the detection closest to where they should be.
            let live = mine.filter { points[$0].filter != nil }
            var dets = free()
            if !live.isEmpty && !dets.isEmpty {
                let cost = live.map { i -> [Double] in
                    let flt = points[i].filter!, p = f.worldToCam.apply(flt.position)
                    guard p.z > 0.05 else { return dets.map { _ in 1e9 } }
                    let uv = f.cam.project(p)
                    let side = f.camToWorld.R * p.unit.anyPerpendicular
                    let s = (flt.cov.variance([side.x, side.y, side.z, 0, 0, 0])).squareRoot() * f.cam.f / p.z
                    return dets.map { d in
                        let e = (f.detections[d].pixel - uv).length, sig = max(3, s)
                        return e * e / (sig * sig)
                    }
                }
                let chosen = LinearAlgebra.assign(cost: cost, gate: 16)
                for (k, d) in chosen.enumerated() {
                    guard let d else { continue }
                    match[live[k]] = dets[d]; used.insert(dets[d])
                    // If another marker of this colour would explain the detection almost as well, the two may have
                    // swapped. Nothing seen later can undo that, so the flag stays until a rigid body or a reset clears it.
                    for o in live.indices where o != k {
                        let now = cost[k][d] + (chosen[o].map { cost[o][$0] } ?? 0)
                        let swapped = cost[o][d] + (chosen[o].map { cost[k][$0] } ?? 0)
                        if swapped < now + 9 && cost[o][d] < 16 { points[live[k]].uncertain = true; points[live[o]].uncertain = true }
                    }
                }
            }
            // 2. Lost markers take what is left: by last known place, or left to right the first time.
            dets = free()
            let lost = mine.filter { points[$0].filter == nil }
            if !lost.isEmpty && !dets.isEmpty {
                let ambiguous = lost.count > 1
                let known = lost.filter { points[$0].lastPosition != nil }
                if !known.isEmpty {
                    let cost = known.map { i in dets.map { (f.point($0, config.markers[i].diameter) - points[i].lastPosition!).length } }
                    for (k, d) in LinearAlgebra.assign(cost: cost, gate: 1e6).enumerated() {
                        if let d { start(known[k], dets[d], f, uncertain: ambiguous, &used, &match) }
                    }
                }
                let fresh = lost.filter { points[$0].lastPosition == nil }
                let left = free().sorted { f.detections[$0].outlineSeen * f.detections[$0].radiusPx > f.detections[$1].outlineSeen * f.detections[$1].radiusPx }
                    .prefix(fresh.count).sorted { f.detections[$0].pixel.x < f.detections[$1].pixel.x }
                for (i, d) in zip(fresh, left) { start(i, d, f, uncertain: false, &used, &match) }
            }
        }
        // 3. A marker that comes back while another of its colour is still hidden could be either one.
        // Markers of a lost body are in the same position from the start: only the body's shape can tell them apart.
        for i in points.indices where owner[i] == nil && match[i] != nil && (points[i].hits == 0 || points[i].missing > 0.1) {
            let twins = points.indices.filter { $0 != i && colorOf[$0] == colorOf[i] }
            let hidden = twins.filter { match[$0] == nil }
            if !hidden.isEmpty { for t in hidden + [i] { points[t].uncertain = true } }
            if !twins.isEmpty && bodies.contains(where: { $0.markerIndex.contains(i) }) { points[i].uncertain = true }
        }
        // 4. Correct the filters.
        for i in points.indices where owner[i] == nil {
            guard let d = match[i] else {
                points[i].miss(f.dt, config.coastTime)
                continue
            }
            let det = f.detections[d], r = det.range(diameter: config.markers[i].diameter, camera: f.cam)
            let ray = f.camToWorld.R * f.cam.ray(det.pixel)
            points[i].hit(measured: f.camToWorld.t + ray * r.range, ray: ray,
                          lateralSigma: max(0.4, det.pixelSigma) * r.range / f.cam.f, rangeSigma: r.sigma)
        }
    }

    private func start(_ i: Int, _ d: Int, _ f: Frame, uncertain: Bool, _ used: inout Set<Int>, _ match: inout [Int?]) {
        points[i].filter = PointFilter(position: f.point(d, config.markers[i].diameter), sigma: 0.1)
        points[i].uncertain = points[i].uncertain || uncertain
        points[i].hits = 0
        points[i].missing = 0
        match[i] = d
        used.insert(d)
    }
}

/// Everything about the current frame that the tracks need.
struct Frame {
    var detections: [Detection]
    var cam: Camera
    var camToWorld, worldToCam: Pose
    var dt: Double
    func point(_ d: Int, _ diameter: Double) -> Vec3 {
        let det = detections[d]
        return camToWorld.apply(cam.ray(det.pixel) * det.range(diameter: diameter, camera: cam).range)
    }
}

private struct PointTrack {
    var filter: PointFilter?
    var lastPosition: Vec3?
    var hits = 0
    var missing = 0.0
    var uncertain = false
    /// Three frames in a row are needed first, so a flash of coloured noise is never reported.
    var confirmed: Bool { hits >= 3 }

    mutating func hit(measured: Vec3, ray: Vec3, lateralSigma: Double, rangeSigma: Double) {
        filter?.update(measured: measured, ray: ray, lateralSigma: lateralSigma, rangeSigma: rangeSigma)
        hits += 1
        missing = 0
        if confirmed { lastPosition = filter?.position }
    }

    mutating func miss(_ dt: Double, _ limit: Double) {
        guard filter != nil else { return }
        missing += dt
        if missing > limit || !confirmed { filter = nil; hits = 0 }
    }

    mutating func follow(position: Vec3, velocity: Vec3, sigma: Double, seen: Bool, dt: Double) {
        var f = PointFilter(position: position, sigma: sigma)
        f.velocity = velocity
        filter = f
        lastPosition = position
        hits = 3
        missing = seen ? 0 : missing + dt
        uncertain = false
    }
}

/// Finds a rigid body among the detections and then follows it.
private final class BodyTrack {
    let spec: RigidBodySpec
    let markerIndex: [Int] // index into config.markers for each body point
    let body: [Vec3]
    var filter: BodyFilter?
    var visible = 0
    var rmsPx = 0.0
    private var blind = 0.0 // seconds without any marker
    private var badFrames = 0, flipVotes = 0, frameNumber = 0, undecided = 0

    private let pixelFloor: Double

    init(spec: RigidBodySpec, markerIndex: [Int], pixelFloor: Double) {
        self.spec = spec; self.markerIndex = markerIndex; self.pixelFloor = pixelFloor
        body = spec.points.map(\.position)
    }

    func position(ofMarker i: Int) -> Vec3 { body[markerIndex.firstIndex(of: i)!] }

    private func observation(_ k: Int, _ d: Int, _ f: Frame, _ c: TrackerConfig) -> BodyObservation {
        let det = f.detections[d], r = det.range(diameter: c.markers[markerIndex[k]].diameter, camera: f.cam)
        // Distance errors of single balls repeat from frame to frame, hence the extra factor.
        return BodyObservation(marker: k, pixel: det.pixel,
                               pixelSigma: (det.pixelSigma * det.pixelSigma + pixelFloor * pixelFloor).squareRoot(),
                               range: r.range, rangeSigma: 3 * r.sigma)
    }

    func step(_ f: Frame, _ c: TrackerConfig, _ colorOf: [Int], _ used: inout Set<Int>, _ match: inout [Int?]) {
        frameNumber += 1
        filter?.predict(f.dt, c.motion)
        if filter != nil {
            follow(f, c, colorOf, &used, &match)
        }
        if filter == nil, let (pose, pairs) = acquire(f, c, colorOf, used) {
            begin(pose, pairs, f, &used, &match)
        }
    }

    private func begin(_ pose: Pose, _ pairs: [(Int, Int)], _ f: Frame, _ used: inout Set<Int>, _ match: inout [Int?]) {
        filter = BodyFilter(pose: f.camToWorld * pose, positionSigma: 0.02, angleSigma: 0.05)
        blind = 0; badFrames = 0; flipVotes = 0
        visible = pairs.count
        for (k, d) in pairs { used.insert(d); match[markerIndex[k]] = d }
    }

    private func follow(_ f: Frame, _ c: TrackerConfig, _ colorOf: [Int], _ used: inout Set<Int>, _ match: inout [Int?]) {
        let dets = f.detections.indices.filter { !used.contains($0) }
        var cost = [[Double]]()
        for (k, b) in body.enumerated() {
            let predicted = filter!.predictPixel(b, f.worldToCam, f.cam)
            cost.append(dets.map { d in
                guard f.detections[d].colorIndex == colorOf[markerIndex[k]], let (uv, s) = predicted else { return 1e9 }
                let e = (f.detections[d].pixel - uv).length
                // Similar-coloured clutter at the wrong distance is rejected here.
                let o = observation(k, d, f, c)
                let expected = f.worldToCam.apply(filter!.pose.apply(b)).length
                guard abs(o.range - expected) < 3 * o.rangeSigma + 0.03 + 3 * filter!.positionSigma else { return 1e9 }
                let sig = (s * s + o.pixelSigma * o.pixelSigma + 1).squareRoot()
                return e * e / (sig * sig)
            })
        }
        let pairs = LinearAlgebra.assign(cost: cost, gate: 16).enumerated().compactMap { k, d in d.map { (k, dets[$0]) } }
        let obs = pairs.map { observation($0.0, $0.1, f, c) }
        for o in obs { filter!.update(o, bodyPoint: body[o.marker], f.worldToCam, f.cam) }
        visible = pairs.count
        blind = visible > 0 ? 0 : blind + f.dt
        for (k, d) in pairs { used.insert(d); match[markerIndex[k]] = d }

        rmsPx = obs.isEmpty ? 0 : (obs.reduce(0.0) {
            let e = f.cam.project((f.worldToCam * filter!.pose).apply(body[$1.marker])) - $1.pixel
            return $0 + e.x * e.x + e.y * e.y
        } / Double(obs.count)).squareRoot()

        // Give up when the pose is no longer believable; a fresh search then starts in the same frame.
        badFrames = rmsPx > 7 * pixelFloor ? badFrames + 1 : 0
        if blind > c.coastTime || filter!.positionSigma > 0.6 || filter!.angleSigma > 0.9 || badFrames > 8 {
            release(&used, &match, pairs)
            return
        }
        // Hardly anything matches: perhaps the body is really somewhere else in the picture.
        if visible < 3 && frameNumber % 5 == 0, let (pose, better) = acquire(f, c, colorOf, []), better.count > visible {
            release(&used, &match, pairs)
            begin(pose, better, f, &used, &match)
        }
        if visible >= 4 && frameNumber % 15 == 0 { checkMirror(obs, f) }
    }

    private func release(_ used: inout Set<Int>, _ match: inout [Int?], _ pairs: [(Int, Int)]) {
        filter = nil; visible = 0; badFrames = 0
        for (k, d) in pairs { used.remove(d); match[markerIndex[k]] = nil }
    }

    /// If the mirrored pose keeps explaining the picture clearly better, switch to it.
    private func checkMirror(_ obs: [BodyObservation], _ f: Frame) {
        let now = f.worldToCam * filter!.pose
        let (same, a) = PoseSolver.refine(now, body, obs, f.cam)
        let (flip, b) = PoseSolver.refine(PoseSolver.mirrored(same, body, obs), body, obs, f.cam)
        flipVotes = b + 20 < a && same.R.angle(to: flip.R) > 0.1 ? flipVotes + 1 : 0
        if flipVotes >= 2 {
            filter = BodyFilter(pose: f.camToWorld * flip, positionSigma: 0.02, angleSigma: 0.05)
            flipVotes = 0
        }
    }

    /// Searches every colour-consistent way to label the detections and keeps the one whose geometry fits.
    private func acquire(_ f: Frame, _ c: TrackerConfig, _ colorOf: [Int], _ used: Set<Int>) -> (Pose, [(Int, Int)])? {
        let n = body.count
        let options: [[(d: Int, o: BodyObservation, p: Vec3)]] = (0..<n).map { k in
            f.detections.indices.filter { !used.contains($0) && f.detections[$0].colorIndex == colorOf[markerIndex[k]] }
                .map { let o = observation(k, $0, f, c); return ($0, o, o.point(f.cam)) }
        }
        guard options.filter({ !$0.isEmpty }).count >= 3 else { return nil }

        struct Candidate { var pose: Pose; var pairs: [(Int, Int)]; var score: Double }
        var found = [Candidate]()
        var budget = 400
        func consistent(_ i: Int, _ a: (d: Int, o: BodyObservation, p: Vec3), _ j: Int, _ b: (d: Int, o: BodyObservation, p: Vec3)) -> Bool {
            guard a.d != b.d else { return false }
            let want = (body[i] - body[j]).length, got = (a.p - b.p).length
            return abs(want - got) < 0.015 + (a.o.rangeSigma * a.o.rangeSigma + b.o.rangeSigma * b.o.rangeSigma).squareRoot()
        }
        for i in 0..<n { for j in (i + 1)..<max(n, i + 1) { for k in (j + 1)..<max(n, j + 1) {
            for a in options[i] { for b in options[j] where consistent(i, a, j, b) {
                for e in options[k] where consistent(i, a, k, e) && consistent(j, b, k, e) {
                    budget -= 1
                    guard budget > 0 else { continue }
                    for s in PoseSolver.solve(body, [a.o, b.o, e.o], f.cam) where s.cost < 40 {
                        // Label the remaining detections by projecting the whole body, then refine on all of them.
                        var pairs = [(i, a.d), (j, b.d), (k, e.d)], obs = [a.o, b.o, e.o]
                        for m in 0..<n where m != i && m != j && m != k {
                            let uv = f.cam.project(s.pose.apply(body[m]))
                            let near = options[m].filter { x in !pairs.contains { $0.1 == x.d } }
                                .min { (f.detections[$0.d].pixel - uv).length < (f.detections[$1.d].pixel - uv).length }
                            if let near, (near.o.pixel - uv).length < max(25, 0.6 * f.detections[near.d].radiusPx) {
                                pairs.append((m, near.d)); obs.append(near.o)
                            }
                        }
                        let (pose, cost) = PoseSolver.refine(s.pose, body, obs, f.cam)
                        guard cost.isFinite, cost < 9 * Double(obs.count) else { continue }
                        // Each extra explained marker is worth more than a small misfit.
                        found.append(Candidate(pose: pose, pairs: pairs, score: cost - 25 * Double(obs.count)))
                    }
                }
            } }
        } } }
        guard let best = found.min(by: { $0.score < $1.score }) else { return nil }
        // Wait while a clearly different answer fits almost as well, but not for ever.
        let rival = found.contains {
            $0.score < best.score + 9 && ($0.pose.R.angle(to: best.pose.R) > 0.35 || ($0.pose.t - best.pose.t).length > 0.1)
        }
        undecided = rival ? undecided + 1 : 0
        guard !rival || undecided > 20 else { return nil }
        undecided = 0
        return (best.pose, best.pairs)
    }
}
