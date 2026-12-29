import Foundation
import MarkerCore

// Measures the whole pipeline (pixels in, metres out) on rendered frames with known ground truth.
// Usage: SimBench distance | body | body2m | bodyfast | free | swap | stream   [csv output path]

let paint: [String: Vec3] = ["red": Vec3(205, 32, 36), "yellow": Vec3(228, 200, 28), "green": Vec3(28, 150, 62),
                             "blue": Vec3(28, 72, 190), "magenta": Vec3(205, 40, 140)]
func percentile(_ v: [Double], _ p: Double) -> Double { v.isEmpty ? .nan : v.sorted()[min(v.count - 1, Int(p * Double(v.count)))] }
func rms(_ v: [Double]) -> Double { (v.reduce(0) { $0 + $1 * $1 } / Double(max(1, v.count))).squareRoot() }
func fmt(_ v: Double, _ d: Int = 1) -> String { String(format: "%.\(d)f", v) }

let layout: [(id: Int, color: String, p: Vec3)] = [
    (1, "red", Vec3(0.05, -0.11, 0.12)), // left of marker 5 when learning starts, as the app numbers them
    (2, "yellow", Vec3(-0.10, 0.08, 0.00)), (3, "green", Vec3(-0.06, -0.12, 0.05)),
    (4, "blue", Vec3(0.02, 0.05, 0.17)), (5, "red", Vec3(0.12, 0.00, 0.02)),
]
let specs = layout.map { MarkerSpec(id: $0.id, color: $0.color) }
let trueBody = RigidBodySpec(name: "robot", points: layout.map { ($0.id, $0.p) })
/// Body axes are z-up; the camera's are y-down.
let upright = Mat3(columns: Vec3(1, 0, 0), Vec3(0, 0, 1), Vec3(0, -1, 0))

func spheres(_ pose: Pose, _ v: Vec3, _ spin: Vec3, painted: [Sphere] = []) -> [Sphere] {
    trueBody.points.map { p in
        let rb = pose.R * p.position
        // Real balls are never exactly their nominal size: these are 0.5 % off.
        return Sphere(center: pose.t + rb, radius: 0.0201, rgb: paint[layout.first { $0.id == p.marker }!.color]!, velocity: v + spin.cross(rb))
    } + [Sphere(center: pose.apply(Vec3(0, 0, -0.03)), radius: 0.055, rgb: Vec3(70, 72, 76), velocity: v, isBall: false)]
}

/// The app only knows the camera's focal length approximately (0.2 % off here).
func assumedCamera(_ c: Camera) -> Camera { var k = c; k.fx *= 1.002; k.fy *= 1.002; return k }

func learnBody(_ r: Renderer) -> BodyLearner.Result {
    var learner = BodyLearner(markers: specs, colors: ColorModel.defaults)
    let detector = BallDetector(colors: ColorModel.defaults), cam = assumedCamera(r.cam)
    var t = 0.0
    while learner.frameCount < learner.maxFrames && t < 25 {
        // The user turns the robot by hand about 0.9 m from the phone.
        let yaw = 0.5 * t, pose = Pose(R: Mat3.rotation(Vec3(0.5 * sin(0.7 * t), 0, 0.25 * sin(0.4 * t))) * Mat3.rotation(Vec3(0, -yaw, 0)) * upright,
                                       t: Vec3(0.05 * sin(t), 0, 0.9 + 0.1 * sin(0.5 * t)))
        r.render(spheres(pose, .zero, Vec3(0, -0.5, 0))) { img, d in
            learner.add(detections: detector.detect(img, camera: cam), camera: cam, time: t)
        }
        t += 1.0 / 15
    }
    print("learning took \(fmt(t)) s of turning, kept \(learner.frameCount) frames")
    return learner.solve(name: "robot")!
}

switch CommandLine.arguments.dropFirst().first ?? "distance" {
case "distance":
    print("ball_mm dist_m | size-only err mm (mean±sd) | LiDAR+size err mm (mean±sd) | sideways sd mm | found")
    for dia in [0.040, 0.060] {
        for z in [0.5, 1.0, 1.5, 2.0, 3.0] {
            let r = Renderer(post: nil, seed: UInt64(z * 1000 + dia * 1e5))
            let det = BallDetector(colors: ColorModel.defaults), cam = assumedCamera(r.cam)
            var a = [Double](), b = [Double](), lat = [Double](), n = 0
            var rng = RNG(7)
            for k in 0..<60 {
                let c = Vec3((rng.uniform() - 0.5) * 0.5 * z, (rng.uniform() - 0.5) * 0.4 * z, z)
                r.render([Sphere(center: c, radius: dia / 2 * 1.005, rgb: paint[["red", "yellow", "green", "blue"][k % 4]]!)]) { img, d in
                    let want = r.cam.project(c)
                    guard var x = det.detect(img, camera: cam).min(by: { ($0.pixel - want).length < ($1.pixel - want).length }), (x.pixel - want).length < 6 else { return }
                    n += 1
                    let s = Double(256) / 1920
                    x.surfaceDepth = { () -> Double in
                        let i = Int(x.pixel.x * s), j = Int(x.pixel.y * s)
                        return Double(d.depth[j * d.depthStride + i])
                    }()
                    let e = x.range(diameter: dia, camera: cam)
                    a.append((e.fromSize - c.length) * 1000); b.append((e.range - c.length) * 1000)
                    lat.append((x.pixel - want).x / r.cam.fx * z * 1000)
                }
            }
            func ms(_ v: [Double]) -> String {
                let m = v.reduce(0, +) / Double(max(1, v.count))
                return "\(fmt(m)) ± \(fmt(rms(v.map { $0 - m })))"
            }
            print("\(Int(dia * 1000))      \(fmt(z))    | \(ms(a)) | \(ms(b)) | \(fmt(rms(lat), 2)) | \(n)/60")
        }
    }

case "body", "body2m", "bodyfast":
    let mode = CommandLine.arguments[1]
    let r = Renderer(post: nil, seed: 3)
    let learned = learnBody(r)
    // As the user would: measure one marker pair with a ruler, here with a 1 mm error.
    let pairLen = trueBody.distance(1, 2)! + 0.001
    let body = learned.body.rescaled(1, 2, to: pairLen)
    var worst = 0.0
    for a in 1...5 { for b in 1...5 where b > a { worst = max(worst, abs(body.distance(a, b)! - trueBody.distance(a, b)!)) } }
    let raw = learned.body.distance(1, 2)! / trueBody.distance(1, 2)!
    print("learned body: rms \(fmt(learned.rmsPx, 2)) px, turned \(Int(learned.rotationDegrees))°, scale before ruler step \(fmt((raw - 1) * 100, 2)) %, worst marker-pair error after \(fmt(worst * 1000, 2)) mm, warnings: \(body.problems(markers: specs))")

    let far = mode == "body2m" ? 2.2 : 1.7, speed = mode == "bodyfast" ? 2.2 : 1.0
    let scene = Renderer(post: (-0.06, 0.06), seed: 5)
    let tracker = MarkerTracker(config: TrackerConfig(markers: specs, bodies: [body], motion: speed > 1.5 ? .fast : .normal))
    func truth(_ t: Double) -> Pose {
        let s = 0.7 * speed * t
        return Pose(R: Mat3.rotation(Vec3(0.12 * sin(1.1 * s), 0, 0.1 * sin(0.8 * s))) * Mat3.rotation(Vec3(0, -0.9 * s, 0)) * upright,
                    t: Vec3(0.55 * sin(s), 0.12 + 0.05 * sin(1.7 * s), far + 0.35 * cos(0.8 * s)))
    }
    // The learned body has its own axes; find the fixed rotation between them and the true ones.
    let lp = body.points.map(\.position), tp = trueBody.points.map(\.position)
    func alignRotation() -> Mat3 { // body(true) → body(learned), via two marker directions
        func frame(_ p: [Vec3]) -> Mat3 { let x = (p[0] - p[1]).unit, z = x.cross(p[2] - p[1]).unit; return Mat3(columns: x, z.cross(x), z) }
        return frame(lp) * frame(tp).transpose
    }
    let axes = alignRotation()
    var errC = [Double](), errDist = [Double](), errAng = [Double](), errVisible = [Double](), errHidden = [Double](), ms = [Double]()
    var hiddenFrames = 0, totalFrames = 0, lostFrames = 0, wrong = 0, silent = 0, reported = 0, jumps = 0, last: Vec3?, cap = 0.0, byVisible = [Int: [Double]]()
    var csv = "t,true_dist,dist,visible,true_x,true_y,true_z,x,y,z\n"
    let cam = assumedCamera(scene.cam)
    let n = 900
    for k in 0..<n {
        let t = Double(k) / 60, p = truth(t), q = truth(t + 1e-4)
        let v = (q.t - p.t) / 1e-4
        let dR = q.R * p.R.transpose, spin = Vec3(dR.r2.y - dR.r1.z, dR.r0.z - dR.r2.x, dR.r1.x - dR.r0.y) / 2e-4
        cap = max(cap, v.length)
        scene.render(spheres(p, v, spin)) { img, d in
            let c0 = DispatchTime.now().uptimeNanoseconds
            let out = tracker.process(image: img, depth: d, camera: cam, time: t)
            ms.append(Double(DispatchTime.now().uptimeNanoseconds - c0) / 1e6)
            totalFrames += 1
            let b = out.bodies[0]
            if let e = b.cameraPose {
                let d3 = (e.t - p.t).length * 1000
                // Error that changes by more than 15 mm within one frame: a jump a robot controller would feel.
                if let l = last, ((e.t - p.t) - l).length > 0.015 { jumps += 1 }
                last = e.t - p.t
                errC.append(d3); errDist.append(abs(e.t.length - p.t.length) * 1000)
                byVisible[b.visibleMarkers, default: []].append(d3)
                errAng.append((e.R * axes).angle(to: p.R) * 180 / .pi)
            } else { lostFrames += 1; last = nil }
            for m in out.markers {
                let tr = p.apply(trueBody.points.first { $0.marker == m.id }!.position)
                guard let c = m.cameraPosition else { continue }
                let e = (c - tr).length * 1000
                reported += 1
                if m.status == .visible { errVisible.append(e) } else { errHidden.append(e); hiddenFrames += 1 }
                // Wrong ID: the reported position is closer to another marker's true position.
                let nearest = trueBody.points.min { (p.apply($0.position) - c).length < (p.apply($1.position) - c).length }!
                if nearest.marker != m.id { wrong += 1; if !m.idUncertain { silent += 1 } }
            }
            if ProcessInfo.processInfo.environment["DEBUG"] != nil {
                let trueSeen = trueBody.points.filter { q in // true visibility: not behind the post
                    let c = p.apply(q.position); return abs(c.x / c.z * 1.1) > 0.06 }.count
                var line = "\(k) seenTrue=\(trueSeen) det=\(out.detections.count) body=\(b.status) n=\(b.visibleMarkers) rms=\(fmt(b.rmsPx)) "
                for m in out.markers {
                    let tr = p.apply(trueBody.points.first { $0.marker == m.id }!.position)
                    line += "\(m.id):\(m.status.rawValue.prefix(4))\(m.idUncertain ? "?" : "")/\(m.cameraPosition.map { fmt(($0 - tr).length * 1000, 0) } ?? "-") "
                }
                print(line)
            }
            let e = b.cameraPose?.t
            csv += "\(t),\(p.t.length),\(e.map { "\($0.length)" } ?? ""),\(b.visibleMarkers),\(p.t.x),\(p.t.y),\(p.t.z),\(e.map { "\($0.x),\($0.y),\($0.z)" } ?? ",,")\n"
        }
    }
    print("\(mode): \(n) frames, top speed \(fmt(cap, 2)) m/s, distance \(fmt(far - 0.35))–\(fmt(far + 0.35)) m")
    print("  centroid 3D error mm: median \(fmt(percentile(errC, 0.5))), rms \(fmt(rms(errC))), 95% \(fmt(percentile(errC, 0.95))), max \(fmt(errC.max() ?? 0))")
    print("  distance error mm: rms \(fmt(rms(errDist))); angle error deg: median \(fmt(percentile(errAng, 0.5), 2)), 95% \(fmt(percentile(errAng, 0.95), 2)), max \(fmt(errAng.max() ?? 0))")
    print("  marker error mm: visible rms \(fmt(rms(errVisible))), hidden rms \(fmt(rms(errHidden))) (\(hiddenFrames) hidden marker-frames of \(reported))")
    print("  wrong IDs: \(wrong) of \(reported), not flagged: \(silent); body lost in \(lostFrames) of \(totalFrames) frames; sudden jumps over 15 mm: \(jumps)")
    print("  rms by visible markers: " + byVisible.keys.sorted().map { "\($0): \(fmt(rms(byVisible[$0]!))) mm (\(byVisible[$0]!.count) fr)" }.joined(separator: ", "))
    print("  processing ms/frame: median \(fmt(percentile(ms, 0.5))), 99% \(fmt(percentile(ms, 0.99)))")
    if CommandLine.arguments.count > 2 { try! csv.write(toFile: CommandLine.arguments[2], atomically: true, encoding: .utf8) }

case "stream":
    // Prints the packets the phone would send, one per line: the test data for the ROS 2 node.
    let scene = Renderer(post: (-0.06, 0.06), seed: 5), cam = assumedCamera(scene.cam)
    let tracker = MarkerTracker(config: TrackerConfig(markers: specs, bodies: [trueBody]))
    // Phone 1 m above the floor, tilted 10° down; ARKit world axes (y up, -z forward). Zero point on the floor, 1.7 m ahead.
    let tilt = 10 * Double.pi / 180, origin = Vec3(0, -1, -1.7)
    let camPose = Pose(R: Mat3.rotation(Vec3(-tilt, 0, 0)) * Mat3(columns: Vec3(1, 0, 0), Vec3(0, -1, 0), Vec3(0, 0, -1)))
    for k in 0..<360 {
        let t = Double(k) / 60
        // The robot turns left on a circle of 0.5 m radius, 0.7 m above the floor. Its body axes are z-up.
        let a = 0.9 * t, world = Pose(R: Mat3.rotation(Vec3(0, a, 0)) * Mat3(columns: Vec3(0, 0, -1), Vec3(-1, 0, 0), Vec3(0, 1, 0)),
                                      t: origin + Vec3(0.5 * cos(a), 0.7, -0.5 * sin(a)))
        let p = camPose.inverse * world, vel = camPose.R.transpose * Vec3(-0.45 * sin(a), 0, -0.45 * cos(a))
        scene.render(spheres(p, vel, camPose.R.transpose * Vec3(0, 0.9, 0))) { img, d in
            let r = tracker.process(image: img, depth: d, camera: cam, cameraPose: camPose, time: 5000 + t)
            print(String(decoding: try! StreamMessage(r, origin: origin).json(), as: UTF8.self))
        }
    }

case "free", "swap":
    // Separate markers with no rigid body. "free": different colours. "swap": two reds that cross behind the post.
    let same = CommandLine.arguments[1] == "swap"
    let cols = same ? ["red", "red", "green"] : ["red", "yellow", "green"]
    let cfg = TrackerConfig(markers: cols.enumerated().map { MarkerSpec(id: $0.offset + 1, color: $0.element) })
    let scene = Renderer(post: (-0.06, 0.06), seed: 9), tracker = MarkerTracker(config: cfg), cam = assumedCamera(scene.cam)
    func pos(_ i: Int, _ t: Double) -> Vec3 {
        [Vec3(-0.45 * cos(0.9 * t), -0.15, 1.6 + 0.2 * sin(t)), Vec3(0.45 * cos(0.9 * t + 0.1), 0.02, 1.8 + 0.2 * cos(t)),
         Vec3(0.4 * sin(0.8 * t), 0.2, 1.5)][i]
    }
    var vis = [Double](), pred = [Double](), wrong = 0, lost = 0, total = 0, flagged = 0
    for k in 0..<900 {
        let t = Double(k) / 60
        scene.render((0..<3).map { Sphere(center: pos($0, t), radius: 0.0201, rgb: paint[cols[$0]]!, velocity: (pos($0, t + 1e-4) - pos($0, t)) / 1e-4) }) { img, d in
            let out = tracker.process(image: img, depth: d, camera: cam, time: t)
            for (i, m) in out.markers.enumerated() where k > 5 {
                total += 1
                guard let c = m.cameraPosition else { lost += 1; continue }
                let e = (c - pos(i, t)).length * 1000
                if m.status == .visible { vis.append(e) } else { pred.append(e) }
                let near = (0..<3).min { (pos($0, t) - c).length < (pos($1, t) - c).length }!
                if near != i { wrong += 1; if m.idUncertain { flagged += 1 } }
            }
        }
    }
    print("\(same ? "swap" : "free"): visible rms \(fmt(rms(vis))) mm (95% \(fmt(percentile(vis, 0.95)))), predicted-while-hidden rms \(fmt(rms(pred))) mm (\(pred.count) samples), lost \(lost)/\(total), wrong ID \(wrong) (of which flagged uncertain: \(flagged))")

default:
    print("unknown scenario")
}
