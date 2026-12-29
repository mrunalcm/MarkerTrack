import XCTest
@testable import MarkerCore

private let cam = Camera(fx: 1450, fy: 1450, cx: 960, cy: 720, width: 1920, height: 1440)
private let names = ColorModel.defaults.map(\.name)
private let layout: [(Int, String, Vec3)] = [
    (1, "red", Vec3(0.12, 0, 0.02)), (2, "yellow", Vec3(-0.10, 0.08, 0)), (3, "green", Vec3(-0.06, -0.12, 0.05)),
    (4, "blue", Vec3(0.02, 0.05, 0.17)), (5, "red", Vec3(0.05, -0.11, 0.12)),
]
private let specs = layout.map { MarkerSpec(id: $0.0, color: $0.1) }
private let body = RigidBodySpec(name: "robot", points: layout.map { ($0.0, $0.2) })

/// A perfect detection of a 40 mm ball centred at p.
private func see(_ color: String, _ p: Vec3) -> Detection {
    let a = asin(0.02 / p.length)
    return Detection(colorIndex: names.firstIndex(of: color)!, pixel: cam.project(p), pixelSigma: 0.2, radiusPx: a * cam.f,
                     angularRadius: a, angularRadiusSigma: 0.2 / cam.f, outlineSeen: 1)
}
private func path(_ t: Double) -> Pose {
    Pose(R: Mat3.rotation(Vec3(0.3 * sin(t), 0.8 * t, 0.2)), t: Vec3(0.4 * sin(t), 0.1, 1.6 + 0.2 * cos(t)))
}

final class MarkerCoreTests: XCTestCase {
    func testQuaternionRoundTrip() {
        for w in [Vec3(0.1, 0.2, 0.3), Vec3(3, 0, 0.1), Vec3(0, 3.1, 0), Vec3(0.1, 0, -3)] {
            let r = Mat3.rotation(w)
            XCTAssertLessThan(Mat3(quaternion: r.quaternion).angle(to: r), 1e-6)
        }
    }

    func testAlignRecoversPose() {
        let p = path(1.3), pts = layout.map(\.2), q = PoseSolver.align(pts, pts.map(p.apply))
        XCTAssertLessThan(q.R.angle(to: p.R), 1e-6)
        XCTAssertLessThan((q.t - p.t).length, 1e-9)
    }

    func testAssignmentIsOptimalAndRespectsGate() {
        XCTAssertEqual(LinearAlgebra.assign(cost: [[1, 2], [1.1, 9]], gate: 16), [1, 0]) // greedy would pick 0 first
        XCTAssertEqual(LinearAlgebra.assign(cost: [[1], [2]], gate: 16), [0, nil])
        XCTAssertEqual(LinearAlgebra.assign(cost: [[50, 3]], gate: 16), [1])
        XCTAssertEqual(LinearAlgebra.assign(cost: [[50, 30]], gate: 16), [nil])
    }

    func testRangeUsesLidarOnlyWhenBallIsWideEnough() {
        var near = see("red", Vec3(0, 0, 0.6)), far = see("red", Vec3(0, 0, 2.5))
        near.surfaceDepth = 0.6 - 0.93 * 0.02; far.surfaceDepth = 2.6
        XCTAssertTrue(near.range(diameter: 0.04, camera: cam).usedLidar)
        XCTAssertFalse(far.range(diameter: 0.04, camera: cam).usedLidar)
        XCTAssertEqual(far.range(diameter: 0.04, camera: cam).range, 2.5, accuracy: 1e-6)
    }

    /// Two red markers, hidden in turn: positions of hidden markers and all IDs must stay right.
    func testBodyKeepsIDsAndCentroidThroughOcclusion() throws {
        let tracker = MarkerTracker(config: TrackerConfig(markers: specs, bodies: [body]))
        for k in 0..<240 {
            let t = Double(k) / 60, pose = path(t)
            // 1 s with three balls in view, 0.5 s with two, 0.25 s with one.
            let (hidden, limit): (Set<Int>, Double) = 60..<120 ~= k ? ([1, 3], 0.01) : 120..<150 ~= k ? ([5, 2, 4], 0.05) : 180..<195 ~= k ? ([1, 2, 3, 4], 0.05) : ([], 0.01)
            let dets = body.points.filter { !hidden.contains($0.marker) }.map { p in see(specs.first { $0.id == p.marker }!.color, pose.apply(p.position)) }
            let r = tracker.process(detections: dets.reversed(), camera: cam, time: t)
            guard k > 2 else { continue }
            let found = try XCTUnwrap(r.bodies[0].cameraPose, "body lost in frame \(k)")
            if !hidden.isEmpty || k % 60 > 10 { XCTAssertLessThan((found.t - pose.t).length, limit, "frame \(k)") }
            for m in r.markers {
                XCTAssertEqual(m.status, hidden.contains(m.id) ? .fromBody : .visible, "marker \(m.id) frame \(k)")
            }
        }
    }

    /// With two balls in view, rotation about the line between them cannot be seen. After a while the body must be
    /// reported as lost instead of as a confident guess.
    func testBodyIsGivenUpWhenPoseIsUnobservable() {
        let tracker = MarkerTracker(config: TrackerConfig(markers: specs, bodies: [body]))
        var r: FrameResult!
        for k in 0..<240 {
            let t = Double(k) / 60, pts = k < 60 ? body.points : body.points.filter { [1, 3].contains($0.marker) }
            r = tracker.process(detections: pts.map { p in see(specs.first { $0.id == p.marker }!.color, path(t).apply(p.position)) }, camera: cam, time: t)
        }
        XCTAssertEqual(r.bodies[0].status, .lost)
        XCTAssertEqual(r.markers[2].status, .visible) // the visible balls are still tracked on their own
        XCTAssertEqual(r.markers[1].status, .lost)
    }

    /// World coordinates must not move when the phone does.
    func testMovingCamera() {
        let tracker = MarkerTracker(config: TrackerConfig(markers: specs, bodies: [body])), world = Pose(t: Vec3(0, 0, 1.6))
        for k in 0..<90 {
            let t = Double(k) / 60, camPose = Pose(R: Mat3.rotation(Vec3(0, 0.1 * sin(3 * t), 0)), t: Vec3(0.1 * sin(2 * t), 0, 0))
            let dets = body.points.map { p in see(specs.first { $0.id == p.marker }!.color, camPose.inverse.apply(world.apply(p.position))) }
            let r = tracker.process(detections: dets, camera: cam, cameraPose: camPose, time: t)
            if k > 3 { XCTAssertLessThan((r.bodies[0].worldPose!.t - world.t).length, 0.002) }
        }
    }

    /// Two reds vanish; only one returns. Nothing can tell which one, so it must be marked as uncertain.
    func testAmbiguousReturnIsFlagged() {
        let tracker = MarkerTracker(config: TrackerConfig(markers: [MarkerSpec(id: 1, color: "red"), MarkerSpec(id: 2, color: "red")]))
        func frame(_ k: Int, _ ps: [Vec3]) -> FrameResult { tracker.process(detections: ps.map { see("red", $0) }, camera: cam, time: Double(k) / 60) }
        var r = frame(0, [])
        for k in 1..<30 { r = frame(k, [Vec3(-0.2, 0, 1.5), Vec3(0.2, 0, 1.5)]) }
        XCTAssertEqual(r.markers.map(\.idUncertain), [false, false])
        XCTAssertLessThan(r.markers[0].cameraPosition!.x, 0) // numbered left to right
        for k in 30..<70 { r = frame(k, []) }
        XCTAssertEqual(r.markers.map(\.status), [.lost, .lost])
        for k in 70..<80 { r = frame(k, [Vec3(0, 0, 1.5)]) }
        XCTAssertTrue(r.markers.contains { $0.status == .visible && $0.idUncertain })
    }

    func testLearnedBodyMatchesTruth() throws {
        var learner = BodyLearner(markers: specs, colors: ColorModel.defaults)
        var ids: [Int: Int] = [:] // same-colour IDs follow left-to-right order in the first frame
        for k in 0..<300 {
            let t = Double(k) / 15, pose = Pose(R: Mat3.rotation(Vec3(0.4 * sin(t), 0, 0)) * Mat3.rotation(Vec3(0, 0.5 * t, 0)), t: Vec3(0, 0, 0.9))
            if k == 0 {
                let reds = body.points.filter { [1, 5].contains($0.marker) }.sorted { cam.project(pose.apply($0.position)).x < cam.project(pose.apply($1.position)).x }
                ids = [1: reds[0].marker, 5: reds[1].marker, 2: 2, 3: 3, 4: 4]
            }
            learner.add(detections: body.points.map { p in see(specs.first { $0.id == p.marker }!.color, pose.apply(p.position)) }, camera: cam, time: t)
        }
        let r = try XCTUnwrap(learner.solve(name: "robot"))
        XCTAssertEqual(learner.frameCount, 60)
        XCTAssertGreaterThan(r.rotationDegrees, 40)
        for a in 1...5 { for b in 1...5 where a < b {
            XCTAssertEqual(r.body.distance(a, b)!, body.distance(ids[a]!, ids[b]!)!, accuracy: 0.001)
        } }
        XCTAssertEqual(r.body.rescaled(1, 2, to: 0.3).distance(1, 2)!, 0.3, accuracy: 1e-9)
    }

    func testLayoutWarnings() {
        let square = RigidBodySpec(name: "flat", points: [(1, Vec3(0, 0, 0)), (2, Vec3(0.2, 0, 0)), (3, Vec3(0.2, 0.2, 0)), (4, Vec3(0, 0.2, 0))])
        let p = square.problems(markers: (1...4).map { MarkerSpec(id: $0, color: "red") })
        XCTAssertTrue(p.contains { $0.contains("one plane") })
        XCTAssertTrue(p.contains { $0.contains("IDs could swap") })
        XCTAssertEqual(body.problems(markers: specs), [])
    }

    /// Draws one ball, increasingly covered from the left, and checks that its true centre and size are still found.
    func testPartlyHiddenBallInPixels() throws {
        let w = 1920, h = 1440, c = Vec2(cam.cx, cam.cy)
        for radius in [10.0, 30.0] { for cover in [0.0, 0.2, 0.3, 0.4, 0.5, 0.6] {
            let y = [UInt8](repeating: 120, count: w * h)
            var uv = [UInt8](repeating: 128, count: w * h / 2)
            for j in 0..<(h / 2) { for i in 0..<(w / 2) {
                let p = Vec2(Double(2 * i) + 0.5, Double(2 * j) + 0.5)
                guard p.x > c.x - radius + 2 * radius * cover else { continue }
                let inside = max(0, min(1, (radius - (p - c).length) / 2 + 0.5)) // 2 px soft edge
                uv[(j * w / 2 + i) * 2] = UInt8(128 - 30 * inside); uv[(j * w / 2 + i) * 2 + 1] = UInt8(128 + 85 * inside)
            } }
            let found = y.withUnsafeBufferPointer { yp in uv.withUnsafeBufferPointer { cp in
                BallDetector(colors: ColorModel.defaults).detect(YCbCrImage(y: yp.baseAddress!, yStride: w, cbcr: cp.baseAddress!, cbcrStride: w, width: w, height: h), camera: cam)
            } }
            let d = try XCTUnwrap(found.first, "radius \(radius), \(Int(cover * 100)) % covered")
            XCTAssertEqual(found.count, 1)
            XCTAssertEqual(names[d.colorIndex], "red")
            XCTAssertLessThan((d.pixel - c).length, cover == 0 ? 0.2 : 1.5, "radius \(radius), cover \(cover)")
            XCTAssertEqual(d.radiusPx, radius, accuracy: cover == 0 ? 0.3 : 1.5, "radius \(radius), cover \(cover)")
        } }
    }

    /// A yellow ball sliding behind a red one must never be reported with the red ball's outline.
    func testBallBehindAnotherColour() {
        let w = 1920, h = 1440, red = Vec2(cam.cx, cam.cy)
        for shift in stride(from: 2.0, through: 50, by: 4) {
            let yellow = red + Vec2(shift, 3), y = [UInt8](repeating: 150, count: w * h)
            var uv = [UInt8](repeating: 128, count: w * h / 2)
            for j in 0..<(h / 2) { for i in 0..<(w / 2) {
                let p = Vec2(Double(2 * i) + 0.5, Double(2 * j) + 0.5)
                func cover(_ c: Vec2, _ r: Double) -> Double { max(0, min(1, (r - (p - c).length) / 3 + 0.5)) }
                let a = cover(red, 24), b = cover(yellow, 20) * (1 - a)
                uv[(j * w / 2 + i) * 2] = UInt8(128 - 30 * a - 90 * b); uv[(j * w / 2 + i) * 2 + 1] = UInt8(128 + 85 * a + 25 * b)
            } }
            let found = y.withUnsafeBufferPointer { yp in uv.withUnsafeBufferPointer { cp in
                BallDetector(colors: ColorModel.defaults).detect(YCbCrImage(y: yp.baseAddress!, yStride: w, cbcr: cp.baseAddress!, cbcrStride: w, width: w, height: h), camera: cam)
            } }
            XCTAssertEqual(found.filter { names[$0.colorIndex] == "red" }.count, 1, "shift \(shift)")
            for d in found where names[d.colorIndex] == "yellow" {
                XCTAssertLessThan((d.pixel - yellow).length, 2.5, "shift \(shift)")
                XCTAssertEqual(d.radiusPx, 20, accuracy: 2.5, "shift \(shift)")
            }
            if shift >= 26 { XCTAssertTrue(found.contains { names[$0.colorIndex] == "yellow" }, "yellow missed at shift \(shift)") }
        }
    }

    func testCSVColumnsMatchHeader() {
        let tracker = MarkerTracker(config: TrackerConfig(markers: specs, bodies: [body])), log = CSVLog(startTime: 0, markers: specs)
        for dets in [[], body.points.map { p in see(specs.first { $0.id == p.marker }!.color, path(0).apply(p.position)) }] {
            let r = tracker.process(detections: dets, camera: cam, time: 0.01)
            func columns(_ s: String) -> Set<Int> { Set(s.split(separator: "\n").map { $0.split(separator: ",", omittingEmptySubsequences: false).count }) }
            XCTAssertEqual(columns(log.markerRows(r, camera: cam)), columns(CSVLog.markerHeader))
            XCTAssertEqual(columns(log.bodyRows(r)), columns(CSVLog.bodyHeader))
        }
    }

    func testStreamMessage() throws {
        let tracker = MarkerTracker(config: TrackerConfig(markers: specs, bodies: [body])), pose = path(0), origin = Vec3(0, 0, 1)
        // Nothing found: must still encode, although the internal uncertainties are infinite.
        let empty = StreamMessage(tracker.process(detections: [], camera: cam, time: 1), origin: origin)
        XCTAssertEqual(try JSONDecoder().decode(StreamMessage.self, from: empty.json()), empty)
        XCTAssertNil(empty.bodies[0].pose)
        let dets = body.points.map { p in see(specs.first { $0.id == p.marker }!.color, pose.apply(p.position)) }
        let m = StreamMessage(tracker.process(detections: dets, camera: cam, time: 1.01), origin: origin), p = try XCTUnwrap(m.bodies[0].pose)
        for i in 0..<3 { XCTAssertEqual(p.p[i], (pose.t - origin)[i], accuracy: 0.005) }
        XCTAssertLessThan(try m.json().count, 1400) // fits one network packet
    }

    func testConfigSurvivesJSON() throws {
        let c = TrackerConfig(markers: specs, bodies: [body], motion: .fast)
        XCTAssertEqual(try JSONDecoder().decode(TrackerConfig.self, from: JSONEncoder().encode(c)), c)
    }
}
