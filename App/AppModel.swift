import MarkerCore
import SwiftUI

/// What the user has set up. Saved as Documents/setup.json, which can also be edited or backed up in the Files app.
struct Setup: Codable, Equatable {
    var tracker = TrackerConfig(markers: [
        MarkerSpec(id: 1, color: "red"), MarkerSpec(id: 2, color: "yellow"), MarkerSpec(id: 3, color: "green"), MarkerSpec(id: 4, color: "blue"),
    ])
    var tripod = true
    var recordVideo = true
    var streamEnabled = false
    var streamHost = ""
    var streamPort = 5005
}

extension Setup {
    /// Fields added in later versions are optional, so an update never throws away a saved setup.
    init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        tracker = try c.decode(TrackerConfig.self, forKey: .tracker)
        tripod = try c.decode(Bool.self, forKey: .tripod)
        recordVideo = try c.decode(Bool.self, forKey: .recordVideo)
        streamEnabled = try c.decodeIfPresent(Bool.self, forKey: .streamEnabled) ?? false
        streamHost = try c.decodeIfPresent(String.self, forKey: .streamHost) ?? ""
        streamPort = try c.decodeIfPresent(Int.self, forKey: .streamPort) ?? 5005
    }
}

struct ChartPoint: Identifiable {
    let id: Int
    let time: Double
    let distance: Double
    let series: String
}

@MainActor
final class AppModel: ObservableObject {
    enum Mode: Equatable { case tracking, pickColor(String), learningBody }

    @Published var setup: Setup { didSet { if setup != oldValue { save(); settingsChanged(from: oldValue) } } }
    @Published private(set) var output: CameraSession.Output?
    @Published private(set) var chart: [ChartPoint] = []
    @Published var mode = Mode.tracking
    @Published var message: String?
    @Published private(set) var isRecording = false
    @Published private(set) var cameraLocked = false

    let camera = CameraSession()
    private var chartStart: Double?, lastChart = 0.0, chartID = 0
    private static var file: URL { FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0].appendingPathComponent("setup.json") }

    init() {
        setup = (try? JSONDecoder().decode(Setup.self, from: Data(contentsOf: Self.file))) ?? Setup()
        camera.onOutput = { [weak self] out in MainActor.assumeIsolated { self?.receive(out) } }
        camera.onEvent = { [weak self] e in MainActor.assumeIsolated { self?.handle(e) } }
        camera.apply(setup.tracker, tripod: setup.tripod)
        applyStream()
    }

    /// Restarts only what a change affects, so that editing the PC address does not interrupt tracking.
    private func settingsChanged(from old: Setup) {
        if setup.tracker != old.tracker || setup.tripod != old.tripod { camera.apply(setup.tracker, tripod: setup.tripod) }
        if setup.streamEnabled != old.streamEnabled || (setup.streamEnabled && (setup.streamHost != old.streamHost || setup.streamPort != old.streamPort)) { applyStream() }
    }

    private func applyStream() { camera.stream(to: setup.streamEnabled ? setup.streamHost : nil, port: setup.streamPort) }

    private func save() {
        do { try JSONEncoder().encode(setup).write(to: Self.file, options: .atomic) }
        catch { message = "Could not save the setup: \(error.localizedDescription)" }
    }

    private func receive(_ out: CameraSession.Output) {
        output = out
        if let n = out.learningFrames, n >= 60, mode == .learningBody { finishLearning() }
        // Ten chart points per second are plenty for the eye; the CSV keeps every frame.
        let t = out.result.time
        guard t - lastChart > 0.1 else { return }
        lastChart = t
        let start = chartStart ?? t
        chartStart = start
        func add(_ d: Double?, _ name: String) {
            guard let d else { return }
            chartID += 1
            chart.append(ChartPoint(id: chartID, time: t - start, distance: d, series: name))
        }
        if let b = out.result.bodies.first { add(b.distance, "Robot centre") } else {
            for m in out.result.markers { add(m.distance, "Marker \(m.id)") }
        }
        chart.removeAll { t - start - $0.time > 15 }
    }

    private func handle(_ e: CameraSession.Event) {
        switch e {
        case .failed(let text): message = text
        case .learnedColor(let c):
            guard let c else { message = "That spot has too little colour. Tap the middle of the ball, or add light."; return }
            if let i = setup.tracker.colors.firstIndex(where: { $0.name == c.name }) { setup.tracker.colors[i] = c } else { setup.tracker.colors.append(c) }
            mode = .tracking
            message = "Learned \(c.name)."
        case .learnedBody(let r):
            mode = .tracking
            guard let r else { message = "Not enough views. Keep all markers in sight and turn the robot slowly."; return }
            setup.tracker.bodies = [r.body]
            var text = String(format: "Rigid body learned (fit %.2f px, turned %.0f°).", r.rmsPx, r.rotationDegrees)
            if r.rmsPx > 1.5 { text += " The fit is poor: check that no marker moves on the robot, then learn again." }
            if r.rotationDegrees < 40 { text += " Turn the robot further next time for a better shape." }
            for p in r.body.problems(markers: setup.tracker.markers) { text += "\n• " + p }
            message = text + "\nNow enter one ruler-measured marker distance under Setup."
        case .savedRecording(let folder): message = "Saved “\(folder.lastPathComponent)” in Files › On My iPhone › MarkerTrack › Recordings."
        }
    }

    func toggleRecording() {
        isRecording.toggle()
        if isRecording { camera.startRecording(video: setup.recordVideo) } else { camera.stopRecording() }
    }

    func toggleCameraLock() {
        if let problem = camera.setCameraLocked(!cameraLocked) { message = problem } else { cameraLocked.toggle() }
    }

    func startLearning() {
        guard setup.tracker.markers.count >= 3 else { message = "A rigid body needs at least 3 markers; use 4 to 6."; return }
        setup.tracker.bodies = []
        mode = .learningBody
        camera.startLearningBody(markers: setup.tracker.markers, colors: setup.tracker.colors)
    }

    func finishLearning() { camera.finishLearningBody(name: "robot") }
    func cancelLearning() { camera.cancelLearning(); mode = .tracking }

    /// The body geometry depends on the marker list, so changing the list discards it.
    func setMarkers(_ m: [MarkerSpec]) {
        let sameSet = m.map(\.id) == setup.tracker.markers.map(\.id) && m.map(\.color) == setup.tracker.markers.map(\.color)
        var t = setup.tracker
        t.markers = m
        if !sameSet { t.bodies = [] }
        setup.tracker = t
    }
}
