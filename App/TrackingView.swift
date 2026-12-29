import ARKit
import Charts
import MarkerCore
import SwiftUI

func swatch(_ name: String) -> Color {
    switch name {
    case "red": return .red
    case "yellow": return .yellow
    case "green": return .green
    case "blue": return .blue
    case "magenta": return .pink
    default: return .white
    }
}

/// Live camera picture. ARKit draws it; nothing virtual is added.
struct CameraPreview: UIViewRepresentable {
    let session: ARSession
    func makeUIView(context: Context) -> ARSCNView {
        let v = ARSCNView()
        v.session = session
        v.rendersContinuously = true
        return v
    }
    func updateUIView(_ v: ARSCNView, context: Context) {}
}

struct TrackingView: View {
    @EnvironmentObject private var model: AppModel
    @State private var showSetup = false
    @State private var showFiles = false

    var body: some View {
        ZStack {
            GeometryReader { geo in
                ZStack {
                    CameraPreview(session: model.camera.session)
                    MarkerOverlay(output: model.output)
                }
                .contentShape(Rectangle())
                .onTapGesture { point in
                    if case .pickColor(let name) = model.mode { model.camera.learnColor(name, at: point) }
                }
                .onAppear { model.camera.setViewSize(geo.size) }
                .onChange(of: geo.size) { _, size in model.camera.setViewSize(size) }
            }
            .ignoresSafeArea()

            HStack(alignment: .top) {
                VStack(alignment: .leading, spacing: 8) {
                    Readout(output: model.output)
                    Spacer()
                    if !model.chart.isEmpty { DistanceChart(points: model.chart) }
                }
                Spacer()
                controls
            }
            .padding(.vertical, 10)

            VStack { banner; Spacer() }.padding(.top, 10)
        }
        .sheet(isPresented: $showSetup) { SetupView().environmentObject(model) }
        .sheet(isPresented: $showFiles) { RecordingsView() }
        .alert("MarkerTrack", isPresented: Binding(get: { model.message != nil }, set: { if !$0 { model.message = nil } })) {
            Button("OK", role: .cancel) {}
        } message: { Text(model.message ?? "") }
    }

    private var controls: some View {
        VStack(spacing: 14) {
            IconButton(icon: "slider.horizontal.3", label: "Setup") { showSetup = true }
            IconButton(icon: model.cameraLocked ? "lock.fill" : "lock.open", label: model.cameraLocked ? "Locked" : "Lock cam") { model.toggleCameraLock() }
            IconButton(icon: "scope", label: "Set zero") { model.camera.setOrigin() }
            IconButton(icon: "folder", label: "Files") { showFiles = true }
            Button { model.toggleRecording() } label: {
                ZStack {
                    Circle().stroke(.white, lineWidth: 3).frame(width: 56, height: 56)
                    RoundedRectangle(cornerRadius: model.isRecording ? 6 : 23).fill(.red)
                        .frame(width: model.isRecording ? 26 : 46, height: model.isRecording ? 26 : 46)
                }
            }
            .accessibilityLabel(model.isRecording ? "Stop recording" : "Start recording")
        }
    }

    @ViewBuilder private var banner: some View {
        switch model.mode {
        case .pickColor(let name):
            Banner(text: "Tap the middle of a \(name) ball") { Button("Cancel") { model.mode = .tracking } }
        case .learningBody:
            Banner(text: "Turn the robot slowly, all markers in sight. \(model.output?.learningVisible ?? 0)/\(model.setup.tracker.markers.count) seen, \(model.output?.learningFrames ?? 0)/60 views") {
                HStack {
                    Button("Done") { model.finishLearning() }
                    Button("Cancel") { model.cancelLearning() }
                }
            }
        case .tracking:
            if model.output?.waitingForPose == true { Banner(text: "Hold still: measuring the camera position") { EmptyView() } }
            else if let s = model.output?.recordingSeconds { Banner(text: String(format: "● REC %.1f s", s)) { EmptyView() } }
        }
    }
}

private struct Banner<Actions: View>: View {
    let text: String
    @ViewBuilder let actions: Actions
    var body: some View {
        HStack(spacing: 12) {
            Text(text).font(.callout.weight(.medium)).monospacedDigit()
            actions.buttonStyle(.bordered)
        }
        .padding(.horizontal, 14).padding(.vertical, 8)
        .background(.black.opacity(0.65), in: Capsule())
    }
}

private struct IconButton: View {
    let icon: String, label: String
    let action: () -> Void
    var body: some View {
        Button(action: action) {
            VStack(spacing: 2) {
                Image(systemName: icon).font(.title3).frame(height: 24)
                Text(label).font(.caption2)
            }
            .frame(width: 62, height: 46)
            .background(.black.opacity(0.55), in: RoundedRectangle(cornerRadius: 10))
        }
        .foregroundStyle(.white)
    }
}

/// Circles on the seen balls, dashed circles where hidden ones should be, and a cross on the robot centre.
private struct MarkerOverlay: View {
    let output: CameraSession.Output?
    var body: some View {
        Canvas { ctx, size in
            guard let o = output else { return }
            func place(_ p: Vec2) -> CGPoint {
                let q = CGPoint(x: p.x / Double(o.camera.width), y: p.y / Double(o.camera.height)).applying(o.imageToView)
                return CGPoint(x: q.x * size.width, y: q.y * size.height)
            }
            let a = place(Vec2(0, 0)), b = place(Vec2(100, 0))
            let scale = hypot(b.x - a.x, b.y - a.y) / 100
            for m in o.result.markers {
                guard let p = m.cameraPosition, p.z > 0.05 else { continue }
                let c = place(o.camera.project(p)), r = max(10, (m.detection?.radiusPx ?? 14) * scale + 4)
                let ring = Path(ellipseIn: CGRect(x: c.x - r, y: c.y - r, width: 2 * r, height: 2 * r))
                ctx.stroke(ring, with: .color(.black), lineWidth: 4)
                ctx.stroke(ring, with: .color(swatch(m.color)), style: StrokeStyle(lineWidth: 2, dash: m.status == .visible ? [] : [4, 4]))
                let label = Text("\(m.id)\(m.idUncertain ? "?" : "")").font(.caption.bold()).foregroundColor(.white)
                ctx.draw(label, at: CGPoint(x: c.x + r + 9, y: c.y - r))
            }
            for body in o.result.bodies {
                guard let t = body.cameraPose?.t, t.z > 0.05 else { continue }
                let c = place(o.camera.project(t))
                var cross = Path()
                cross.move(to: CGPoint(x: c.x - 12, y: c.y)); cross.addLine(to: CGPoint(x: c.x + 12, y: c.y))
                cross.move(to: CGPoint(x: c.x, y: c.y - 12)); cross.addLine(to: CGPoint(x: c.x, y: c.y + 12))
                ctx.stroke(cross, with: .color(.black), lineWidth: 5)
                ctx.stroke(cross, with: .color(.white), lineWidth: 2)
            }
        }
        .allowsHitTesting(false)
    }
}

private struct Readout: View {
    let output: CameraSession.Output?
    var body: some View {
        VStack(alignment: .leading, spacing: 4) {
            if let o = output {
                ForEach(Array(o.result.bodies.enumerated()), id: \.offset) { _, b in
                    Text(b.distance.map { String(format: "%.3f m", $0) } ?? "– – –").font(.title.bold())
                    Text(b.cameraPose == nil ? "Robot centre: not found" : "Robot centre, \(b.visibleMarkers) markers seen").font(.caption)
                    if let p = b.worldPose?.t { Text(xyz(p - o.origin)).font(.caption) }
                    Divider().frame(width: 190)
                }
                ForEach(o.result.markers, id: \.id) { m in
                    HStack(spacing: 6) {
                        Circle().fill(swatch(m.color)).frame(width: 10, height: 10)
                        Text("\(m.id)\(m.idUncertain ? "?" : "")").frame(width: 24, alignment: .leading)
                        Text(m.distance.map { String(format: "%.3f m", $0) } ?? "–").frame(width: 66, alignment: .trailing)
                        Text(status(m.status)).foregroundStyle(m.status == .visible ? Color.white : Color.orange)
                    }
                    .font(.caption)
                }
                Text(String(format: "%.0f fps, %.1f ms", o.fps, o.processingMs)).font(.caption2).foregroundStyle(.secondary)
                if o.streaming {
                    Text(o.streamProblem ?? "Streaming to ROS 2").font(.caption2).lineLimit(2).frame(maxWidth: 200, alignment: .leading)
                        .foregroundStyle(o.streamProblem == nil ? Color.green : Color.orange)
                }
            } else {
                Text("Starting camera…").font(.caption)
            }
        }
        .monospacedDigit()
        .padding(10)
        .background(.black.opacity(0.6), in: RoundedRectangle(cornerRadius: 12))
    }

    private func xyz(_ p: Vec3) -> String { String(format: "x %+.3f  y %+.3f  z %+.3f", p.x, p.y, p.z) }
    private func status(_ s: TrackStatus) -> String {
        switch s {
        case .visible: return "seen"
        case .fromBody: return "hidden, from body"
        case .predicted: return "hidden, predicted"
        case .lost: return "lost"
        }
    }
}

private struct DistanceChart: View {
    let points: [ChartPoint]
    var body: some View {
        Chart(points) { p in
            LineMark(x: .value("Time", p.time), y: .value("Distance", p.distance), series: .value("Object", p.series))
                .foregroundStyle(by: .value("Object", p.series))
        }
        .chartYScale(domain: .automatic(includesZero: false))
        .chartXAxisLabel("time (s)")
        .chartYAxisLabel("distance (m)")
        .chartLegend(position: .top)
        .frame(width: 270, height: 130)
        .padding(8)
        .background(.black.opacity(0.6), in: RoundedRectangle(cornerRadius: 12))
    }
}
