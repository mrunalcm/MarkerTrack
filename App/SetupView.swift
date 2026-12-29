import MarkerCore
import SwiftUI

struct SetupView: View {
    @EnvironmentObject private var model: AppModel
    @Environment(\.dismiss) private var dismiss
    @State private var pairA = 0
    @State private var pairB = 0
    @State private var rulerCm = ""

    private var markers: [MarkerSpec] { model.setup.tracker.markers }

    var body: some View {
        NavigationStack {
            Form {
                markerSection
                colorSection
                bodySection
                streamSection
                Section("Robot speed") {
                    Picker("Motion", selection: $model.setup.tracker.motion) {
                        Text("Slow").tag(MotionModel.slow)
                        Text("Normal").tag(MotionModel.normal)
                        Text("Fast").tag(MotionModel.fast)
                    }
                    .pickerStyle(.segmented)
                }
                Section {
                    Toggle("Phone is on a tripod", isOn: $model.setup.tripod)
                    if model.setup.tripod { Button("Re-measure camera position") { model.camera.relock(); dismiss() } }
                    Toggle("Record video with the data", isOn: $model.setup.recordVideo)
                } footer: {
                    Text("On a tripod the camera position is measured once and then kept. Turn this off only if you must move the phone while tracking.")
                }
            }
            .navigationTitle("Setup")
            .toolbar { Button("Done") { dismiss() } }
        }
    }

    private var markerSection: some View {
        Section {
            ForEach(markers) { m in
                HStack {
                    Circle().fill(swatch(m.color)).frame(width: 14, height: 14)
                    Picker("Marker \(m.id)", selection: binding(m.id, \.color)) {
                        ForEach(model.setup.tracker.colors) { Text($0.name).tag($0.name) }
                    }
                    Stepper("\(Int((m.diameter * 1000).rounded())) mm", value: binding(m.id, \.diameter), in: 0.015...0.12, step: 0.001)
                        .fixedSize()
                }
            }
            .onDelete { rows in
                var list = markers
                list.remove(atOffsets: rows)
                model.setMarkers(list)
            }
            Button("Add marker") {
                model.setMarkers(markers + [MarkerSpec(id: (markers.map(\.id).max() ?? 0) + 1, color: "red", diameter: markers.last?.diameter ?? 0.04)])
            }
        } header: { Text("Markers") } footer: {
            Text("Measure the ball diameter carefully: 1 % wrong here is 1 % wrong in distance. Swipe to delete.")
        }
    }

    private var streamSection: some View {
        Section {
            TextField("PC address, for example 192.168.1.20", text: $model.setup.streamHost)
                .keyboardType(.numbersAndPunctuation)
                .disabled(model.setup.streamEnabled)
            Stepper("Port \(String(model.setup.streamPort))", value: $model.setup.streamPort, in: 1024...65535)
                .disabled(model.setup.streamEnabled)
            Toggle("Stream to ROS 2", isOn: $model.setup.streamEnabled)
                .disabled(model.setup.streamHost.isEmpty)
        } header: { Text("ROS 2") } footer: {
            Text("The node prints the address to enter here when it starts. Phone and PC must be on the same network. Allow local network access when iOS asks.")
        }
    }

    private var colorSection: some View {
        Section {
            ForEach(model.setup.tracker.colors) { c in
                Button { model.mode = .pickColor(c.name); dismiss() } label: {
                    Label("Learn \(c.name) from a ball", systemImage: "eyedropper").foregroundStyle(swatch(c.name))
                }
            }
        } header: { Text("Colours") } footer: { Text("Lock the camera first, then learn each colour under the light you will use.") }
    }

    @ViewBuilder private var bodySection: some View {
        Section {
            Button(model.setup.tracker.bodies.isEmpty ? "Learn rigid body" : "Learn rigid body again") { model.startLearning(); dismiss() }
            if let b = model.setup.tracker.bodies.first {
                ForEach(b.problems(markers: markers), id: \.self) { Label($0, systemImage: "exclamationmark.triangle").foregroundStyle(.orange) }
                HStack {
                    Picker("From", selection: $pairA) { ForEach(b.points, id: \.marker) { Text("\($0.marker)").tag($0.marker) } }
                    Picker("to", selection: $pairB) { ForEach(b.points, id: \.marker) { Text("\($0.marker)").tag($0.marker) } }
                }
                .onAppear { pairA = b.points[0].marker; pairB = b.points[1].marker }
                if let d = b.distance(pairA, pairB), pairA != pairB {
                    LabeledContent("Learned distance", value: String(format: "%.1f cm", d * 100))
                    HStack {
                        TextField("Ruler, centre to centre (cm)", text: $rulerCm).keyboardType(.decimalPad)
                        Button("Apply") {
                            guard let cm = Double(rulerCm.replacingOccurrences(of: ",", with: ".")), abs(cm / 100 / d - 1) < 0.25 else {
                                model.message = "That differs from the learned distance by more than 25 %. Check the two marker numbers."
                                dismiss()
                                return
                            }
                            model.setup.tracker.bodies = [b.rescaled(pairA, pairB, to: cm / 100)]
                            rulerCm = ""
                        }
                    }
                }
                Button("Remove rigid body", role: .destructive) { model.setup.tracker.bodies = [] }
            }
        } header: { Text("Rigid body (robot)") } footer: {
            Text("Learning finds where the markers sit on the robot. Then measure the two markers that are furthest apart with a ruler; that sets the true scale.")
        }
    }

    private func binding<T>(_ id: Int, _ key: WritableKeyPath<MarkerSpec, T>) -> Binding<T> {
        Binding(get: { (markers.first { $0.id == id } ?? MarkerSpec(id: id, color: "red"))[keyPath: key] },
                set: { v in
                    var list = markers
                    guard let i = list.firstIndex(where: { $0.id == id }) else { return }
                    list[i][keyPath: key] = v
                    model.setMarkers(list)
                })
    }
}

struct RecordingsView: View {
    @Environment(\.dismiss) private var dismiss
    @State private var folders: [URL] = []

    var body: some View {
        NavigationStack {
            List {
                ForEach(folders, id: \.self) { f in
                    Section(f.lastPathComponent) {
                        ForEach(files(f), id: \.self) { file in
                            ShareLink(item: file) { Label(file.lastPathComponent, systemImage: "square.and.arrow.up") }
                        }
                        Button("Delete recording", role: .destructive) {
                            try? FileManager.default.removeItem(at: f)
                            reload()
                        }
                    }
                }
                if folders.isEmpty { Text("No recordings yet.") }
            }
            .navigationTitle("Recordings")
            .toolbar { Button("Done") { dismiss() } }
            .onAppear(perform: reload)
        }
    }

    private func reload() {
        folders = ((try? FileManager.default.contentsOfDirectory(at: Recorder.root, includingPropertiesForKeys: nil)) ?? [])
            .sorted { $0.lastPathComponent > $1.lastPathComponent }
    }
    private func files(_ f: URL) -> [URL] {
        ((try? FileManager.default.contentsOfDirectory(at: f, includingPropertiesForKeys: nil)) ?? []).sorted { $0.lastPathComponent < $1.lastPathComponent }
    }
}
