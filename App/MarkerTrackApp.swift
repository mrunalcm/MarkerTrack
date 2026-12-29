import SwiftUI

@main
struct MarkerTrackApp: App {
    @StateObject private var model = AppModel()
    @Environment(\.scenePhase) private var phase
    @State private var running = false

    var body: some Scene {
        WindowGroup {
            Group {
                if CameraSession.isSupported { TrackingView().environmentObject(model) } else {
                    Text("MarkerTrack needs an iPhone or iPad with a LiDAR scanner (a Pro model).").padding()
                }
            }
            .preferredColorScheme(.dark)
            .onChange(of: phase, initial: true) { _, now in
                guard CameraSession.isSupported else { return }
                if now == .active && !running { // pulling down Control Centre must not restart a measurement
                    running = true
                    model.camera.start()
                    UIApplication.shared.isIdleTimerDisabled = true
                } else if now == .background {
                    if model.isRecording { model.toggleRecording() }
                    model.camera.pause()
                    running = false
                }
            }
        }
    }
}
