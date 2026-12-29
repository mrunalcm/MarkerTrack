import ARKit
import AVFoundation
import MarkerCore

/// Runs ARKit, feeds every frame through the tracker, and records. All tracking state is touched only on `queue`.
final class CameraSession: NSObject, ARSessionDelegate {
    /// One processed frame, ready to draw.
    struct Output {
        var result: FrameResult
        var camera: Camera
        /// Image coordinates (0–1) → view coordinates (0–1).
        var imageToView: CGAffineTransform
        var origin: Vec3
        var fps: Double
        var processingMs: Double
        var recordingSeconds: Double?
        var learningFrames: Int?
        var learningVisible: Int
        var waitingForPose: Bool
        var streaming: Bool
        var streamProblem: String?
    }

    enum Event {
        case failed(String)
        case learnedColor(ColorModel?)
        case learnedBody(BodyLearner.Result?)
        case savedRecording(URL)
    }

    let session = ARSession()
    var onOutput: ((Output) -> Void)?
    var onEvent: ((Event) -> Void)?

    private let queue = DispatchQueue(label: "tracking", qos: .userInteractive)
    private var tracker = MarkerTracker(config: TrackerConfig(markers: []))
    private var detector = BallDetector(colors: ColorModel.defaults)
    private var viewSize = CGSize(width: 852, height: 393)
    private var tripod = true
    private var lockedPose: Pose?
    private var firstTime: TimeInterval?
    private var origin = Vec3.zero
    private var lastResult: FrameResult?
    private var frameTimes: [TimeInterval] = []
    private var colorRequest: (name: String, viewPoint: CGPoint)?
    private var learner: BodyLearner?
    private var recorder: Recorder?
    private var streamer: Streamer?

    static var isSupported: Bool { ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth) }

    override init() {
        super.init()
        session.delegate = self
        session.delegateQueue = queue
    }

    // MARK: Called from the main thread

    func start() {
        let c = ARWorldTrackingConfiguration()
        c.worldAlignment = .gravity
        c.frameSemantics = .sceneDepth
        // Largest 60 fps picture: more pixels per ball means a better distance.
        if let best = ARWorldTrackingConfiguration.supportedVideoFormats
            .filter({ $0.framesPerSecond == 60 && $0.captureDevicePosition == .back })
            .max(by: { $0.imageResolution.width * $0.imageResolution.height < $1.imageResolution.width * $1.imageResolution.height }),
           best.imageResolution.width <= 1920 {
            c.videoFormat = best
        }
        session.run(c, options: [.resetTracking, .removeExistingAnchors])
        queue.async { self.lockedPose = nil; self.firstTime = nil; self.tracker.reset() }
    }

    func pause() { session.pause() }

    func apply(_ config: TrackerConfig, tripod: Bool) {
        queue.async {
            self.tracker = MarkerTracker(config: config)
            self.detector = BallDetector(colors: config.colors)
            if self.tripod != tripod { self.lockedPose = nil; self.firstTime = nil }
            self.tripod = tripod
        }
    }

    /// Sends every frame to a PC, or stops doing so when `host` is nil.
    func stream(to host: String?, port: Int) {
        queue.async {
            self.streamer = host.flatMap { Streamer(host: $0, port: port, queue: self.queue) }
            if host != nil && self.streamer == nil { self.send(.failed("Enter the PC's IP address and a port between 1 and 65535.")) }
        }
    }

    func setViewSize(_ size: CGSize) { queue.async { self.viewSize = size } }

    /// Makes the current robot position (or the first visible marker) the zero point of the world coordinates.
    func setOrigin() {
        queue.async {
            let r = self.lastResult
            if let p = r?.bodies.first?.worldPose?.t ?? r?.markers.first(where: { $0.status == .visible })?.worldPosition { self.origin = p }
        }
    }

    /// Use after the tripod was bumped.
    func relock() { queue.async { self.lockedPose = nil; self.firstTime = nil; self.tracker.reset() } }

    func learnColor(_ name: String, at viewPoint: CGPoint) { queue.async { self.colorRequest = (name, viewPoint) } }

    func startLearningBody(markers: [MarkerSpec], colors: [ColorModel]) {
        queue.async { self.learner = BodyLearner(markers: markers, colors: colors) }
    }

    func finishLearningBody(name: String) {
        queue.async {
            guard let l = self.learner else { return }
            self.learner = nil
            // Fewer than ten views do not pin the shape down.
            let r = l.frameCount >= 10 ? l.solve(name: name) : nil
            self.send(.learnedBody(r))
        }
    }

    func cancelLearning() { queue.async { self.learner = nil } }

    func startRecording(video: Bool) {
        queue.async {
            guard self.recorder == nil else { return }
            do { self.recorder = try Recorder(video: video, markers: self.tracker.config.markers, origin: self.origin) }
            catch { self.send(.failed("Could not start recording: \(error.localizedDescription)")) }
        }
    }

    func stopRecording() {
        queue.async {
            guard let r = self.recorder else { return }
            self.recorder = nil
            r.finish { result in
                switch result {
                case .success(let folder): self.send(.savedRecording(folder))
                case .failure(let e): self.send(.failed("Recording problem: \(e.localizedDescription)"))
                }
            }
        }
    }

    /// Freezes white balance, focus and exposure so that the learned colours stay valid, and shortens the exposure
    /// so that moving balls stay round. Returns nil on success or a message for the user.
    func setCameraLocked(_ locked: Bool) -> String? {
        guard let device = ARWorldTrackingConfiguration.configurableCaptureDeviceForPrimaryCamera else {
            return "This iPhone does not allow camera settings to be locked."
        }
        do {
            try device.lockForConfiguration()
            defer { device.unlockForConfiguration() }
            if locked {
                if device.isWhiteBalanceModeSupported(.locked) { device.whiteBalanceMode = .locked }
                if device.isFocusModeSupported(.locked) { device.focusMode = .locked }
                if device.isExposureModeSupported(.custom) {
                    let now = device.exposureDuration.seconds
                    let short = max(min(now, 1.0 / 240), device.activeFormat.minExposureDuration.seconds)
                    // Keep the brightness by raising the ISO as far as the sensor allows.
                    let iso = Float(Double(device.iso) * now / short)
                    device.setExposureModeCustom(duration: CMTime(seconds: short, preferredTimescale: 1_000_000),
                                                 iso: min(max(iso, device.activeFormat.minISO), device.activeFormat.maxISO),
                                                 completionHandler: nil)
                }
            } else {
                if device.isWhiteBalanceModeSupported(.continuousAutoWhiteBalance) { device.whiteBalanceMode = .continuousAutoWhiteBalance }
                if device.isFocusModeSupported(.continuousAutoFocus) { device.focusMode = .continuousAutoFocus }
                if device.isExposureModeSupported(.continuousAutoExposure) { device.exposureMode = .continuousAutoExposure }
            }
            return nil
        } catch {
            return "Could not change the camera settings: \(error.localizedDescription)"
        }
    }

    // MARK: ARSessionDelegate (on `queue`)

    func session(_ session: ARSession, didFailWithError error: Error) { send(.failed(error.localizedDescription)) }

    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        let t0 = CACurrentMediaTime()
        // If the phone falls behind, drop frames rather than show old positions.
        if t0 - frame.timestamp > 0.15 { return }

        let k = frame.camera.intrinsics, size = frame.camera.imageResolution
        let camera = Camera(fx: Double(k.columns.0.x), fy: Double(k.columns.1.y), cx: Double(k.columns.2.x), cy: Double(k.columns.2.y),
                            width: Int(size.width), height: Int(size.height))
        let toView = frame.displayTransform(for: .landscapeRight, viewportSize: viewSize)
        let start = firstTime ?? frame.timestamp
        firstTime = start

        // On a tripod the camera pose is measured once and then kept, so a moving robot cannot disturb it.
        var pose = Self.visionPose(frame.camera.transform), waiting = false
        if tripod {
            if let locked = lockedPose { pose = locked } else {
                if case .normal = frame.camera.trackingState { lockedPose = pose } else if frame.timestamp - start > 3 { lockedPose = pose } else { waiting = true }
                if lockedPose != nil { tracker.reset() }
            }
        }

        guard let result = process(frame, camera: camera, pose: pose, toView: toView) else { return }
        lastResult = result
        recorder?.add(result, camera: camera, frame: frame)
        // Until the camera position is known, world coordinates mean nothing to a receiver.
        if let streamer, !waiting, let packet = try? StreamMessage(result, origin: origin).json() { streamer.send(packet) }

        frameTimes.append(frame.timestamp)
        frameTimes.removeAll { frame.timestamp - $0 > 1 }
        let out = Output(result: result, camera: camera, imageToView: toView, origin: origin, fps: Double(frameTimes.count),
                         processingMs: (CACurrentMediaTime() - t0) * 1000, recordingSeconds: recorder?.seconds,
                         learningFrames: learner?.frameCount, learningVisible: learner?.visibleNow ?? 0, waitingForPose: waiting,
                         streaming: streamer != nil, streamProblem: streamer?.problem)
        DispatchQueue.main.async { self.onOutput?(out) }
    }

    private func process(_ frame: ARFrame, camera: Camera, pose: Pose, toView: CGAffineTransform) -> FrameResult? {
        let pixels = frame.capturedImage
        guard CVPixelBufferLockBaseAddress(pixels, .readOnly) == kCVReturnSuccess else { return nil }
        defer { CVPixelBufferUnlockBaseAddress(pixels, .readOnly) }
        guard CVPixelBufferGetPlaneCount(pixels) == 2, let y = CVPixelBufferGetBaseAddressOfPlane(pixels, 0),
              let c = CVPixelBufferGetBaseAddressOfPlane(pixels, 1) else { return nil }
        let image = YCbCrImage(y: UnsafePointer(y.assumingMemoryBound(to: UInt8.self)), yStride: CVPixelBufferGetBytesPerRowOfPlane(pixels, 0),
                               cbcr: UnsafePointer(c.assumingMemoryBound(to: UInt8.self)), cbcrStride: CVPixelBufferGetBytesPerRowOfPlane(pixels, 1),
                               width: CVPixelBufferGetWidthOfPlane(pixels, 0), height: CVPixelBufferGetHeightOfPlane(pixels, 0))

        if let request = colorRequest {
            colorRequest = nil
            let p = CGPoint(x: request.viewPoint.x / viewSize.width, y: request.viewPoint.y / viewSize.height).applying(toView.inverted())
            let px = Vec2(Double(p.x) * Double(camera.width), Double(p.y) * Double(camera.height))
            send(.learnedColor(camera.contains(px) ? ColorModel.learn(name: request.name, from: image, at: px) : nil))
        }
        if learner != nil { learner?.add(detections: detector.detect(image, camera: camera), camera: camera, time: frame.timestamp) }

        guard let scene = frame.sceneDepth else {
            return tracker.process(image: image, depth: nil, camera: camera, cameraPose: pose, time: frame.timestamp)
        }
        let map = scene.depthMap, conf = scene.confidenceMap
        CVPixelBufferLockBaseAddress(map, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(map, .readOnly) }
        if let conf { CVPixelBufferLockBaseAddress(conf, .readOnly) }
        defer { if let conf { CVPixelBufferUnlockBaseAddress(conf, .readOnly) } }
        var depth: DepthImage?
        if let d = CVPixelBufferGetBaseAddress(map) {
            let q = conf.flatMap { CVPixelBufferGetBaseAddress($0) }
            depth = DepthImage(depth: UnsafePointer(d.assumingMemoryBound(to: Float32.self)), depthStride: CVPixelBufferGetBytesPerRow(map) / 4,
                               confidence: q.map { UnsafePointer($0.assumingMemoryBound(to: UInt8.self)) },
                               confidenceStride: conf.map { CVPixelBufferGetBytesPerRow($0) } ?? 0,
                               width: CVPixelBufferGetWidth(map), height: CVPixelBufferGetHeight(map))
        }
        return tracker.process(image: image, depth: depth, camera: camera, cameraPose: pose, time: frame.timestamp)
    }

    private func send(_ e: Event) { DispatchQueue.main.async { self.onEvent?(e) } }

    /// ARKit's camera looks along -z with y up; the tracker's looks along +z with y down.
    private static func visionPose(_ m: simd_float4x4) -> Pose {
        func v(_ c: simd_float4) -> Vec3 { Vec3(Double(c.x), Double(c.y), Double(c.z)) }
        return Pose(R: Mat3(columns: v(m.columns.0), -v(m.columns.1), -v(m.columns.2)), t: v(m.columns.3))
    }
}
