import ARKit
import AVFoundation
import MarkerCore

/// Writes one recording folder: markers.csv, body.csv and, if wanted, video.mov on the same clock.
final class Recorder {
    static var root: URL { FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0].appendingPathComponent("Recordings") }

    let folder: URL
    private(set) var seconds = 0.0
    private let wantsVideo: Bool
    private let markers: [MarkerSpec], origin: Vec3
    private let markerFile: FileHandle, bodyFile: FileHandle
    private var log: CSVLog?
    private var markerText = "", bodyText = ""
    private var firstError: Error?
    private var writer: AVAssetWriter?, input: AVAssetWriterInput?, adaptor: AVAssetWriterInputPixelBufferAdaptor?

    init(video: Bool, markers: [MarkerSpec], origin: Vec3) throws {
        let name = DateFormatter()
        name.locale = Locale(identifier: "en_US_POSIX")
        name.dateFormat = "yyyy-MM-dd_HH-mm-ss"
        folder = Self.root.appendingPathComponent(name.string(from: Date()))
        try FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
        let m = folder.appendingPathComponent("markers.csv"), b = folder.appendingPathComponent("body.csv")
        try CSVLog.markerHeader.write(to: m, atomically: true, encoding: .utf8)
        try CSVLog.bodyHeader.write(to: b, atomically: true, encoding: .utf8)
        markerFile = try FileHandle(forWritingTo: m); bodyFile = try FileHandle(forWritingTo: b)
        try markerFile.seekToEnd(); try bodyFile.seekToEnd()
        wantsVideo = video
        self.markers = markers; self.origin = origin
    }

    func add(_ r: FrameResult, camera: Camera, frame: ARFrame) {
        if log == nil {
            log = CSVLog(startTime: r.time, origin: origin, markers: markers)
            if wantsVideo {
                do { try startVideo(CVPixelBufferGetWidth(frame.capturedImage), CVPixelBufferGetHeight(frame.capturedImage)) }
                catch { firstError = error }
            }
        }
        guard let log else { return }
        seconds = r.time - log.startTime
        markerText += log.markerRows(r, camera: camera)
        bodyText += log.bodyRows(r)
        if markerText.utf8.count > 60_000 { flush() }
        if let input, let adaptor, input.isReadyForMoreMediaData {
            // Video time zero is the first CSV row.
            adaptor.append(frame.capturedImage, withPresentationTime: CMTime(seconds: seconds, preferredTimescale: 600_000))
        }
    }

    func finish(_ done: @escaping (Result<URL, Error>) -> Void) {
        flush()
        try? markerFile.close(); try? bodyFile.close()
        guard let writer, writer.status == .writing else {
            done((firstError ?? writer?.error).map { .failure($0) } ?? .success(folder))
            return
        }
        input?.markAsFinished()
        writer.finishWriting { [folder, firstError] in
            done((firstError ?? writer.error).map { .failure($0) } ?? .success(folder))
        }
    }

    private func flush() {
        do {
            try markerFile.write(contentsOf: Data(markerText.utf8))
            try bodyFile.write(contentsOf: Data(bodyText.utf8))
        } catch { firstError = firstError ?? error }
        markerText = ""; bodyText = ""
    }

    private func startVideo(_ width: Int, _ height: Int) throws {
        let w = try AVAssetWriter(outputURL: folder.appendingPathComponent("video.mov"), fileType: .mov)
        let i = AVAssetWriterInput(mediaType: .video, outputSettings: [
            AVVideoCodecKey: AVVideoCodecType.hevc, AVVideoWidthKey: width, AVVideoHeightKey: height,
        ])
        i.expectsMediaDataInRealTime = true
        let a = AVAssetWriterInputPixelBufferAdaptor(assetWriterInput: i, sourcePixelBufferAttributes: nil)
        w.add(i)
        guard w.startWriting() else { throw w.error ?? CocoaError(.fileWriteUnknown) }
        w.startSession(atSourceTime: .zero)
        writer = w; input = i; adaptor = a
    }
}
