import Foundation
import MarkerCore

struct RNG: RandomNumberGenerator {
    var s: UInt64
    init(_ seed: UInt64) { s = seed &* 0x9E3779B97F4A7C15 | 1 }
    mutating func next() -> UInt64 { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return s }
    mutating func uniform() -> Double { Double(next() >> 11) / Double(1 << 53) }
    mutating func gauss() -> Double { (-2 * log(max(1e-300, uniform()))).squareRoot() * cos(2 * .pi * uniform()) }
}

struct Sphere { var center: Vec3; var radius: Double; var rgb: Vec3; var velocity = Vec3.zero; var isBall = true }

/// Draws what an iPhone camera would deliver: blurred, noisy, half-resolution colour, plus a coarse LiDAR map.
final class Renderer {
    let cam = Camera(fx: 1450, fy: 1450, cx: 962, cy: 718, width: 1920, height: 1440)
    let w = 960, h = 720, dw = 256, dh = 192
    let postX: (Double, Double)?, postZ = 1.1, wallZ = 3.6
    let exposure: Double
    private var background: [Vec3]
    private var planes: [(y: [UInt8], c: [UInt8])] = []
    private var y: [UInt8], c: [UInt8]
    private var depth: [Float32], conf: [UInt8]
    private var rng: RNG
    private var frame = 0
    private var lidarBias: [Double] = []
    private let noise: Double

    init(post: (Double, Double)?, exposure: Double = 1.0 / 240, noise: Double = 2.0, seed: UInt64 = 1) {
        postX = post; self.exposure = exposure; self.noise = noise
        rng = RNG(seed)
        background = [Vec3](repeating: .zero, count: w * h)
        for j in 0..<h { for i in 0..<w {
            let a = 0.5 + 0.5 * sin(Double(i) * 0.021) * cos(Double(j) * 0.017)
            var v = Vec3(120, 116, 108) + Vec3(40, 38, 34) * a
            if (i / 60 + j / 60) % 2 == 0 { v *= 0.86 }
            if i > 40 && i < 150 && j > 500 && j < 640 { v = Vec3(170, 35, 30) }   // red box
            if i > 820 && i < 930 && j > 60 && j < 190 { v = Vec3(40, 130, 55) }   // green poster
            if i > 60 && i < 90 && j > 80 && j < 260 { v = Vec3(215, 190, 40) }    // yellow strip
            if let p = post {
                let x = (Double(i) * 2 + 0.5 - cam.cx) / cam.fx * postZ
                if x > p.0 && x < p.1 { v = Vec3(95, 92, 90) }
            }
            background[j * w + i] = v
        } }
        y = [UInt8](repeating: 0, count: 1920 * 1440); c = [UInt8](repeating: 0, count: w * h * 2)
        depth = [Float32](repeating: 0, count: dw * dh); conf = [UInt8](repeating: 2, count: dw * dh)
        for _ in 0..<4 {
            for j in 0..<h { for i in 0..<w { store(background[j * w + i], i, j) } }
            planes.append((y, c))
        }
    }

    private func byte(_ v: Double) -> UInt8 { UInt8(max(0, min(255, v.rounded()))) }
    private func store(_ v: Vec3, _ i: Int, _ j: Int) {
        let luma = 0.299 * v.x + 0.587 * v.y + 0.114 * v.z
        for b in 0..<2 { for a in 0..<2 { y[(2 * j + b) * 1920 + 2 * i + a] = byte(luma + noise * rng.gauss()) } }
        c[2 * (j * w + i)] = byte(128 + 0.564 * (v.z - luma) + 0.7 * noise * rng.gauss())
        c[2 * (j * w + i) + 1] = byte(128 + 0.713 * (v.x - luma) + 0.7 * noise * rng.gauss())
    }

    private func hit(_ s: Sphere, _ dir: Vec3, _ time: Double) -> Double? { // dir has z = 1
        let o = s.center + s.velocity * time
        let a = dir.dot(dir), b = dir.dot(o), d = b * b - a * (o.dot(o) - s.radius * s.radius)
        return d < 0 ? nil : (b - d.squareRoot()) / a
    }

    func render(_ spheres: [Sphere], _ body: (YCbCrImage, DepthImage) -> Void) {
        y = planes[frame % 4].y; c = planes[frame % 4].c
        frame += 1
        let light = Vec3(-0.35, -0.8, -0.5).unit
        // Bounding boxes in chroma pixels, merged so that no region is drawn (and given noise) twice.
        var boxes = [(Int, Int, Int, Int)]()
        for s in spheres where s.center.z > 0.2 {
            let p = cam.project(s.center) / 2, r = s.radius * cam.fx / s.center.z / 2 * 1.15 + 5 + s.velocity.length * exposure * cam.fx / s.center.z
            boxes.append((max(1, Int(p.x - r)), min(w - 2, Int(p.x + r)), max(1, Int(p.y - r)), min(h - 2, Int(p.y + r))))
        }
        var merged = true
        while merged {
            merged = false
            outer: for i in boxes.indices { for j in boxes.indices where j > i {
                let a = boxes[i], b = boxes[j]
                if a.0 <= b.1 + 2 && b.0 <= a.1 + 2 && a.2 <= b.3 + 2 && b.2 <= a.3 + 2 {
                    boxes[i] = (min(a.0, b.0), max(a.1, b.1), min(a.2, b.2), max(a.3, b.3))
                    boxes.remove(at: j); merged = true; break outer
                }
            } }
        }
        for (x0, x1, y0, y1) in boxes where x0 < x1 && y0 < y1 {
            let bw = x1 - x0 + 3, bh = y1 - y0 + 3
            var buf = [Vec3](repeating: .zero, count: bw * bh)
            for j in 0..<bh { for i in 0..<bw {
                let px = x0 - 1 + i, py = y0 - 1 + j
                var sum = Vec3.zero
                for k in 0..<16 {
                    let sx = 2 * (Double(px) + (Double(k % 4) - 1.5) / 4) + 0.5, sy = 2 * (Double(py) + (Double(k / 4) - 1.5) / 4) + 0.5
                    let dir = Vec3((sx - cam.cx) / cam.fx, (sy - cam.cy) / cam.fy, 1)
                    let time = (Double((k * 7) % 16) / 15 - 0.5) * exposure
                    var best = Double.infinity, col = background[py * w + px]
                    if let p = postX, dir.x * postZ > p.0, dir.x * postZ < p.1 { best = postZ; col = Vec3(95, 92, 90) }
                    for s in spheres { if let z = hit(s, dir, time), z < best, z > 0 {
                        best = z
                        let n = (dir * z - s.center - s.velocity * time) / s.radius
                        col = s.rgb * (0.45 + 0.6 * max(0, n.dot(light)))
                    } }
                    sum += col
                }
                buf[j * bw + i] = sum / 16
            } }
            for j in 1..<(bh - 1) { for i in 1..<(bw - 1) { // lens and chroma-subsampling blur
                var v = Vec3.zero
                for b in -1...1 { for a in -1...1 { v += buf[(j + b) * bw + i + a] * (a == 0 ? 0.5 : 0.25) * (b == 0 ? 0.5 : 0.25) } }
                store(v, x0 - 1 + i, y0 - 1 + j)
            } }
        }
        drawDepth(spheres)
        y.withUnsafeBufferPointer { yp in c.withUnsafeBufferPointer { cp in
            depth.withUnsafeBufferPointer { dp in conf.withUnsafeBufferPointer { qp in
                body(YCbCrImage(y: yp.baseAddress!, yStride: 1920, cbcr: cp.baseAddress!, cbcrStride: 1920, width: 1920, height: 1440),
                     DepthImage(depth: dp.baseAddress!, depthStride: dw, confidence: qp.baseAddress!, confidenceStride: dw, width: dw, height: dh))
            } }
        } }
    }

    /// Smearing by about one LiDAR dot spacing makes small balls melt into the wall, as on the real phone.
    private func drawDepth(_ spheres: [Sphere]) {
        if lidarBias.count != spheres.count { lidarBias = spheres.map { _ in 0.008 * rng.gauss() } }
        for i in lidarBias.indices { lidarBias[i] = 0.995 * lidarBias[i] + 0.0008 * rng.gauss() }
        var raw = [Double](repeating: 0, count: dw * dh)
        for j in 0..<dh { for i in 0..<dw {
            let dir = Vec3(((Double(i) + 0.5) * 7.5 - cam.cx) / cam.fx, ((Double(j) + 0.5) * 7.5 - cam.cy) / cam.fy, 1)
            var z = wallZ
            if let p = postX, dir.x * postZ > p.0, dir.x * postZ < p.1 { z = postZ }
            for (k, s) in spheres.enumerated() where abs(dir.x * s.center.z - s.center.x) < 1.2 * s.radius {
                if let d = hit(s, dir, 0), d < z { z = d * (1 + lidarBias[k]) }
            }
            raw[j * dw + i] = z
        } }
        let kernel = [0.06, 0.24, 0.4, 0.24, 0.06]
        var tmp = raw
        for j in 0..<dh { for i in 2..<(dw - 2) {
            var v = 0.0
            for k in 0..<5 { v += kernel[k] * raw[j * dw + i + k - 2] }
            tmp[j * dw + i] = v
        } }
        for j in 0..<dh { for i in 0..<dw {
            var v = 0.0
            for k in 0..<5 { v += kernel[k] * tmp[max(0, min(dh - 1, j + k - 2)) * dw + i] }
            depth[j * dw + i] = Float32(v + 0.003 * rng.gauss())
        } }
    }
}
