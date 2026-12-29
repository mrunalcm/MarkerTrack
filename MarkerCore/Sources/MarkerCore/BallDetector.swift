import Foundation

/// One coloured ball seen in one frame. Its marker ID is not known yet.
public struct Detection {
    public var colorIndex: Int
    /// Where the ball's true centre projects, in full-resolution pixels.
    public var pixel: Vec2
    public var pixelSigma: Double
    public var radiusPx: Double
    /// Half-angle of the cone from the lens that just touches the ball, radians.
    public var angularRadius: Double
    public var angularRadiusSigma: Double
    /// Share of the outline that was actually seen (1 = fully visible).
    public var outlineSeen: Double
    /// LiDAR z-depth of the visible surface, metres.
    public var surfaceDepth: Double?

    public init(colorIndex: Int, pixel: Vec2, pixelSigma: Double, radiusPx: Double, angularRadius: Double,
                angularRadiusSigma: Double, outlineSeen: Double, surfaceDepth: Double? = nil) {
        self.colorIndex = colorIndex; self.pixel = pixel; self.pixelSigma = pixelSigma
        self.radiusPx = radiusPx; self.angularRadius = angularRadius
        self.angularRadiusSigma = angularRadiusSigma; self.outlineSeen = outlineSeen
        self.surfaceDepth = surfaceDepth
    }
}

/// Finds coloured balls: classify pixels → connected blobs → sub-pixel outline → robust cone fit.
public final class BallDetector {
    private struct Run { var x0, x1, label: Int32; var cls: UInt8 }
    private struct Blob { var cls: UInt8 = 255; var area = 0; var sx = 0, sy = 0; var x0 = Int.max, x1 = 0, y0 = Int.max, y1 = 0 }

    private var table: ColorTable
    private let colorCount: Int
    public var minAreaPx = 16 // in half-resolution chroma pixels: a ball about 9 px across in the full image
    public var minLuma: UInt8 = 22
    public var maxPerColor = 12

    public init(colors: [ColorModel]) {
        table = ColorTable(colors)
        colorCount = colors.count
    }

    public func detect(_ image: YCbCrImage, camera: Camera) -> [Detection] {
        var perColor = [Int](repeating: 0, count: colorCount)
        var out = [Detection]()
        for b in blobs(image).sorted(by: { $0.area > $1.area }) {
            let c = Int(b.cls)
            guard perColor[c] < maxPerColor else { continue }
            if let d = fitBall(b, image, camera) {
                out.append(d)
                perColor[c] += 1
            }
        }
        return out
    }

    // MARK: Connected components, using horizontal runs and union-find

    private func blobs(_ image: YCbCrImage) -> [Blob] {
        let w = image.width / 2, h = image.height / 2
        var parent = [Int32]()
        var stats = [Blob]()
        var previous = [Run](), current = [Run]()

        func root(_ i: Int32) -> Int32 {
            var i = i
            while parent[Int(i)] != i {
                parent[Int(i)] = parent[Int(parent[Int(i)])]
                i = parent[Int(i)]
            }
            return i
        }

        table.table.withUnsafeBufferPointer { lut in
            for y in 0..<h {
                current.removeAll(keepingCapacity: true)
                let row = image.cbcr + y * image.cbcrStride
                let luma = image.y + 2 * y * image.yStride
                var x = 0
                while x < w {
                    let cls = lut[Int(row[2 * x]) << 8 | Int(row[2 * x + 1])]
                    if cls == ColorTable.none || luma[2 * x] < minLuma { x += 1; continue }
                    let start = x
                    var end = x
                    x += 1
                    while x < w { // tolerate a one-pixel noise gap inside a run
                        if lut[Int(row[2 * x]) << 8 | Int(row[2 * x + 1])] == cls { end = x } else if x - end > 1 { break }
                        x += 1
                    }
                    current.append(Run(x0: Int32(start), x1: Int32(end), label: -1, cls: cls))
                }
                var p = 0
                for i in current.indices {
                    let r = current[i]
                    while p < previous.count && previous[p].x1 < r.x0 - 1 { p += 1 }
                    var q = p
                    var label: Int32 = -1
                    while q < previous.count && previous[q].x0 <= r.x1 + 1 {
                        if previous[q].cls == r.cls {
                            let l = root(previous[q].label)
                            if label < 0 { label = l } else if l != label {
                                let (a, b) = (min(l, label), max(l, label))
                                parent[Int(b)] = a
                                label = a
                            }
                        }
                        q += 1
                    }
                    if label < 0 {
                        label = Int32(parent.count)
                        parent.append(label)
                        stats.append(Blob(cls: r.cls))
                    }
                    current[i].label = label
                    let n = Int(r.x1 - r.x0) + 1, k = Int(label)
                    stats[k].area += n
                    stats[k].sx += n * Int(r.x0 + r.x1) / 2
                    stats[k].sy += n * y
                    stats[k].x0 = min(stats[k].x0, Int(r.x0)); stats[k].x1 = max(stats[k].x1, Int(r.x1))
                    stats[k].y0 = min(stats[k].y0, y); stats[k].y1 = max(stats[k].y1, y)
                }
                swap(&previous, &current)
            }
        }

        for i in parent.indices {
            let r = Int(root(Int32(i)))
            guard r != i else { continue }
            stats[r].area += stats[i].area; stats[r].sx += stats[i].sx; stats[r].sy += stats[i].sy
            stats[r].x0 = min(stats[r].x0, stats[i].x0); stats[r].x1 = max(stats[r].x1, stats[i].x1)
            stats[r].y0 = min(stats[r].y0, stats[i].y0); stats[r].y1 = max(stats[r].y1, stats[i].y1)
        }
        return parent.indices.compactMap { parent[$0] == Int32($0) && stats[$0].area >= minAreaPx ? stats[$0] : nil }
    }

    // MARK: Outline and cone fit

    private static let rayCount = 48
    private static let directions: [Vec2] = (0..<rayCount).map {
        let a = 2 * Double.pi * Double($0) / Double(rayCount)
        return Vec2(cos(a), sin(a))
    }

    private func fitBall(_ b: Blob, _ image: YCbCrImage, _ camera: Camera) -> Detection? {
        let bw = Double(b.x1 - b.x0 + 1), bh = Double(b.y1 - b.y0 + 1)
        guard max(bw, bh) < 5 * min(bw, bh), Double(b.area) > 0.3 * bw * bh else { return nil }
        var center = Vec2(Double(b.sx) / Double(b.area), Double(b.sy) / Double(b.area)) * 2 + Vec2(0.5, 0.5)
        var radius = max(bw, bh) // chroma diameter == full-resolution radius
        // Start from the middle of the blob, which is certainly inside the ball even when half is hidden.
        var searchFrom = center
        var points = [Vec2](), inliers = [Vec2](), blur = 0.0

        // The blob is part of the ball, so its extent limits the radius from both sides.
        let radii = (0.8 * radius - 2)...(1.5 * radius + 3)
        for pass in 0..<3 {
            (points, blur) = outline(image, from: searchFrom, radius: radius, cls: b.cls)
            guard points.count >= 8, let (c, r, inl) = Self.robustCircle(points, radii) else { return nil }
            center = c; radius = r; inliers = inl
            // Rays only work from inside the visible part, so move only as far as that stays true.
            if pass == 0 && (center - searchFrom).length > 0.5 * radius { continue }
            searchFrom = center
        }

        // The outline of a sphere is a cone of rays u with u·w = 1, w = axis / cos(half-angle).
        // This is exact anywhere in the image, unlike a circle fit, and it is linear in w.
        var axis = Vec3.zero, alpha = 0.0, pxVar = 0.0, alphaVar = 0.0
        for _ in 0..<2 {
            guard inliers.count >= 8 else { return nil }
            var a = [Double](repeating: 0, count: 9), rhs = [Double](repeating: 0, count: 3)
            let rays = inliers.map { camera.ray($0) }
            for u in rays {
                for i in 0..<3 {
                    rhs[i] += u[i]
                    for j in 0..<3 { a[i * 3 + j] += u[i] * u[j] }
                }
            }
            guard let inv = LinearAlgebra.inverseSPD(a, 3), let ws = LinearAlgebra.solveSPD(a, 3, rhs) else { return nil }
            let w = Vec3(ws[0], ws[1], ws[2]), m = w.length
            guard m > 1 + 1e-9 else { return nil }
            axis = w / m
            alpha = acos(1 / m)
            let sa = sin(alpha)
            let edge = 0.4 / camera.f // random outline error of 0.4 px per point
            var ss = 0.0
            for u in rays { let e = u.dot(w) - 1; ss += e * e }
            let s2 = max(ss / Double(max(1, rays.count - 3)), (edge * sa) * (edge * sa))
            func variance(_ v: Vec3) -> Double {
                var s = 0.0
                for i in 0..<3 { for j in 0..<3 { s += v[i] * inv[i * 3 + j] * v[j] } }
                return s * s2
            }
            let t1 = axis.anyPerpendicular, t2 = axis.cross(t1)
            pxVar = (variance(t1) + variance(t2)) / 2 / (m * m) * camera.f * camera.f
            alphaVar = variance(axis) / pow(m * m * sa, 2)
            let tol = max(0.5, 0.03 * radius) / camera.f
            inliers = zip(inliers, rays).filter { abs(acos(min(1, $0.1.dot(axis))) - alpha) < tol }.map(\.0)
        }

        // Blur moves the halfway point of a curved edge inwards by σ²/2r, which matters for small, distant balls.
        alpha += min(0.1 * alpha, blur * blur / (2 * alpha * camera.f) / camera.f)

        let seen = Double(inliers.count) / Double(Self.rayCount)
        let fill = Double(b.area) * 4 / (.pi * radius * radius)
        guard seen >= 0.3, fill > 0.25, fill < 1.35 else { return nil }
        // 0.2 px of the radius error is systematic (lens blur, colour bleed), so it does not average out.
        let bias = 0.2 / camera.f
        return Detection(colorIndex: Int(b.cls), pixel: camera.project(axis),
                         pixelSigma: (pxVar + 0.01).squareRoot(), radiusPx: alpha * camera.f,
                         angularRadius: alpha, angularRadiusSigma: (alphaVar + bias * bias).squareRoot(),
                         outlineSeen: min(1, seen))
    }

    /// Walks outwards along each ray and returns the sub-pixel positions where the colour has fallen
    /// halfway from "ball" to "background", judged separately for every ray. Also measures the edge blur σ in pixels.
    private func outline(_ image: YCbCrImage, from c: Vec2, radius r: Double, cls: UInt8) -> ([Vec2], Double) {
        var mean = Vec2.zero
        for d in Self.directions { mean += image.chroma(at: c + d * (0.4 * r)) + image.chroma(at: c + d * (0.2 * r)) }
        guard mean.length > 1 else { return ([], 0) }
        let hue = mean / mean.length
        let step = 0.5, end = 1.6 * r + 5
        let n = Int(end / step)
        var profile = [Double](repeating: 0, count: n + 1)
        var out = [Vec2](), widths = [Double]()
        out.reserveCapacity(Self.rayCount)
        let limit = Vec2(Double(image.width) - 2, Double(image.height) - 2)
        for d in Self.directions {
            for i in 0...n {
                let v = image.chroma(at: c + d * (Double(i) * step))
                profile[i] = v.x * hue.x + v.y * hue.y
            }
            // Rough edge: the steepest fall over a 3 px span.
            let k = 3
            var edge = -1, drop = 0.0
            for i in k..<(n - k) where profile[i - k] - profile[i + k] > drop {
                drop = profile[i - k] - profile[i + k]; edge = i
            }
            guard edge > 0, drop > 8 else { continue }
            // Flat levels a little to each side of it, then the halfway crossing between them.
            let i0 = max(0, edge - 9), i1 = max(0, edge - 6), o0 = min(n, edge + 6), o1 = min(n, edge + 9)
            let inside = profile[i0...i1].reduce(0, +) / Double(i1 - i0 + 1)
            let outside = profile[o0...o1].reduce(0, +) / Double(o1 - o0 + 1)
            /// Distance at which the profile falls through a level.
            func crossing(_ level: Double) -> Double? {
                for i in max(1, edge - 8)...min(n, edge + 8) where profile[i - 1] >= level && profile[i] < level {
                    return (Double(i - 1) + (profile[i - 1] - level) / (profile[i - 1] - profile[i])) * step
                }
                return nil
            }
            guard let at = crossing((inside + outside) / 2) else { continue }
            let p = c + d * at
            guard p.x > 2 && p.y > 2 && p.x < limit.x && p.y < limit.y else { continue }
            // Just inside its edge the ball must have its own colour. Otherwise this is the edge of another ball in front.
            let within = image.chroma(at: p - d * min(4, 0.35 * r))
            guard table.table[Int(within.x + 128.5) << 8 | Int(within.y + 128.5)] == cls else { continue }
            out.append(p)
            if let a = crossing(0.75 * inside + 0.25 * outside), let b = crossing(0.25 * inside + 0.75 * outside), b > a {
                widths.append((b - a) / 1.349) // the 25–75 % width of a Gaussian blur is 1.349 σ
            }
        }
        widths.sort()
        return (out, widths.isEmpty ? 0 : widths[widths.count / 2])
    }

    /// RANSAC circle, so that the straight edge of whatever hides part of a ball is ignored.
    private static func robustCircle(_ pts: [Vec2], _ radii: ClosedRange<Double>) -> (Vec2, Double, [Vec2])? {
        var seed: UInt32 = 12345
        func next(_ n: Int) -> Int {
            seed = seed &* 1664525 &+ 1013904223
            return Int(seed >> 8) % n
        }
        var best: (Vec2, Double, Int) = (.zero, 0, 0)
        for _ in 0..<70 {
            let i = next(pts.count), j = next(pts.count), k = next(pts.count)
            guard i != j, j != k, i != k, let (c, r) = circle(pts[i], pts[j], pts[k]), radii.contains(r) else { continue }
            let tol = max(0.6, 0.04 * r)
            // Whatever hides part of a ball cuts into its circle. Colour reaching outside the circle means it is not a ball.
            var count = 0
            for p in pts {
                let e = (p - c).length - r
                count += abs(e) < tol ? 1 : (e > 0 ? -2 : 0)
            }
            if count > best.2 { best = (c, r, count) }
        }
        guard best.2 >= 8 else { return nil }
        let tol = max(0.6, 0.04 * best.1)
        return (best.0, best.1, pts.filter { abs(($0 - best.0).length - best.1) < tol })
    }

    private static func circle(_ a: Vec2, _ b: Vec2, _ c: Vec2) -> (Vec2, Double)? {
        let u = b - a, v = c - a
        let d = 2 * (u.x * v.y - u.y * v.x)
        guard abs(d) > 1e-6 else { return nil }
        let uu = u.x * u.x + u.y * u.y, vv = v.x * v.x + v.y * v.y
        let o = Vec2(v.y * uu - u.y * vv, u.x * vv - v.x * uu) / d
        return (a + o, o.length)
    }
}
