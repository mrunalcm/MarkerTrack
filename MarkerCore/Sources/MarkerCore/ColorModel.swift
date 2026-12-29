import Foundation

/// A marker colour, described by its hue angle in the Cb/Cr plane. That angle barely changes when
/// the ball moves between light and shade, because shading scales Cb and Cr together.
public struct ColorModel: Codable, Equatable, Identifiable {
    public var name: String
    /// atan2(Cr, Cb) in degrees, 0..<360.
    public var hue: Double
    /// Half-width of the accepted hue window, degrees.
    public var tolerance: Double
    /// Minimum distance from grey in the Cb/Cr plane (0–180).
    public var minChroma: Double
    public var id: String { name }

    public init(name: String, hue: Double, tolerance: Double = 20, minChroma: Double = 26) {
        self.name = name; self.hue = hue; self.tolerance = tolerance; self.minChroma = minChroma
    }

    /// Starting points only. Teach the app your real markers under your real lighting.
    public static let defaults = [
        ColorModel(name: "red", hue: 109),
        ColorModel(name: "yellow", hue: 165),
        ColorModel(name: "green", hue: 235, tolerance: 24),
        ColorModel(name: "blue", hue: 337, tolerance: 24),
        ColorModel(name: "magenta", hue: 68),
    ]

    public static func hueAngle(cb: Double, cr: Double) -> Double {
        let a = atan2(cr, cb) * 180 / .pi
        return a < 0 ? a + 360 : a
    }

    static func hueDistance(_ a: Double, _ b: Double) -> Double {
        let d = abs(a - b).truncatingRemainder(dividingBy: 360)
        return min(d, 360 - d)
    }
}

/// Camera frame in the iPhone's native format: full-resolution Y, half-resolution interleaved CbCr.
public struct YCbCrImage {
    public var y: UnsafePointer<UInt8>, yStride: Int
    public var cbcr: UnsafePointer<UInt8>, cbcrStride: Int
    public var width, height: Int // of the Y plane
    public init(y: UnsafePointer<UInt8>, yStride: Int, cbcr: UnsafePointer<UInt8>, cbcrStride: Int,
                width: Int, height: Int) {
        self.y = y; self.yStride = yStride; self.cbcr = cbcr; self.cbcrStride = cbcrStride
        self.width = width; self.height = height
    }

    /// Bilinear (Cb-128, Cr-128) at a full-resolution pixel position.
    @inline(__always)
    func chroma(at p: Vec2) -> Vec2 {
        let w = width / 2, h = height / 2
        let x = max(0, min(Double(w) - 1.001, (p.x - 0.5) / 2))
        let y = max(0, min(Double(h) - 1.001, (p.y - 0.5) / 2))
        let ix = Int(x), iy = Int(y)
        let ax = x - Double(ix), ay = y - Double(iy)
        let q = cbcr + iy * cbcrStride + ix * 2, r = q + cbcrStride
        let w00 = (1 - ax) * (1 - ay), w10 = ax * (1 - ay), w01 = (1 - ax) * ay, w11 = ax * ay
        let cb = w00 * Double(q[0]) + w10 * Double(q[2]) + w01 * Double(r[0]) + w11 * Double(r[2])
        let cr = w00 * Double(q[1]) + w10 * Double(q[3]) + w01 * Double(r[1]) + w11 * Double(r[3])
        return Vec2(cb - 128, cr - 128)
    }
}

/// Maps every possible (Cb, Cr) pair to a colour index once, so classifying a pixel is one table read.
struct ColorTable {
    static let none: UInt8 = 255
    private(set) var table = [UInt8](repeating: ColorTable.none, count: 65536)

    init(_ colors: [ColorModel]) {
        for cb in 0..<256 {
            for cr in 0..<256 {
                let u = Double(cb) - 128, v = Double(cr) - 128
                let chroma = (u * u + v * v).squareRoot()
                let hue = ColorModel.hueAngle(cb: u, cr: v)
                var best = Double.infinity
                for (i, c) in colors.enumerated() where chroma >= c.minChroma {
                    let d = ColorModel.hueDistance(hue, c.hue)
                    if d <= c.tolerance && d < best {
                        best = d
                        table[cb << 8 | cr] = UInt8(i)
                    }
                }
            }
        }
    }
}

public extension ColorModel {
    /// Learns a colour from a small patch around a tapped pixel. Returns nil if the patch is too grey
    /// to be a usable marker colour.
    static func learn(name: String, from image: YCbCrImage, at pixel: Vec2, radius: Double = 8) -> ColorModel? {
        var cbs = [Double](), crs = [Double]()
        for dy in stride(from: -radius, through: radius, by: 2) {
            for dx in stride(from: -radius, through: radius, by: 2) where dx * dx + dy * dy <= radius * radius {
                let c = image.chroma(at: pixel + Vec2(dx, dy))
                cbs.append(c.x); crs.append(c.y)
            }
        }
        cbs.sort(); crs.sort()
        let cb = cbs[cbs.count / 2], cr = crs[crs.count / 2]
        let chroma = (cb * cb + cr * cr).squareRoot()
        guard chroma >= 22 else { return nil }
        return ColorModel(name: name, hue: hueAngle(cb: cb, cr: cr), tolerance: 18,
                          minChroma: max(16, chroma * 0.45))
    }
}
