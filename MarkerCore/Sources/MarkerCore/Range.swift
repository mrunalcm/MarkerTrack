import Foundation

/// LiDAR depth map as ARKit delivers it: 256×192 Float32 metres, covering the same view as the image.
public struct DepthImage {
    public var depth: UnsafePointer<Float32>, depthStride: Int // stride in elements
    public var confidence: UnsafePointer<UInt8>?, confidenceStride: Int // 0 low, 1 medium, 2 high
    public var width, height: Int
    public init(depth: UnsafePointer<Float32>, depthStride: Int, confidence: UnsafePointer<UInt8>?,
                confidenceStride: Int, width: Int, height: Int) {
        self.depth = depth; self.depthStride = depthStride; self.confidence = confidence
        self.confidenceStride = confidenceStride; self.width = width; self.height = height
    }

    /// Median depth over the middle of a ball, ignoring low-confidence pixels.
    func surfaceDepth(at pixel: Vec2, radiusPx: Double, camera: Camera) -> Double? {
        let s = Double(width) / Double(camera.width)
        let c = pixel * s - Vec2(0.5, 0.5), r = max(0.5, 0.5 * radiusPx * s)
        let x0 = max(0, Int((c.x - r).rounded())), x1 = min(width - 1, Int((c.x + r).rounded()))
        let y0 = max(0, Int((c.y - r).rounded())), y1 = min(height - 1, Int((c.y + r).rounded()))
        guard x0 <= x1, y0 <= y1 else { return nil }
        var v = [Float32]()
        for y in y0...y1 {
            for x in x0...x1 {
                if let q = confidence, q[y * confidenceStride + x] == 0 { continue }
                let d = depth[y * depthStride + x]
                if d.isFinite && d > 0.1 && d < 6 { v.append(d) }
            }
        }
        guard !v.isEmpty else { return nil }
        v.sort()
        return Double(v[v.count / 2])
    }
}

/// Distance from the lens to a ball's centre, and how far to trust it.
public struct RangeEstimate {
    public var range, sigma: Double
    public var fromSize: Double
    public var fromLidar: Double?
    public var usedLidar: Bool
}

extension Detection {
    /// Combines two independent measurements: how big the ball looks, and what the LiDAR says.
    public func range(diameter: Double, camera: Camera) -> RangeEstimate {
        let R = diameter / 2
        let size = R / sin(angularRadius)
        let sizeSigma = size * angularRadiusSigma / tan(angularRadius)
        let cosAxis = camera.ray(pixel).z
        // The LiDAR hits the front of the ball; averaged over the middle of the disc that is 0.93 R before the centre.
        guard let z = surfaceDepth else {
            return RangeEstimate(range: size, sigma: sizeSigma, fromSize: size, fromLidar: nil, usedLidar: false)
        }
        let lidar = z / cosAxis + 0.93 * R
        // The iPhone projects only 576 LiDAR dots, about 2.5° apart. When a ball is clearly narrower than that, few or no
        // dots land on it and the depth map blends in the background, which reads too far. Then only the size is used.
        let coverage = 2 * angularRadius / (2.5 * .pi / 180)
        let lidarSigma = 0.010 + 0.005 * z
        // A strong disagreement also means the LiDAR saw past the ball.
        guard coverage > 0.8, abs(lidar - size) < 2.5 * (sizeSigma * sizeSigma + lidarSigma * lidarSigma).squareRoot() else {
            return RangeEstimate(range: size, sigma: sizeSigma, fromSize: size, fromLidar: lidar, usedLidar: false)
        }
        let a = 1 / (sizeSigma * sizeSigma), b = 1 / (lidarSigma * lidarSigma)
        return RangeEstimate(range: (a * size + b * lidar) / (a + b), sigma: (1 / (a + b)).squareRoot(),
                             fromSize: size, fromLidar: lidar, usedLidar: true)
    }
}
