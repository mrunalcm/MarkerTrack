import Foundation

enum LinearAlgebra {
    /// In-place Cholesky factorisation of a symmetric positive-definite n×n matrix (row-major).
    static func cholesky(_ a: inout [Double], _ n: Int) -> Bool {
        for j in 0..<n {
            var d = a[j * n + j]
            for k in 0..<j { d -= a[j * n + k] * a[j * n + k] }
            guard d > 1e-300, d.isFinite else { return false }
            let l = d.squareRoot()
            a[j * n + j] = l
            for i in (j + 1)..<max(n, j + 1) {
                var s = a[i * n + j]
                for k in 0..<j { s -= a[i * n + k] * a[j * n + k] }
                a[i * n + j] = s / l
            }
        }
        return true
    }

    /// Solves L Lᵀ x = b, given the factor from `cholesky`.
    static func solveFactored(_ l: [Double], _ n: Int, _ b: [Double]) -> [Double] {
        var x = b
        for i in 0..<n {
            for k in 0..<i { x[i] -= l[i * n + k] * x[k] }
            x[i] /= l[i * n + i]
        }
        for i in stride(from: n - 1, through: 0, by: -1) {
            for k in (i + 1)..<max(n, i + 1) { x[i] -= l[k * n + i] * x[k] }
            x[i] /= l[i * n + i]
        }
        return x
    }

    static func solveSPD(_ a: [Double], _ n: Int, _ b: [Double]) -> [Double]? {
        var l = a
        guard cholesky(&l, n) else { return nil }
        return solveFactored(l, n, b)
    }

    /// Inverse of a symmetric positive-definite matrix.
    static func inverseSPD(_ a: [Double], _ n: Int) -> [Double]? {
        var l = a
        guard cholesky(&l, n) else { return nil }
        var out = [Double](repeating: 0, count: n * n)
        for c in 0..<n {
            var e = [Double](repeating: 0, count: n)
            e[c] = 1
            let x = solveFactored(l, n, e)
            for r in 0..<n { out[r * n + c] = x[r] }
        }
        return out
    }

    /// Eigenvector of the largest eigenvalue of a symmetric 4×4 matrix (Jacobi rotations).
    static func largestEigenvector4(_ m: [Double]) -> SIMD4<Double> {
        var a = m
        var v: [Double] = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
        for _ in 0..<40 {
            var off = 0.0
            for p in 0..<3 { for q in (p + 1)..<4 { off += a[p * 4 + q] * a[p * 4 + q] } }
            if off < 1e-26 { break }
            for p in 0..<3 {
                for q in (p + 1)..<4 where abs(a[p * 4 + q]) > 1e-300 {
                    let theta = (a[q * 4 + q] - a[p * 4 + p]) / (2 * a[p * 4 + q])
                    let t = (theta >= 0 ? 1.0 : -1.0) / (abs(theta) + (theta * theta + 1).squareRoot())
                    let c = 1 / (t * t + 1).squareRoot(), s = t * c
                    for k in 0..<4 {
                        let x = a[k * 4 + p], y = a[k * 4 + q]
                        a[k * 4 + p] = c * x - s * y; a[k * 4 + q] = s * x + c * y
                    }
                    for k in 0..<4 {
                        let x = a[p * 4 + k], y = a[q * 4 + k]
                        a[p * 4 + k] = c * x - s * y; a[q * 4 + k] = s * x + c * y
                    }
                    for k in 0..<4 {
                        let x = v[k * 4 + p], y = v[k * 4 + q]
                        v[k * 4 + p] = c * x - s * y; v[k * 4 + q] = s * x + c * y
                    }
                }
            }
        }
        var best = 0
        for i in 1..<4 where a[i * 5] > a[best * 5] { best = i }
        return SIMD4(v[best], v[4 + best], v[8 + best], v[12 + best])
    }

    /// Minimum-cost assignment (Hungarian algorithm). Returns the column given to each row,
    /// or nil where the best available match costs `gate` or more.
    static func assign(cost: [[Double]], gate: Double) -> [Int?] {
        let n = cost.count
        guard n > 0, let realCols = cost.first?.count, realCols > 0 else { return Array(repeating: nil, count: n) }
        let m = realCols + n // one dummy column per row, so "unmatched" is always possible
        func c(_ i: Int, _ j: Int) -> Double { j < realCols ? min(cost[i][j], gate * 4) : gate }
        var u = [Double](repeating: 0, count: n + 1), v = [Double](repeating: 0, count: m + 1)
        var p = [Int](repeating: 0, count: m + 1), way = [Int](repeating: 0, count: m + 1)
        for i in 1...n {
            p[0] = i
            var j0 = 0
            var minv = [Double](repeating: .infinity, count: m + 1)
            var used = [Bool](repeating: false, count: m + 1)
            repeat {
                used[j0] = true
                let i0 = p[j0]
                var delta = Double.infinity, j1 = 0
                for j in 1...m where !used[j] {
                    let cur = c(i0 - 1, j - 1) - u[i0] - v[j]
                    if cur < minv[j] { minv[j] = cur; way[j] = j0 }
                    if minv[j] < delta { delta = minv[j]; j1 = j }
                }
                for j in 0...m {
                    if used[j] { u[p[j]] += delta; v[j] -= delta } else { minv[j] -= delta }
                }
                j0 = j1
            } while p[j0] != 0
            repeat { let j1 = way[j0]; p[j0] = p[j1]; j0 = j1 } while j0 != 0
        }
        var out = [Int?](repeating: nil, count: n)
        for j in 1...realCols where p[j] > 0 && cost[p[j] - 1][j - 1] < gate { out[p[j] - 1] = j - 1 }
        return out
    }
}
