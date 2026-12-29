// swift-tools-version:5.9
import PackageDescription

let package = Package(
    name: "MarkerCore",
    platforms: [.iOS(.v17), .macOS(.v13)],
    products: [.library(name: "MarkerCore", targets: ["MarkerCore"])],
    targets: [
        .target(name: "MarkerCore"),
        .executableTarget(name: "SimBench", dependencies: ["MarkerCore"]),
        .testTarget(name: "MarkerCoreTests", dependencies: ["MarkerCore"]),
    ]
)
