// swift-tools-version:5.9
import PackageDescription

let package = Package(
    name: "HPASSKit",
    platforms: [.iOS(.v16), .macOS(.v13)],
    products: [
        .library(name: "HPASSKit", targets: ["HPASSKit"]),
        .executable(name: "hpass-replay", targets: ["hpass-replay"]),
        .executable(name: "hpass-eval", targets: ["hpass-eval"]),
        .executable(name: "hpass-build", targets: ["hpass-build"]),
    ],
    targets: [
        // zlib (raw DEFLATE) for map packages: Foundation on Apple platforms, system zlib on Linux (apt install zlib1g-dev)
        .systemLibrary(name: "CZlib", path: "Sources/CZlib"),
        .target(name: "HPASSKit", dependencies: [.target(name: "CZlib", condition: .when(platforms: [.linux]))]),
        .executableTarget(name: "hpass-replay", dependencies: ["HPASSKit"]),
        .executableTarget(name: "hpass-eval", dependencies: ["HPASSKit"]),
        .executableTarget(name: "hpass-build", dependencies: ["HPASSKit"]),
        .testTarget(name: "HPASSKitTests", dependencies: ["HPASSKit"]),
    ]
)
