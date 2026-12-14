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
        // 地图包的 zlib（raw DEFLATE）：苹果平台用 Foundation，Linux 用系统 zlib（apt install zlib1g-dev）
        .systemLibrary(name: "CZlib", path: "Sources/CZlib"),
        .target(name: "HPASSKit", dependencies: [.target(name: "CZlib", condition: .when(platforms: [.linux]))]),
        .executableTarget(name: "hpass-replay", dependencies: ["HPASSKit"]),
        .executableTarget(name: "hpass-eval", dependencies: ["HPASSKit"]),
        .executableTarget(name: "hpass-build", dependencies: ["HPASSKit"]),
        .testTarget(name: "HPASSKitTests", dependencies: ["HPASSKit"]),
    ]
)
