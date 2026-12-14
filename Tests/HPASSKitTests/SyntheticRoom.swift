import Foundation
import HPASSKit

/// Synthesise a small room + a few walked sessions (written as real session directories) to test build and evaluation on room maps (no corridors).
/// Uses only public API, so a temporary executable target can use this file directly.
enum SyntheticRoom {
    /// A 6 m × 5 m room with a 1 m × 1 m desk
    static func map() throws -> StoreMap {
        var inp = RoomMapBuilder.Input()
        inp.walls = [
            .init(category: "wall", center: Point2(3, 0), width: 6, depth: 0, height: 2.6, yaw: 0),
            .init(category: "wall", center: Point2(3, 5), width: 6, depth: 0, height: 2.6, yaw: .pi),
            .init(category: "wall", center: Point2(0, 2.5), width: 5, depth: 0, height: 2.6, yaw: .pi / 2),
            .init(category: "wall", center: Point2(6, 2.5), width: 5, depth: 0, height: 2.6, yaw: -.pi / 2),
        ]
        inp.objects = [.init(category: "table", center: Point2(4.5, 3.5), width: 1, depth: 1, height: 0.75, yaw: 0)]
        return try RoomMapBuilder.build(inp, name: "Synthetic room").map
    }

    /// Field at map coordinates (cm) (device flat and not rotating, device frame = world frame)
    static func field(_ p: Point2) -> (Double, Double, Double) {
        (20 + 8 * sin(p.x / 90) + 5 * cos(p.y / 70), 5 + 6 * sin(p.y / 80 + p.x / 200), -43 + 7 * sin(p.x / 110 + p.y / 95))
    }

    /// Route: the first leg goes straight along +y for at least 1.5 m (to set the heading), then follows the waypoints polyline.
    /// magOffset: this session's overall field offset (µT, device frame = world frame). Added to the calibrated field: after subtracting the estimated bias from raw, the features differ by exactly this much
    static func writeSession(_ dir: URL, waypoints: [Point2], phi: Double = 0.6, speed: Double = 100,
                             magOffset: (Double, Double, Double) = (0, 0, 0)) throws {
        try FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
        let a0 = Point2(37, -12), p0 = waypoints[0]
        func ar(_ p: Point2) -> Point2 {
            let d = p - p0, c = cos(-phi), s = sin(-phi)
            return Point2(a0.x + d.x * c - d.y * s, a0.y + d.x * s + d.y * c)
        }
        var pts: [Point2] = []                                   // one point per 10 ms
        for i in 1..<waypoints.count {
            let a = waypoints[i - 1], b = waypoints[i]
            let n = max(Int(a.distance(to: b) / speed * 100), 1)
            for k in 0..<n { pts.append(a + (b - a) * (Double(k) / Double(n))) }
        }
        pts.append(waypoints.last!)
        let T0: Int64 = 1_700_000_000_000
        var imu = "t_ms,ax,ay,az,gx,gy,gz,mx,my,mz\n", raw = "t_ms,x,y,z\n", pose = "t_ms,x,y,z,qx,qy,qz,qw,state\n"
        let bias = (80.0, -110.0, -650.0)
        for (i, p) in pts.enumerated() {
            let t = T0 + Int64(i * 10), f = field(p)
            if i % 2 == 0 { imu += "\(t),0,0,9.81,0,0,0,\(f.0 + magOffset.0),\(f.1 + magOffset.1),\(f.2 + magOffset.2)\n" }
            raw += "\(t),\(f.0 + bias.0),\(f.1 + bias.1),\(f.2 + bias.2)\n"
            if i % 3 == 0 { let a = ar(p); pose += "\(t),\(a.x / 100),0,\(a.y / 100),0,0,0,1,2\n" }
        }
        let anchors = "t_ms,kind,map_x_cm,map_y_cm,ar_x_cm,ar_z_cm,heading_rad,note\n"
            + "\(T0),start,\(p0.x),\(p0.y),\(ar(p0).x),\(ar(p0).y),,\n"
            + "\(T0 + 5),heading,\(p0.x),\(p0.y),\(ar(p0).x),\(ar(p0).y),0,\n"
        try imu.write(to: dir.appendingPathComponent("imu.csv"), atomically: true, encoding: .utf8)
        try raw.write(to: dir.appendingPathComponent("mag_raw.csv"), atomically: true, encoding: .utf8)
        try pose.write(to: dir.appendingPathComponent("arkit_pose.csv"), atomically: true, encoding: .utf8)
        try anchors.write(to: dir.appendingPathComponent("anchors.csv"), atomically: true, encoding: .utf8)
    }

    /// Build route: vertical sweeps back and forth (x = 200…600, one pass every 100 cm)
    static var buildRoute: [Point2] {
        var w = [Point2(200, 150)]
        for (i, x) in stride(from: 200.0, through: 600, by: 100).enumerated() {
            let up = i % 2 == 0
            if i > 0 { w.append(Point2(x, w.last!.y)) }
            w.append(Point2(x, up ? 450 : 150))
        }
        return w
    }

    /// Test route: 1 m vertical first, then horizontal sweeps (different from the build route)
    static var testRoute: [Point2] {
        var w = [Point2(250, 150), Point2(250, 250)]
        for (i, y) in stride(from: 250.0, through: 450, by: 100).enumerated() {
            let right = i % 2 == 0
            if i > 0 { w.append(Point2(w.last!.x, y)) }
            w.append(Point2(right ? 600 : 250, y))
        }
        return w
    }

    /// Build + evaluate, return the report
    static func run() throws -> (EvalReport, StoreMap) {
        let map = try Self.map()
        let root = FileManager.default.temporaryDirectory.appendingPathComponent("synroom_\(UUID().uuidString)")
        defer { try? FileManager.default.removeItem(at: root) }
        let b1 = root.appendingPathComponent("build1"), t1 = root.appendingPathComponent("test1")
        try writeSession(b1, waypoints: buildRoute)
        try writeSession(t1, waypoints: testRoute)
        let built = try SessionEvaluator.buildMaps(sessions: [b1], map: map)
        let rep = try SessionEvaluator.evaluate(dir: t1, map: map, field: built.field, ble: nil,
                                                walkable: SessionEvaluator.walkable(map))
        return (rep, map)
    }
}
