import Foundation

extension SegmentedVectorMatcher {
    struct Path {
        private let relativeSamples: [Sample]
        private let split: Int?
        private let splitFromEnd: Point2

        init?(samples: [Sample], split: Int?) {
            guard let end = samples.last?.position, samples.count <= SegmentedVectorMatcher.maxSamples else { return nil }
            if let split, !(split > 0 && split < samples.count - 1) { return nil }
            let joint = split.map { samples[$0].position } ?? end
            var relative: [Sample] = []
            relative.reserveCapacity(samples.count)
            for (index, sample) in samples.enumerated() {
                guard sample.position.x.isFinite, sample.position.y.isFinite else { return nil }
                if let field = sample.field, !Self.isFinite(field) { return nil }
                let anchor = index <= (split ?? -1) ? joint : end
                relative.append(.init(position: sample.position - anchor, field: sample.field))
            }
            self.relativeSamples = relative
            self.split = split
            self.splitFromEnd = joint - end
        }

        func project(pose: Pose, correction: Correction, visit: (Point2, SIMD3<Double>) -> Bool) -> Bool {
            projectAll(pose: pose, correction: correction) { position, field, rotation in
                guard let field else { return true }
                let rotated = rotation.field(field)
                return Self.isFinite(rotated) && visit(position, rotated)
            }
        }

        /// Check the straight correction from the seed endpoint, then the refined
        /// trajectory, including samples without a magnetic field.
        func isGeometryValid(seed: Pose, pose: Pose, correction: Correction, isWalkable: (Point2) -> Bool,
                             isSegmentClear: (Point2, Point2) -> Bool) -> Bool {
            guard seed.isValid, pose.isValid, isWalkable(seed.endpoint), isWalkable(pose.endpoint),
                  isSegmentClear(seed.endpoint, pose.endpoint) else { return false }
            var previous: Point2?
            return projectAll(pose: pose, correction: correction) { position, _, _ in
                guard isWalkable(position) else { return false }
                if let previous, !isSegmentClear(previous, position) { return false }
                previous = position
                return true
            }
        }

        private func projectAll(pose: Pose, correction: Correction,
                                visit: (Point2, SIMD3<Double>?, Rotation) -> Bool) -> Bool {
            guard pose.isValid, abs(correction.yawDeg) <= 10, abs(correction.scale) <= 0.15 else {
                return false
            }
            let yaw = pose.yawDeg.truncatingRemainder(dividingBy: 360)
            let recent = Rotation(yawDeg: yaw)
            var recentStart = 0
            if let split {
                let olderScale = pose.scale + correction.scale
                guard Pose.isValidScale(olderScale) else { return false }
                // Integrating the recent part backward locates the shared joint.
                let joint = pose.endpoint + recent.displacement(splitFromEnd, scale: pose.scale)
                guard joint.x.isFinite, joint.y.isFinite,
                      projectSamples(0..<(split + 1), anchor: joint, rotation: Rotation(yawDeg: yaw + correction.yawDeg),
                                     scale: olderScale, visit: visit) else { return false }
                recentStart = split + 1
            } else if correction.yawDeg != 0 || correction.scale != 0 {
                return false
            }
            return projectSamples(recentStart..<relativeSamples.count, anchor: pose.endpoint, rotation: recent,
                                  scale: pose.scale, visit: visit)
        }

        private func projectSamples(_ indices: Range<Int>, anchor: Point2, rotation: Rotation, scale: Double,
                                    visit: (Point2, SIMD3<Double>?, Rotation) -> Bool) -> Bool {
            for index in indices {
                let sample = relativeSamples[index]
                let position = anchor + rotation.displacement(sample.position, scale: scale)
                guard position.x.isFinite, position.y.isFinite, visit(position, sample.field, rotation) else { return false }
            }
            return true
        }

        private struct Rotation {
            let c: Double
            let s: Double

            init(yawDeg: Double) {
                let radians = yawDeg * (.pi / 180)
                c = cos(radians)
                s = sin(radians)
            }

            func displacement(_ point: Point2, scale: Double) -> Point2 {
                Point2((c * point.x - s * point.y) * scale, (s * point.x + c * point.y) * scale)
            }

            func field(_ values: SIMD3<Double>) -> SIMD3<Double> {
                SIMD3(c * values.x - s * values.y, s * values.x + c * values.y, values.z)
            }
        }

        private static func isFinite(_ field: SIMD3<Double>) -> Bool {
            field.x.isFinite && field.y.isFinite && field.z.isFinite
        }
    }
}
