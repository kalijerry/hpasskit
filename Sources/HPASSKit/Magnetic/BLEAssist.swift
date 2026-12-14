import Foundation

/// Bluetooth assistance (once per second): shared by live phone positioning and desktop replay evaluation.
///
/// 1. **Coarse position**: tags heard in the last few seconds → coarse position that nudges the magnetic particles (scattering more there while not located);
/// 2. **Outside the surveyed area**: most strong tags heard are not in the fingerprints → the person is somewhere unsurveyed; magnetic convergence is blocked (better show nothing than a wrong fix);
/// 3. **Cross-check**: already located, but the Bluetooth coarse position stays far away for several seconds → judged wrong, search again.
///
/// Measured (mapping / test data split): "confidently wrong" fixes in unsurveyed areas dropped by 50%–89%, with no change in accuracy in normal areas.
public final class BLEAssist {
    public let map: BLEFingerprintMap
    public var crossCheckEnabled = true
    public var minKnownFraction = 0.4
    public var crossCheckSeconds = 6
    public var crossCheckCm = 1500.0
    /// Per-tag range constraints (see MagneticLocalizer.applyTagRanges); false = the old way (only the weighted-mean coarse position)
    public var tagRanges = BLEAssist.defaultTagRanges
    /// For evaluation comparisons (hpass-eval --old-ble)
    nonisolated(unsafe) public static var defaultTagRanges = true
    public var tagRangeMinRssi = -90.0
    public var tagRangeMax = 8

    /// Located only when the evidence agrees: the magnetic position must lie within most strong tags' ranges. disagreeSeconds in a row of disagreement → judged wrong, search again;
    /// after that it must agree again (≥ agreeFraction) before locating is allowed.
    public var agreementGate = true
    /// Not in the field map: the patch where the tags place the person (near the intersection of the strongest tags' ranges) has basically no field data → magnetics may not declare a fix.
    /// (With the venue-wide tag table as the Bluetooth base map, "heard tags missing from the fingerprints" can no longer tell that the person is somewhere unsurveyed; without this gate magnetics would force a lock on a similar-looking
    /// surveyed place nearby, which looks like drifting away and then being pulled back by the tags after a few steps)
    public var fieldCoverageGate = BLEAssist.defaultCoverageGate
    nonisolated(unsafe) public static var defaultCoverageGate = true
    /// Penalty for places without field data when tags are present (0 = none)
    nonisolated(unsafe) public static var defaultMissingPenalty: Double? = 0
    public var minFieldCoverage = 0.15
    public private(set) var outsideField = false
    private var outsideFieldStreak = 0, insideFieldStreak = 0

    /// Fraction of the tag-indicated area where the field map has data
    public func fieldCoverage(_ obs: [String: Double], field: MagneticFieldMap, learned: Bool = false) -> Double? {
        let tags = BLEFingerprintMap.strongest(obs, k: 4, minRssi: -85).compactMap { o in map.tags[o.0].map { (Point2($0.x, $0.y), self.rangeCm(o.1, learned: learned)) } }
        guard tags.count >= 2 else { return nil }
        // Take points within the strongest tag's range and keep those that also fall within most other tags' ranges
        let (c0, r0) = tags.min { $0.1 < $1.1 }!
        var inside = 0, covered = 0
        for gx in stride(from: -r0, through: r0, by: 100) {
            for gy in stride(from: -r0, through: r0, by: 100) where gx * gx + gy * gy <= r0 * r0 {
                let p = Point2(c0.x + gx, c0.y + gy)
                let ok = tags.filter { p.distance(to: $0.0) <= $0.1 }.count
                guard Double(ok) >= Double(tags.count) * 0.6 else { continue }
                inside += 1
                if field.sample(at: p) != nil { covered += 1 }
            }
        }
        return inside >= 5 ? Double(covered) / Double(inside) : nil
    }

    /// Must agree before declaring a fix (false = check only after locating, the old way)
    public var preConvergenceGate = BLEAssist.defaultPreGate
    nonisolated(unsafe) public static var defaultPreGate = true
    public var agreeFraction = 0.5
    public var disagreeSeconds = 3
    private var disagreeStreak = 0
    private var blockedByDisagree = false
    /// Latest: fraction of strong tags whose ranges contain the magnetic position (nil with fewer than 3 strong tags)
    public private(set) var lastAgreement: Double?
    /// Close to a tag: this strong means the phone is right next to the tag (tag transmit power is low; normal walking rarely exceeds −62)
    public static let touchRssi = -55.0

    /// Fraction of strong tags (≥ −85 dBm, at most 6) whose ranges contain p. learned: use learned ranges (only for the soft tracking constraint), otherwise the fixed table
    public func agreement(_ obs: [String: Double], at p: Point2, learned: Bool = false) -> Double? {
        let tags = BLEFingerprintMap.strongest(obs, k: 6, minRssi: -85).compactMap { o in map.tags[o.0].map { (Point2($0.x, $0.y), self.rangeCm(o.1, learned: learned)) } }
        guard tags.count >= 3 else { return nil }
        return Double(tags.filter { p.distance(to: $0.0) <= $0.1 }.count) / Double(tags.count)
    }

    /// Tag range. Uses learned ranges when learned = true and the base map has learned this venue's ranges (BLEFingerprintMap.learnedRanges), otherwise the fixed table `rangeCm(_:)`.
    /// Learned ranges are only ever larger than the fixed table (the fixed table was measured on shelf tags and is already the tightest; venue tags are further from people and learned tag positions are biased too).
    /// Only the soft constraint of known-start tracking (`softTrackingTick`) passes true; cold start / hard constraints (coverage gate, evidence gate, convergence blocking, tag range constraints)
    /// always use the fixed table, behaving as before ranges were learned.
    public func rangeCm(_ rssi: Double, learned: Bool) -> Double {
        let fixed = Self.rangeCm(rssi)
        guard learned, useLearnedRanges, let r = map.learnedRangeCm(rssi) else { return fixed }
        return max(r, fixed)
    }
    /// Use ranges learned in the base map (false = always the fixed table, tracking uses hard constraints too; for evaluation comparisons)
    public var useLearnedRanges = BLEAssist.defaultLearnedRanges
    nonisolated(unsafe) public static var defaultLearnedRanges = true
    /// Whether this base map can use the soft tracking constraint: only if it learned this venue's tag ranges. Base maps synthesized from a manual tag location table (TagLocations.seededBLEMap)
    /// have no learned ranges, only the wide position-prior soft constraint, which measured unstable on public data (P90 5.8–6.4 m); such base maps keep hard constraints while tracking.
    public var supportsSoftTracking: Bool { useLearnedRanges && map.learnedRanges?.isEmpty == false }

    /// Under the soft tracking constraint, after a local recovery, if Bluetooth disagrees persistently again before re-agreeing (≥ agreeFraction + 0.1) this many times:
    /// stop searching around the rejected position and escalate to the original hard constraint (global search, convergence blocked until located again with Bluetooth agreeing).
    /// The centre of local recovery is the last reliable position, which is exactly the one Bluetooth just rejected; with a wrong start / a lock in the wrong place, local recovery alone keeps pulling back there.
    public var softEscalateAfter = 1
    private var softLocalRecoveries = 0
    /// The soft constraint escalated to the hard one (see softEscalateAfter)
    public private(set) var softEscalated = false

    /// Signal (2.5 s mean, dBm) → maximum distance (cm) from the person to the centre of the tag's shelf: measured P90 + 1 m margin (the mean is steadier than single readings; table positions are shelf centres)
    public static func rangeCm(_ rssi: Double) -> Double {
        switch rssi {
        case (-75)...: return 350
        case (-80)...: return 420
        case (-85)...: return 600
        case (-90)...: return 900
        default: return 1500
        }
    }

    private var unknownStreak = 0
    private var knownStreak = 0
    private var farStreak = 0
    public private(set) var outsideSurveyed = false
    public private(set) var resets = 0
    public private(set) var lastEstimate: (position: Point2, spreadCm: Double)?
    public private(set) var lastHeard = 0

    public init(map: BLEFingerprintMap) { self.map = map }

    /// - Parameters:
    ///   - obs: mean signal of each tag over the last 2.5 seconds
    ///   - current: current magnetic position estimate (used for the cross-check once converged)
    /// - candidate: current magnetic position (given even when not confident), used to judge "does it agree"
    public func tick(obs: [String: Double], localizer: MagneticLocalizer, current: Point2?, candidate: Point2? = nil) {
        let soft = localizer.config.bleSoftTracking && localizer.startedFromPrior && supportsSoftTracking
        if soft && !softEscalated {
            softTrackingTick(obs: obs, localizer: localizer, current: current, candidate: candidate)
            return
        }
        lastHeard = obs.count
        if tagRanges { localizer.missingDataPenaltyOverride = Self.defaultMissingPenalty }
        if agreementGate, let c = current ?? candidate {
            lastAgreement = agreement(obs, at: c)
            localizer.externalAgreement = lastAgreement
            if let a = lastAgreement {
                // After escalating to the hard constraint: located again and Bluetooth agrees too → back to the soft constraint
                if softEscalated && localizer.isConverged && a >= agreeFraction + 0.1 { softEscalated = false; softLocalRecoveries = 0 }
                if localizer.isConverged && a < agreeFraction {
                    disagreeStreak += 1
                    if disagreeStreak >= disagreeSeconds {
                        localizer.declareLost(); resets += 1; disagreeStreak = 0; blockedByDisagree = true
                    }
                } else { disagreeStreak = 0 }
                if blockedByDisagree && a >= agreeFraction + 0.1 { blockedByDisagree = false }
            }
        } else { lastAgreement = nil }
        if crossCheckEnabled {
            let strong = BLEFingerprintMap.strongest(obs, k: 8, minRssi: -85)
            if strong.count >= 4 {
                let known = Double(strong.filter { map.tags[$0.0] != nil }.count) / Double(strong.count)
                if known < minKnownFraction { unknownStreak += 1; knownStreak = 0 } else { knownStreak += 1; unknownStreak = 0 }
                if !outsideSurveyed && unknownStreak >= 3 {
                    outsideSurveyed = true
                    if localizer.isConverged { localizer.declareLost(); resets += 1 }
                } else if outsideSurveyed && knownStreak >= 3 {
                    outsideSurveyed = false
                }
            }
        }
        if fieldCoverageGate, let cov = fieldCoverage(obs, field: localizer.field, learned: false) {
            if cov < minFieldCoverage { outsideFieldStreak += 1; insideFieldStreak = 0 } else { insideFieldStreak += 1; outsideFieldStreak = 0 }
            if !outsideField && outsideFieldStreak >= 2 {
                outsideField = true
                if localizer.isConverged { localizer.declareLost(); resets += 1 }
            } else if outsideField && insideFieldStreak >= 2 {
                outsideField = false
            }
        }
        // Check the evidence before locating: if the candidate is not within most strong tags' ranges, no fix may be declared (do not show a wrong position first and pull it back later)
        let preBlocked = agreementGate && preConvergenceGate && !localizer.isConverged && (lastAgreement.map { $0 < agreeFraction } ?? false)
        localizer.convergenceBlocked = outsideSurveyed || outsideField || blockedByDisagree || preBlocked
        guard let e = map.estimateByTags(obs) else { lastEstimate = nil; return }
        lastEstimate = e
        if crossCheckEnabled, localizer.isConverged, let cur = current {
            if cur.distance(to: e.position) > max(crossCheckCm, 3 * e.spreadCm) { farStreak += 1 } else { farStreak = 0 }
            if farStreak >= crossCheckSeconds {
                localizer.declareLost()
                farStreak = 0
                resets += 1
            }
        }
        let conv = localizer.isConverged
        if tagRanges {
            let tags = BLEFingerprintMap.strongest(obs, k: tagRangeMax, minRssi: tagRangeMinRssi)
                .compactMap { o in map.tags[o.0].map { (position: Point2($0.x, $0.y), rangeCm: self.rangeCm(o.1, learned: false)) } }
            if tags.count >= 2 {
                localizer.applyTagRanges(tags, weight: conv ? 0.5 : 1, injectFraction: conv ? 0 : 0.2)
                return
            }
        }
        localizer.applyPositionPrior(e.position, sigmaCm: max(e.spreadCm, conv ? 500 : 400),
                                     weight: conv ? 0.3 : 1, injectFraction: conv ? 0 : 0.2)
    }

    /// Tracking from a known start (tracking profile bleSoftTracking, base map with learned venue tag ranges): Bluetooth is only a soft constraint, using learned ranges.
    /// - No convergence blocking, and no "lost" from "outside the surveyed area / no field data within tag ranges" (the tracking profile discounts magnetics by coverage itself);
    /// - when the current position stays outside most strong tags' ranges for disagreeSeconds, or far from the Bluetooth coarse position for crossCheckSeconds:
    ///   first trigger only a local recovery (declareLost(local: true)), not a global search; if Bluetooth disagrees again before agreeing after recovery (softEscalateAfter),
    ///   escalate to the hard constraint (global search, convergence blocked);
    /// - base map with learned venue tag ranges (learnedRanges): one capped soft range constraint per strong tag
    ///   (penalized only beyond the learned P90 range, σ bleSoftRangeSigmaCm, at most bleSoftRangeCapLog per tag per second, weight bleSoftRangeWeight);
    /// - not learned (fixed table / tag location table): one wide position prior per second (σ ≥ bleSoftPriorSigmaCm, low weight), no per-tag hard range constraints.
    private func softTrackingTick(obs: [String: Double], localizer: MagneticLocalizer, current: Point2?, candidate: Point2?) {
        lastHeard = obs.count
        localizer.convergenceBlocked = false
        if tagRanges { localizer.missingDataPenaltyOverride = Self.defaultMissingPenalty }
        outsideSurveyed = false; outsideField = false; blockedByDisagree = false
        var lose = false
        if agreementGate, let c = current ?? candidate {
            lastAgreement = agreement(obs, at: c, learned: true)
            localizer.externalAgreement = lastAgreement
            if let a = lastAgreement, a >= agreeFraction + 0.1 { softLocalRecoveries = 0 }
            if let a = lastAgreement, localizer.isConverged, a < agreeFraction {
                disagreeStreak += 1
                if disagreeStreak >= disagreeSeconds { lose = true }
            } else { disagreeStreak = 0 }
        } else { lastAgreement = nil }
        let e = map.estimateByTags(obs)
        lastEstimate = e
        if crossCheckEnabled, localizer.isConverged, let cur = current, let e {
            if cur.distance(to: e.position) > max(crossCheckCm, 3 * e.spreadCm) { farStreak += 1 } else { farStreak = 0 }
            if farStreak >= crossCheckSeconds { lose = true }
        }
        if lose && localizer.isConverged && localizer.config.bleSoftLocalRecovery {
            if softLocalRecoveries >= softEscalateAfter {
                // Local recovery already happened and Bluetooth still disagrees: stop searching around the rejected position
                localizer.declareLost()
                blockedByDisagree = true
                localizer.convergenceBlocked = true
                softEscalated = true
                softLocalRecoveries = 0
            } else {
                localizer.declareLost(local: true)
                softLocalRecoveries += 1
            }
            resets += 1; disagreeStreak = 0; farStreak = 0
        }
        let cfg = localizer.config
        if useLearnedRanges, map.learnedRanges?.isEmpty == false, cfg.bleSoftRangeWeight > 0 {
            let tags = BLEFingerprintMap.strongest(obs, k: tagRangeMax, minRssi: tagRangeMinRssi)
                .compactMap { o in map.tags[o.0].map { (position: Point2($0.x, $0.y), rangeCm: self.rangeCm(o.1, learned: true)) } }
            if tags.count >= 2 {
                localizer.applyTagRanges(tags, sigmaCm: cfg.bleSoftRangeSigmaCm, capLog: cfg.bleSoftRangeCapLog,
                                         weight: cfg.bleSoftRangeWeight)
            }
            return
        }
        guard let e else { return }
        localizer.applyPositionPrior(e.position, sigmaCm: max(e.spreadCm, cfg.bleSoftPriorSigmaCm), weight: cfg.bleSoftPriorWeight)
    }
}
