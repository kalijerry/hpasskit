import Foundation

/// Role of the camera in end-user positioning: an optional enhancement only; it never takes over positioning.
///
/// - The camera is off by default ("visual enhancement" is off in settings); every carry mode (pocket, swinging hand, reading, phone call, bag) relies only on steps + magnetics + map;
/// - with "visual enhancement" on, only when the phone is upright / tilted for reading and ARKit tracking is normal is one visual relocalization handed to the particle filter as a position observation with σ≈50 cm;
///   steps always drive the particles; vision no longer "uses the visual position directly once it recognizes the room, without magnetics";
/// - the ARKit session itself also starts and stops with the pose: in a pocket / with a swinging hand the camera is off (saves power and heat, and it cannot recognize rooms from a pocket).
///
/// The pose currently comes from HoldClassifier (upright / reading count as "upright / reading the screen"); it switches to CarryMode once the carry-mode classifier takes over.
public enum VisualFixPolicy {
    /// Standard deviation (cm) of visual relocalization used as a position observation
    public static let sigmaCm = 50.0
    /// Fraction of particles injected near the visual observation while not converged (still searching)
    public static let searchInjectFraction = 0.2
    /// Pose must hold this long before ARKit starts (seconds)
    public static let startAfterSec = 3.0
    /// ARKit stops after the pose fails (or tracking stays abnormal) this long (seconds)
    public static let stopAfterSec = 6.0

    /// Holding poses in which the camera can see ahead
    public static func postureAllowsCamera(_ p: HoldPosture) -> Bool {
        p == .upright || p == .reading
    }

    /// Whether this visual relocalization can be used as an observation.
    public static func acceptsFix(enhancementEnabled: Bool, posture: HoldPosture, arTrackingNormal: Bool) -> Bool {
        enhancementEnabled && arTrackingNormal && postureAllowsCamera(posture)
    }

    /// Whether the ARKit session should be running (with hysteresis: callers time `startAfterSec` / `stopAfterSec`).
    public static func wantsARSession(enhancementEnabled: Bool, posture: HoldPosture) -> Bool {
        enhancementEnabled && postureAllowsCamera(posture)
    }
}
