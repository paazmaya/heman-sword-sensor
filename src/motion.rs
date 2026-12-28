//! Raw-count motion classification and gesture detection.

use crate::{
    fusion::{fast_inv_sqrt, Quaternion},
    led, SensorData, IMPACT_THRESHOLD, THRUST_THRESHOLD,
};

/// Default thrust threshold in gravity-compensated accelerometer counts.
pub const LINEAR_THRUST_THRESHOLD: i16 = 3_000;
/// Default impact threshold in gravity-compensated accelerometer counts.
pub const LINEAR_IMPACT_THRESHOLD: i16 = 9_000;

const ONE_G: f32 = 1.0 / 0.000_061;
const SETTLE_SAMPLES: u8 = 4;

/// Stateful detector for prop lights and sound.
#[derive(Default)]
pub struct GestureDetector {
    settling: u8,
    quiet: u8,
}

impl GestureDetector {
    /// Suppress events until gravity can be measured again after a sample gap.
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Acquire a starting orientation in a stationary pose near one g.
    pub fn acquire_gravity(&mut self, sample: &SensorData) -> Option<Quaternion> {
        if self.is_ready() {
            return None;
        }
        let [x, y, z] = acceleration(sample);
        let norm_sq = x * x + y * y + z * z;
        if !(ONE_G * ONE_G * 0.85..=ONE_G * ONE_G * 1.15).contains(&norm_sq)
            || [sample.gyro_x, sample.gyro_y, sample.gyro_z]
                .iter()
                .any(|&rate| rate.unsigned_abs() > 400)
        {
            self.settling = 0;
            return None;
        }
        self.settling += 1;
        if !self.is_ready() {
            return None;
        }
        self.quiet = 2;
        let inverse_norm = fast_inv_sqrt(norm_sq);
        let gz = z * inverse_norm;
        let rotation = if gz < -0.99 {
            // Compose a half turn with a well-conditioned correction near -Z.
            Quaternion::new(1.0 - gz, -y * inverse_norm, -x * inverse_norm, 0.0)
                .normalized()
                .multiply(Quaternion::new(0.0, 1.0, 0.0, 0.0))
        } else {
            Quaternion::new(1.0 + gz, y * inverse_norm, -x * inverse_norm, 0.0)
        };
        Some(rotation.normalized())
    }

    /// Whether a gravity reference has been acquired.
    pub fn is_ready(&self) -> bool {
        self.settling == SETTLE_SAMPLES
    }

    /// Accept acceleration-based orientation correction only near the gravity prediction.
    pub fn trusts_acceleration(sample: &SensorData, orientation: Quaternion) -> bool {
        linear_acceleration(sample, orientation)
            .iter()
            .all(|&axis| axis.abs() < 1_500.0)
    }

    /// Emit once per excursion, re-arming after two quiet samples.
    pub fn update(
        &mut self,
        sample: &SensorData,
        orientation: Quaternion,
        thrust: i16,
        impact: i16,
    ) -> Option<(led::LedAnimation, i16)> {
        if !self.is_ready() {
            return None;
        }
        let [x, y, z] = linear_acceleration(sample, orientation);
        let peak = x.abs().max(y.abs()).max(z.abs());
        let thrust = f32::from(thrust);
        if peak < thrust * 0.5 {
            self.quiet = (self.quiet + 1).min(2);
            return None;
        }
        if self.quiet != 2 {
            self.quiet = 0;
            return None;
        }
        let gyro =
            u32::from(sample.gyro_x.unsigned_abs()) + u32::from(sample.gyro_y.unsigned_abs());
        let gesture = if peak >= f32::from(impact) {
            led::LedAnimation::ImpactHit
        } else if z >= thrust {
            led::LedAnimation::UpwardThrust
        } else if z <= -thrust && gyro >= 400 {
            led::LedAnimation::DownwardSlash
        } else {
            return None;
        };
        self.quiet = 0;
        Some((gesture, peak as i16))
    }
}

fn acceleration(sample: &SensorData) -> [f32; 3] {
    [
        sample.accel_x.into(),
        sample.accel_y.into(),
        sample.accel_z.into(),
    ]
}

fn linear_acceleration(sample: &SensorData, orientation: Quaternion) -> [f32; 3] {
    let [x, y, z] = acceleration(sample);
    let (gx, gy, gz) = orientation.gravity_vector();
    [x - gx * ONE_G, y - gy * ONE_G, z - gz * ONE_G]
}

#[cfg(test)]
mod gesture_tests {
    use super::*;
    use crate::fusion::MadgwickAhrs;

    fn sample(x: i16, y: i16, z: i16) -> SensorData {
        SensorData::new(x, y, z, 0, 0, 0)
    }

    fn update(
        detector: &mut GestureDetector,
        pose: Quaternion,
        sample: &SensorData,
    ) -> Option<led::LedAnimation> {
        detector
            .update(
                sample,
                pose,
                LINEAR_THRUST_THRESHOLD,
                LINEAR_IMPACT_THRESHOLD,
            )
            .map(|(animation, _)| animation)
    }

    fn settle(detector: &mut GestureDetector, sample: &SensorData) -> Quaternion {
        for _ in 0..3 {
            assert!(detector.acquire_gravity(sample).is_none());
            assert!(update(detector, Quaternion::IDENTITY, sample).is_none());
        }
        detector.acquire_gravity(sample).unwrap()
    }

    #[test]
    fn stationary_and_tilted_poses_are_not_impacts() {
        for idle in [
            sample(0, 0, 16_393),
            sample(11_592, 11_592, 0),
            sample(0, 0, -16_393),
            sample(900, -800, -16_348),
        ] {
            let mut detector = GestureDetector::default();
            let pose = settle(&mut detector, &idle);
            assert!(detector.acquire_gravity(&idle).is_none());
            assert!(GestureDetector::trusts_acceleration(&idle, pose));
            assert_eq!(update(&mut detector, pose, &idle), None);
        }

        let mut detector = GestureDetector::default();
        let mut ahrs = MadgwickAhrs::default();
        ahrs.seed(settle(&mut detector, &sample(0, 0, 16_393)));
        ahrs.update_with_accel_gate(&sample(9_000, 0, 16_393), 0.05, false);
        assert!(ahrs.quaternion().gravity_vector().0.abs() < 0.001);
        // A 30-degree tilt has large raw acceleration on two axes but no translation.
        let tilted = Quaternion::new(0.965_926, 0.258_819, 0.0, 0.0).normalized();
        assert_eq!(
            update(&mut detector, tilted, &sample(0, 8_197, 14_197)),
            None
        );
    }

    #[test]
    fn gravity_reacquisition_preserves_existing_relative_yaw() {
        let mut ahrs = MadgwickAhrs::default();
        ahrs.update_imu(0.0, 0.0, 2.0, 0.0, 0.0, 0.0);
        let previous = ahrs.quaternion();
        let tilted = Quaternion::new(0.965_926, 0.258_819, 0.0, 0.0).normalized();
        ahrs.seed(tilted);
        let current = ahrs.quaternion();
        let preserved = current.multiply(tilted.conjugate());
        assert!((preserved.z - previous.z).abs() < 0.001);
        assert!((current.gravity_vector().1 - 0.5).abs() < 0.001);
    }

    #[test]
    fn gesture_excursions_rearm_only_after_quiet_and_reacquire_after_gap() {
        let idle = sample(0, 0, 16_393);
        let thrust = sample(0, 0, 20_000);
        let impact = sample(11_000, 0, 16_393);
        let slash = SensorData::new(0, 0, 11_000, 500, 0, 0);
        let mut detector = GestureDetector::default();
        assert!(detector.acquire_gravity(&thrust).is_none());
        let pose = settle(&mut detector, &idle);
        assert!(!GestureDetector::trusts_acceleration(&thrust, pose));
        assert_eq!(
            update(&mut detector, pose, &thrust),
            Some(led::LedAnimation::UpwardThrust)
        );
        for _ in 0..20 {
            assert_eq!(update(&mut detector, pose, &thrust), None);
        }
        update(&mut detector, pose, &idle);
        assert_eq!(update(&mut detector, pose, &impact), None);
        for _ in 0..2 {
            update(&mut detector, pose, &idle);
        }
        assert_eq!(
            update(&mut detector, pose, &impact),
            Some(led::LedAnimation::ImpactHit)
        );
        detector.reset();
        assert_eq!(update(&mut detector, pose, &impact), None);
        let pose = settle(&mut detector, &idle);
        assert_eq!(update(&mut detector, pose, &sample(0, 0, 11_000)), None);
        assert_eq!(
            update(&mut detector, pose, &slash),
            Some(led::LedAnimation::DownwardSlash)
        );
    }
}

// ============================================================================

/// Detect upward thrust based on Z-axis acceleration.
/// Returns `true` if acceleration exceeds [`THRUST_THRESHOLD`].
pub fn detect_upward_thrust(accel_z: i16) -> bool {
    accel_z > THRUST_THRESHOLD
}

/// Classify motion based on acceleration magnitude in uncalibrated raw counts.
///
/// The fixed historical boundaries do not remove gravity; a stationary
/// approximately 1 g sample can therefore classify as intense.
/// Upward thrust has priority; otherwise squared magnitude `>= 10_000` is
/// intense, `>= 900` is moderate, and smaller values are idle.
pub fn classify_motion(accel_x: i16, accel_y: i16, accel_z: i16) -> MotionType {
    let magnitude_sq = (accel_x as i64).pow(2) + (accel_y as i64).pow(2) + (accel_z as i64).pow(2);

    if detect_upward_thrust(accel_z) {
        MotionType::UpwardThrust
    } else if magnitude_sq >= 10000 {
        MotionType::Intense
    } else if magnitude_sq >= 900 {
        MotionType::Moderate
    } else {
        MotionType::Idle
    }
}

/// Motion classification result.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MotionType {
    /// Below the moderate raw-count magnitude boundary.
    Idle,
    /// Magnitude squared is at least 900 and below the intense boundary.
    Moderate,
    /// Magnitude squared is at least 10,000.
    Intense,
    /// Z acceleration strictly exceeds the configured thrust threshold.
    UpwardThrust,
}

/// Detect a sword combat gesture from 6-axis sensor data and map it to
/// the corresponding [`led::LedAnimation`].
///
/// Thresholds are uncalibrated raw counts. Gravity compensation is not
/// performed, so a stationary 1 g sample can be classified as an impact.
///
/// Priority order:
/// 1. [`led::LedAnimation::ImpactHit`] — any absolute axis meets `IMPACT_THRESHOLD`
/// 2. [`led::LedAnimation::UpwardThrust`] — `accel_z > THRUST_THRESHOLD`
/// 3. [`led::LedAnimation::DownwardSlash`] — `accel_z < SLASH_THRESHOLD` with pitch/roll rotation
pub fn detect_sword_gesture(data: &SensorData) -> Option<led::LedAnimation> {
    detect_sword_gesture_with_thresholds(data, THRUST_THRESHOLD, IMPACT_THRESHOLD)
}

/// Detect a sword combat gesture using configurable raw-count thresholds.
///
/// The impact comparison is inclusive and precedes thrust/slash checks.
pub fn detect_sword_gesture_with_thresholds(
    data: &SensorData,
    thrust_threshold: i16,
    impact_threshold: i16,
) -> Option<led::LedAnimation> {
    let impact_limit = impact_threshold.saturating_abs().max(1);
    if data.accel_x.saturating_abs() >= impact_limit
        || data.accel_y.saturating_abs() >= impact_limit
        || data.accel_z.saturating_abs() >= impact_limit
    {
        return Some(led::LedAnimation::ImpactHit);
    }

    if data.accel_z > thrust_threshold {
        return Some(led::LedAnimation::UpwardThrust);
    }

    let slash_limit = -(thrust_threshold.saturating_abs().max(1));
    let gyro_mag = (data.gyro_x as i32).abs() + (data.gyro_y as i32).abs();
    if data.accel_z < slash_limit && (gyro_mag >= 40 || data.accel_y < slash_limit) {
        return Some(led::LedAnimation::DownwardSlash);
    }

    None
}
