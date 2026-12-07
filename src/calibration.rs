//! Host-testable stationary IMU calibration.

/// Gyroscope offsets in raw sensor counts.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct GyroBias {
    /// X-axis offset in raw LSM6DS3TR counts.
    pub x: i16,
    /// Y-axis offset in raw LSM6DS3TR counts.
    pub y: i16,
    /// Z-axis offset in raw LSM6DS3TR counts.
    pub z: i16,
}

impl GyroBias {
    /// Construct a raw-count gyro bias.
    pub const fn new(x: i16, y: i16, z: i16) -> Self {
        Self { x, y, z }
    }

    /// Remove the calibrated offset from a raw gyro sample.
    pub fn correct(self, x: i16, y: i16, z: i16) -> [i16; 3] {
        [
            x.saturating_sub(self.x),
            y.saturating_sub(self.y),
            z.saturating_sub(self.z),
        ]
    }
}

/// Reason a stationary calibration capture cannot complete.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalibrationError {
    /// Too few samples were captured for a stable estimate.
    TooFewSamples,
    /// Motion exceeded the configured peak-to-peak limit.
    MotionDetected,
}

/// Incremental stationary gyro-bias capture.
#[derive(Clone, Copy, Debug)]
pub struct StationaryCalibration {
    samples: u16,
    required_samples: u16,
    maximum_spread: i16,
    sum_x: i64,
    sum_y: i64,
    sum_z: i64,
    min_x: i16,
    min_y: i16,
    min_z: i16,
    max_x: i16,
    max_y: i16,
    max_z: i16,
}

impl StationaryCalibration {
    /// Start a capture requiring `required_samples` and bounded peak-to-peak motion.
    pub fn new(required_samples: u16, maximum_spread: i16) -> Self {
        Self {
            samples: 0,
            required_samples,
            maximum_spread: maximum_spread.max(0),
            sum_x: 0,
            sum_y: 0,
            sum_z: 0,
            min_x: i16::MAX,
            min_y: i16::MAX,
            min_z: i16::MAX,
            max_x: i16::MIN,
            max_y: i16::MIN,
            max_z: i16::MIN,
        }
    }

    /// Add one raw gyro sample to the capture.
    pub fn push(&mut self, x: i16, y: i16, z: i16) {
        self.samples = self.samples.saturating_add(1);
        self.sum_x += i64::from(x);
        self.sum_y += i64::from(y);
        self.sum_z += i64::from(z);
        self.min_x = self.min_x.min(x);
        self.min_y = self.min_y.min(y);
        self.min_z = self.min_z.min(z);
        self.max_x = self.max_x.max(x);
        self.max_y = self.max_y.max(y);
        self.max_z = self.max_z.max(z);
    }

    /// Return the number of captured samples.
    pub const fn sample_count(&self) -> u16 {
        self.samples
    }

    /// Return the required number of samples.
    pub const fn required_samples(&self) -> u16 {
        self.required_samples
    }

    /// Finish a capture and calculate the rounded raw-count mean.
    pub fn finish(self) -> Result<GyroBias, CalibrationError> {
        if self.samples < self.required_samples {
            return Err(CalibrationError::TooFewSamples);
        }
        let spread = self
            .max_x
            .saturating_sub(self.min_x)
            .max(self.max_y.saturating_sub(self.min_y))
            .max(self.max_z.saturating_sub(self.min_z));
        if spread > self.maximum_spread {
            return Err(CalibrationError::MotionDetected);
        }
        let divisor = i64::from(self.samples);
        Ok(GyroBias::new(
            round_div(self.sum_x, divisor),
            round_div(self.sum_y, divisor),
            round_div(self.sum_z, divisor),
        ))
    }
}

fn round_div(value: i64, divisor: i64) -> i16 {
    let quotient = value / divisor;
    let rounded = if value >= 0 {
        quotient + ((value % divisor) * 2 >= divisor) as i64
    } else {
        quotient - ((-value % divisor) * 2 >= divisor) as i64
    };
    rounded.clamp(i16::MIN as i64, i16::MAX as i64) as i16
}

#[cfg(test)]
mod tests {
    use super::{CalibrationError, GyroBias, StationaryCalibration};

    #[test]
    fn bias_corrects_each_axis_without_wrapping() {
        let bias = GyroBias::new(2, -3, i16::MAX);
        assert_eq!(bias.correct(5, -5, i16::MAX), [3, -2, 0]);
        assert_eq!(
            bias.correct(i16::MIN, i16::MIN, i16::MIN),
            [i16::MIN, -32765, i16::MIN]
        );
    }

    #[test]
    fn capture_requires_samples_and_rejects_motion() {
        let mut short = StationaryCalibration::new(3, 2);
        short.push(1, 2, 3);
        assert_eq!(short.finish(), Err(CalibrationError::TooFewSamples));

        let mut moving = StationaryCalibration::new(2, 2);
        moving.push(0, 0, 0);
        moving.push(3, 0, 0);
        assert_eq!(moving.finish(), Err(CalibrationError::MotionDetected));
    }

    #[test]
    fn capture_rounds_positive_and_negative_means() {
        let mut capture = StationaryCalibration::new(2, 4);
        capture.push(1, -2, 4);
        capture.push(2, -3, 3);
        assert_eq!(capture.sample_count(), 2);
        assert_eq!(capture.required_samples(), 2);
        assert_eq!(capture.finish(), Ok(GyroBias::new(2, -3, 4)));
    }
}
