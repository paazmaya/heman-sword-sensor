//! Pure Rust sound selection and gesture deduplication policy.

/// Original synthesized sound requested by a firmware/UI event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SoundEffect {
    /// Continuous low-energy idle hum.
    Hum,
    /// Upward thrust energy sweep.
    Thrust,
    /// Downward slash pass.
    Slash,
    /// Short metal/energy impact.
    Impact,
    /// Friendly connection power-up.
    Connect,
    /// Soft disconnection power-down.
    Disconnect,
    /// Neutral calibration success.
    CalibrationSuccess,
    /// Neutral hold-still/retry cue.
    CalibrationFailure,
    /// Short manual UI preview tick.
    Preview,
}

/// Browser synthesis parameters for a compact original sound.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SoundRecipe {
    /// Starting oscillator frequency in hertz.
    pub start_hz: f32,
    /// Ending oscillator frequency in hertz.
    pub end_hz: f32,
    /// Duration in seconds.
    pub seconds: f32,
    /// Peak output before master volume.
    pub peak_gain: f32,
    /// Oscillator shape accepted by Web Audio.
    pub waveform: &'static str,
}

impl SoundEffect {
    /// Return the deterministic generated-audio recipe.
    pub const fn recipe(self) -> SoundRecipe {
        match self {
            Self::Hum => SoundRecipe {
                start_hz: 70.0,
                end_hz: 76.0,
                seconds: 1.5,
                peak_gain: 0.035,
                waveform: "sine",
            },
            Self::Thrust => SoundRecipe {
                start_hz: 120.0,
                end_hz: 900.0,
                seconds: 0.75,
                peak_gain: 0.18,
                waveform: "triangle",
            },
            Self::Slash => SoundRecipe {
                start_hz: 700.0,
                end_hz: 180.0,
                seconds: 0.38,
                peak_gain: 0.14,
                waveform: "sawtooth",
            },
            Self::Impact => SoundRecipe {
                start_hz: 160.0,
                end_hz: 55.0,
                seconds: 0.45,
                peak_gain: 0.22,
                waveform: "square",
            },
            Self::Connect => SoundRecipe {
                start_hz: 180.0,
                end_hz: 720.0,
                seconds: 0.9,
                peak_gain: 0.1,
                waveform: "sine",
            },
            Self::Disconnect => SoundRecipe {
                start_hz: 420.0,
                end_hz: 90.0,
                seconds: 0.7,
                peak_gain: 0.08,
                waveform: "sine",
            },
            Self::CalibrationSuccess => SoundRecipe {
                start_hz: 440.0,
                end_hz: 660.0,
                seconds: 0.3,
                peak_gain: 0.09,
                waveform: "sine",
            },
            Self::CalibrationFailure => SoundRecipe {
                start_hz: 260.0,
                end_hz: 150.0,
                seconds: 0.4,
                peak_gain: 0.07,
                waveform: "triangle",
            },
            Self::Preview => SoundRecipe {
                start_hz: 500.0,
                end_hz: 320.0,
                seconds: 0.1,
                peak_gain: 0.05,
                waveform: "sine",
            },
        }
    }
}

/// Map a stable firmware animation identifier to one-shot generated audio.
pub const fn effect_for_animation(animation_id: u8) -> Option<SoundEffect> {
    match animation_id {
        2 => Some(SoundEffect::Thrust),
        3 => Some(SoundEffect::Slash),
        4 => Some(SoundEffect::Impact),
        _ => None,
    }
}

/// Stateful deduplication for wrapped gesture sequence numbers.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SequenceDeduper {
    last: Option<u16>,
}

impl SequenceDeduper {
    /// Return true for the first occurrence of a sequence.
    pub fn accept(&mut self, sequence: u16) -> bool {
        if self.last == Some(sequence) {
            false
        } else {
            self.last = Some(sequence);
            true
        }
    }

    /// Clear connection-local sequence state.
    pub fn reset(&mut self) {
        self.last = None;
    }
}

#[cfg(test)]
mod tests {
    use super::{SequenceDeduper, SoundEffect, effect_for_animation};

    #[test]
    fn animation_mapping_and_recipes_are_valid() {
        assert_eq!(effect_for_animation(2), Some(SoundEffect::Thrust));
        assert_eq!(effect_for_animation(3), Some(SoundEffect::Slash));
        assert_eq!(effect_for_animation(4), Some(SoundEffect::Impact));
        assert_eq!(effect_for_animation(1), None);
        for effect in [
            SoundEffect::Hum,
            SoundEffect::Thrust,
            SoundEffect::Slash,
            SoundEffect::Impact,
            SoundEffect::Connect,
            SoundEffect::Disconnect,
            SoundEffect::CalibrationSuccess,
            SoundEffect::CalibrationFailure,
            SoundEffect::Preview,
        ] {
            let recipe = effect.recipe();
            assert!(recipe.start_hz > 0.0 && recipe.end_hz > 0.0);
            assert!(recipe.seconds > 0.0 && recipe.peak_gain > 0.0);
            assert!(!recipe.waveform.is_empty());
        }
    }

    #[test]
    fn sequence_deduper_rejects_only_consecutive_duplicates() {
        let mut deduper = SequenceDeduper::default();
        assert!(deduper.accept(1));
        assert!(!deduper.accept(1));
        assert!(deduper.accept(2));
        deduper.reset();
        assert!(deduper.accept(2));
    }
}
