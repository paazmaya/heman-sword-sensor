//! Versioned local companion profile independent of firmware storage.

#![cfg_attr(not(target_arch = "wasm32"), allow(dead_code))]

use serde::{Deserialize, Serialize};

const STORAGE_KEY: &str = "heman-sword-companion.profile.v2";
const SCHEMA_VERSION: u8 = 2;

/// Locally stored blade, gesture, and audio settings.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct LocalProfile {
    /// Explicit local schema version.
    pub version: u8,
    /// User-visible profile name.
    pub name: String,
    /// Global LED brightness (`0..=255`).
    pub brightness: u8,
    /// Manual RGB value.
    pub color: [u8; 3],
    /// Upward thrust threshold.
    pub thrust_threshold: i16,
    /// Impact threshold.
    pub impact_threshold: i16,
    /// Whether generated sound is enabled.
    pub sound_enabled: bool,
}

impl Default for LocalProfile {
    fn default() -> Self {
        Self {
            version: SCHEMA_VERSION,
            name: "My sword".into(),
            brightness: 255,
            color: [80, 180, 255],
            thrust_threshold: heman_sword_sensor::motion::LINEAR_THRUST_THRESHOLD,
            impact_threshold: heman_sword_sensor::motion::LINEAR_IMPACT_THRESHOLD,
            sound_enabled: true,
        }
    }
}

impl LocalProfile {
    /// Return whether all persistable fields are safe and internally ordered.
    pub const fn is_valid(&self) -> bool {
        self.version == SCHEMA_VERSION
            && self.thrust_threshold > 0
            && self.impact_threshold > self.thrust_threshold
    }
}

/// Encode a profile to stable JSON.
pub fn encode(profile: &LocalProfile) -> Result<String, serde_json::Error> {
    serde_json::to_string(profile)
}

/// Decode a profile, rejecting unknown schemas or unsafe threshold ordering.
pub fn decode(json: &str) -> Result<LocalProfile, ProfileDecodeError> {
    let profile: LocalProfile =
        serde_json::from_str(json).map_err(|_| ProfileDecodeError::InvalidJson)?;
    if !profile.is_valid() {
        return Err(ProfileDecodeError::InvalidProfile);
    }
    Ok(profile)
}

/// Browser-local profile persistence failure.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProfileDecodeError {
    /// The JSON is malformed or has incompatible field types.
    InvalidJson,
    /// The decoded schema/version/threshold ordering is invalid.
    InvalidProfile,
    /// Local storage could not be accessed or decoded.
    BrowserStorage,
}

/// Save a valid local profile using browser localStorage.
#[cfg(target_arch = "wasm32")]
pub fn save(profile: &LocalProfile) -> Result<(), ProfileDecodeError> {
    if !profile.is_valid() {
        return Err(ProfileDecodeError::InvalidProfile);
    }
    let serialized = encode(profile).map_err(|_| ProfileDecodeError::InvalidJson)?;
    leptos::prelude::window()
        .local_storage()
        .map_err(|_| ProfileDecodeError::BrowserStorage)?
        .ok_or(ProfileDecodeError::BrowserStorage)?
        .set_item(STORAGE_KEY, &serialized)
        .map_err(|_| ProfileDecodeError::BrowserStorage)
}

/// Load a local profile, returning defaults if no record exists.
#[cfg(target_arch = "wasm32")]
pub fn load() -> Result<Option<LocalProfile>, ProfileDecodeError> {
    let storage = leptos::prelude::window()
        .local_storage()
        .map_err(|_| ProfileDecodeError::BrowserStorage)?
        .ok_or(ProfileDecodeError::BrowserStorage)?;
    storage
        .get_item(STORAGE_KEY)
        .map_err(|_| ProfileDecodeError::BrowserStorage)?
        .map(|json| decode(&json))
        .transpose()
}

/// Report browser-storage unavailability on host targets.
#[cfg(not(target_arch = "wasm32"))]
pub fn save(profile: &LocalProfile) -> Result<(), ProfileDecodeError> {
    if !profile.is_valid() {
        Err(ProfileDecodeError::InvalidProfile)
    } else {
        Err(ProfileDecodeError::BrowserStorage)
    }
}

/// Report browser-storage unavailability on host targets.
#[cfg(not(target_arch = "wasm32"))]
pub fn load() -> Result<Option<LocalProfile>, ProfileDecodeError> {
    Err(ProfileDecodeError::BrowserStorage)
}

#[cfg(test)]
mod tests {
    use super::{LocalProfile, ProfileDecodeError, decode, encode, load, save};

    #[test]
    fn profile_json_round_trips_and_validates() {
        let profile = LocalProfile::default();
        assert_eq!(decode(&encode(&profile).unwrap()).unwrap(), profile);
        assert_eq!(
            decode(r#"{"version":2}"#),
            Err(ProfileDecodeError::InvalidJson)
        );

        let invalid = LocalProfile {
            thrust_threshold: 500,
            impact_threshold: 100,
            ..profile
        };
        assert!(!invalid.is_valid());
        assert_eq!(
            decode(&encode(&invalid).unwrap()),
            Err(ProfileDecodeError::InvalidProfile)
        );
        assert!(save(&invalid).is_err());
    }

    #[test]
    fn host_storage_boundary_is_explicit() {
        assert_eq!(load(), Err(ProfileDecodeError::BrowserStorage));
        assert_eq!(
            save(&LocalProfile::default()),
            Err(ProfileDecodeError::BrowserStorage)
        );
    }
}
