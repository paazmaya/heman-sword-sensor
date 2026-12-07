//! Connection state machine values shown by the UI.

/// High-level state of the browser-to-sword connection workflow.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConnectionState {
    /// No sword is selected or connected.
    Disconnected,
    /// The browser device chooser is open or pending a choice.
    ChoosingDevice,
    /// The browser is opening a GATT connection.
    Connecting,
    /// Services and characteristics are being negotiated.
    Discovering,
    /// The required protocol is ready for application commands.
    Ready,
    /// A supported connection exists, but one or more optional features failed.
    Degraded,
}

impl ConnectionState {
    /// Return a concise user-facing description of the state.
    pub const fn description(self) -> &'static str {
        match self {
            Self::Disconnected => "No sword connected.",
            Self::ChoosingDevice => "Choose the sword in the browser device dialog.",
            Self::Connecting => "Opening the Bluetooth connection.",
            Self::Discovering => "Checking services and protocol capabilities.",
            Self::Ready => "Ready to control the sword.",
            Self::Degraded => "Connected with one or more unavailable features.",
        }
    }
}

#[cfg(test)]
mod tests {
    use super::ConnectionState;

    #[test]
    fn descriptions_cover_every_state() {
        let states = [
            ConnectionState::Disconnected,
            ConnectionState::ChoosingDevice,
            ConnectionState::Connecting,
            ConnectionState::Discovering,
            ConnectionState::Ready,
            ConnectionState::Degraded,
        ];

        for state in states {
            assert!(!state.description().is_empty());
        }
    }
}
