//! Display-friendly firmware diagnostic formatting.

use crate::ble::protocol::{DeviceInfo, SwordEvent};

/// Format a compact protocol version string.
pub fn protocol_version(info: DeviceInfo) -> String {
    format!("{}.{}", info.protocol_major, info.protocol_minor)
}

/// Format a compact firmware version string.
pub fn firmware_version(info: DeviceInfo) -> String {
    format!(
        "{}.{}.{}",
        info.firmware_major, info.firmware_minor, info.firmware_patch
    )
}

/// Format an event for the on-device diagnostics log.
pub fn event_label(event: SwordEvent) -> String {
    format!("{event:?}")
}

#[cfg(test)]
mod tests {
    use crate::ble::protocol::{ApiEvent, ApiStatus, Capabilities, DeviceInfo, SwordEvent};

    use super::{event_label, firmware_version, protocol_version};

    #[test]
    fn versions_are_human_readable() {
        let info = DeviceInfo {
            protocol_major: 1,
            protocol_minor: 2,
            firmware_major: 3,
            firmware_minor: 4,
            firmware_patch: 5,
            sample_rate_hz: 20,
            capabilities: Capabilities::new(0),
            status_flags: 0,
            reset_reason: 255,
        };
        assert_eq!(protocol_version(info), "1.2");
        assert_eq!(firmware_version(info), "3.4.5");
        let event = SwordEvent::Legacy(ApiEvent::CommandAck {
            ref_opcode: 1,
            status: ApiStatus::Ok,
        });
        assert!(event_label(event).contains("CommandAck"));
    }
}
