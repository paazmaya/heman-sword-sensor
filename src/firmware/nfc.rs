//! Embedded nfc adapter. Hardware-independent contracts live in the library.

use defmt::info;
use embassy_nrf::nfct::NfcT;
use embassy_time::{Duration, Timer};
use xiao_nrf52840_sword::{
    nfc::{parse_nfct_uid, store_activated_uid},
    set_nfc_pairing_status, NfcPairingStatus,
};

use super::ble::PAIRING_REQUEST_SIGNAL;

/// Local tag identifier, shared with NFCT configuration; never a reader identity.
pub(crate) const LOCAL_NFC_ID: [u8; 4] = [0x04, 0x01, 0x02, 0x03];

/// Wait for an NFC field using the real embassy-nrf NFCT peripheral.
/// Returns `true` if a field was detected within `timeout_ms` milliseconds.
pub(crate) async fn detect_nfc_field(nfct: &mut NfcT<'static>, timeout_ms: u64) -> bool {
    info!("📡 NFC scan – timeout {} ms", timeout_ms);
    set_nfc_pairing_status(NfcPairingStatus::Scanning);
    let result =
        embassy_time::with_timeout(Duration::from_millis(timeout_ms), nfct.activate()).await;
    match result {
        Ok(_) => {
            info!("✅ NFC field detected");
            set_nfc_pairing_status(NfcPairingStatus::Authenticating);
            true
        }
        Err(_) => {
            info!("⏱️  NFC timeout");
            set_nfc_pairing_status(NfcPairingStatus::Timeout);
            false
        }
    }
}

/// Monitor NFC continuously without delaying BLE advertising or claiming reader identity.
#[embassy_executor::task]
pub(crate) async fn nfc_monitor_task(mut nfct: NfcT<'static>) {
    loop {
        if detect_nfc_field(&mut nfct, 2_000).await {
            if parse_nfct_uid(&LOCAL_NFC_ID).is_some() {
                store_activated_uid(&LOCAL_NFC_ID);
                set_nfc_pairing_status(NfcPairingStatus::Success);
                PAIRING_REQUEST_SIGNAL.signal(());
            } else {
                set_nfc_pairing_status(NfcPairingStatus::Failed);
            }
            Timer::after_millis(250).await;
        }
    }
}
