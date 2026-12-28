//! Browser Web Bluetooth adapter implemented with `wasm-bindgen`.

#![cfg_attr(not(target_arch = "wasm32"), allow(dead_code, unused_imports))]

use std::{
    cell::{Cell, RefCell},
    rc::Rc,
};

use js_sys::{Array, Function, Object, Promise, Reflect, Uint8Array};
use wasm_bindgen::{JsCast, JsValue, closure::Closure};
use wasm_bindgen_futures::JsFuture;
use web_sys::Event;

use super::protocol::{
    ApiCommand, ApiEvent, COMMAND_UUID, DEVICE_INFO_UUID, DeviceInfo, ORIENTATION_UUID,
    PAIRING_UUID, SENSOR_UUID, SERVICE_UUID, SwordNotification, decode_orientation, decode_sensor,
};

thread_local! {
    static ACTIVE_CONNECTION: RefCell<Option<BrowserConnection>> = const { RefCell::new(None) };
    static NEXT_TRANSACTION_ID: Cell<u16> = const { Cell::new(1) };
    static PENDING_ACK: RefCell<Option<PendingAck>> = const { RefCell::new(None) };
}

/// Error returned at the untrusted browser API boundary.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BrowserError(pub String);

impl core::fmt::Display for BrowserError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        formatter.write_str(&self.0)
    }
}

impl core::error::Error for BrowserError {}

/// A live browser BLE connection and retained notification callbacks.
pub struct BrowserConnection {
    _device: JsValue,
    _server: JsValue,
    command: JsValue,
    _listeners: Vec<ConnectionListener>,
    callback: Rc<dyn Fn(SwordNotification)>,
}

struct PendingAck {
    transaction_id: u16,
    opcode: u8,
}

struct ConnectionListener {
    target: JsValue,
    event: &'static str,
    closure: Closure<dyn FnMut(Event)>,
}

impl Drop for ConnectionListener {
    fn drop(&mut self) {
        if let Some(target) = self.target.dyn_ref::<web_sys::EventTarget>() {
            let _ = target.remove_event_listener_with_callback(
                self.event,
                self.closure.as_ref().unchecked_ref(),
            );
        }
    }
}

/// Snapshot returned after a successful capability-aware connection.
#[derive(Clone, Debug)]
pub struct ConnectedDevice {
    /// Browser-reported device name, or the stable fallback name.
    pub name: String,
    /// Protocol/capability value advertised by v1.0 firmware.
    pub info: Option<DeviceInfo>,
}

impl BrowserConnection {
    /// Ask the user to choose a sword, connect, discover the service, and subscribe.
    #[cfg(target_arch = "wasm32")]
    pub async fn connect(
        on_notification: impl Fn(SwordNotification) + 'static,
    ) -> Result<ConnectedDevice, BrowserError> {
        let navigator = leptos::prelude::window().navigator();
        let bluetooth = get_property(&navigator, "bluetooth")
            .ok_or_else(|| BrowserError("Web Bluetooth is not available".into()))?;
        let options = request_options()?;
        let device = invoke_promise(&bluetooth, "requestDevice", &[options.into()]).await?;
        let name = get_string(&device, "name").unwrap_or_else(|| "He-Man Sword".into());
        let gatt = get_property(&device, "gatt")
            .ok_or_else(|| BrowserError("The selected device has no GATT server".into()))?;
        let server = invoke_promise(&gatt, "connect", &[]).await?;
        let service = invoke_promise(&server, "getPrimaryService", &[SERVICE_UUID.into()]).await?;
        let command = invoke_promise(&service, "getCharacteristic", &[COMMAND_UUID.into()]).await?;
        let sensor = invoke_promise(&service, "getCharacteristic", &[SENSOR_UUID.into()]).await?;
        let pairing = invoke_promise(&service, "getCharacteristic", &[PAIRING_UUID.into()]).await?;
        let orientation =
            invoke_promise(&service, "getCharacteristic", &[ORIENTATION_UUID.into()]).await?;

        let info_characteristic =
            invoke_promise(&service, "getCharacteristic", &[DEVICE_INFO_UUID.into()])
                .await
                .ok();
        let info = if let Some(characteristic) = info_characteristic.as_ref() {
            let value = invoke_promise(characteristic, "readValue", &[]).await?;
            DeviceInfo::decode(&data_view_bytes(value)?)
        } else {
            None
        };

        let callback: Rc<dyn Fn(SwordNotification)> = Rc::new(on_notification);
        let mut listeners = Vec::new();
        listeners.push(subscribe(&command, callback.clone(), NotificationKind::Event).await?);
        listeners.push(subscribe(&sensor, callback.clone(), NotificationKind::Sensor).await?);
        listeners.push(subscribe(&pairing, callback.clone(), NotificationKind::Pairing).await?);
        listeners.push(
            subscribe(
                &orientation,
                callback.clone(),
                NotificationKind::Orientation,
            )
            .await?,
        );
        listeners.push(disconnect_listener(&device, callback.clone())?);

        ACTIVE_CONNECTION.with(|active| {
            *active.borrow_mut() = Some(Self {
                _device: device,
                _server: server,
                command,
                _listeners: listeners,
                callback,
            });
        });
        Ok(ConnectedDevice { name, info })
    }

    /// Return an error on non-WASM host targets without touching browser globals.
    #[cfg(not(target_arch = "wasm32"))]
    pub async fn connect(
        _on_notification: impl Fn(SwordNotification) + 'static,
    ) -> Result<ConnectedDevice, BrowserError> {
        Err(BrowserError(
            "Web Bluetooth requires a WASM browser target".into(),
        ))
    }
}

/// Write one fixed command packet to the active characteristic.
#[cfg(target_arch = "wasm32")]
pub async fn write_command(command: ApiCommand) -> Result<(), BrowserError> {
    if PENDING_ACK.with(|pending| pending.borrow().is_some()) {
        return Err(BrowserError(
            "Another BLE command is still awaiting its acknowledgement".into(),
        ));
    }

    let (characteristic, callback) = ACTIVE_CONNECTION
        .with(|active| {
            active
                .borrow()
                .as_ref()
                .map(|connection| (connection.command.clone(), connection.callback.clone()))
        })
        .ok_or_else(|| BrowserError("No sword is connected".into()))?;
    let transaction_id = NEXT_TRANSACTION_ID.with(|next| {
        let id = next.get();
        next.set(id.wrapping_add(1));
        id
    });
    let opcode = command.opcode();
    PENDING_ACK.with(|pending| {
        *pending.borrow_mut() = Some(PendingAck {
            transaction_id,
            opcode,
        });
    });
    let bytes = Uint8Array::from(command.encode(transaction_id).as_slice());
    if let Err(error) =
        invoke_promise(&characteristic, "writeValueWithResponse", &[bytes.into()]).await
    {
        clear_pending(transaction_id);
        return Err(error);
    }
    leptos::task::spawn_local(async move {
        timeout_millis(5_000).await;
        if clear_pending(transaction_id) {
            callback(SwordNotification::Error(format!(
                "BLE command {opcode:#04x} timed out waiting for transaction {transaction_id}"
            )));
        }
    });
    Ok(())
}

/// Disconnect the active GATT server and release notification callbacks.
#[cfg(target_arch = "wasm32")]
pub fn disconnect() -> Result<(), BrowserError> {
    PENDING_ACK.with(|pending| *pending.borrow_mut() = None);
    let connection = ACTIVE_CONNECTION.with(|active| active.borrow_mut().take());
    let connection = connection.ok_or_else(|| BrowserError("No sword is connected".into()))?;
    let function = get_property(&connection._server, "disconnect")
        .ok_or_else(|| BrowserError("GATT disconnect is unavailable".into()))?
        .dyn_into::<Function>()
        .map_err(|_| BrowserError("GATT disconnect is not callable".into()))?;
    function
        .apply(&connection._server, &Array::new())
        .map_err(js_error)?;
    Ok(())
}

/// Report transport unavailability on host test targets.
#[cfg(not(target_arch = "wasm32"))]
pub async fn write_command(_command: ApiCommand) -> Result<(), BrowserError> {
    Err(BrowserError("No browser transport is available".into()))
}

/// Report transport unavailability on host targets.
#[cfg(not(target_arch = "wasm32"))]
pub fn disconnect() -> Result<(), BrowserError> {
    Err(BrowserError("No browser transport is available".into()))
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum NotificationKind {
    Sensor,
    Pairing,
    Orientation,
    Event,
}

fn request_options() -> Result<Object, BrowserError> {
    let options = Object::new();
    let filter = Object::new();
    let services = Array::new();
    services.push(&SERVICE_UUID.into());
    set_property(&filter, "services", &services.into())?;
    let filters = Array::new();
    filters.push(&filter);
    set_property(&options, "filters", &filters.into())?;
    let optional = Array::new();
    optional.push(&SERVICE_UUID.into());
    set_property(&options, "optionalServices", &optional.into())?;
    Ok(options)
}

async fn subscribe(
    characteristic: &JsValue,
    callback: Rc<dyn Fn(SwordNotification)>,
    kind: NotificationKind,
) -> Result<ConnectionListener, BrowserError> {
    let characteristic = invoke_promise(characteristic, "startNotifications", &[]).await?;
    let listener = Closure::wrap(Box::new(move |event: Event| {
        let Some(target) = event.target() else {
            return;
        };
        let Some(value) = get_property(&target.into(), "value") else {
            return;
        };
        let Ok(bytes) = data_view_bytes(value) else {
            return;
        };
        let notification = match kind {
            NotificationKind::Sensor => decode_sensor(&bytes).map(SwordNotification::Sensor),
            NotificationKind::Pairing => (bytes.len() == 1)
                .then(|| bytes[0])
                .map(SwordNotification::PairingStatus),
            NotificationKind::Orientation => {
                decode_orientation(&bytes).map(SwordNotification::Orientation)
            }
            NotificationKind::Event => {
                if let Some(event) = ApiEvent::parse(&bytes) {
                    validate_event_transaction(event, &callback);
                    Some(SwordNotification::Event(event))
                } else {
                    callback(SwordNotification::Error(
                        "Firmware sent a malformed command/event packet".into(),
                    ));
                    None
                }
            }
        };
        if let Some(notification) = notification {
            callback(notification);
        } else if kind != NotificationKind::Event {
            callback(SwordNotification::Error(
                "Firmware sent a malformed telemetry packet".into(),
            ));
        }
    }) as Box<dyn FnMut(Event)>);
    let target: &web_sys::EventTarget = characteristic
        .dyn_ref()
        .ok_or_else(|| BrowserError("GATT characteristic is not an EventTarget".into()))?;
    target
        .add_event_listener_with_callback(
            "characteristicvaluechanged",
            listener.as_ref().unchecked_ref(),
        )
        .map_err(js_error)?;
    Ok(ConnectionListener {
        target: characteristic.clone(),
        event: "characteristicvaluechanged",
        closure: listener,
    })
}

fn disconnect_listener(
    device: &JsValue,
    callback: Rc<dyn Fn(SwordNotification)>,
) -> Result<ConnectionListener, BrowserError> {
    let listener = Closure::wrap(Box::new(move |_event: Event| {
        PENDING_ACK.with(|pending| *pending.borrow_mut() = None);
        callback(SwordNotification::Disconnected);
        let connection = ACTIVE_CONNECTION.with(|active| active.borrow_mut().take());
        leptos::task::spawn_local(async move {
            drop(connection);
        });
    }) as Box<dyn FnMut(Event)>);
    let target: &web_sys::EventTarget = device
        .dyn_ref()
        .ok_or_else(|| BrowserError("BLE device is not an EventTarget".into()))?;
    target
        .add_event_listener_with_callback(
            "gattserverdisconnected",
            listener.as_ref().unchecked_ref(),
        )
        .map_err(js_error)?;
    Ok(ConnectionListener {
        target: device.clone(),
        event: "gattserverdisconnected",
        closure: listener,
    })
}

fn validate_event_transaction(event: ApiEvent, callback: &Rc<dyn Fn(SwordNotification)>) {
    if let ApiEvent::CommandAck {
        transaction_id,
        ref_opcode,
        ..
    } = event
    {
        let outcome = PENDING_ACK.with(|pending| {
            let mut pending = pending.borrow_mut();
            let Some(expected) = pending.as_ref() else {
                return Err(None);
            };
            if expected.transaction_id != transaction_id || expected.opcode != ref_opcode {
                return Err(Some((expected.transaction_id, expected.opcode)));
            }
            *pending = None;
            Ok(())
        });
        if let Err(None) = outcome {
            callback(SwordNotification::Error(format!(
                "Unexpected ACK for transaction {transaction_id}"
            )));
            return;
        }
        if let Err(Some((expected_id, expected_opcode))) = outcome {
            callback(SwordNotification::Error(format!(
                "ACK mismatch: expected {} for {:#04x}, received {} for {ref_opcode:#04x}",
                expected_id, expected_opcode, transaction_id
            )));
        }
    }
}

fn clear_pending(transaction_id: u16) -> bool {
    PENDING_ACK.with(|pending| {
        let mut pending = pending.borrow_mut();
        if pending
            .as_ref()
            .is_some_and(|value| value.transaction_id == transaction_id)
        {
            *pending = None;
            true
        } else {
            false
        }
    })
}

#[cfg(target_arch = "wasm32")]
async fn timeout_millis(milliseconds: i32) {
    let promise = Promise::new(&mut |resolve, _reject| {
        let callback = Closure::once_into_js(move || {
            let _ = resolve.call0(&JsValue::UNDEFINED);
        });
        let _ = leptos::prelude::window().set_timeout_with_callback_and_timeout_and_arguments(
            callback.unchecked_ref(),
            milliseconds,
            &Array::new(),
        );
    });
    let _ = JsFuture::from(promise).await;
}

fn get_property(value: &JsValue, name: &str) -> Option<JsValue> {
    Reflect::get(value, &JsValue::from_str(name))
        .ok()
        .filter(|value| !value.is_undefined() && !value.is_null())
}

fn set_property(target: &JsValue, name: &str, value: &JsValue) -> Result<(), BrowserError> {
    Reflect::set(target, &JsValue::from_str(name), value)
        .map(|_| ())
        .map_err(js_error)
}

fn get_string(value: &JsValue, name: &str) -> Option<String> {
    get_property(value, name)?.as_string()
}

async fn invoke_promise(
    target: &JsValue,
    method: &str,
    arguments: &[JsValue],
) -> Result<JsValue, BrowserError> {
    let function = get_property(target, method)
        .ok_or_else(|| BrowserError(format!("Browser API method {method} is unavailable")))?
        .dyn_into::<Function>()
        .map_err(|_| BrowserError(format!("Browser API member {method} is not callable")))?;
    let args = Array::new();
    for argument in arguments {
        args.push(argument);
    }
    let promise: Promise = function
        .apply(target, &args)
        .map_err(js_error)?
        .dyn_into()
        .map_err(|_| {
            BrowserError(format!(
                "Browser API method {method} did not return a promise"
            ))
        })?;
    JsFuture::from(promise).await.map_err(js_error)
}

fn data_view_bytes(value: JsValue) -> Result<Vec<u8>, BrowserError> {
    let buffer = get_property(&value, "buffer")
        .ok_or_else(|| BrowserError("BLE value is not a DataView/ArrayBuffer view".into()))?;
    let offset = get_property(&value, "byteOffset")
        .and_then(|value| value.as_f64())
        .unwrap_or(0.0) as u32;
    let length = get_property(&value, "byteLength")
        .and_then(|value| value.as_f64())
        .ok_or_else(|| BrowserError("BLE value has no byte length".into()))?
        as u32;
    let data = Uint8Array::new_with_byte_offset_and_length(&buffer, offset, length);
    let mut bytes = vec![0; length as usize];
    data.copy_to(&mut bytes);
    Ok(bytes)
}

fn js_error(error: JsValue) -> BrowserError {
    let message = js_sys::JSON::stringify(&error)
        .ok()
        .and_then(|value| value.as_string())
        .unwrap_or_else(|| "Unknown browser error".into());
    BrowserError(message)
}

#[cfg(test)]
mod tests {
    use std::{cell::Cell, rc::Rc};

    use super::{
        ApiCommand, BrowserError, PENDING_ACK, PendingAck, clear_pending,
        validate_event_transaction, write_command,
    };
    use crate::ble::protocol::{ApiEvent, ApiStatus, SwordNotification};

    #[test]
    fn browser_error_exposes_message() {
        assert_eq!(BrowserError("example".into()).to_string(), "example");
    }

    #[test]
    fn host_transport_rejects_non_browser_calls() {
        assert!(futures::executor::block_on(write_command(ApiCommand::GetStatus)).is_err());
    }

    #[test]
    fn ack_matching_clears_only_the_expected_transaction() {
        PENDING_ACK.with(|pending| {
            *pending.borrow_mut() = Some(PendingAck {
                transaction_id: 9,
                opcode: ApiCommand::GetStatus.opcode(),
            });
        });
        assert!(!clear_pending(8));
        let errors = Rc::new(Cell::new(0));
        let callback_errors = errors.clone();
        let callback: Rc<dyn Fn(SwordNotification)> = Rc::new(move |notification| {
            if matches!(notification, SwordNotification::Error(_)) {
                callback_errors.set(callback_errors.get() + 1);
            }
        });
        validate_event_transaction(
            ApiEvent::CommandAck {
                transaction_id: 9,
                ref_opcode: ApiCommand::GetStatus.opcode(),
                status: ApiStatus::Ok,
            },
            &callback,
        );
        assert_eq!(errors.get(), 0);
        assert!(PENDING_ACK.with(|pending| pending.borrow().is_none()));
    }

    #[test]
    fn mismatched_ack_is_reported() {
        PENDING_ACK.with(|pending| {
            *pending.borrow_mut() = Some(PendingAck {
                transaction_id: 3,
                opcode: 2,
            });
        });
        let errors = Rc::new(Cell::new(0));
        let callback_errors = errors.clone();
        let callback: Rc<dyn Fn(SwordNotification)> = Rc::new(move |notification| {
            if matches!(notification, SwordNotification::Error(_)) {
                callback_errors.set(callback_errors.get() + 1);
            }
        });
        validate_event_transaction(
            ApiEvent::CommandAck {
                transaction_id: 4,
                ref_opcode: 2,
                status: ApiStatus::Ok,
            },
            &callback,
        );
        assert_eq!(errors.get(), 1);
        assert_eq!(
            PENDING_ACK.with(|pending| pending.borrow().as_ref().map(|v| v.transaction_id)),
            Some(3)
        );
    }
}
