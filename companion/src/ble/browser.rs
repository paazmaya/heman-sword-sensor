//! Browser Web Bluetooth adapter implemented with `wasm-bindgen`.

#![cfg_attr(not(target_arch = "wasm32"), allow(dead_code, unused_imports))]

use std::{cell::RefCell, rc::Rc};

use js_sys::{Array, Function, Object, Promise, Reflect, Uint8Array};
use wasm_bindgen::{JsCast, JsValue, closure::Closure};
use wasm_bindgen_futures::JsFuture;
use web_sys::Event;

use super::protocol::{
    COMMAND_UUID, DEVICE_INFO_UUID, DeviceInfo, ORIENTATION_UUID, PAIRING_UUID, SENSOR_UUID,
    SERVICE_UUID, SwordEvent, SwordNotification, decode_orientation, decode_sensor,
};

thread_local! {
    static ACTIVE_CONNECTION: RefCell<Option<BrowserConnection>> = const { RefCell::new(None) };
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
    _listeners: Vec<Closure<dyn FnMut(Event)>>,
}

/// Snapshot returned after a successful capability-aware connection.
#[derive(Clone, Debug)]
pub struct ConnectedDevice {
    /// Browser-reported device name, or the stable fallback name.
    pub name: String,
    /// Protocol/capability value when v1.1 firmware is present.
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

        let callback = Rc::new(on_notification);
        let mut listeners = Vec::new();
        listeners.push(subscribe(&command, callback.clone(), NotificationKind::Event).await?);
        listeners.push(subscribe(&sensor, callback.clone(), NotificationKind::Sensor).await?);
        listeners.push(subscribe(&pairing, callback.clone(), NotificationKind::Pairing).await?);
        listeners.push(subscribe(&orientation, callback, NotificationKind::Orientation).await?);

        ACTIVE_CONNECTION.with(|active| {
            *active.borrow_mut() = Some(Self {
                _device: device,
                _server: server,
                command,
                _listeners: listeners,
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
pub async fn write_command(packet: &[u8]) -> Result<(), BrowserError> {
    if packet.len() != 16 {
        return Err(BrowserError(
            "BLE command packets must contain 16 bytes".into(),
        ));
    }
    let command = ACTIVE_CONNECTION.with(|active| {
        active
            .borrow()
            .as_ref()
            .map(|connection| connection.command.clone())
    });
    let command = command.ok_or_else(|| BrowserError("No sword is connected".into()))?;
    let bytes = Uint8Array::from(packet);
    invoke_promise(&command, "writeValueWithResponse", &[bytes.into()]).await?;
    Ok(())
}

/// Report transport unavailability on host test targets.
#[cfg(not(target_arch = "wasm32"))]
pub async fn write_command(packet: &[u8]) -> Result<(), BrowserError> {
    if packet.len() != 16 {
        Err(BrowserError(
            "BLE command packets must contain 16 bytes".into(),
        ))
    } else {
        Err(BrowserError("No browser transport is available".into()))
    }
}

#[derive(Clone, Copy)]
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
    callback: Rc<impl Fn(SwordNotification) + 'static>,
    kind: NotificationKind,
) -> Result<Closure<dyn FnMut(Event)>, BrowserError> {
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
            NotificationKind::Pairing => {
                bytes.first().copied().map(SwordNotification::PairingStatus)
            }
            NotificationKind::Orientation => {
                decode_orientation(&bytes).map(SwordNotification::Orientation)
            }
            NotificationKind::Event => SwordEvent::parse(&bytes).map(SwordNotification::Event),
        };
        if let Some(notification) = notification {
            callback(notification);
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
    Ok(listener)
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
    use super::{BrowserError, write_command};

    #[test]
    fn browser_error_exposes_message() {
        assert_eq!(BrowserError("example".into()).to_string(), "example");
    }

    #[test]
    fn host_transport_rejects_invalid_or_non_browser_calls() {
        assert!(futures::executor::block_on(write_command(&[0; 15])).is_err());
        assert!(futures::executor::block_on(write_command(&[0; 16])).is_err());
    }
}
