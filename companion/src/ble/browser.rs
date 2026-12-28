//! Browser Web Bluetooth adapter implemented with `wasm-bindgen`.

#![cfg_attr(not(target_arch = "wasm32"), allow(dead_code, unused_imports))]

use std::{
    cell::{Cell, RefCell},
    future::Future,
    rc::Rc,
};

use futures::channel::oneshot;
#[cfg(target_arch = "wasm32")]
use futures::future::{Either, select};
use js_sys::{Array, Function, Object, Promise, Reflect, Uint8Array};
use wasm_bindgen::{JsCast, JsValue, closure::Closure};
use wasm_bindgen_futures::JsFuture;
use web_sys::Event;

use super::protocol::{
    ApiCommand, ApiEvent, ApiStatus, COMMAND_UUID, DEVICE_INFO_UUID, DeviceInfo, ORIENTATION_UUID,
    PAIRING_UUID, SENSOR_UUID, SERVICE_UUID, SwordNotification, decode_orientation, decode_sensor,
};

thread_local! {
    static ACTIVE_CONNECTION: RefCell<Option<BrowserConnection>> = const { RefCell::new(None) };
    static NEXT_TRANSACTION_ID: Cell<u16> = const { Cell::new(1) };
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
    pending: PendingSlot,
}

type CommandReply = Result<Option<ApiEvent>, BrowserError>;
type PendingSlot = Rc<RefCell<Option<PendingAck>>>;

struct PendingAck {
    transaction_id: u16,
    opcode: u8,
    acknowledged: bool,
    snapshot: Option<ApiEvent>,
    response: Option<oneshot::Sender<CommandReply>>,
}

struct PendingGuard(PendingSlot);

impl Drop for PendingGuard {
    fn drop(&mut self) {
        self.0.borrow_mut().take();
    }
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
    /// Protocol and capabilities advertised by the firmware.
    pub info: DeviceInfo,
}

impl BrowserConnection {
    /// Ask the user to choose a sword, connect, discover the service, and subscribe.
    #[cfg(target_arch = "wasm32")]
    pub async fn connect(
        on_notification: impl Fn(SwordNotification) + 'static,
    ) -> Result<ConnectedDevice, BrowserError> {
        if ACTIVE_CONNECTION.with(|active| active.borrow().is_some()) {
            return Err(BrowserError("Disconnect the current sword first".into()));
        }
        let navigator = leptos::prelude::window().navigator();
        let bluetooth = get_property(&navigator, "bluetooth")
            .ok_or_else(|| BrowserError("Web Bluetooth is not available".into()))?;
        let options = request_options()?;
        let device = invoke_promise(&bluetooth, "requestDevice", &[options.into()]).await?;
        let name = get_string(&device, "name").unwrap_or_else(|| "He-Man Sword".into());
        let gatt = get_property(&device, "gatt")
            .ok_or_else(|| BrowserError("The selected device has no GATT server".into()))?;
        let server = match within(
            invoke_promise(&gatt, "connect", &[]),
            10_000,
            "GATT connection timed out",
        )
        .await
        {
            Ok(server) => server,
            Err(error) => {
                if let Err(cleanup) = disconnect_gatt(&gatt) {
                    return Err(BrowserError(format!("{error}; cleanup failed: {cleanup}")));
                }
                return Err(error);
            }
        };
        let pending = PendingSlot::default();
        let callback: Rc<dyn Fn(SwordNotification)> = Rc::new(on_notification);
        let setup = within(
            Self::discover(&server, &device, &pending, callback),
            10_000,
            "GATT discovery or subscription timed out",
        )
        .await;
        let (command, listeners, info) = match setup {
            Ok(setup) => setup,
            Err(error) => {
                if let Err(cleanup) = disconnect_gatt(&server) {
                    return Err(BrowserError(format!("{error}; cleanup failed: {cleanup}")));
                }
                return Err(error);
            }
        };
        ACTIVE_CONNECTION.with(|active| {
            *active.borrow_mut() = Some(Self {
                _device: device,
                _server: server,
                command,
                _listeners: listeners,
                pending,
            });
        });
        Ok(ConnectedDevice { name, info })
    }

    #[cfg(target_arch = "wasm32")]
    async fn discover(
        server: &JsValue,
        device: &JsValue,
        pending: &PendingSlot,
        callback: Rc<dyn Fn(SwordNotification)>,
    ) -> Result<(JsValue, Vec<ConnectionListener>, DeviceInfo), BrowserError> {
        let service = invoke_promise(server, "getPrimaryService", &[SERVICE_UUID.into()]).await?;
        let command = invoke_promise(&service, "getCharacteristic", &[COMMAND_UUID.into()]).await?;
        let sensor = invoke_promise(&service, "getCharacteristic", &[SENSOR_UUID.into()]).await?;
        let pairing = invoke_promise(&service, "getCharacteristic", &[PAIRING_UUID.into()]).await?;
        let orientation =
            invoke_promise(&service, "getCharacteristic", &[ORIENTATION_UUID.into()]).await?;

        let info_characteristic =
            invoke_promise(&service, "getCharacteristic", &[DEVICE_INFO_UUID.into()]).await?;
        let value = invoke_promise(&info_characteristic, "readValue", &[]).await?;
        let info = DeviceInfo::decode(&data_view_bytes(value)?)
            .ok_or_else(|| BrowserError("Firmware sent malformed device information".into()))?;
        let slot = pending.clone();
        let dispatch = Rc::new(move |notification| {
            if is_active(&slot) {
                if let SwordNotification::Event(event) = notification {
                    resolve_event(&slot, event);
                }
                callback(notification);
            }
        });
        let mut listeners = Vec::new();
        listeners.push(subscribe(&command, dispatch.clone(), NotificationKind::Event).await?);
        listeners.push(subscribe(&sensor, dispatch.clone(), NotificationKind::Sensor).await?);
        listeners.push(subscribe(&pairing, dispatch.clone(), NotificationKind::Pairing).await?);
        listeners.push(
            subscribe(
                &orientation,
                dispatch.clone(),
                NotificationKind::Orientation,
            )
            .await?,
        );
        listeners.push(disconnect_listener(device, pending.clone(), dispatch)?);
        if get_property(server, "connected").and_then(|value| value.as_bool()) != Some(true) {
            return Err(BrowserError("The sword disconnected during setup".into()));
        }
        Ok((command, listeners, info))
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

/// Write one command and await the firmware ACK and any requested status snapshot.
#[cfg(target_arch = "wasm32")]
pub async fn write_command(command: ApiCommand) -> CommandReply {
    let (characteristic, pending) = ACTIVE_CONNECTION
        .with(|active| {
            active
                .borrow()
                .as_ref()
                .map(|connection| (connection.command.clone(), connection.pending.clone()))
        })
        .ok_or_else(|| BrowserError("No sword is connected".into()))?;
    if pending.borrow().is_some() {
        return Err(BrowserError("Another BLE command is outstanding".into()));
    }
    let transaction_id = NEXT_TRANSACTION_ID.with(|next| {
        let id = next.get();
        next.set(id.wrapping_add(1));
        id
    });
    let opcode = command.opcode();
    let (response, reply) = oneshot::channel();
    *pending.borrow_mut() = Some(PendingAck {
        transaction_id,
        opcode,
        acknowledged: false,
        snapshot: None,
        response: Some(response),
    });
    let _guard = PendingGuard(pending);
    let bytes = Uint8Array::from(command.encode(transaction_id).as_slice());
    within(
        invoke_promise(&characteristic, "writeValueWithResponse", &[bytes.into()]),
        5_000,
        "BLE write timed out; command outcome is unknown",
    )
    .await?;
    within(
        async {
            reply.await.map_err(|_| {
                BrowserError("Disconnected before command completed; outcome is unknown".into())
            })?
        },
        5_000,
        "Firmware reply timed out; command outcome is unknown",
    )
    .await
}

/// Disconnect the active GATT server and release notification callbacks.
#[cfg(target_arch = "wasm32")]
pub fn disconnect() -> Result<(), BrowserError> {
    let server = ACTIVE_CONNECTION
        .with(|active| {
            active
                .borrow()
                .as_ref()
                .map(|connection| connection._server.clone())
        })
        .ok_or_else(|| BrowserError("No sword is connected".into()))?;
    disconnect_gatt(&server)?;
    if let Some(connection) = ACTIVE_CONNECTION.with(|active| active.borrow_mut().take()) {
        connection.pending.borrow_mut().take();
    }
    Ok(())
}

#[cfg(target_arch = "wasm32")]
fn disconnect_gatt(server: &JsValue) -> Result<(), BrowserError> {
    let function = get_property(server, "disconnect")
        .ok_or_else(|| BrowserError("GATT disconnect is unavailable".into()))?
        .dyn_into::<Function>()
        .map_err(|_| BrowserError("GATT disconnect is not callable".into()))?;
    function.apply(server, &Array::new()).map_err(js_error)?;
    Ok(())
}

/// Report transport unavailability on host test targets.
#[cfg(not(target_arch = "wasm32"))]
pub async fn write_command(_command: ApiCommand) -> CommandReply {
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
    pending: PendingSlot,
    callback: Rc<dyn Fn(SwordNotification)>,
) -> Result<ConnectionListener, BrowserError> {
    let listener = Closure::wrap(Box::new(move |_event: Event| {
        if !is_active(&pending) {
            return;
        }
        pending.borrow_mut().take();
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

fn is_active(pending: &PendingSlot) -> bool {
    ACTIVE_CONNECTION.with(|active| {
        active
            .borrow()
            .as_ref()
            .is_some_and(|connection| Rc::ptr_eq(&connection.pending, pending))
    })
}

fn resolve_event(pending: &PendingSlot, event: ApiEvent) {
    let mut pending = pending.borrow_mut();
    let Some(expected) = pending.as_mut() else {
        return;
    };
    let wants_snapshot = expected.opcode == ApiCommand::GetStatus.opcode();
    match event {
        ApiEvent::CommandAck {
            transaction_id,
            ref_opcode,
            status,
        } if transaction_id == expected.transaction_id && ref_opcode == expected.opcode => {
            if status != ApiStatus::Ok {
                if let Some(response) = expected.response.take() {
                    let _ = response.send(Err(BrowserError(format!(
                        "Firmware rejected command {ref_opcode:#04x}: {status:?}"
                    ))));
                }
                return;
            }
            expected.acknowledged = true;
        }
        ApiEvent::DeviceStatus { transaction_id, .. }
            if wants_snapshot && transaction_id == expected.transaction_id =>
        {
            expected.snapshot = Some(event);
        }
        _ => return,
    };
    if expected.acknowledged
        && (!wants_snapshot || expected.snapshot.is_some())
        && let Some(response) = expected.response.take()
    {
        let _ = response.send(Ok(expected.snapshot));
    }
}

#[cfg(target_arch = "wasm32")]
async fn within<T>(
    future: impl Future<Output = Result<T, BrowserError>>,
    milliseconds: i32,
    timeout: &str,
) -> Result<T, BrowserError> {
    let window = leptos::prelude::window();
    let (elapsed, timer) = oneshot::channel();
    let callback = Closure::once(move || {
        let _ = elapsed.send(());
    });
    let timeout_handle = window
        .set_timeout_with_callback_and_timeout_and_arguments(
            callback.as_ref().unchecked_ref(),
            milliseconds,
            &Array::new(),
        )
        .map_err(js_error)?;
    struct Timer(web_sys::Window, i32);
    impl Drop for Timer {
        fn drop(&mut self) {
            self.0.clear_timeout_with_handle(self.1);
        }
    }
    let _timer = Timer(window, timeout_handle);
    match select(Box::pin(future), timer).await {
        Either::Left((result, _)) => result,
        Either::Right(_) => Err(BrowserError(timeout.into())),
    }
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
    let message = get_string(&error, "message")
        .or_else(|| error.as_string())
        .unwrap_or_else(|| "Unknown browser error".into());
    BrowserError(message)
}

#[cfg(test)]
mod tests {
    use futures::channel::oneshot;

    use super::{
        ApiCommand, ApiEvent, ApiStatus, BrowserError, PendingAck, PendingSlot, resolve_event,
    };

    #[test]
    fn browser_error_exposes_message() {
        assert_eq!(BrowserError("example".into()).to_string(), "example");
    }

    #[test]
    #[cfg(not(target_arch = "wasm32"))]
    fn host_transport_rejects_non_browser_calls() {
        assert!(futures::executor::block_on(super::write_command(ApiCommand::GetStatus)).is_err());
    }

    fn pending(command: ApiCommand) -> (PendingSlot, oneshot::Receiver<super::CommandReply>) {
        let slot = PendingSlot::default();
        let (response, reply) = oneshot::channel();
        *slot.borrow_mut() = Some(PendingAck {
            transaction_id: 9,
            opcode: command.opcode(),
            acknowledged: false,
            snapshot: None,
            response: Some(response),
        });
        (slot, reply)
    }

    #[test]
    fn get_status_requires_both_matching_replies() {
        let (slot, mut reply) = pending(ApiCommand::GetStatus);
        resolve_event(
            &slot,
            ApiEvent::CommandAck {
                transaction_id: 9,
                ref_opcode: ApiCommand::GetStatus.opcode(),
                status: ApiStatus::Ok,
            },
        );
        assert_eq!(reply.try_recv(), Ok(None));
        let status = ApiEvent::DeviceStatus {
            transaction_id: 9,
            pairing_status: 0,
            led_mode: 0,
            active_animation: 1,
            brightness: 77,
            thrust_threshold: 3000,
            impact_threshold: 9000,
        };
        resolve_event(&slot, status);
        assert_eq!(reply.try_recv(), Ok(Some(Ok(Some(status)))));
    }

    #[test]
    fn stale_ack_is_ignored_and_rejection_is_surfaced() {
        let command = ApiCommand::SaveProfile;
        let (slot, mut reply) = pending(command);
        for (transaction_id, ref_opcode) in
            [(8, command.opcode()), (9, ApiCommand::GetStatus.opcode())]
        {
            resolve_event(
                &slot,
                ApiEvent::CommandAck {
                    transaction_id,
                    ref_opcode,
                    status: ApiStatus::Ok,
                },
            );
            assert_eq!(reply.try_recv(), Ok(None));
        }
        resolve_event(
            &slot,
            ApiEvent::CommandAck {
                transaction_id: 9,
                ref_opcode: command.opcode(),
                status: ApiStatus::QueueOrStorageError,
            },
        );
        let Some(Err(error)) = reply.try_recv().unwrap() else {
            panic!("expected rejected command")
        };
        assert!(error.0.contains("Firmware rejected"));
    }

    #[test]
    fn ordinary_ack_resolves_without_snapshot() {
        let command = ApiCommand::SaveProfile;
        let (slot, mut reply) = pending(command);
        resolve_event(
            &slot,
            ApiEvent::CommandAck {
                transaction_id: 9,
                ref_opcode: command.opcode(),
                status: ApiStatus::Ok,
            },
        );
        assert_eq!(reply.try_recv(), Ok(Some(Ok(None))));
    }
}
