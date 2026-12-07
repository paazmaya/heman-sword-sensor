//! Minimal Web Audio adapter for generated oscillator sounds.

#![cfg_attr(not(target_arch = "wasm32"), allow(dead_code))]

use std::cell::RefCell;

#[cfg(target_arch = "wasm32")]
use js_sys::{Array, Function, Reflect};
#[cfg(target_arch = "wasm32")]
use wasm_bindgen::{JsCast, JsValue};

use super::policy::SoundEffect;

#[cfg(target_arch = "wasm32")]
thread_local! {
    static AUDIO_CONTEXT: RefCell<Option<JsValue>> = const { RefCell::new(None) };
    static MUTED: RefCell<bool> = const { RefCell::new(false) };
}

#[cfg(not(target_arch = "wasm32"))]
thread_local! {
    static MUTED: RefCell<bool> = const { RefCell::new(false) };
}

/// Error from the browser's Web Audio boundary.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AudioError(pub String);

impl core::fmt::Display for AudioError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        formatter.write_str(&self.0)
    }
}

impl core::error::Error for AudioError {}

/// Create/resume the audio context after an explicit user action.
#[cfg(target_arch = "wasm32")]
pub fn unlock() -> Result<(), AudioError> {
    AUDIO_CONTEXT.with(|slot| -> Result<(), AudioError> {
        let window = leptos::prelude::window();
        let context = if let Some(context) = slot.borrow().clone() {
            context
        } else {
            let constructor = Reflect::get(&window, &JsValue::from_str("AudioContext"))
                .or_else(|_| Reflect::get(&window, &JsValue::from_str("webkitAudioContext")))
                .map_err(js_error)?;
            let constructor: Function = constructor
                .dyn_into()
                .map_err(|_| AudioError("Web Audio constructor is unavailable".into()))?;
            let context = Reflect::construct(&constructor, &Array::new()).map_err(js_error)?;
            *slot.borrow_mut() = Some(context.clone());
            context
        };
        if let Ok(resume) = Reflect::get(&context, &JsValue::from_str("resume")) {
            let resume: Function = resume
                .dyn_into()
                .map_err(|_| AudioError("Audio resume method is unavailable".into()))?;
            resume.call0(&context).map_err(js_error)?;
        }
        play_on_context(&context, SoundEffect::Preview)?;
        Ok(())
    })
}

/// Report that Web Audio cannot be unlocked outside a browser target.
#[cfg(not(target_arch = "wasm32"))]
pub fn unlock() -> Result<(), AudioError> {
    Err(AudioError(
        "Web Audio requires a WASM browser target".into(),
    ))
}

/// Set whether generated effects are suppressed.
pub fn set_muted(muted: bool) {
    MUTED.with(|value| *value.borrow_mut() = muted);
}

/// Play an original generated sound if the browser audio context is unlocked.
#[cfg(target_arch = "wasm32")]
pub fn play(effect: SoundEffect) {
    let muted = MUTED.with(|value| *value.borrow());
    if muted {
        return;
    }
    AUDIO_CONTEXT.with(|slot| {
        if let Some(context) = slot.borrow().as_ref() {
            let _ = play_on_context(context, effect);
        }
    });
}

/// No-op on host targets, where no audio graph exists.
#[cfg(not(target_arch = "wasm32"))]
pub fn play(_effect: SoundEffect) {}

#[cfg(target_arch = "wasm32")]
fn play_on_context(context: &JsValue, effect: SoundEffect) -> Result<(), AudioError> {
    let recipe = effect.recipe();
    let oscillator = call(context, "createOscillator", &[])?;
    let gain = call(context, "createGain", &[])?;
    set(&oscillator, "type", &JsValue::from_str(recipe.waveform))?;
    let destination = get(context, "destination")?;
    call(&gain, "connect", &[destination])?;
    call(&oscillator, "connect", std::slice::from_ref(&gain))?;

    let frequency = get(&oscillator, "frequency")?;
    let gain_param = get(&gain, "gain")?;
    let now = get(context, "currentTime")?.as_f64().unwrap_or(0.0);
    call(
        &frequency,
        "setValueAtTime",
        &[
            JsValue::from_f64(f64::from(recipe.start_hz)),
            JsValue::from_f64(now),
        ],
    )?;
    call(
        &frequency,
        "exponentialRampToValueAtTime",
        &[
            JsValue::from_f64(f64::from(recipe.end_hz)),
            JsValue::from_f64(now + f64::from(recipe.seconds)),
        ],
    )?;
    call(
        &gain_param,
        "setValueAtTime",
        &[JsValue::from_f64(0.0001), JsValue::from_f64(now)],
    )?;
    call(
        &gain_param,
        "exponentialRampToValueAtTime",
        &[
            JsValue::from_f64(f64::from(recipe.peak_gain)),
            JsValue::from_f64(now + 0.015),
        ],
    )?;
    call(
        &gain_param,
        "exponentialRampToValueAtTime",
        &[
            JsValue::from_f64(0.0001),
            JsValue::from_f64(now + f64::from(recipe.seconds)),
        ],
    )?;
    call(&oscillator, "start", &[JsValue::from_f64(now)])?;
    call(
        &oscillator,
        "stop",
        &[JsValue::from_f64(now + f64::from(recipe.seconds) + 0.02)],
    )?;
    Ok(())
}

#[cfg(target_arch = "wasm32")]
fn get(target: &JsValue, name: &str) -> Result<JsValue, AudioError> {
    Reflect::get(target, &JsValue::from_str(name)).map_err(js_error)
}

#[cfg(target_arch = "wasm32")]
fn set(target: &JsValue, name: &str, value: &JsValue) -> Result<(), AudioError> {
    Reflect::set(target, &JsValue::from_str(name), value)
        .map(|_| ())
        .map_err(js_error)
}

#[cfg(target_arch = "wasm32")]
fn call(target: &JsValue, name: &str, arguments: &[JsValue]) -> Result<JsValue, AudioError> {
    let function: Function = get(target, name)?
        .dyn_into()
        .map_err(|_| AudioError(format!("Audio method {name} is not callable")))?;
    let args = Array::new();
    for argument in arguments {
        args.push(argument);
    }
    function.apply(target, &args).map_err(js_error)
}

#[cfg(target_arch = "wasm32")]
fn js_error(value: JsValue) -> AudioError {
    AudioError(
        js_sys::JSON::stringify(&value)
            .ok()
            .and_then(|text| text.as_string())
            .unwrap_or_else(|| "Unknown Web Audio error".into()),
    )
}

#[cfg(test)]
mod tests {
    use super::{AudioError, set_muted, unlock};

    #[test]
    fn host_audio_reports_transport_limit_and_mute_is_safe() {
        assert_eq!(
            unlock(),
            Err(AudioError(
                "Web Audio requires a WASM browser target".into()
            ))
        );
        set_muted(true);
        set_muted(false);
    }
}
