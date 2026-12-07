//! Browser capability detection for the static companion.

#[cfg(target_arch = "wasm32")]
use leptos::prelude::window;
#[cfg(target_arch = "wasm32")]
use wasm_bindgen::JsValue;

/// Relevant browser capabilities required by the PWA.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BrowserCapabilities {
    /// Whether the standard Web Bluetooth API is exposed by the browser.
    pub bluetooth: bool,
    /// Whether the application is running in a secure browser context.
    pub secure_origin: bool,
}

impl BrowserCapabilities {
    /// Detect browser capabilities without requesting Bluetooth permission.
    #[cfg(target_arch = "wasm32")]
    pub fn detect() -> Self {
        let window = window();
        let navigator = window.navigator();
        let bluetooth =
            js_sys::Reflect::has(&navigator, &JsValue::from_str("bluetooth")).unwrap_or(false);

        Self {
            bluetooth,
            secure_origin: window.is_secure_context(),
        }
    }

    /// Report unavailable browser APIs during host-side component tests.
    #[cfg(not(target_arch = "wasm32"))]
    pub fn detect() -> Self {
        Self {
            bluetooth: false,
            secure_origin: false,
        }
    }

    /// Return an actionable Web Bluetooth support message.
    pub const fn bluetooth_message(self) -> &'static str {
        if self.bluetooth {
            "Web Bluetooth is available."
        } else {
            "Web Bluetooth is unavailable. Use Android or desktop Chrome/Edge, or a browser with the standard API."
        }
    }

    /// Return an actionable secure-context message.
    pub const fn secure_origin_message(self) -> &'static str {
        if self.secure_origin {
            "The application is running in a secure context."
        } else {
            "Bluetooth requires HTTPS (localhost is allowed for development)."
        }
    }
}

#[cfg(test)]
mod tests {
    use super::BrowserCapabilities;

    #[test]
    fn support_messages_cover_both_capability_states() {
        let supported = BrowserCapabilities {
            bluetooth: true,
            secure_origin: true,
        };
        let unsupported = BrowserCapabilities {
            bluetooth: false,
            secure_origin: false,
        };

        assert_ne!(
            supported.bluetooth_message(),
            unsupported.bluetooth_message()
        );
        assert_ne!(
            supported.secure_origin_message(),
            unsupported.secure_origin_message()
        );
        assert_eq!(
            BrowserCapabilities::detect(),
            BrowserCapabilities {
                bluetooth: false,
                secure_origin: false,
            }
        );
    }
}
