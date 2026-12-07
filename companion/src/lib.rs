//! Static Leptos companion application for the He-Man sword firmware.
//!
//! The application is compiled to WebAssembly and deployed as static HTTPS
//! assets. Browser-specific APIs live behind small adapter modules; protocol,
//! state, and policy logic remains ordinary Rust that can be tested on the host.

#![warn(missing_docs, rustdoc::broken_intra_doc_links)]

pub mod app;
pub mod audio;
pub mod ble;
pub mod features;
pub mod state;
pub mod storage;

/// Mount the Leptos application into the document body.
///
/// This function is intended to be called once by the WebAssembly entry point.
#[cfg(target_arch = "wasm32")]
pub fn mount() {
    use leptos::prelude::mount_to_body;

    mount_to_body(app::App);
}
