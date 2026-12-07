//! WebAssembly entry point for the companion application.

#[cfg(target_arch = "wasm32")]
fn main() {
    heman_sword_companion::mount();
}

#[cfg(not(target_arch = "wasm32"))]
fn main() {
    eprintln!("The companion application is built for wasm32-unknown-unknown with Trunk.");
}
