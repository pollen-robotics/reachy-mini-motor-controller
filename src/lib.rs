mod controller;
pub use controller::ReachyMiniMotorController;

// Both modules are coupled to pyo3 (pyclass structs), so they need the
// `python` feature. The serial controller above does not.
#[cfg(feature = "python")]
pub mod bindings;

#[cfg(feature = "python")]
pub mod control_loop;
