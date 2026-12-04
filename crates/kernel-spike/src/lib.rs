//! M8 kernel spike. Placeholder lib; the real probes are in tests/.
//!
//! M9 LOAD-BEARING NOTE: tests/m9_occt.rs does `use kernel_spike as _;`.
//! Cargo passes build-script `-l` native-link directives to the package's
//! LIB target only; an integration test that never references the package
//! rlib has the unused `--extern` stripped, and with it the OCCT link
//! attributes (symptom: undefined `occt_*` at test-binary link). Keeping
//! one reference pins the rlib so its #[link] attrs propagate.

#[cfg(occt)]
/// True when the crate was built against the user-local OCCT sysroot.
pub fn occt_linked() -> bool {
    true
}
