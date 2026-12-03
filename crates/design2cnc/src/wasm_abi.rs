//! Zero-dependency WebAssembly C-ABI (`wasm32-unknown-unknown`, `--features wasm`).
//!
//! Exports:
//! - `alloc(len: usize) -> *mut u8`
//! - `free(ptr: *mut u8, len: usize)`
//! - `result_ptr() -> *const u8`
//! - `result_len() -> usize`
//! - `step_to_nc_eval(step_ptr: *const u8, step_len: usize, req_ptr: *const u8, req_len: usize) -> i32`
//!
//! Returns `0` on success (`result_ptr`/`result_len` holds UTF-8 JSON `StepToNcResult`)
//! or `1` on error (`result_ptr`/`result_len` holds UTF-8 JSON `{"ok":false,"error":"..."}`).

#[cfg(all(target_arch = "wasm32", feature = "wasm"))]
mod abi {
    use std::alloc::{alloc as std_alloc, dealloc as std_dealloc, Layout};
    use std::cell::RefCell;

    use crate::oneshot::{error_envelope_json, eval_step_to_nc_bytes};

    thread_local! {
        static RESULT_BUF: RefCell<Vec<u8>> = const { RefCell::new(Vec::new()) };
    }

    fn set_result(bytes: Vec<u8>) {
        RESULT_BUF.with(|cell| {
            *cell.borrow_mut() = bytes;
        });
    }

    #[no_mangle]
    pub extern "C" fn alloc(len: usize) -> *mut u8 {
        let size = len.max(1);
        let Ok(layout) = Layout::from_size_align(size, 1) else {
            return std::ptr::null_mut();
        };
        unsafe { std_alloc(layout) }
    }

    #[no_mangle]
    pub extern "C" fn free(ptr: *mut u8, len: usize) {
        if ptr.is_null() {
            return;
        }
        let size = len.max(1);
        if let Ok(layout) = Layout::from_size_align(size, 1) {
            unsafe { std_dealloc(ptr, layout) };
        }
    }

    #[no_mangle]
    pub extern "C" fn result_ptr() -> *const u8 {
        RESULT_BUF.with(|cell| cell.borrow().as_ptr())
    }

    #[no_mangle]
    pub extern "C" fn result_len() -> usize {
        RESULT_BUF.with(|cell| cell.borrow().len())
    }

    #[no_mangle]
    pub extern "C" fn step_to_nc_eval(
        step_ptr: *const u8,
        step_len: usize,
        req_ptr: *const u8,
        req_len: usize,
    ) -> i32 {
        let step_slice = if step_ptr.is_null() || step_len == 0 {
            &[]
        } else {
            unsafe { std::slice::from_raw_parts(step_ptr, step_len) }
        };
        let req_slice = if req_ptr.is_null() || req_len == 0 {
            &[]
        } else {
            unsafe { std::slice::from_raw_parts(req_ptr, req_len) }
        };

        match eval_step_to_nc_bytes(step_slice, req_slice) {
            Ok(bytes) => {
                set_result(bytes);
                0
            }
            Err(msg) => {
                set_result(error_envelope_json(&msg));
                1
            }
        }
    }
}
