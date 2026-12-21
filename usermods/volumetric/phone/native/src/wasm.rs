//! The scan engine for the phone page (feature `wasm`, wasm32-unknown-unknown). See WASM.md.
//!
//! One scan per instance (one Web Worker). The page writes each frame's green channel into
//! memory from `vs_alloc` and calls `vs_frame`, or, with several workers, finds the blobs in
//! helper instances (`vs_blobs`, result at `vs_out_ptr`/`vs_out_len`) and hands them to the
//! main instance (`vs_add_blobs`); `vs_up` adds the phone's gravity readings. `vs_process` then builds the map; its results are read
//! with `vs_out_ptr(k)`/`vs_out_len(k)`: 0 map JSON, 1 summary JSON, 2 VMAP bytes, 3 the
//! error message. Progress during `vs_process` goes to the one import, `env.vs_progress`.

use std::alloc::{alloc, dealloc, Layout};
use std::cell::RefCell;

use crate::engine::blobs::{detect_blobs, Scratch, NCOL};
use crate::engine::scan::Scan;

#[link(wasm_import_module = "env")]
extern "C" {
    /// (stage: 0 decode, 1 solve; fraction 0..1; UTF-8 detail)
    fn vs_progress(stage: i32, frac: f64, ptr: *const u8, len: usize);
}

struct State {
    scan: Option<Scan>,
    live: Option<crate::engine::live::Live>,
    scratch: Scratch,
    out: [Vec<u8>; 4],
}

thread_local! {
    static ST: RefCell<State> = RefCell::new(State { scan: None, live: None, scratch: Scratch::default(), out: Default::default() });
}

fn set_err(st: &mut State, e: &str) {
    st.out[3] = e.as_bytes().to_vec();
}

/// Allocate `size` bytes (8-byte aligned); free with `vs_free(ptr, size)`.
#[no_mangle]
pub extern "C" fn vs_alloc(size: usize) -> *mut u8 {
    let Ok(layout) = Layout::from_size_align(size.max(1), 8) else {
        return std::ptr::null_mut();
    };
    unsafe { alloc(layout) }
}

/// # Safety
/// `ptr` must come from `vs_alloc(size)`.
#[no_mangle]
pub unsafe extern "C" fn vs_free(ptr: *mut u8, size: usize) {
    if !ptr.is_null() {
        dealloc(ptr, Layout::from_size_align_unchecked(size.max(1), 8));
    }
}

/// Start a scan of `n` LEDs (dropping any previous one). 0 ok, -1 error (message: out 3).
#[no_mangle]
pub extern "C" fn vs_start(n: u32) -> i32 {
    ST.with(|s| {
        let mut st = s.borrow_mut();
        st.out = Default::default();
        match Scan::new(n as usize) {
            Ok(sc) => {
                st.scan = Some(sc);
                0
            }
            Err(e) => {
                set_err(&mut st, &e);
                -1
            }
        }
    })
}

/// Blobs of a frame, kept in the scan: the blob count, or -1 (message: out 3).
///
/// # Safety
/// `ptr` must point to `w * h` readable bytes.
#[no_mangle]
pub unsafe extern "C" fn vs_frame(t: f64, ptr: *const u8, w: u32, h: u32) -> i32 {
    let g = std::slice::from_raw_parts(ptr, (w * h) as usize);
    ST.with(|s| {
        let mut st = s.borrow_mut();
        let r = match st.scan.as_mut() {
            Some(sc) => sc.add_frame(t, g, w as usize, h as usize),
            None => Err("no scan started".into()),
        };
        match r {
            Ok(k) => k as i32,
            Err(e) => {
                set_err(&mut st, &e);
                -1
            }
        }
    })
}

/// Blobs of a frame without keeping them: the count; the rows (count * 6 f32) at out 0.
///
/// # Safety
/// `ptr` must point to `w * h` readable bytes.
#[no_mangle]
pub unsafe extern "C" fn vs_blobs(ptr: *const u8, w: u32, h: u32) -> i32 {
    let g = std::slice::from_raw_parts(ptr, (w * h) as usize);
    ST.with(|s| {
        let mut st = s.borrow_mut();
        let st = &mut *st;
        let b = detect_blobs(g, w as usize, h as usize, &mut st.scratch);
        st.out[0] = b.iter().flat_map(|v| v.to_le_bytes()).collect();
        (b.len() / NCOL) as i32
    })
}

/// Keep blobs found by `vs_blobs` in another instance: k rows of 6 f32 at `ptr`.
///
/// # Safety
/// `ptr` must point to `k * 6` readable f32 values (4-byte aligned).
#[no_mangle]
pub unsafe extern "C" fn vs_add_blobs(t: f64, ptr: *const f32, k: u32, w: u32, h: u32) -> i32 {
    let b = if k == 0 {
        &[][..]
    } else {
        std::slice::from_raw_parts(ptr, k as usize * NCOL)
    };
    ST.with(|s| {
        let mut st = s.borrow_mut();
        let r = match st.scan.as_mut() {
            Some(sc) => sc.add_blobs(t, b, w as usize, h as usize),
            None => Err("no scan started".into()),
        };
        match r {
            Ok(k) => k as i32,
            Err(e) => {
                set_err(&mut st, &e);
                -1
            }
        }
    })
}

/// An orientation-sensor reading for the scan: world up in camera coordinates (x right,
/// y down, z forward) at time t on the frames' clock. 0 ok, -1 no scan started.
#[no_mangle]
pub extern "C" fn vs_up(t: f64, x: f64, y: f64, z: f64) -> i32 {
    ST.with(|s| match s.borrow_mut().scan.as_mut() {
        Some(sc) => {
            sc.add_up(t, [x, y, z]);
            0
        }
        None => -1,
    })
}

/// Build the map. `height_cm` <= 0: unknown. 0 ok (results at out 0..2), -1 error (out 3).
#[no_mangle]
pub extern "C" fn vs_process(height_cm: f64) -> i32 {
    ST.with(|s| {
        let mut st = s.borrow_mut();
        let st = &mut *st;
        st.scratch = Scratch::default();
        let Some(sc) = st.scan.as_mut() else {
            set_err(st, "no scan started");
            return -1;
        };
        let r = sc.process(Some(height_cm), |stage, f, d| unsafe {
            vs_progress(i32::from(stage != "decode"), f, d.as_ptr(), d.len());
        });
        match r {
            Ok(res) => {
                st.out = [
                    res.map_json.into_bytes(),
                    res.summary_json.into_bytes(),
                    res.vmap,
                    Vec::new(),
                ];
                0
            }
            Err(e) => {
                set_err(st, &e);
                -1
            }
        }
    })
}

/// Pointer to output `k` (0 map JSON / blob rows, 1 summary JSON, 2 VMAP, 3 error).
#[no_mangle]
pub extern "C" fn vs_out_ptr(k: u32) -> *const u8 {
    ST.with(|s| {
        s.borrow()
            .out
            .get(k as usize)
            .map_or(std::ptr::null(), |v| v.as_ptr())
    })
}

#[no_mangle]
pub extern "C" fn vs_out_len(k: u32) -> usize {
    ST.with(|s| s.borrow().out.get(k as usize).map_or(0, |v| v.len()))
}

/// Frames kept so far.
#[no_mangle]
pub extern "C" fn vs_frames() -> u32 {
    ST.with(|s| s.borrow().scan.as_ref().map_or(0, |sc| sc.frames() as u32))
}

/// Start the live feedback of a walk (n LEDs, live frames of w x h). 0 ok.
#[no_mangle]
pub extern "C" fn vs_live_start(n: u32, w: u32, h: u32) -> i32 {
    ST.with(|s| {
        s.borrow_mut().live = Some(crate::engine::live::Live::new(
            n as usize, w as usize, h as usize,
        ));
        0
    })
}

/// A live frame: k blob rows (from `vs_blobs`) at `ptr`, and the camera's heading in degrees
/// (NaN: unknown).
///
/// # Safety
/// `ptr` must point to `k * 6` readable f32 values (4-byte aligned).
#[no_mangle]
pub unsafe extern "C" fn vs_live_add(t: f64, ptr: *const f32, k: u32, heading: f64) -> i32 {
    let b = if k == 0 {
        &[][..]
    } else {
        std::slice::from_raw_parts(ptr, k as usize * NCOL)
    };
    ST.with(|s| match s.borrow_mut().live.as_mut() {
        Some(l) => {
            l.add(
                t,
                b,
                if heading.is_finite() {
                    Some(heading)
                } else {
                    None
                },
            );
            0
        }
        None => -1,
    })
}

/// The live status (JSON) at out 1. 0 ok.
#[no_mangle]
pub extern "C" fn vs_live_status(elapsed: f64) -> i32 {
    ST.with(|s| {
        let mut st = s.borrow_mut();
        let st = &mut *st;
        match st.live.as_mut() {
            Some(l) => {
                st.out[1] = l.status(elapsed).into_bytes();
                0
            }
            None => -1,
        }
    })
}

/// A live frame: find its blobs (green channel, `w*h` bytes at `ptr`) and add them to the live
/// feedback with the camera's heading (degrees; NaN: unknown). Returns the blob count, -1 if
/// the live feedback wasn't started.
///
/// # Safety
/// `ptr` must point to `w * h` readable bytes.
#[no_mangle]
pub unsafe extern "C" fn vs_live_frame(
    t: f64,
    ptr: *const u8,
    w: u32,
    h: u32,
    heading: f64,
) -> i32 {
    let g = std::slice::from_raw_parts(ptr, (w * h) as usize);
    ST.with(|s| {
        let mut st = s.borrow_mut();
        let st = &mut *st;
        let Some(live) = st.live.as_mut() else {
            return -1;
        };
        let b = detect_blobs(g, w as usize, h as usize, &mut st.scratch);
        live.add(
            t,
            &b,
            if heading.is_finite() {
                Some(heading)
            } else {
                None
            },
        );
        (b.len() / NCOL) as i32
    })
}
