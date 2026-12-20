//! WebAssembly entry points for the scenario editor (`editor/`).
//!
//! The ABI is plain functions with integer and float arguments, so the page
//! needs no generated glue code:
//!
//! 1. `tw_alloc(len)` returns a buffer; the page copies UTF-8 scenario JSON into it.
//! 2. A call (`tw_check`, `tw_network`, `tw_start`) reads the buffer and frees it.
//! 3. The result text is at `tw_out_ptr()` / `tw_out_len()` until the next call.
//!
//! A run: `tw_start(ptr, len)`, then `tw_advance(seconds)` until it returns
//! the end time (`tw_end_time()`), then `tw_finish()` (output = recording,
//! JSON Lines) and `tw_summary()` (output = totals, JSON).
//!
//! Status codes: 0 = done, 1 = the scenario has errors (output = problems
//! JSON), 2 = no run is active.

use std::cell::RefCell;

use traffic_scenario::{load, parse, Problem, Recorder, RunSummary, Severity};
use traffic_sim::view::ViewBridge;
use traffic_sim::Params;

#[derive(Default)]
struct State {
    out: Vec<u8>,
    run: Option<Recorder<Vec<u8>>>,
    summary: Option<RunSummary>,
}

thread_local! {
    static STATE: RefCell<State> = RefCell::new(State::default());
}

#[derive(serde::Serialize)]
struct Report<'a> {
    ok: bool,
    problems: &'a [Problem],
}

fn set_out(bytes: Vec<u8>) {
    STATE.with(|s| s.borrow_mut().out = bytes);
}

fn report(ok: bool, problems: &[Problem]) {
    set_out(serde_json::to_vec(&Report { ok, problems }).unwrap());
}

/// Read and free a buffer from `tw_alloc`.
///
/// # Safety
/// `ptr` and `len` must come from one `tw_alloc(len)` call that was not freed.
unsafe fn take_input(ptr: *mut u8, len: usize) -> String {
    let v = Vec::from_raw_parts(ptr, len, len);
    String::from_utf8_lossy(&v).into_owned()
}

/// Check scenario text; Ok has the loaded run and the warnings.
pub fn check_text(text: &str) -> Result<traffic_scenario::Loaded, Vec<Problem>> {
    let s = parse(text).map_err(|p| vec![p])?;
    load(&s, Params::default())
}

#[no_mangle]
pub extern "C" fn tw_alloc(len: usize) -> *mut u8 {
    let mut v = vec![0u8; len];
    let p = v.as_mut_ptr();
    std::mem::forget(v);
    p
}

/// Free a buffer from `tw_alloc` that was not passed to another call.
///
/// # Safety
/// `ptr` and `len` must come from one `tw_alloc(len)` call that was not freed.
#[no_mangle]
pub unsafe extern "C" fn tw_free(ptr: *mut u8, len: usize) {
    drop(Vec::from_raw_parts(ptr, len, len));
}

#[no_mangle]
pub extern "C" fn tw_out_ptr() -> *const u8 {
    STATE.with(|s| s.borrow().out.as_ptr())
}

#[no_mangle]
pub extern "C" fn tw_out_len() -> usize {
    STATE.with(|s| s.borrow().out.len())
}

/// Check a scenario. Output: `{"ok": bool, "problems": [...]}`. `ok` is false
/// when there is at least one error.
///
/// # Safety
/// See [`take_input`].
#[no_mangle]
pub unsafe extern "C" fn tw_check(ptr: *mut u8, len: usize) -> u32 {
    let text = take_input(ptr, len);
    match check_text(&text) {
        Ok(l) => report(true, &l.warnings),
        Err(p) => report(false, &p),
    }
    0
}

/// Build the network of a scenario. Output: the view network (the first
/// line of a recording) as JSON, or the problems when it does not load.
///
/// # Safety
/// See [`take_input`].
#[no_mangle]
pub unsafe extern "C" fn tw_network(ptr: *mut u8, len: usize) -> u32 {
    let text = take_input(ptr, len);
    match check_text(&text) {
        Ok(l) => {
            let bridge = ViewBridge::new(&l.sim);
            set_out(serde_json::to_vec(bridge.network()).unwrap());
            0
        }
        Err(p) => {
            report(false, &p);
            1
        }
    }
}

/// Load a scenario and start a run. Output: the problems report (warnings
/// on success).
///
/// # Safety
/// See [`take_input`].
#[no_mangle]
pub unsafe extern "C" fn tw_start(ptr: *mut u8, len: usize) -> u32 {
    let text = take_input(ptr, len);
    match check_text(&text) {
        Ok(l) => {
            report(true, &l.warnings);
            STATE.with(|s| {
                let mut s = s.borrow_mut();
                s.run = Some(Recorder::new(l, Vec::new()));
                s.summary = None;
            });
            0
        }
        Err(p) => {
            report(false, &p);
            1
        }
    }
}

/// End time of the active run (s), or -1.
#[no_mangle]
pub extern "C" fn tw_end_time() -> f64 {
    STATE.with(|s| {
        s.borrow()
            .run
            .as_ref()
            .map(|r| r.run.end_time())
            .unwrap_or(-1.0)
    })
}

/// Simulate up to `seconds` more. Returns the simulated time, or -1 when no
/// run is active.
#[no_mangle]
pub extern "C" fn tw_advance(seconds: f64) -> f64 {
    STATE.with(|s| match s.borrow_mut().run.as_mut() {
        Some(r) => r.advance(seconds).unwrap_or(-1.0),
        None => -1.0,
    })
}

/// End the run. Output: the recording (JSON Lines).
#[no_mangle]
pub extern "C" fn tw_finish() -> u32 {
    let Some(run) = STATE.with(|s| s.borrow_mut().run.take()) else {
        return 2;
    };
    match run.finish() {
        Ok((bytes, summary)) => {
            STATE.with(|s| {
                let mut s = s.borrow_mut();
                s.out = bytes;
                s.summary = Some(summary);
            });
            0
        }
        Err(e) => {
            let p = Problem {
                severity: Severity::Error,
                path: String::new(),
                message: e.to_string(),
            };
            report(false, &[p]);
            1
        }
    }
}

/// Output: the totals of the last finished run (JSON).
#[no_mangle]
pub extern "C" fn tw_summary() -> u32 {
    let Some(sum) = STATE.with(|s| s.borrow().summary.clone()) else {
        return 2;
    };
    set_out(serde_json::to_vec(&sum).unwrap());
    0
}

#[cfg(test)]
mod tests {
    use super::*;

    fn call(f: unsafe extern "C" fn(*mut u8, usize) -> u32, text: &str) -> (u32, String) {
        let p = tw_alloc(text.len());
        unsafe { std::ptr::copy_nonoverlapping(text.as_ptr(), p, text.len()) };
        let code = unsafe { f(p, text.len()) };
        (code, out())
    }

    fn out() -> String {
        let (p, n) = (tw_out_ptr(), tw_out_len());
        String::from_utf8(unsafe { std::slice::from_raw_parts(p, n) }.to_vec()).unwrap()
    }

    const SAMPLE: &str = include_str!("../../../scenarios/crossroads.json");

    #[test]
    fn check_reports_errors_as_json() {
        let (code, o) = call(
            tw_check,
            r#"{"nodes":[{"id":"a","x":0,"y":0}],"roads":[{"id":"r","from":"a","to":"b","forward":[{}]}]}"#,
        );
        assert_eq!(code, 0);
        let v: serde_json::Value = serde_json::from_str(&o).unwrap();
        assert_eq!(v["ok"], false);
        assert_eq!(v["problems"][0]["path"], "roads[0].to");
        let (_, o) = call(tw_check, "not json");
        assert!(o.contains("not a valid scenario file"));
    }

    #[test]
    fn full_run_through_the_abi() {
        let (code, o) = call(tw_network, SAMPLE);
        assert_eq!(code, 0, "{o}");
        assert!(o.contains("\"lanes\""));
        let (code, o) = call(tw_start, SAMPLE);
        assert_eq!(code, 0, "{o}");
        let end = tw_end_time();
        assert!(end > 0.0);
        let mut t = 0.0;
        while t < end - 1e-9 {
            t = tw_advance(25.0);
            assert!(t >= 0.0);
        }
        assert_eq!(tw_finish(), 0);
        let rec = out();
        assert!(rec.starts_with("{\"type\":\"network\""));
        assert!(rec.lines().count() > 100);
        assert_eq!(tw_summary(), 0);
        let v: serde_json::Value = serde_json::from_str(&out()).unwrap();
        assert_eq!(v["overlap_faults"], 0);
        assert_eq!(tw_finish(), 2);
    }
}
