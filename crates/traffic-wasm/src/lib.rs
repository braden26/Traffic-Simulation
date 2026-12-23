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
//! A live run (no end, no recording): `tw_live_start(ptr, len)`, then
//! `tw_live_network()` once, and `tw_live_advance(seconds)` with
//! `tw_live_frame()` and `tw_live_stats()` as often as the page needs them.
//! `tw_live_demand(scale)` changes the traffic at any time. The page runs the
//! warm-up itself (`tw_live_warm_up()` seconds), so that it can show progress.
//!
//! Status codes: 0 = done, 1 = the scenario has errors (output = problems
//! JSON), 2 = no run is active.
//!
//! A panic in the core stops the module with a trap (wasm has no unwinding).
//! The panic message is kept: after a trap the page reads it with
//! `tw_panic_ptr()` / `tw_panic_len()` (empty if there was no panic), so that
//! the editor can show where the core failed. Make a new instance after a
//! trap.

use std::cell::RefCell;
use std::sync::Once;

use traffic_scenario::{load, parse, Live, Problem, Recorder, RunSummary, Severity};
use traffic_sim::view::ViewBridge;
use traffic_sim::Params;

#[derive(Default)]
struct State {
    out: Vec<u8>,
    run: Option<Recorder<Vec<u8>>>,
    summary: Option<RunSummary>,
    live: Option<Live>,
}

thread_local! {
    static STATE: RefCell<State> = RefCell::new(State::default());
    /// The message of the last panic (kept apart from STATE, which can be
    /// borrowed when the panic happens).
    static PANIC: RefCell<Vec<u8>> = const { RefCell::new(Vec::new()) };
}

/// Keep panic messages for `tw_panic_ptr` (once per instance).
fn keep_panics() {
    static HOOK: Once = Once::new();
    HOOK.call_once(|| {
        let default = std::panic::take_hook();
        std::panic::set_hook(Box::new(move |info| {
            let msg = info.to_string().into_bytes();
            let _ = PANIC.try_with(|p| {
                if let Ok(mut p) = p.try_borrow_mut() {
                    *p = msg;
                }
            });
            default(info);
        }));
    });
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
    let b = Box::from_raw(std::ptr::slice_from_raw_parts_mut(ptr, len));
    String::from_utf8_lossy(&b).into_owned()
}

/// Check scenario text; Ok has the loaded run and the warnings.
pub fn check_text(text: &str) -> Result<traffic_scenario::Loaded, Vec<Problem>> {
    let s = parse(text).map_err(|p| vec![p])?;
    load(&s, Params::default())
}

/// A buffer of `len` bytes for the input of the next call. (A boxed slice,
/// so that its allocation has exactly `len` bytes and `take_input` can free
/// it with the same layout.)
#[no_mangle]
pub extern "C" fn tw_alloc(len: usize) -> *mut u8 {
    keep_panics();
    Box::into_raw(vec![0u8; len].into_boxed_slice()) as *mut u8
}

/// Free a buffer from `tw_alloc` that was not passed to another call.
///
/// # Safety
/// `ptr` and `len` must come from one `tw_alloc(len)` call that was not freed.
#[no_mangle]
pub unsafe extern "C" fn tw_free(ptr: *mut u8, len: usize) {
    drop(Box::from_raw(std::ptr::slice_from_raw_parts_mut(ptr, len)));
}

/// The message of the last panic (UTF-8, `tw_panic_len()` bytes).
#[no_mangle]
pub extern "C" fn tw_panic_ptr() -> *const u8 {
    PANIC.with(|p| p.borrow().as_ptr())
}

#[no_mangle]
pub extern "C" fn tw_panic_len() -> usize {
    PANIC.with(|p| p.borrow().len())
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

/// Load a scenario for a live run at demand scale 1. Output: the problems
/// report (warnings on success).
///
/// # Safety
/// See [`take_input`].
#[no_mangle]
pub unsafe extern "C" fn tw_live_start(ptr: *mut u8, len: usize) -> u32 {
    let text = take_input(ptr, len);
    let live = parse(&text)
        .map_err(|p| vec![p])
        .and_then(|s| Live::new(&s, Params::default()));
    match live {
        Ok(l) => {
            report(true, &l.run.warnings);
            STATE.with(|s| s.borrow_mut().live = Some(l));
            0
        }
        Err(p) => {
            report(false, &p);
            1
        }
    }
}

/// Write the result of `f` on the live run as JSON; 2 when there is no run.
fn live_out<T: serde::Serialize>(f: impl FnOnce(&Live) -> T) -> u32 {
    let json = STATE.with(|s| {
        let s = s.borrow();
        s.live
            .as_ref()
            .map(|l| serde_json::to_vec(&f(l)).expect("plain data"))
    });
    match json {
        Some(b) => {
            set_out(b);
            0
        }
        None => 2,
    }
}

/// Output: the network of the live run (as `tw_network`).
#[no_mangle]
pub extern "C" fn tw_live_network() -> u32 {
    live_out(|l| l.network().clone())
}

/// The warm-up time of the live run (s), or -1.
#[no_mangle]
pub extern "C" fn tw_live_warm_up() -> f64 {
    STATE.with(|s| s.borrow().live.as_ref().map_or(-1.0, |l| l.warm_up()))
}

/// Factor on every flow, 0 to 10. Returns 1 for a bad value.
#[no_mangle]
pub extern "C" fn tw_live_demand(scale: f64) -> u32 {
    STATE.with(|s| match s.borrow_mut().live.as_mut() {
        Some(l) => !l.set_demand(scale) as u32,
        None => 2,
    })
}

/// Simulate `seconds` more. Returns the simulated time, or -1 when no live
/// run is active.
#[no_mangle]
pub extern "C" fn tw_live_advance(seconds: f64) -> f64 {
    STATE.with(|s| match s.borrow_mut().live.as_mut() {
        Some(l) => l.advance(seconds),
        None => -1.0,
    })
}

/// Output: the frame now (as a frame line of a recording).
#[no_mangle]
pub extern "C" fn tw_live_frame() -> u32 {
    live_out(|l| l.frame())
}

/// Output: the state of the traffic and the totals (`LiveStats`).
#[no_mangle]
pub extern "C" fn tw_live_stats() -> u32 {
    live_out(|l| l.stats())
}

/// Output: delay and queues at each junction (`JunctionTable`).
#[no_mangle]
pub extern "C" fn tw_live_junctions() -> u32 {
    live_out(|l| l.junctions())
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
    fn panic_message_is_kept() {
        unsafe { tw_free(tw_alloc(4), 4) };
        let r = std::panic::catch_unwind(|| panic!("test fault 42"));
        assert!(r.is_err());
        let (p, n) = (tw_panic_ptr(), tw_panic_len());
        let msg = String::from_utf8(unsafe { std::slice::from_raw_parts(p, n) }.to_vec()).unwrap();
        assert!(
            msg.contains("test fault 42") && msg.contains("lib.rs"),
            "{msg}"
        );
    }

    #[test]
    fn empty_input_is_an_error_not_a_fault() {
        let (code, o) = call(tw_check, "");
        assert_eq!(code, 0);
        assert!(o.contains("not a valid scenario file"), "{o}");
    }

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

    #[test]
    fn live_run_through_the_abi() {
        assert_eq!(tw_live_frame(), 2);
        assert_eq!(tw_live_advance(1.0), -1.0);
        let (code, _) = call(tw_live_start, "{");
        assert_eq!(code, 1);
        let (code, o) = call(tw_live_start, SAMPLE);
        assert_eq!(code, 0, "{o}");
        assert_eq!(tw_live_network(), 0);
        assert!(out().contains("\"lanes\""));
        // It goes on after the end of the recording time of the scenario.
        let end = traffic_scenario::parse(SAMPLE).unwrap();
        let end = end.warm_up + end.duration;
        tw_live_advance(end);
        let stats = || -> serde_json::Value {
            assert_eq!(tw_live_stats(), 0);
            serde_json::from_str(&out()).unwrap()
        };
        let a = stats();
        tw_live_advance(120.0);
        let b = stats();
        assert!(b["vehicles_spawned"].as_u64() > a["vehicles_spawned"].as_u64());
        assert_eq!(b["faults"], 0);
        // Without demand the streets get empty.
        assert_eq!(tw_live_demand(f64::NAN), 1);
        assert_eq!(tw_live_demand(0.0), 0);
        tw_live_advance(400.0);
        let c = stats();
        assert!(
            c["vehicles"].as_u64() < Some(10),
            "{c} (transit still runs)"
        );
        assert_eq!(tw_live_frame(), 0);
        assert!(out().contains("\"agents\""));
    }
}
