//! The clock behind `time.monotonic_ns()`, and the sleep between ticks.

use std::sync::{Condvar, Mutex, PoisonError};
use std::time::Duration;

use pyo3::prelude::*;

/// `time.monotonic_ns()`, or None where this build does not know Python's clock.
#[cfg(unix)]
pub fn monotonic_ns() -> Option<i64> {
    #[cfg(target_vendor = "apple")]
    const CLOCK: libc::clockid_t = libc::CLOCK_UPTIME_RAW;
    #[cfg(not(target_vendor = "apple"))]
    const CLOCK: libc::clockid_t = libc::CLOCK_MONOTONIC;
    let mut ts = libc::timespec { tv_sec: 0, tv_nsec: 0 };
    // SAFETY: `ts` is valid for writes, and both clocks exist on their platforms.
    let ok = unsafe { libc::clock_gettime(CLOCK, &mut ts) } == 0;
    #[allow(clippy::unnecessary_cast)] // the field widths differ on 32-bit boards
    ok.then_some(ts.tv_sec as i64 * 1_000_000_000 + ts.tv_nsec as i64)
}

#[cfg(not(unix))]
pub fn monotonic_ns() -> Option<i64> {
    None
}

fn python_monotonic_ns(py: Python<'_>) -> PyResult<i64> {
    match monotonic_ns() {
        Some(now) => Ok(now),
        None => py.import("time")?.call_method0("monotonic_ns")?.extract(),
    }
}

const MARGIN_NS: i64 = if cfg!(target_os = "linux") { 0 } else { 200_000 };
const MAX_LEAD_NS: i64 = 10_000_000;
const OUTLIER_NS: f64 = 50_000.0;

/// Replaces `threading.Event` as the thing that ends the executor's sleep early.
#[pyclass(frozen)]
pub struct Waker {
    set: Mutex<bool>,
    changed: Condvar,
    oversleep_ns: Mutex<f64>,
}

impl Waker {
    /// Wait without the GIL. True if the flag was set.
    fn wait_ns(&self, ns: i64) -> bool {
        let guard = self.set.lock().unwrap_or_else(PoisonError::into_inner);
        let timeout = Duration::from_nanos(ns.max(0) as u64);
        let (guard, _) = self
            .changed
            .wait_timeout_while(guard, timeout, |set| !*set)
            .unwrap_or_else(PoisonError::into_inner);
        *guard
    }

    fn flag(&self) -> bool {
        *self.set.lock().unwrap_or_else(PoisonError::into_inner)
    }
}

#[pymethods]
impl Waker {
    #[new]
    fn new() -> Self {
        Waker { set: Mutex::new(false), changed: Condvar::new(), oversleep_ns: Mutex::new(0.0) }
    }

    fn set(&self) {
        *self.set.lock().unwrap_or_else(PoisonError::into_inner) = true;
        self.changed.notify_all();
    }

    fn clear(&self) {
        *self.set.lock().unwrap_or_else(PoisonError::into_inner) = false;
    }

    fn is_set(&self) -> bool {
        self.flag()
    }

    fn wait(&self, py: Python<'_>, timeout_s: f64) -> bool {
        py.detach(|| self.wait_ns((timeout_s * 1e9) as i64))
    }

    /// `SystemClock.sleep_until_ns`: sleep short by the learned overshoot, then yield until
    /// the target. Returns early once set.
    fn sleep_until_ns(&self, py: Python<'_>, target_ns: i64) -> PyResult<()> {
        let now = python_monotonic_ns(py)?;
        let oversleep = *self.oversleep_ns.lock().unwrap_or_else(PoisonError::into_inner);
        let coarse = target_ns - now - (oversleep as i64 + MARGIN_NS).min(MAX_LEAD_NS);
        if coarse <= 0 {
            // No sleep to learn from. Without this decay a long lead would never shrink.
            *self.oversleep_ns.lock().unwrap_or_else(PoisonError::into_inner) = oversleep * 0.95;
        } else {
            if py.detach(|| self.wait_ns(coarse)) {
                return Ok(());
            }
            let sample = (python_monotonic_ns(py)? - (now + coarse)).max(0) as f64;
            let sample = sample.min(2.0 * oversleep + OUTLIER_NS);
            // Rise fast and decay slowly, to track the upper envelope of the overshoot.
            let alpha = if sample > oversleep { 0.5 } else { 0.05 };
            *self.oversleep_ns.lock().unwrap_or_else(PoisonError::into_inner) += alpha * (sample - oversleep);
        }
        if monotonic_ns().is_some() {
            py.detach(|| {
                while monotonic_ns().is_some_and(|now| now < target_ns) && !self.flag() {
                    std::thread::yield_now();
                }
            });
            return Ok(());
        }
        while python_monotonic_ns(py)? < target_ns && !self.flag() {
            py.detach(std::thread::yield_now);
        }
        Ok(())
    }
}
