//! Counter, Gauge, and Histogram, as in `robot_core/_core_py.py`.

use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
use std::sync::{Mutex, MutexGuard, PoisonError};

use pyo3::prelude::*;
use pyo3::types::PyDict;

/// An f64 updated only while its writer holds the GIL, so plain loads and stores suffice.
struct Cell64(AtomicU64);

impl Cell64 {
    fn new() -> Self {
        Cell64(AtomicU64::new(0f64.to_bits()))
    }
    fn get(&self) -> f64 {
        f64::from_bits(self.0.load(Relaxed))
    }
    fn set(&self, value: f64) {
        self.0.store(value.to_bits(), Relaxed);
    }
}

#[pyclass(frozen)]
pub struct Counter(Cell64);

impl Counter {
    pub fn add(&self, _py: Python<'_>, amount: f64) {
        self.0.set(self.0.get() + amount);
    }
}

#[pymethods]
impl Counter {
    #[new]
    fn new() -> Self {
        Counter(Cell64::new())
    }

    #[pyo3(signature = (amount = 1.0))]
    fn inc(&self, py: Python<'_>, amount: f64) {
        self.add(py, amount);
    }

    #[getter]
    fn value(&self) -> f64 {
        self.0.get()
    }

    #[setter]
    fn set_value(&self, value: f64) {
        self.0.set(value);
    }
}

#[pyclass(frozen)]
pub struct Gauge(Cell64);

#[pymethods]
impl Gauge {
    #[new]
    fn new() -> Self {
        Gauge(Cell64::new())
    }

    fn set(&self, value: f64) {
        self.0.set(value);
    }

    #[getter]
    fn value(&self) -> f64 {
        self.0.get()
    }

    #[setter]
    fn set_value(&self, value: f64) {
        self.0.set(value);
    }
}

struct Samples {
    bucket_counts: Vec<u64>,
    reservoir: Vec<f64>,
    recent: Vec<f64>,
    recent_at: usize,
    rng: u64,
    count: u64,
    sum: f64,
    min: f64,
    max: f64,
}

/// Prometheus-style buckets plus sample windows for quantiles.
#[pyclass(frozen)]
pub struct Histogram {
    bounds: Vec<f64>,
    reservoir_size: usize,
    recent_window: usize,
    samples: Mutex<Samples>,
}

impl Histogram {
    fn lock(&self) -> MutexGuard<'_, Samples> {
        self.samples.lock().unwrap_or_else(PoisonError::into_inner)
    }

    pub fn record(&self, value: f64) {
        let bucket = self.bounds.partition_point(|b| *b < value);
        let mut guard = self.lock();
        let s = &mut *guard;
        s.bucket_counts[bucket] += 1;
        s.count += 1;
        s.sum += value;
        if value < s.min {
            s.min = value;
        }
        if value > s.max {
            s.max = value;
        }
        if s.recent.len() < self.recent_window {
            s.recent.push(value);
        } else if self.recent_window > 0 {
            s.recent[s.recent_at] = value;
            s.recent_at = (s.recent_at + 1) % self.recent_window;
        }
        if s.reservoir.len() < self.reservoir_size {
            s.reservoir.push(value);
        } else {
            // splitmix64, then a multiply-shift onto 0..count.
            s.rng = s.rng.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let mut z = s.rng;
            z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            z ^= z >> 31;
            let slot = ((z as u128 * s.count as u128) >> 64) as usize;
            if let Some(kept) = s.reservoir.get_mut(slot) {
                *kept = value;
            }
        }
    }
}

fn quantile(sorted: &[f64], q: f64) -> Option<f64> {
    let last = sorted.len().checked_sub(1)?;
    let rank = (q * sorted.len() as f64).ceil() as usize;
    Some(sorted[rank.saturating_sub(1).min(last)])
}

#[pymethods]
impl Histogram {
    #[new]
    #[pyo3(signature = (buckets = None, *, reservoir_size = 4096, recent_window = 256))]
    fn new(py: Python<'_>, buckets: Option<Bound<'_, PyAny>>, reservoir_size: usize, recent_window: usize) -> PyResult<Self> {
        let buckets = match buckets {
            Some(b) => b,
            None => py.import("robot_core.core")?.getattr("LATENCY_BUCKETS_S")?,
        };
        let mut bounds = buckets.try_iter()?.map(|b| b?.extract::<f64>()).collect::<PyResult<Vec<_>>>()?;
        bounds.sort_by(f64::total_cmp);
        let samples = Samples {
            bucket_counts: vec![0; bounds.len() + 1],
            reservoir: Vec::new(),
            recent: Vec::new(),
            recent_at: 0,
            rng: 0x5EED,
            count: 0,
            sum: 0.0,
            min: f64::INFINITY,
            max: f64::NEG_INFINITY,
        };
        Ok(Histogram { bounds, reservoir_size, recent_window, samples: Mutex::new(samples) })
    }

    fn observe(&self, value: f64) {
        self.record(value);
    }

    #[getter]
    fn buckets<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, pyo3::types::PyTuple>> {
        pyo3::types::PyTuple::new(py, &self.bounds)
    }

    #[getter]
    fn count(&self) -> u64 {
        self.lock().count
    }

    #[getter]
    fn sum(&self) -> f64 {
        self.lock().sum
    }

    #[getter]
    fn min(&self) -> f64 {
        self.lock().min
    }

    #[getter]
    fn max(&self) -> f64 {
        self.lock().max
    }

    fn prometheus_snapshot(&self) -> (Vec<(f64, u64)>, f64, u64) {
        let s = self.lock();
        let mut running = 0;
        let bounds = self.bounds.iter().copied().chain([f64::INFINITY]);
        let cumulative = bounds
            .zip(&s.bucket_counts)
            .map(|(bound, n)| {
                running += n;
                (bound, running)
            })
            .collect();
        (cumulative, s.sum, s.count)
    }

    fn summary<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let (mut sample, mut recent, count, sum, min, max) = {
            let s = self.lock();
            (s.reservoir.clone(), s.recent.clone(), s.count, s.sum, s.min, s.max)
        };
        sample.sort_by(f64::total_cmp);
        recent.sort_by(f64::total_cmp);
        let some = |v: f64| (count > 0).then_some(v);
        let out = PyDict::new(py);
        out.set_item("count", count)?;
        out.set_item("mean", some(sum / count as f64))?;
        out.set_item("min", some(min))?;
        out.set_item("max", some(max))?;
        for (key, q) in [("p50", 0.50), ("p90", 0.90), ("p95", 0.95), ("p99", 0.99)] {
            out.set_item(key, quantile(&sample, q))?;
        }
        out.set_item("recent_p50", quantile(&recent, 0.50))?;
        out.set_item("recent_p95", quantile(&recent, 0.95))?;
        out.set_item("recent_max", recent.last())?;
        Ok(out)
    }
}
