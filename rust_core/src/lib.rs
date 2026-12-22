//! NervLynx's runtime hot path. The interface is docs/NATIVE_CORE.md and the reference is
//! `robot_core/_core_py.py`; every safety decision stays in Python, in `robot_core/live.py`.

use pyo3::prelude::*;

mod executor;
mod metrics;
mod time;

#[pymodule]
fn nervlynx_core_rust(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add("INTERFACE", 1)?;
    m.add_class::<metrics::Counter>()?;
    m.add_class::<metrics::Gauge>()?;
    m.add_class::<metrics::Histogram>()?;
    m.add_class::<time::Waker>()?;
    m.add_class::<executor::Slot>()?;
    m.add_class::<executor::TopicStats>()?;
    m.add_class::<executor::Executor>()?;
    Ok(())
}
