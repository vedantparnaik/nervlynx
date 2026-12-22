//! Slot, TopicStats, and Executor, as in `robot_core/_core_py.py`.
//!
//! Nodes call back into `emit` while the executor is calling them, so no lock and no
//! borrow of a Python object may be held across a call into Python.

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap, VecDeque};
use std::sync::{Mutex, MutexGuard, PoisonError};
use std::time::Instant;

use pyo3::exceptions::{PyException, PyValueError};
use pyo3::gc::{PyTraverseError, PyVisit};
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList, PyString, PyTuple, PyType};
use pyo3::{ffi, intern};

use crate::metrics::{Counter, Histogram};
use crate::time::monotonic_ns;

const RATE_WINDOW_NS: i64 = 2_000_000_000;
const RECENT: usize = 256;
const TRACE_ORIGIN_CAPACITY: usize = 8192;
const DEFAULT_PRIORITY: f64 = 100.0;

/// Per-node execution state.
#[pyclass(get_all, set_all)]
pub struct Slot {
    name: Py<PyString>,
    node: Py<PyAny>,
    ctx: Py<PyAny>,
    topics: Py<PyAny>,
    period_ns: Option<i64>,
    critical: bool,
    stale_after_ns: Option<i64>,
    handler_hist: Py<Histogram>,
    tick_hist: Option<Py<Histogram>>,
    lateness_hist: Option<Py<Histogram>>,
    next_tick_ns: i64,
    ticks: u64,
    handled: u64,
    errors: u64,
    consecutive_errors: u64,
    breaker_open_until_ns: i64,
    breaker_trips: u64,
    overruns: u64,
    missed_ticks: i64,
    skipped: u64,
    last_ok_ns: Option<i64>,
    stale: bool,
    last_error: Option<Py<PyAny>>,
}

#[pymethods]
impl Slot {
    #[new]
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (name, node, ctx, topics, period_ns, critical, stale_after_ns, handler_hist, tick_hist, lateness_hist))]
    fn new(
        name: Py<PyString>,
        node: Py<PyAny>,
        ctx: Py<PyAny>,
        topics: Py<PyAny>,
        period_ns: Option<i64>,
        critical: bool,
        stale_after_ns: Option<i64>,
        handler_hist: Py<Histogram>,
        tick_hist: Option<Py<Histogram>>,
        lateness_hist: Option<Py<Histogram>>,
    ) -> Self {
        Slot {
            name,
            node,
            ctx,
            topics,
            period_ns,
            critical,
            stale_after_ns,
            handler_hist,
            tick_hist,
            lateness_hist,
            next_tick_ns: 0,
            ticks: 0,
            handled: 0,
            errors: 0,
            consecutive_errors: 0,
            breaker_open_until_ns: 0,
            breaker_trips: 0,
            overruns: 0,
            missed_ticks: 0,
            skipped: 0,
            last_ok_ns: None,
            stale: false,
            last_error: None,
        }
    }

    fn __traverse__(&self, visit: PyVisit<'_>) -> Result<(), PyTraverseError> {
        visit.call(&self.node)?;
        visit.call(&self.ctx)
    }

    fn __clear__(&mut self, py: Python<'_>) {
        self.node = py.None();
        self.ctx = py.None();
    }
}

#[pyclass]
pub struct TopicStats {
    #[pyo3(get, set)]
    count: u64,
    #[pyo3(get, set)]
    dropped: u64,
    #[pyo3(get, set)]
    conflated: u64,
    #[pyo3(get)]
    latency: Py<Histogram>,
    #[pyo3(get, set)]
    last_payload: Option<Py<PyAny>>,
    #[pyo3(get, set)]
    last_source: Option<Py<PyString>>,
    recent: VecDeque<i64>,
}

#[pymethods]
impl TopicStats {
    #[new]
    fn new(latency: Py<Histogram>) -> Self {
        TopicStats {
            count: 0,
            dropped: 0,
            conflated: 0,
            latency,
            last_payload: None,
            last_source: None,
            recent: VecDeque::new(),
        }
    }

    /// Messages per second over the last couple of seconds (0 once the topic goes quiet).
    fn rate_hz(&self, now_ns: i64) -> f64 {
        let Some(&newest) = self.recent.back() else { return 0.0 };
        if now_ns - newest > RATE_WINDOW_NS {
            return 0.0;
        }
        let first = self.recent.partition_point(|t| *t < now_ns - RATE_WINDOW_NS);
        let in_window = self.recent.len() - first;
        if in_window < 2 {
            return 0.0;
        }
        let span = newest - self.recent[first];
        if span > 0 {
            (in_window - 1) as f64 * 1e9 / span as f64
        } else {
            0.0
        }
    }

    fn __traverse__(&self, visit: PyVisit<'_>) -> Result<(), PyTraverseError> {
        visit.call(&self.last_payload)
    }

    fn __clear__(&mut self) {
        self.last_payload = None;
    }
}

struct Route {
    slot: Py<Slot>,
    handler: Option<Py<PyAny>>,
    delivered: Py<Counter>,
}

struct Source {
    name: Py<PyString>,
    text: String,
    sequence: u64,
    published: Option<Py<Counter>>,
}

struct Topic {
    name: Py<PyString>,
    stats: Option<Py<TopicStats>>,
    routes: Vec<Route>,
    sources: Vec<Source>,
    priority: f64,
    latest_only: bool,
    latest_enqueued: u64,
}

struct Queued {
    priority: f64,
    order: u64,
    topic: usize,
    trace: Py<PyString>,
    msg: Py<PyAny>,
}

impl Ord for Queued {
    /// Reversed: `BinaryHeap` pops its greatest, and the lowest priority value goes first.
    fn cmp(&self, other: &Self) -> Ordering {
        other.priority.total_cmp(&self.priority).then(other.order.cmp(&self.order))
    }
}
impl PartialOrd for Queued {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}
impl PartialEq for Queued {
    fn eq(&self, other: &Self) -> bool {
        self.cmp(other) == Ordering::Equal
    }
}
impl Eq for Queued {}

/// When each recent trace began, keyed by its 32 hex digits.
#[derive(Default)]
struct TraceOrigins {
    by_id: HashMap<u128, i64>,
    ids: VecDeque<u128>,
    newest: Option<(u128, i64)>,
}

fn trace_key(id: &str) -> Option<u128> {
    let hex = id.len() == 32 && id.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f'));
    hex.then(|| u128::from_str_radix(id, 16).ok()).flatten()
}

impl TraceOrigins {
    fn insert(&mut self, id: &str, now: i64) {
        let Some(key) = trace_key(id) else { return };
        if self.by_id.insert(key, now).is_none() {
            self.ids.push_back(key);
        }
        self.newest = Some((key, now));
        if self.ids.len() > TRACE_ORIGIN_CAPACITY {
            if let Some(oldest) = self.ids.pop_front() {
                self.by_id.remove(&oldest);
            }
        }
    }

    fn get(&self, id: &str) -> Option<i64> {
        let key = trace_key(id)?;
        match self.newest {
            Some((newest, at)) if newest == key => Some(at),
            _ => self.by_id.get(&key).copied(),
        }
    }
}

#[derive(Default)]
struct State {
    topics: Vec<Topic>,
    topic_index: HashMap<String, usize>,
    queue: BinaryHeap<Queued>,
    traces: TraceOrigins,
    tick_slots: Vec<Py<Slot>>,
    enqueue_counter: u64,
    hops_left: i64,
    hop_limit_hit: bool,
    published: u64,
    delivered: u64,
    dropped: u64,
    conflated: u64,
    hop_limit_events: u64,
    queue_depth_max: usize,
}

/// Queues messages and calls nodes.
#[pyclass(frozen)]
pub struct Executor {
    runtime: Py<PyAny>,
    /// None for `SystemClock`, which is read natively.
    clock: Option<Py<PyAny>>,
    new_trace_id: Py<PyAny>,
    listeners: Py<PyList>,
    envelope: Py<PyType>,
    message: Py<PyType>,
    topics: Py<PyDict>,
    priority: HashMap<String, f64>,
    latest: Vec<String>,
    max_queue_size: usize,
    max_hops_per_step: i64,
    state: Mutex<State>,
}

/// Build a frozen dataclass without its `__init__`, which sets each field the same way but
/// through a Python call per field.
fn build<'py>(py: Python<'py>, class: &Py<PyType>, fields: &[(&Bound<'py, PyString>, &Bound<'py, PyAny>)]) -> PyResult<Bound<'py, PyAny>> {
    // SAFETY: `class` is a plain heap type (a dataclass), and every pointer is live. The
    // generic setter is what `object.__setattr__` calls, which dataclasses use themselves.
    unsafe {
        let obj = Bound::from_owned_ptr_or_err(py, ffi::PyType_GenericAlloc(class.as_ptr().cast(), 0))?;
        for (name, value) in fields {
            if ffi::PyObject_GenericSetAttr(obj.as_ptr(), name.as_ptr(), value.as_ptr()) != 0 {
                return Err(PyErr::fetch(py));
            }
        }
        Ok(obj)
    }
}

/// `topic, schema, payload = item`
fn unpack<'py>(item: &Bound<'py, PyAny>) -> PyResult<[Bound<'py, PyAny>; 3]> {
    if let Ok(tuple) = item.cast_exact::<PyTuple>() {
        if tuple.len() == 3 {
            return Ok([tuple.get_item(0)?, tuple.get_item(1)?, tuple.get_item(2)?]);
        }
    }
    let parts = item.try_iter()?.collect::<PyResult<Vec<_>>>()?;
    let n = parts.len();
    <[Bound<'py, PyAny>; 3]>::try_from(parts).map_err(|_| {
        PyValueError::new_err(if n < 3 {
            format!("not enough values to unpack (expected 3, got {n})")
        } else {
            "too many values to unpack (expected 3)".to_string()
        })
    })
}

impl Executor {
    fn state(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn now(&self, py: Python<'_>) -> PyResult<i64> {
        match &self.clock {
            None => Ok(monotonic_ns().unwrap_or_default()),
            Some(clock) => clock.bind(py).call_method0(intern!(py, "monotonic_ns"))?.extract(),
        }
    }

    fn topic_id(&self, topic: &Bound<'_, PyString>) -> PyResult<usize> {
        let text = topic.to_str()?;
        let mut state = self.state();
        if let Some(&id) = state.topic_index.get(text) {
            return Ok(id);
        }
        let id = state.topics.len();
        state.topics.push(Topic {
            name: topic.clone().unbind(),
            stats: None,
            routes: Vec::new(),
            sources: Vec::new(),
            priority: self.priority.get(text).copied().unwrap_or(DEFAULT_PRIORITY),
            latest_only: self.latest.iter().any(|t| t == text),
            latest_enqueued: 0,
        });
        state.topic_index.insert(text.to_owned(), id);
        Ok(id)
    }

    fn stats(&self, py: Python<'_>, topic: usize) -> PyResult<Py<TopicStats>> {
        let name = {
            let state = self.state();
            let entry = &state.topics[topic];
            if let Some(stats) = &entry.stats {
                return Ok(stats.clone_ref(py));
            }
            entry.name.clone_ref(py)
        };
        let latency = self.runtime.bind(py).call_method1(intern!(py, "_latency_hist"), (&name,))?;
        let stats = Py::new(py, TopicStats::new(latency.cast_into::<Histogram>()?.unbind()))?;
        self.topics.bind(py).set_item(&name, &stats)?;
        self.state().topics[topic].stats = Some(stats.clone_ref(py));
        Ok(stats)
    }

    /// The (source, topic) entry with its sequence number advanced.
    fn next_sequence(&self, topic: usize, source: &Bound<'_, PyString>) -> PyResult<(usize, u64)> {
        let mut state = self.state();
        let sources = &mut state.topics[topic].sources;
        let mut found = sources.iter().position(|s| s.name.as_ptr() == source.as_ptr());
        if found.is_none() {
            let text = source.to_str()?;
            found = sources.iter().position(|s| s.text == text);
            if found.is_none() {
                sources.push(Source { name: source.clone().unbind(), text: text.to_owned(), sequence: 0, published: None });
            }
        }
        let id = found.unwrap_or(sources.len() - 1);
        sources[id].sequence += 1;
        Ok((id, sources[id].sequence))
    }

    #[allow(clippy::too_many_arguments)]
    fn message<'py>(
        &self,
        py: Python<'py>,
        source: &Bound<'py, PyString>,
        topic: &Bound<'py, PyString>,
        schema: &Bound<'py, PyAny>,
        payload: &Bound<'py, PyAny>,
        trace_id: &Bound<'py, PyString>,
        sequence: u64,
        now: i64,
    ) -> PyResult<Bound<'py, PyAny>> {
        let envelope = build(
            py,
            &self.envelope,
            &[
                (intern!(py, "topic"), topic.as_any()),
                (intern!(py, "source"), source.as_any()),
                (intern!(py, "sequence"), sequence.into_pyobject(py)?.as_any()),
                (intern!(py, "monotonic_time_ns"), now.into_pyobject(py)?.as_any()),
                (intern!(py, "trace_id"), trace_id.as_any()),
                (intern!(py, "schema"), schema),
            ],
        )?;
        build(py, &self.message, &[(intern!(py, "envelope"), &envelope), (intern!(py, "payload"), payload)])
    }

    fn publish<'py>(
        &self,
        source: &Bound<'py, PyString>,
        topic: &Bound<'py, PyString>,
        schema: &Bound<'py, PyAny>,
        payload: &Bound<'py, PyAny>,
        trace_id: Option<&Bound<'py, PyString>>,
    ) -> PyResult<Bound<'py, PyAny>> {
        let py = source.py();
        let now = self.now(py)?;
        let (trace, is_root) = match trace_id {
            Some(id) => (id.clone(), false),
            None => (self.new_trace_id.bind(py).call0()?.cast_into::<PyString>()?, true),
        };
        let topic_id = self.topic_id(topic)?;
        let (source_id, sequence) = self.next_sequence(topic_id, source)?;
        let msg = self.message(py, source, topic, schema, payload, &trace, sequence, now)?;

        let stats = self.stats(py, topic_id)?;
        let latency = {
            let mut s = stats.borrow_mut(py);
            s.count += 1;
            if s.recent.len() == RECENT {
                s.recent.pop_front();
            }
            s.recent.push_back(now);
            let old = s.last_payload.replace(payload.clone().unbind());
            s.last_source = Some(source.clone().unbind());
            let latency = s.latency.clone_ref(py);
            drop(s);
            drop(old); // may run a destructor, so only once the borrow is over
            latency
        };
        let counter = self.state().topics[topic_id].sources[source_id].published.as_ref().map(|c| c.clone_ref(py));
        let counter = match counter {
            Some(c) => c,
            None => {
                let made = self.runtime.bind(py).call_method1(intern!(py, "_published_counter"), (source, topic))?;
                let made = made.cast_into::<Counter>()?.unbind();
                self.state().topics[topic_id].sources[source_id].published = Some(made.clone_ref(py));
                made
            }
        };
        counter.get().add(py, 1.0);

        let origin = {
            let mut state = self.state();
            state.published += 1;
            if is_root {
                state.traces.insert(trace.to_str()?, now);
                None
            } else {
                state.traces.get(trace.to_str()?)
            }
        };
        if let Some(origin) = origin {
            latency.get().record((now - origin) as f64 / 1e9);
        }

        let listeners = self.listeners.bind(py);
        let mut i = 0;
        while i < listeners.len() {
            listeners.get_item(i)?.call1((&msg,))?;
            i += 1;
        }

        let full = {
            let mut state = self.state();
            if state.queue.len() >= self.max_queue_size {
                state.dropped += 1;
                true
            } else {
                state.enqueue_counter += 1;
                let order = state.enqueue_counter;
                let entry = &mut state.topics[topic_id];
                entry.latest_enqueued = order;
                let priority = entry.priority;
                state.queue.push(Queued { priority, order, topic: topic_id, trace: trace.unbind(), msg: msg.clone().unbind() });
                state.queue_depth_max = state.queue_depth_max.max(state.queue.len());
                false
            }
        };
        if full {
            stats.borrow_mut(py).dropped += 1;
            self.runtime.bind(py).call_method1(intern!(py, "_on_backpressure"), (topic,))?;
        }
        Ok(msg)
    }

    /// Publish what a node returned.
    fn publish_all<'py>(&self, slot: &Bound<'py, Slot>, out: &Bound<'py, PyAny>, trace: Option<&Bound<'py, PyString>>) -> PyResult<()> {
        if out.is_none() || !out.is_truthy()? {
            return Ok(());
        }
        let name = slot.borrow().name.clone_ref(slot.py()).into_bound(slot.py());
        for item in out.try_iter()? {
            let [topic, schema, payload] = unpack(&item?)?;
            self.publish(&name, topic.cast::<PyString>()?, &schema, &payload, trace)?;
        }
        Ok(())
    }

    /// Hand a node's exception to the runtime. Anything but an `Exception` is returned.
    fn node_failed(&self, slot: &Bound<'_, Slot>, err: PyErr, place: &str) -> PyResult<()> {
        let py = slot.py();
        if !err.is_instance_of::<PyException>(py) {
            return Err(err);
        }
        self.runtime.bind(py).call_method1(intern!(py, "_node_failed"), (slot, err.into_value(py), place))?;
        Ok(())
    }

    fn node_ok(&self, slot: &Bound<'_, Slot>) -> PyResult<()> {
        let py = slot.py();
        let now = self.now(py)?;
        let was_open = {
            let mut s = slot.borrow_mut();
            s.last_ok_ns = Some(now);
            s.consecutive_errors = 0;
            std::mem::take(&mut s.breaker_open_until_ns) != 0
        };
        if was_open {
            self.runtime.bind(py).call_method1(intern!(py, "_on_breaker_closed"), (slot,))?;
        }
        Ok(())
    }

    fn deliver<'py>(
        &self,
        slot: &Bound<'py, Slot>,
        handler: Option<&Bound<'py, PyAny>>,
        delivered: &Counter,
        msg: &Bound<'py, PyAny>,
        topic: &Bound<'py, PyString>,
        trace: &Bound<'py, PyString>,
    ) -> PyResult<()> {
        let py = slot.py();
        let open_until = slot.borrow().breaker_open_until_ns;
        if open_until != 0 && self.now(py)? < open_until {
            slot.borrow_mut().skipped += 1;
            self.runtime.bind(py).call_method1(intern!(py, "_on_breaker_drop"), (topic,))?;
            return Ok(());
        }
        let (node, ctx, hist) = {
            let s = slot.borrow();
            (s.node.clone_ref(py).into_bound(py), s.ctx.clone_ref(py).into_bound(py), s.handler_hist.clone_ref(py))
        };
        let current_trace = intern!(py, "_current_trace");
        ctx.setattr(current_trace, trace)?;
        let started = Instant::now();
        let result = match handler {
            Some(handler) => handler.call1((msg,)),
            None => node.call_method1(intern!(py, "on_message"), (msg, &ctx)),
        };
        // As in Python, the runtime hears of an error while the trace is still current.
        let out = match result {
            Ok(out) => Ok(Some(out)),
            Err(err) => self.node_failed(slot, err, &format!("on_message({topic})")).map(|()| None),
        };
        ctx.setattr(current_trace, py.None())?;
        hist.get().record(started.elapsed().as_secs_f64());
        let Some(out) = out? else { return Ok(()) };
        slot.borrow_mut().handled += 1;
        self.state().delivered += 1;
        delivered.add(py, 1.0);
        self.node_ok(slot)?;
        self.publish_all(slot, &out, Some(trace))
    }
}

#[pymethods]
impl Executor {
    #[new]
    #[allow(clippy::too_many_arguments)]
    fn new(
        py: Python<'_>,
        runtime: Py<PyAny>,
        clock: Bound<'_, PyAny>,
        new_trace_id: Py<PyAny>,
        listeners: Py<PyList>,
        topic_priority: HashMap<String, f64>,
        latest_topics: Bound<'_, PyAny>,
        max_queue_size: usize,
        max_hops_per_step: i64,
    ) -> PyResult<Self> {
        let types = py.import("robot_core.runtime")?;
        let native_clock = monotonic_ns().is_some() && clock.get_type().is(types.getattr("SystemClock")?);
        Ok(Executor {
            runtime,
            clock: (!native_clock).then(|| clock.unbind()),
            new_trace_id,
            listeners,
            envelope: types.getattr("Envelope")?.cast_into::<PyType>()?.unbind(),
            message: types.getattr("RuntimeMessage")?.cast_into::<PyType>()?.unbind(),
            topics: PyDict::new(py).unbind(),
            priority: topic_priority,
            latest: latest_topics.try_iter()?.map(|t| t?.extract()).collect::<PyResult<_>>()?,
            max_queue_size,
            max_hops_per_step,
            state: Mutex::new(State { hops_left: max_hops_per_step, ..State::default() }),
        })
    }

    #[getter]
    fn topics(&self, py: Python<'_>) -> Py<PyDict> {
        self.topics.clone_ref(py)
    }

    #[getter]
    fn queue_depth(&self) -> usize {
        self.state().queue.len()
    }

    #[getter]
    fn queue_depth_max(&self) -> usize {
        self.state().queue_depth_max
    }

    #[getter]
    fn published(&self) -> u64 {
        self.state().published
    }

    #[getter]
    fn delivered(&self) -> u64 {
        self.state().delivered
    }

    #[getter]
    fn dropped(&self) -> u64 {
        self.state().dropped
    }

    #[getter]
    fn conflated(&self) -> u64 {
        self.state().conflated
    }

    #[getter]
    fn hop_limit_events(&self) -> u64 {
        self.state().hop_limit_events
    }

    fn add_tick_slot(&self, slot: Py<Slot>) {
        self.state().tick_slots.push(slot);
    }

    fn add_route(&self, topic: &Bound<'_, PyString>, slot: Py<Slot>, handler: Option<Py<PyAny>>, delivered: Py<Counter>) -> PyResult<()> {
        let topic = self.topic_id(topic)?;
        self.state().topics[topic].routes.push(Route { slot, handler, delivered });
        Ok(())
    }

    fn topic_stats(&self, py: Python<'_>, topic: &Bound<'_, PyString>) -> PyResult<Py<TopicStats>> {
        self.stats(py, self.topic_id(topic)?)
    }

    fn next_tick_ns(&self, py: Python<'_>) -> Option<i64> {
        self.state().tick_slots.iter().map(|slot| slot.borrow(py).next_tick_ns).min()
    }

    fn begin_step(&self) {
        let mut state = self.state();
        state.hops_left = self.max_hops_per_step;
        state.hop_limit_hit = false;
    }

    fn make_message<'py>(
        &self,
        source: &Bound<'py, PyString>,
        topic: &Bound<'py, PyString>,
        schema: &Bound<'py, PyAny>,
        payload: &Bound<'py, PyAny>,
        trace_id: &Bound<'py, PyString>,
    ) -> PyResult<Bound<'py, PyAny>> {
        let py = source.py();
        let (_, sequence) = self.next_sequence(self.topic_id(topic)?, source)?;
        self.message(py, source, topic, schema, payload, trace_id, sequence, self.now(py)?)
    }

    #[pyo3(signature = (source, topic, schema, payload, trace_id))]
    fn emit<'py>(
        &self,
        source: &Bound<'py, PyString>,
        topic: &Bound<'py, PyString>,
        schema: &Bound<'py, PyAny>,
        payload: &Bound<'py, PyAny>,
        trace_id: Option<&Bound<'py, PyString>>,
    ) -> PyResult<Bound<'py, PyAny>> {
        self.publish(source, topic, schema, payload, trace_id)
    }

    fn count_conflated(&self, topic: &Bound<'_, PyString>, n: u64) -> PyResult<()> {
        let py = topic.py();
        self.stats(py, self.topic_id(topic)?)?.borrow_mut(py).conflated += n;
        self.state().conflated += n;
        self.runtime.bind(py).call_method1(intern!(py, "_on_conflated"), (topic, n))?;
        Ok(())
    }

    fn count_dropped(&self, topic: &Bound<'_, PyString>, n: u64) -> PyResult<()> {
        let py = topic.py();
        self.stats(py, self.topic_id(topic)?)?.borrow_mut(py).dropped += n;
        self.state().dropped += n;
        Ok(())
    }

    /// Tick every due node in registration order, dispatching each one's outputs right away.
    fn run_due_ticks(&self, py: Python<'_>, now: i64) -> PyResult<u64> {
        let mut processed = 0;
        let mut i = 0;
        loop {
            let Some(slot) = self.state().tick_slots.get(i).map(|s| s.clone_ref(py).into_bound(py)) else {
                return Ok(processed);
            };
            i += 1;
            let (lateness, overran, blocked, lateness_hist) = {
                let mut s = slot.borrow_mut();
                if now < s.next_tick_ns {
                    continue;
                }
                let period = s.period_ns.unwrap_or(1).max(1);
                let lateness = now - s.next_tick_ns;
                let overran = lateness >= period;
                if overran {
                    s.overruns += 1;
                    s.missed_ticks += lateness / period;
                    s.next_tick_ns = now + period;
                } else {
                    s.next_tick_ns += period;
                }
                let blocked = s.breaker_open_until_ns != 0 && now < s.breaker_open_until_ns;
                if blocked {
                    s.skipped += 1;
                }
                (lateness, overran, blocked, s.lateness_hist.as_ref().map(|h| h.clone_ref(py)))
            };
            if overran {
                self.runtime.bind(py).call_method1(intern!(py, "_on_overrun"), (&slot,))?;
            }
            if let Some(hist) = lateness_hist {
                hist.get().record(lateness as f64 / 1e9);
            }
            if blocked {
                continue;
            }
            let (node, ctx, tick_hist) = {
                let s = slot.borrow();
                (s.node.clone_ref(py).into_bound(py), s.ctx.clone_ref(py).into_bound(py), s.tick_hist.as_ref().map(|h| h.clone_ref(py)))
            };
            ctx.setattr(intern!(py, "_current_trace"), py.None())?;
            let started = Instant::now();
            let out = match node.call_method1(intern!(py, "tick"), (&ctx,)) {
                Ok(out) => Ok(Some(out)),
                Err(err) => self.node_failed(&slot, err, "tick").map(|()| None),
            };
            if let Some(hist) = tick_hist {
                hist.get().record(started.elapsed().as_secs_f64());
            }
            let Some(out) = out? else { continue };
            slot.borrow_mut().ticks += 1;
            self.node_ok(&slot)?;
            self.publish_all(&slot, &out, None)?;
            processed += self.dispatch(py)?;
        }
    }

    /// Deliver queued messages until the queue empties or the step's hop budget runs out.
    fn dispatch(&self, py: Python<'_>) -> PyResult<u64> {
        let mut processed = 0;
        loop {
            let (item, topic, superseded, routes) = {
                let mut guard = self.state();
                let state = &mut *guard;
                if state.queue.is_empty() {
                    return Ok(processed);
                }
                if state.hops_left <= 0 {
                    let first = !std::mem::replace(&mut state.hop_limit_hit, true);
                    state.hop_limit_events += u64::from(first);
                    drop(guard);
                    if first {
                        self.runtime.bind(py).call_method0(intern!(py, "_on_hop_limit"))?;
                    }
                    return Ok(processed);
                }
                let Some(item) = state.queue.pop() else { return Ok(processed) };
                let entry = &state.topics[item.topic];
                let superseded = entry.latest_only && item.order != entry.latest_enqueued;
                if !superseded {
                    state.hops_left -= 1;
                }
                let topic = entry.name.clone_ref(py).into_bound(py);
                let routes = entry.routes.len();
                (item, topic, superseded, routes)
            };
            if superseded {
                self.count_conflated(&topic, 1)?;
                continue;
            }
            processed += 1;
            let (msg, trace) = (item.msg.into_bound(py), item.trace.into_bound(py));
            for r in 0..routes {
                let (slot, handler, delivered) = {
                    let state = self.state();
                    let route = &state.topics[item.topic].routes[r];
                    (
                        route.slot.clone_ref(py).into_bound(py),
                        route.handler.as_ref().map(|h| h.clone_ref(py).into_bound(py)),
                        route.delivered.clone_ref(py),
                    )
                };
                self.deliver(&slot, handler.as_ref(), delivered.get(), &msg, &topic, &trace)?;
            }
        }
    }

    fn __traverse__(&self, visit: PyVisit<'_>) -> Result<(), PyTraverseError> {
        // A reference left unvisited only delays collection, so a held lock is safe to skip.
        let Ok(state) = self.state.try_lock() else { return Ok(()) };
        visit.call(&self.runtime)?;
        visit.call(&self.clock)?;
        visit.call(&self.new_trace_id)?;
        visit.call(&self.listeners)?;
        visit.call(&self.topics)?;
        for slot in &state.tick_slots {
            visit.call(slot)?;
        }
        for topic in &state.topics {
            for route in &topic.routes {
                visit.call(&route.slot)?;
                visit.call(&route.handler)?;
            }
        }
        for item in &state.queue {
            visit.call(&item.msg)?;
        }
        Ok(())
    }

    /// Breaks the cycle runtime -> executor -> slot -> context -> runtime.
    fn __clear__(&self) {
        let old = std::mem::take(&mut *self.state());
        drop(old);
    }
}
