// nervlynx_core_cpp: the live runtime's hot path in C++ (docs/NATIVE_CORE.md, interface 1).
//
// robot_core/_core_py.py is the reference: every class here has the same constructor,
// methods, and attributes, and does the same things in the same order. Safety decisions are
// not made here; they stay in robot_core/live.py and are reached through the runtime's
// `_node_failed` and `_on_*` methods.
//
// Threads: every entry point runs holding the GIL, which is what makes an update atomic, and
// nothing blocks while holding it except Waker, which releases it to wait. So the stall guard
// thread always gets in between two node calls.
//
// Built against the stable ABI (Python 3.10), so one wheel per platform serves every Python.
#define PY_SSIZE_T_CLEAN
#ifndef Py_LIMITED_API
#define Py_LIMITED_API 0x030A0000
#endif
#include <Python.h>
#include <structmember.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <new>
#include <thread>
#include <vector>

#if defined(__linux__) || defined(__APPLE__)
#include <time.h>
#define NLX_NATIVE_MONOTONIC 1
#endif

namespace {

using i64 = long long;
using u64 = unsigned long long;
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr i64 kRateWindowNs = 2'000'000'000LL;
constexpr Py_ssize_t kTraceOriginCapacity = 8192;
constexpr int kRecentStamps = 256;
#if defined(__linux__)
constexpr i64 kSleepMarginNs = 0;  // matches SystemClock._MARGIN_NS
#else
constexpr i64 kSleepMarginNs = 200'000;
#endif
constexpr i64 kMaxLeadNs = 10'000'000;
constexpr double kOutlierNs = 50'000;  // SystemClock._OUTLIER_NS

// Interned names and imported objects, set once in module init.
PyObject* s_tick;
PyObject* s_on_message;
PyObject* s_inc;
PyObject* s_observe;
PyObject* s_monotonic_ns;
PyObject* s_current_trace;
PyObject* s_envelope;
PyObject* s_trace_id;
PyObject* s_node_failed;
PyObject* s_node_ok_closed;  // _on_breaker_closed
PyObject* s_on_overrun;
PyObject* s_on_hop_limit;
PyObject* s_on_breaker_drop;
PyObject* s_on_backpressure;
PyObject* s_on_conflated;
PyObject* s_latency_hist;
PyObject* s_published_counter;
PyObject* s_where_tick;
PyObject* s_name;
PyObject* py_monotonic_ns;  // time.monotonic_ns, for platforms without a matching native clock

PyTypeObject* CounterType;
PyTypeObject* GaugeType;
PyTypeObject* HistogramType;
PyTypeObject* WakerType;
PyTypeObject* SlotType;
PyTypeObject* TopicStatsType;
PyTypeObject* ExecutorType;

// RAII owner of one reference.
struct Ref {
  PyObject* p = nullptr;
  Ref() = default;
  explicit Ref(PyObject* o) : p(o) {}
  Ref(const Ref&) = delete;
  Ref& operator=(const Ref&) = delete;
  ~Ref() { Py_XDECREF(p); }
  PyObject* get() const { return p; }
  PyObject* release() {
    PyObject* o = p;
    p = nullptr;
    return o;
  }
  explicit operator bool() const { return p != nullptr; }
};

void set_obj(PyObject** slot, PyObject* value) {  // takes a new reference to value
  Py_XINCREF(value);
  PyObject* old = *slot;
  *slot = value;
  Py_XDECREF(old);
}

i64 steady_ns() {
#if defined(__APPLE__)
  return static_cast<i64>(clock_gettime_nsec_np(CLOCK_UPTIME_RAW));  // steady_clock is a different one here
#else
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
#endif
}

void yield_cpu() {
#if defined(__APPLE__)
  const timespec none = {0, 0};  // sched_yield lowers the thread's priority on macOS
  nanosleep(&none, nullptr);
#else
  std::this_thread::yield();
#endif
}

// The same clock as time.monotonic_ns(). Returns -1 with an exception set on failure.
i64 monotonic_ns() {
#if defined(__linux__)
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<i64>(ts.tv_sec) * 1'000'000'000LL + ts.tv_nsec;
#elif defined(__APPLE__)
  return static_cast<i64>(clock_gettime_nsec_np(CLOCK_UPTIME_RAW));  // what mach_absolute_time counts
#else
  Ref r(PyObject_CallObject(py_monotonic_ns, nullptr));
  if (!r) return -1;
  return PyLong_AsLongLong(r.get());
#endif
}

template <class F>
PyObject* guarded(F&& f) {
  try {
    return f();
  } catch (const std::bad_alloc&) {
    return PyErr_NoMemory();
  }
}

void dealloc_heap(PyObject* self) {
  PyTypeObject* tp = Py_TYPE(self);
  auto free_fn = reinterpret_cast<freefunc>(PyType_GetSlot(tp, Py_tp_free));
  free_fn(self);
  Py_DECREF(tp);
}

PyObject* alloc(PyTypeObject* type) {
  auto a = reinterpret_cast<allocfunc>(PyType_GetSlot(type, Py_tp_alloc));
  return a(type, 0);
}

// ================================================================ Counter

struct Counter {
  PyObject_HEAD
  double value;
};

PyObject* counter_new(PyTypeObject* type, PyObject*, PyObject*) {
  PyObject* self = alloc(type);
  if (self) reinterpret_cast<Counter*>(self)->value = 0.0;
  return self;
}

int counter_init(PyObject*, PyObject* args, PyObject* kwargs) {
  static const char* names[] = {nullptr};
  return PyArg_ParseTupleAndKeywords(args, kwargs, "", const_cast<char**>(names)) ? 0 : -1;
}

PyObject* counter_inc(PyObject* self, PyObject* const* args, Py_ssize_t nargs) {
  if (nargs > 1) {
    PyErr_SetString(PyExc_TypeError, "inc() takes at most 1 argument");
    return nullptr;
  }
  double amount = 1.0;
  if (nargs == 1) {
    amount = PyFloat_AsDouble(args[0]);
    if (amount == -1.0 && PyErr_Occurred()) return nullptr;
  }
  reinterpret_cast<Counter*>(self)->value += amount;
  Py_RETURN_NONE;
}

void counter_dealloc(PyObject* self) { dealloc_heap(self); }

PyMethodDef counter_methods[] = {
  {"inc", reinterpret_cast<PyCFunction>(reinterpret_cast<void (*)(void)>(counter_inc)), METH_FASTCALL, "Add amount (default 1)."},
  {nullptr, nullptr, 0, nullptr},
};
PyMemberDef counter_members[] = {
  {const_cast<char*>("value"), T_DOUBLE, offsetof(Counter, value), 0, nullptr},
  {nullptr, 0, 0, 0, nullptr},
};
PyType_Slot counter_slots[] = {
  {Py_tp_new, reinterpret_cast<void*>(counter_new)},
  {Py_tp_init, reinterpret_cast<void*>(counter_init)},
  {Py_tp_dealloc, reinterpret_cast<void*>(counter_dealloc)},
  {Py_tp_methods, counter_methods},
  {Py_tp_members, counter_members},
  {0, nullptr},
};
PyType_Spec counter_spec = {"nervlynx_core_cpp.Counter", sizeof(Counter), 0, Py_TPFLAGS_DEFAULT, counter_slots};

// Increment a Counter, natively when it is ours.
int counter_bump(PyObject* counter, double amount = 1.0) {
  if (Py_TYPE(counter) == CounterType) {
    reinterpret_cast<Counter*>(counter)->value += amount;
    return 0;
  }
  Ref r(amount == 1.0 ? PyObject_CallMethodObjArgs(counter, s_inc, nullptr) : nullptr);
  if (amount != 1.0) {
    Ref a(PyFloat_FromDouble(amount));
    if (!a) return -1;
    r.p = PyObject_CallMethodObjArgs(counter, s_inc, a.get(), nullptr);
  }
  return r ? 0 : -1;
}

// ================================================================ Gauge

struct Gauge {
  PyObject_HEAD
  PyObject* value;  // any number, kept as given so the text format matches
};

PyObject* gauge_new(PyTypeObject* type, PyObject*, PyObject*) {
  PyObject* self = alloc(type);
  if (!self) return nullptr;
  reinterpret_cast<Gauge*>(self)->value = PyFloat_FromDouble(0.0);
  if (!reinterpret_cast<Gauge*>(self)->value) {
    Py_DECREF(self);
    return nullptr;
  }
  return self;
}

PyObject* gauge_set(PyObject* self, PyObject* value) {
  set_obj(&reinterpret_cast<Gauge*>(self)->value, value);
  Py_RETURN_NONE;
}

int gauge_traverse(PyObject* self, visitproc visit, void* arg) {
  Py_VISIT(Py_TYPE(self));
  Py_VISIT(reinterpret_cast<Gauge*>(self)->value);
  return 0;
}

int gauge_clear(PyObject* self) {
  Py_CLEAR(reinterpret_cast<Gauge*>(self)->value);
  return 0;
}

void gauge_dealloc(PyObject* self) {
  PyObject_GC_UnTrack(self);
  gauge_clear(self);
  dealloc_heap(self);
}

PyMethodDef gauge_methods[] = {
  {"set", gauge_set, METH_O, "Set the value."},
  {nullptr, nullptr, 0, nullptr},
};
PyMemberDef gauge_members[] = {
  {const_cast<char*>("value"), T_OBJECT, offsetof(Gauge, value), 0, nullptr},
  {nullptr, 0, 0, 0, nullptr},
};
PyType_Slot gauge_slots[] = {
  {Py_tp_new, reinterpret_cast<void*>(gauge_new)},
  {Py_tp_init, reinterpret_cast<void*>(counter_init)},
  {Py_tp_dealloc, reinterpret_cast<void*>(gauge_dealloc)},
  {Py_tp_traverse, reinterpret_cast<void*>(gauge_traverse)},
  {Py_tp_clear, reinterpret_cast<void*>(gauge_clear)},
  {Py_tp_methods, gauge_methods},
  {Py_tp_members, gauge_members},
  {0, nullptr},
};
PyType_Spec gauge_spec = {"nervlynx_core_cpp.Gauge", sizeof(Gauge), 0, Py_TPFLAGS_DEFAULT | Py_TPFLAGS_HAVE_GC, gauge_slots};

// ================================================================ Histogram

struct HistogramData {
  std::vector<double> buckets;
  std::vector<i64> bucket_counts{0};
  std::vector<double> reservoir;
  std::vector<double> recent;  // ring buffer, oldest at recent_next once full
  size_t reservoir_size = 4096;
  size_t recent_window = 256;
  size_t recent_next = 0;
  u64 rng = 0x5EED;
  i64 count = 0;
  double sum = 0.0;
  double min = kInf;
  double max = -kInf;

  u64 next_random() {  // splitmix64: a fixed seed, as the interface asks
    u64 z = (rng += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
  }

  void observe(double v) {
    const auto at = std::lower_bound(buckets.begin(), buckets.end(), v) - buckets.begin();  // bisect_left
    ++bucket_counts[static_cast<size_t>(at)];
    ++count;
    sum += v;
    if (v < min) min = v;
    if (v > max) max = v;
    if (recent.size() < recent_window) {
      recent.push_back(v);
    } else if (recent_window > 0) {
      recent[recent_next] = v;
      recent_next = (recent_next + 1) % recent_window;
    }
    if (reservoir.size() < reservoir_size) {
      reservoir.push_back(v);
    } else {
      const u64 slot = next_random() % static_cast<u64>(count);
      if (slot < reservoir_size) reservoir[slot] = v;
    }
  }
};

struct Histogram {
  PyObject_HEAD
  HistogramData* d;
  PyObject* buckets;  // tuple of floats
};

PyObject* histogram_new(PyTypeObject* type, PyObject*, PyObject*) {
  PyObject* self = alloc(type);
  if (!self) return nullptr;
  auto* h = reinterpret_cast<Histogram*>(self);
  h->d = new (std::nothrow) HistogramData();
  h->buckets = PyTuple_New(0);
  if (!h->d || !h->buckets) {
    Py_DECREF(self);
    return PyErr_NoMemory();
  }
  return self;
}

// Looked up once: the names would otherwise be made again on every call.
PyObject* py_default_buckets;
PyObject* py_envelope;
PyObject* py_runtime_message;
PyObject* py_system_clock;

PyObject* attr_of(const char* module, const char* name) {
  Ref m(PyImport_ImportModule(module));
  if (!m) return nullptr;
  Ref key(PyUnicode_InternFromString(name));
  return key ? PyObject_GetAttr(m.get(), key.get()) : nullptr;
}

PyObject* default_buckets() {
  if (!py_default_buckets) py_default_buckets = attr_of("robot_core.core", "LATENCY_BUCKETS_S");
  return Py_XNewRef(py_default_buckets);
}

bool runtime_types() {
  if (!py_envelope) py_envelope = attr_of("robot_core.runtime", "Envelope");
  if (!py_runtime_message) py_runtime_message = attr_of("robot_core.runtime", "RuntimeMessage");
  if (!py_system_clock) py_system_clock = attr_of("robot_core.runtime", "SystemClock");
  return py_envelope && py_runtime_message && py_system_clock;
}

int histogram_init(PyObject* self, PyObject* args, PyObject* kwargs) {
  static const char* names[] = {"buckets", "reservoir_size", "recent_window", nullptr};
  PyObject* buckets = Py_None;
  Py_ssize_t reservoir_size = 4096, recent_window = 256;
  if (!PyArg_ParseTupleAndKeywords(args, kwargs, "|O$nn", const_cast<char**>(names), &buckets, &reservoir_size, &recent_window)) return -1;
  if (reservoir_size < 0 || recent_window < 0) {
    PyErr_SetString(PyExc_ValueError, "reservoir_size and recent_window must be >= 0");
    return -1;
  }
  Ref source(buckets == Py_None ? default_buckets() : Py_NewRef(buckets));
  if (!source) return -1;
  Ref it(PyObject_GetIter(source.get()));
  if (!it) return -1;
  try {
    HistogramData fresh;
    while (PyObject* item = PyIter_Next(it.get())) {
      const double b = PyFloat_AsDouble(item);
      Py_DECREF(item);
      if (b == -1.0 && PyErr_Occurred()) return -1;
      fresh.buckets.push_back(b);
    }
    if (PyErr_Occurred()) return -1;
    std::sort(fresh.buckets.begin(), fresh.buckets.end());
    fresh.bucket_counts.assign(fresh.buckets.size() + 1, 0);
    fresh.reservoir_size = static_cast<size_t>(reservoir_size);
    fresh.recent_window = static_cast<size_t>(recent_window);
    fresh.reservoir.reserve(std::min<size_t>(fresh.reservoir_size, 4096));
    fresh.recent.reserve(fresh.recent_window);
    Ref tuple(PyTuple_New(static_cast<Py_ssize_t>(fresh.buckets.size())));
    if (!tuple) return -1;
    for (size_t i = 0; i < fresh.buckets.size(); ++i) {
      PyObject* f = PyFloat_FromDouble(fresh.buckets[i]);
      if (!f || PyTuple_SetItem(tuple.get(), static_cast<Py_ssize_t>(i), f) < 0) return -1;
    }
    auto* h = reinterpret_cast<Histogram*>(self);
    *h->d = std::move(fresh);
    set_obj(&h->buckets, tuple.get());
  } catch (const std::bad_alloc&) {
    PyErr_NoMemory();
    return -1;
  }
  return 0;
}

void histogram_dealloc(PyObject* self) {
  auto* h = reinterpret_cast<Histogram*>(self);
  delete h->d;
  Py_XDECREF(h->buckets);
  dealloc_heap(self);
}

PyObject* histogram_observe(PyObject* self, PyObject* arg) {
  const double v = PyFloat_AsDouble(arg);
  if (v == -1.0 && PyErr_Occurred()) return nullptr;
  return guarded([&] {
    reinterpret_cast<Histogram*>(self)->d->observe(v);
    Py_RETURN_NONE;
  });
}

// Observe on a histogram that may not be ours.
int hist_observe(PyObject* hist, double v) {
  if (Py_TYPE(hist) == HistogramType) {
    try {
      reinterpret_cast<Histogram*>(hist)->d->observe(v);
    } catch (const std::bad_alloc&) {
      PyErr_NoMemory();
      return -1;
    }
    return 0;
  }
  Ref f(PyFloat_FromDouble(v));
  if (!f) return -1;
  Ref r(PyObject_CallMethodObjArgs(hist, s_observe, f.get(), nullptr));
  return r ? 0 : -1;
}

PyObject* histogram_prometheus(PyObject* self, PyObject*) {
  const HistogramData& d = *reinterpret_cast<Histogram*>(self)->d;
  Ref list(PyList_New(0));
  if (!list) return nullptr;
  i64 running = 0;
  for (size_t i = 0; i <= d.buckets.size(); ++i) {
    running += d.bucket_counts[i];
    Ref pair(Py_BuildValue("(dL)", i < d.buckets.size() ? d.buckets[i] : kInf, running));
    if (!pair || PyList_Append(list.get(), pair.get()) < 0) return nullptr;
  }
  return Py_BuildValue("(OdL)", list.get(), d.sum, d.count);
}

// Nearest rank, as robot_core._core_py._quantile.
double quantile(const std::vector<double>& sorted, double q) {
  const auto n = static_cast<i64>(sorted.size());
  const i64 at = static_cast<i64>(std::ceil(q * static_cast<double>(n))) - 1;
  return sorted[static_cast<size_t>(std::min(n - 1, std::max(0LL, at)))];
}

PyObject* histogram_summary(PyObject* self, PyObject*) {
  return guarded([&]() -> PyObject* {
    const HistogramData& d = *reinterpret_cast<Histogram*>(self)->d;
    Ref out(PyDict_New());
    if (!out) return nullptr;
    auto put = [&](const char* key, PyObject* v) {
      const bool ok = v != nullptr && PyDict_SetItemString(out.get(), key, v) == 0;
      Py_XDECREF(v);
      return ok;
    };
    const char* keys[] = {"mean", "min", "max", "p50", "p90", "p95", "p99", "recent_p50", "recent_p95", "recent_max"};
    if (!put("count", PyLong_FromLongLong(d.count))) return nullptr;
    if (d.count == 0) {
      for (const char* key : keys)
        if (!put(key, Py_NewRef(Py_None))) return nullptr;
      return out.release();
    }
    std::vector<double> sample = d.reservoir, recent = d.recent;
    std::sort(sample.begin(), sample.end());
    std::sort(recent.begin(), recent.end());
    auto q = [](const std::vector<double>& v, double p) { return v.empty() ? Py_NewRef(Py_None) : PyFloat_FromDouble(quantile(v, p)); };
    if (!put("mean", PyFloat_FromDouble(d.sum / static_cast<double>(d.count))) || !put("min", PyFloat_FromDouble(d.min)) ||
        !put("max", PyFloat_FromDouble(d.max)) || !put("p50", q(sample, 0.50)) || !put("p90", q(sample, 0.90)) ||
        !put("p95", q(sample, 0.95)) || !put("p99", q(sample, 0.99)) || !put("recent_p50", q(recent, 0.50)) ||
        !put("recent_p95", q(recent, 0.95)) ||
        !put("recent_max", recent.empty() ? Py_NewRef(Py_None) : PyFloat_FromDouble(recent.back())))
      return nullptr;
    return out.release();
  });
}

HistogramData& hist_data(PyObject* s) { return *reinterpret_cast<Histogram*>(s)->d; }

PyMethodDef histogram_methods[] = {
  {"observe", histogram_observe, METH_O, "Record one value."},
  {"prometheus_snapshot", histogram_prometheus, METH_NOARGS, "(cumulative buckets, sum, count)."},
  {"summary", histogram_summary, METH_NOARGS, "Lifetime and recent statistics."},
  {nullptr, nullptr, 0, nullptr},
};
PyGetSetDef histogram_getset[] = {
  {"buckets", [](PyObject* s, void*) { return Py_NewRef(reinterpret_cast<Histogram*>(s)->buckets); }, nullptr, nullptr, nullptr},
  {"count", [](PyObject* s, void*) { return PyLong_FromLongLong(hist_data(s).count); }, nullptr, nullptr, nullptr},
  {"sum", [](PyObject* s, void*) { return PyFloat_FromDouble(hist_data(s).sum); }, nullptr, nullptr, nullptr},
  {"min", [](PyObject* s, void*) { return PyFloat_FromDouble(hist_data(s).min); }, nullptr, nullptr, nullptr},
  {"max", [](PyObject* s, void*) { return PyFloat_FromDouble(hist_data(s).max); }, nullptr, nullptr, nullptr},
  {nullptr, nullptr, nullptr, nullptr, nullptr},
};
PyType_Slot histogram_slots[] = {
  {Py_tp_new, reinterpret_cast<void*>(histogram_new)},
  {Py_tp_init, reinterpret_cast<void*>(histogram_init)},
  {Py_tp_dealloc, reinterpret_cast<void*>(histogram_dealloc)},
  {Py_tp_methods, histogram_methods},
  {Py_tp_getset, histogram_getset},
  {0, nullptr},
};
PyType_Spec histogram_spec = {"nervlynx_core_cpp.Histogram", sizeof(Histogram), 0, Py_TPFLAGS_DEFAULT, histogram_slots};

// ================================================================ Waker

struct WakerData {
  std::mutex m;
  std::condition_variable cv;
  bool flag = false;
  double oversleep_ns = 0.0;  // learned, as SystemClock._oversleep_ns
};

struct Waker {
  PyObject_HEAD
  WakerData* d;
};

PyObject* waker_new(PyTypeObject* type, PyObject*, PyObject*) {
  PyObject* self = alloc(type);
  if (!self) return nullptr;
  reinterpret_cast<Waker*>(self)->d = new (std::nothrow) WakerData();
  if (!reinterpret_cast<Waker*>(self)->d) {
    Py_DECREF(self);
    return PyErr_NoMemory();
  }
  return self;
}

void waker_dealloc(PyObject* self) {
  delete reinterpret_cast<Waker*>(self)->d;
  dealloc_heap(self);
}

PyObject* waker_set(PyObject* self, PyObject*) {
  WakerData* d = reinterpret_cast<Waker*>(self)->d;
  {
    std::lock_guard<std::mutex> lock(d->m);
    d->flag = true;
  }
  d->cv.notify_all();
  Py_RETURN_NONE;
}

PyObject* waker_clear(PyObject* self, PyObject*) {
  WakerData* d = reinterpret_cast<Waker*>(self)->d;
  std::lock_guard<std::mutex> lock(d->m);
  d->flag = false;
  Py_RETURN_NONE;
}

PyObject* waker_is_set(PyObject* self, PyObject*) {
  WakerData* d = reinterpret_cast<Waker*>(self)->d;
  std::lock_guard<std::mutex> lock(d->m);
  return PyBool_FromLong(d->flag);
}

PyObject* waker_wait(PyObject* self, PyObject* args, PyObject* kwargs) {
  static const char* names[] = {"timeout", nullptr};
  PyObject* timeout = Py_None;
  if (!PyArg_ParseTupleAndKeywords(args, kwargs, "|O", const_cast<char**>(names), &timeout)) return nullptr;
  double seconds = -1.0;
  if (timeout != Py_None) {
    seconds = PyFloat_AsDouble(timeout);
    if (seconds == -1.0 && PyErr_Occurred()) return nullptr;
    if (seconds < 0) seconds = 0;
  }
  WakerData* d = reinterpret_cast<Waker*>(self)->d;
  bool flag;
  Py_BEGIN_ALLOW_THREADS
  {
    std::unique_lock<std::mutex> lock(d->m);
    if (seconds < 0) {
      d->cv.wait(lock, [d] { return d->flag; });
    } else {
      const auto until = std::chrono::steady_clock::now() + std::chrono::nanoseconds(static_cast<i64>(seconds * 1e9));
      d->cv.wait_until(lock, until, [d] { return d->flag; });
    }
    flag = d->flag;
  }
  Py_END_ALLOW_THREADS
  return PyBool_FromLong(flag);
}

// Sleep `remaining` ns on the steady clock, without the GIL: short by the learned overshoot,
// then yield through the rest. Returns true as soon as the waker is set. `again` marks a
// second go at the same target, which must not decay what was learned twice.
bool sleep_steady(WakerData* d, i64 remaining, bool again) {
  const i64 now = steady_ns();
  const i64 deadline = now + remaining;
  std::unique_lock<std::mutex> lock(d->m);
  const i64 lead = std::min(static_cast<i64>(d->oversleep_ns) + kSleepMarginNs, kMaxLeadNs);
  const i64 coarse = remaining - lead;
  if (coarse <= 0) {
    // Too close to sleep, so nothing to measure. Without this decay, a lead longer than the
    // tick period would never shrink and the executor would never sleep again.
    if (!again) d->oversleep_ns *= 0.95;
  } else {
    if (d->cv.wait_for(lock, std::chrono::nanoseconds(coarse), [d] { return d->flag; })) return true;
    double sample = static_cast<double>(std::max<i64>(0, steady_ns() - (now + coarse)));
    sample = std::min(sample, 2 * d->oversleep_ns + kOutlierNs);  // one late wake-up says little
    const double alpha = sample > d->oversleep_ns ? 0.5 : 0.05;  // rise fast, decay slowly
    d->oversleep_ns += alpha * (sample - d->oversleep_ns);
  }
  while (steady_ns() < deadline) {
    if (d->flag) return true;
    lock.unlock();
    yield_cpu();
    lock.lock();
  }
  return d->flag;
}

// SystemClock.sleep_until_ns without the GIL. It goes by time.monotonic_ns(), which can be
// much coarser than the steady clock (15.6 ms steps on Windows before Python 3.13), so it
// checks that clock again before returning and sleeps on if the target is still ahead.
PyObject* waker_sleep_until_ns(PyObject* self, PyObject* arg) {
  const i64 target = PyLong_AsLongLong(arg);
  if (target == -1 && PyErr_Occurred()) return nullptr;
  WakerData* d = reinterpret_cast<Waker*>(self)->d;
  for (bool again = false;; again = true) {
    const i64 now = monotonic_ns();
    if (now == -1 && PyErr_Occurred()) return nullptr;
    if (now >= target) break;
    bool woken;
    Py_BEGIN_ALLOW_THREADS
    woken = sleep_steady(d, target - now, again);
    Py_END_ALLOW_THREADS
    if (woken) break;
  }
  Py_RETURN_NONE;
}

PyMethodDef waker_methods[] = {
  {"set", waker_set, METH_NOARGS, "Wake every waiter."},
  {"clear", waker_clear, METH_NOARGS, "Reset the flag."},
  {"is_set", waker_is_set, METH_NOARGS, "True once set and not cleared."},
  {"wait", reinterpret_cast<PyCFunction>(reinterpret_cast<void (*)(void)>(waker_wait)), METH_VARARGS | METH_KEYWORDS, "Block until set or timeout; return the flag."},
  {"sleep_until_ns", waker_sleep_until_ns, METH_O, "Sleep until a time.monotonic_ns() target, or until set."},
  {nullptr, nullptr, 0, nullptr},
};
PyObject* waker_oversleep(PyObject* self, void*) {
  WakerData* d = reinterpret_cast<Waker*>(self)->d;
  std::lock_guard<std::mutex> lock(d->m);
  return PyFloat_FromDouble(d->oversleep_ns);
}

PyGetSetDef waker_getset[] = {
  {"_oversleep_ns", waker_oversleep, nullptr, "The learned overshoot, as SystemClock._oversleep_ns.", nullptr},
  {nullptr, nullptr, nullptr, nullptr, nullptr},
};
PyType_Slot waker_slots[] = {
  {Py_tp_getset, waker_getset},
  {Py_tp_new, reinterpret_cast<void*>(waker_new)},
  {Py_tp_init, reinterpret_cast<void*>(counter_init)},
  {Py_tp_dealloc, reinterpret_cast<void*>(waker_dealloc)},
  {Py_tp_methods, waker_methods},
  {0, nullptr},
};
PyType_Spec waker_spec = {"nervlynx_core_cpp.Waker", sizeof(Waker), 0, Py_TPFLAGS_DEFAULT, waker_slots};

// ================================================================ Slot

struct Slot {
  PyObject_HEAD
  PyObject* dict;
  PyObject* name;
  PyObject* node;
  PyObject* ctx;
  PyObject* topics;
  PyObject* period_ns;
  PyObject* critical;
  PyObject* stale_after_ns;
  PyObject* handler_hist;
  PyObject* tick_hist;
  PyObject* lateness_hist;
  PyObject* last_ok_ns;
  PyObject* stale;
  PyObject* last_error;
  i64 next_tick_ns;
  i64 ticks;
  i64 handled;
  i64 errors;
  i64 consecutive_errors;
  i64 breaker_open_until_ns;
  i64 breaker_trips;
  i64 overruns;
  i64 missed_ticks;
  i64 skipped;
};

#define SLOT_OBJECTS(X) X(dict) X(name) X(node) X(ctx) X(topics) X(period_ns) X(critical) X(stale_after_ns) X(handler_hist) X(tick_hist) X(lateness_hist) X(last_ok_ns) X(stale) X(last_error)

PyObject* slot_new(PyTypeObject* type, PyObject*, PyObject*) {
  PyObject* self = alloc(type);  // zero-filled
  if (!self) return nullptr;
  auto* s = reinterpret_cast<Slot*>(self);
  s->last_ok_ns = Py_NewRef(Py_None);
  s->stale = Py_NewRef(Py_False);
  s->last_error = Py_NewRef(Py_None);
  return self;
}

int slot_init(PyObject* self, PyObject* args, PyObject* kwargs) {
  static const char* names[] = {"name", "node", "ctx", "topics", "period_ns", "critical", "stale_after_ns", "handler_hist", "tick_hist", "lateness_hist", nullptr};
  PyObject* v[10];
  if (!PyArg_ParseTupleAndKeywords(args, kwargs, "OOOOOOOOOO", const_cast<char**>(names), &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6], &v[7], &v[8], &v[9])) return -1;
  auto* s = reinterpret_cast<Slot*>(self);
  PyObject** fields[] = {&s->name, &s->node, &s->ctx, &s->topics, &s->period_ns, &s->critical, &s->stale_after_ns, &s->handler_hist, &s->tick_hist, &s->lateness_hist};
  for (int i = 0; i < 10; ++i) set_obj(fields[i], v[i]);
  return 0;
}

int slot_traverse(PyObject* self, visitproc visit, void* arg) {
  Py_VISIT(Py_TYPE(self));
  auto* s = reinterpret_cast<Slot*>(self);
#define X(f) Py_VISIT(s->f);
  SLOT_OBJECTS(X)
#undef X
  return 0;
}

int slot_clear(PyObject* self) {
  auto* s = reinterpret_cast<Slot*>(self);
#define X(f) Py_CLEAR(s->f);
  SLOT_OBJECTS(X)
#undef X
  return 0;
}

void slot_dealloc(PyObject* self) {
  PyObject_GC_UnTrack(self);
  slot_clear(self);
  dealloc_heap(self);
}

#define OBJ_MEMBER(T, f) {const_cast<char*>(#f), T_OBJECT, offsetof(T, f), 0, nullptr}
#define INT_MEMBER(T, f) {const_cast<char*>(#f), T_LONGLONG, offsetof(T, f), 0, nullptr}

PyMemberDef slot_members[] = {
  OBJ_MEMBER(Slot, name), OBJ_MEMBER(Slot, node), OBJ_MEMBER(Slot, ctx), OBJ_MEMBER(Slot, topics),
  OBJ_MEMBER(Slot, period_ns), OBJ_MEMBER(Slot, critical), OBJ_MEMBER(Slot, stale_after_ns),
  OBJ_MEMBER(Slot, handler_hist), OBJ_MEMBER(Slot, tick_hist), OBJ_MEMBER(Slot, lateness_hist),
  OBJ_MEMBER(Slot, last_ok_ns), OBJ_MEMBER(Slot, stale), OBJ_MEMBER(Slot, last_error),
  INT_MEMBER(Slot, next_tick_ns), INT_MEMBER(Slot, ticks), INT_MEMBER(Slot, handled), INT_MEMBER(Slot, errors),
  INT_MEMBER(Slot, consecutive_errors), INT_MEMBER(Slot, breaker_open_until_ns), INT_MEMBER(Slot, breaker_trips),
  INT_MEMBER(Slot, overruns), INT_MEMBER(Slot, missed_ticks), INT_MEMBER(Slot, skipped),
  {const_cast<char*>("__dictoffset__"), T_PYSSIZET, offsetof(Slot, dict), READONLY, nullptr},
  {nullptr, 0, 0, 0, nullptr},
};
PyType_Slot slot_slots[] = {
  {Py_tp_new, reinterpret_cast<void*>(slot_new)},
  {Py_tp_init, reinterpret_cast<void*>(slot_init)},
  {Py_tp_dealloc, reinterpret_cast<void*>(slot_dealloc)},
  {Py_tp_traverse, reinterpret_cast<void*>(slot_traverse)},
  {Py_tp_clear, reinterpret_cast<void*>(slot_clear)},
  {Py_tp_members, slot_members},
  {Py_tp_doc, const_cast<char*>("Per-node execution state.")},
  {0, nullptr},
};
PyType_Spec slot_spec = {"nervlynx_core_cpp.Slot", sizeof(Slot), 0, Py_TPFLAGS_DEFAULT | Py_TPFLAGS_HAVE_GC, slot_slots};

// ================================================================ TopicStats

struct TopicStats {
  PyObject_HEAD
  PyObject* latency;
  PyObject* published_counters;  // dict source -> Counter
  PyObject* last_payload;
  PyObject* last_source;
  i64 count;
  i64 dropped;
  i64 conflated;
  i64 recent[kRecentStamps];  // ring buffer of publish times
  int recent_len;
  int recent_head;  // index of the oldest
};

void stats_push(TopicStats* t, i64 stamp) {
  if (t->recent_len < kRecentStamps) {
    t->recent[(t->recent_head + t->recent_len++) % kRecentStamps] = stamp;
  } else {
    t->recent[t->recent_head] = stamp;
    t->recent_head = (t->recent_head + 1) % kRecentStamps;
  }
}

PyObject* stats_new(PyTypeObject* type, PyObject*, PyObject*) {
  PyObject* self = alloc(type);
  if (!self) return nullptr;
  auto* t = reinterpret_cast<TopicStats*>(self);
  t->published_counters = PyDict_New();
  t->last_payload = Py_NewRef(Py_None);
  t->last_source = Py_NewRef(Py_None);
  t->latency = Py_NewRef(Py_None);
  if (!t->published_counters) {
    Py_DECREF(self);
    return nullptr;
  }
  return self;
}

int stats_init(PyObject* self, PyObject* args, PyObject* kwargs) {
  static const char* names[] = {"latency", nullptr};
  PyObject* latency;
  if (!PyArg_ParseTupleAndKeywords(args, kwargs, "O", const_cast<char**>(names), &latency)) return -1;
  set_obj(&reinterpret_cast<TopicStats*>(self)->latency, latency);
  return 0;
}

int stats_traverse(PyObject* self, visitproc visit, void* arg) {
  Py_VISIT(Py_TYPE(self));
  auto* t = reinterpret_cast<TopicStats*>(self);
  Py_VISIT(t->latency);
  Py_VISIT(t->published_counters);
  Py_VISIT(t->last_payload);
  Py_VISIT(t->last_source);
  return 0;
}

int stats_clear(PyObject* self) {
  auto* t = reinterpret_cast<TopicStats*>(self);
  Py_CLEAR(t->latency);
  Py_CLEAR(t->published_counters);
  Py_CLEAR(t->last_payload);
  Py_CLEAR(t->last_source);
  return 0;
}

void stats_dealloc(PyObject* self) {
  PyObject_GC_UnTrack(self);
  stats_clear(self);
  dealloc_heap(self);
}

PyObject* stats_rate_hz(PyObject* self, PyObject* arg) {
  const i64 now = PyLong_AsLongLong(arg);
  if (now == -1 && PyErr_Occurred()) return nullptr;
  const auto* t = reinterpret_cast<TopicStats*>(self);
  auto at = [t](int i) { return t->recent[(t->recent_head + i) % kRecentStamps]; };
  if (t->recent_len < 2 || now - at(t->recent_len - 1) > kRateWindowNs) return PyFloat_FromDouble(0.0);
  const i64 cutoff = now - kRateWindowNs;
  int n = 0;
  i64 first = 0, last = 0;
  for (int i = 0; i < t->recent_len; ++i) {
    const i64 stamp = at(i);
    if (stamp >= cutoff) {
      if (n++ == 0) first = stamp;
      last = stamp;
    }
  }
  if (n < 2) return PyFloat_FromDouble(0.0);
  const i64 span = last - first;
  return PyFloat_FromDouble(span > 0 ? static_cast<double>(n - 1) * 1e9 / static_cast<double>(span) : 0.0);
}

PyObject* stats_recent(PyObject* self, void*) {
  const auto* t = reinterpret_cast<TopicStats*>(self);
  Ref list(PyList_New(t->recent_len));
  if (!list) return nullptr;
  for (int i = 0; i < t->recent_len; ++i) {
    PyObject* v = PyLong_FromLongLong(t->recent[(t->recent_head + i) % kRecentStamps]);
    if (!v || PyList_SetItem(list.get(), i, v) < 0) return nullptr;
  }
  return list.release();
}

PyMethodDef stats_methods[] = {
  {"rate_hz", stats_rate_hz, METH_O, "Messages per second over the last couple of seconds."},
  {nullptr, nullptr, 0, nullptr},
};
PyMemberDef stats_members[] = {
  OBJ_MEMBER(TopicStats, latency), OBJ_MEMBER(TopicStats, published_counters), OBJ_MEMBER(TopicStats, last_payload),
  OBJ_MEMBER(TopicStats, last_source), INT_MEMBER(TopicStats, count), INT_MEMBER(TopicStats, dropped),
  INT_MEMBER(TopicStats, conflated),
  {nullptr, 0, 0, 0, nullptr},
};
PyGetSetDef stats_getset[] = {
  {"recent", stats_recent, nullptr, "Recent publish times, oldest first (a copy).", nullptr},
  {nullptr, nullptr, nullptr, nullptr, nullptr},
};
PyType_Slot stats_slots[] = {
  {Py_tp_new, reinterpret_cast<void*>(stats_new)},
  {Py_tp_init, reinterpret_cast<void*>(stats_init)},
  {Py_tp_dealloc, reinterpret_cast<void*>(stats_dealloc)},
  {Py_tp_traverse, reinterpret_cast<void*>(stats_traverse)},
  {Py_tp_clear, reinterpret_cast<void*>(stats_clear)},
  {Py_tp_methods, stats_methods},
  {Py_tp_members, stats_members},
  {Py_tp_getset, stats_getset},
  {0, nullptr},
};
PyType_Spec stats_spec = {"nervlynx_core_cpp.TopicStats", sizeof(TopicStats), 0, Py_TPFLAGS_DEFAULT | Py_TPFLAGS_HAVE_GC, stats_slots};

// ================================================================ Executor

struct Route {
  PyObject* slot;      // Slot
  PyObject* handler;   // callable, or nullptr for slot.node.on_message
  PyObject* delivered; // Counter
};

struct Source {
  PyObject* source;
  i64 sequence = 0;
  PyObject* counter = nullptr;  // set on first emit
};

// Everything known about one topic, found with a single dict lookup.
struct Entry {
  PyObject* topic;
  PyObject* stats = nullptr;  // TopicStats, created on first use
  PyObject* where = nullptr;  // "on_message(<topic>)", created on first failure
  std::vector<Source> sources;
  std::vector<Route> routes;
  double priority = 100;
  bool latest = false;
  u64 latest_enqueued = 0;
};

struct QItem {
  double priority;
  u64 order;
  PyObject* msg;
  PyObject* trace_id;
  Entry* entry;
};

struct QLater {  // std heap is a max-heap, so "less" means "comes out later"
  bool operator()(const QItem& a, const QItem& b) const {
    return a.priority != b.priority ? a.priority > b.priority : a.order > b.order;
  }
};

struct ExecData {
  std::vector<std::unique_ptr<Entry>> entries;  // pointers stay valid while it grows
  std::vector<QItem> queue;
  std::vector<PyObject*> tick_slots;
};

struct Executor {
  PyObject_HEAD
  ExecData* d;
  PyObject* runtime;
  PyObject* clock;
  PyObject* new_trace_id;
  PyObject* listeners;
  PyObject* topic_priority;
  PyObject* latest_topics;
  PyObject* index;          // topic -> int index into d->entries
  PyObject* trace_origin;   // trace id -> root publish time, insertion ordered
  PyObject* topics;         // topic -> TopicStats
  PyObject* envelope_type;
  PyObject* message_type;
  int native_clock;
  i64 max_queue_size;
  i64 max_hops_per_step;
  i64 hops_left;
  int hop_limit_hit;
  u64 enqueue_counter;
  i64 published;
  i64 delivered;
  i64 dropped;
  i64 conflated;
  i64 hop_limit_events;
  i64 queue_depth_max;
};

#define EXEC_OBJECTS(X) X(runtime) X(clock) X(new_trace_id) X(listeners) X(topic_priority) X(latest_topics) X(index) X(trace_origin) X(topics) X(envelope_type) X(message_type)

Executor* ex(PyObject* o) { return reinterpret_cast<Executor*>(o); }
Slot* sl(PyObject* o) { return reinterpret_cast<Slot*>(o); }

i64 clock_now(Executor* e) {
#ifdef NLX_NATIVE_MONOTONIC
  if (e->native_clock) return monotonic_ns();
#endif
  Ref r(PyObject_CallMethodObjArgs(e->clock, s_monotonic_ns, nullptr));
  if (!r) return -1;
  return PyLong_AsLongLong(r.get());
}
#define NOW_OR_FAIL(var, e, fail)                         \
  const i64 var = clock_now(e);                           \
  if (var == -1 && PyErr_Occurred()) return fail;

PyObject* exec_new(PyTypeObject* type, PyObject*, PyObject*) {
  PyObject* self = alloc(type);
  if (!self) return nullptr;
  ex(self)->d = new (std::nothrow) ExecData();
  if (!ex(self)->d) {
    Py_DECREF(self);
    return PyErr_NoMemory();
  }
  return self;
}

int exec_init(PyObject* self, PyObject* args, PyObject* kwargs) {
  static const char* names[] = {"runtime", "clock", "new_trace_id", "listeners", "topic_priority", "latest_topics", "max_queue_size", "max_hops_per_step", nullptr};
  PyObject *runtime, *clock, *new_trace_id, *listeners, *priority, *latest;
  long long max_queue, max_hops;
  if (!PyArg_ParseTupleAndKeywords(args, kwargs, "OOOOOOLL", const_cast<char**>(names), &runtime, &clock, &new_trace_id, &listeners, &priority, &latest, &max_queue, &max_hops)) return -1;
  if (!PyList_Check(listeners)) {
    PyErr_SetString(PyExc_TypeError, "listeners must be a list (it is shared with the runtime)");
    return -1;
  }
  if (!runtime_types()) return -1;
  PyObject* envelope = py_envelope;
  PyObject* message = py_runtime_message;
  PyObject* system_clock = py_system_clock;
  Ref priority_copy(PyDict_New());
  Ref latest_set(PyFrozenSet_New(latest));
  Ref index(PyDict_New()), origin(PyDict_New()), topics(PyDict_New());
  if (!priority_copy || !latest_set || !index || !origin || !topics) return -1;
  if (PyDict_Update(priority_copy.get(), priority) < 0) return -1;
  Executor* e = ex(self);
  set_obj(&e->runtime, runtime);
  set_obj(&e->clock, clock);
  set_obj(&e->new_trace_id, new_trace_id);
  set_obj(&e->listeners, listeners);
  set_obj(&e->topic_priority, priority_copy.get());
  set_obj(&e->latest_topics, latest_set.get());
  set_obj(&e->index, index.get());
  set_obj(&e->trace_origin, origin.get());
  set_obj(&e->topics, topics.get());
  set_obj(&e->envelope_type, envelope);
  set_obj(&e->message_type, message);
  e->native_clock = reinterpret_cast<PyObject*>(Py_TYPE(clock)) == system_clock;
  e->max_queue_size = max_queue;
  e->max_hops_per_step = max_hops;
  e->hops_left = max_hops;
  return 0;
}

void exec_release_items(ExecData* d) {
  for (auto& q : d->queue) {
    Py_CLEAR(q.msg);
    Py_CLEAR(q.trace_id);
  }
  d->queue.clear();
  for (auto& s : d->tick_slots) Py_CLEAR(s);
  d->tick_slots.clear();
  for (auto& ent : d->entries) {
    Py_CLEAR(ent->topic);
    Py_CLEAR(ent->stats);
    Py_CLEAR(ent->where);
    for (auto& s : ent->sources) {
      Py_CLEAR(s.source);
      Py_CLEAR(s.counter);
    }
    for (auto& r : ent->routes) {
      Py_CLEAR(r.slot);
      Py_CLEAR(r.handler);
      Py_CLEAR(r.delivered);
    }
  }
  d->entries.clear();
}

int exec_traverse(PyObject* self, visitproc visit, void* arg) {
  Py_VISIT(Py_TYPE(self));
  Executor* e = ex(self);
#define X(f) Py_VISIT(e->f);
  EXEC_OBJECTS(X)
#undef X
  if (e->d) {
    for (auto& q : e->d->queue) {
      Py_VISIT(q.msg);
      Py_VISIT(q.trace_id);
    }
    for (auto* s : e->d->tick_slots) Py_VISIT(s);
    for (auto& ent : e->d->entries) {
      Py_VISIT(ent->topic);
      Py_VISIT(ent->stats);
      Py_VISIT(ent->where);
      for (auto& s : ent->sources) {
        Py_VISIT(s.source);
        Py_VISIT(s.counter);
      }
      for (auto& r : ent->routes) {
        Py_VISIT(r.slot);
        Py_VISIT(r.handler);
        Py_VISIT(r.delivered);
      }
    }
  }
  return 0;
}

int exec_clear(PyObject* self) {
  Executor* e = ex(self);
  if (e->d) exec_release_items(e->d);
#define X(f) Py_CLEAR(e->f);
  EXEC_OBJECTS(X)
#undef X
  return 0;
}

void exec_dealloc(PyObject* self) {
  PyObject_GC_UnTrack(self);
  exec_clear(self);
  delete ex(self)->d;
  dealloc_heap(self);
}

// The entry for a topic, created on first use. Borrowed pointer, valid for the executor's life.
Entry* entry_for(Executor* e, PyObject* topic) {
  PyObject* found = PyDict_GetItemWithError(e->index, topic);
  if (found) return e->d->entries[static_cast<size_t>(PyLong_AsSsize_t(found))].get();
  if (PyErr_Occurred()) return nullptr;
  auto ent = std::make_unique<Entry>();
  PyObject* pri = PyDict_GetItemWithError(e->topic_priority, topic);
  if (pri) {
    ent->priority = PyFloat_AsDouble(pri);
    if (ent->priority == -1.0 && PyErr_Occurred()) return nullptr;
  } else if (PyErr_Occurred()) {
    return nullptr;
  }
  const int latest = PySet_Contains(e->latest_topics, topic);
  if (latest < 0) return nullptr;
  ent->latest = latest == 1;
  Ref idx(PyLong_FromSize_t(e->d->entries.size()));
  if (!idx || PyDict_SetItem(e->index, topic, idx.get()) < 0) return nullptr;
  ent->topic = Py_NewRef(topic);
  e->d->entries.push_back(std::move(ent));
  return e->d->entries.back().get();
}

PyObject* stats_for(Executor* e, Entry* ent) {  // borrowed
  if (ent->stats) return ent->stats;
  Ref latency(PyObject_CallMethodObjArgs(e->runtime, s_latency_hist, ent->topic, nullptr));
  if (!latency) return nullptr;
  if (ent->stats) return ent->stats;  // made while the runtime ran Python
  Ref stats(PyObject_CallFunctionObjArgs(reinterpret_cast<PyObject*>(TopicStatsType), latency.get(), nullptr));
  if (!stats || PyDict_SetItem(e->topics, ent->topic, stats.get()) < 0) return nullptr;
  ent->stats = stats.release();
  return ent->stats;
}

Source* source_for(Entry* ent, PyObject* source) {
  for (auto& s : ent->sources)
    if (s.source == source) return &s;
  for (auto& s : ent->sources) {
    const int eq = PyObject_RichCompareBool(s.source, source, Py_EQ);
    if (eq < 0) return nullptr;
    if (eq) return &s;
  }
  ent->sources.push_back(Source{Py_NewRef(source)});
  return &ent->sources.back();
}

PyObject* new_message(Executor* e, Entry* ent, PyObject* source, PyObject* schema, PyObject* payload, PyObject* trace_id) {
  Source* src = source_for(ent, source);
  if (!src) return nullptr;
  const i64 seq = ++src->sequence;
  NOW_OR_FAIL(stamp, e, nullptr);
  Ref seq_obj(PyLong_FromLongLong(seq)), stamp_obj(PyLong_FromLongLong(stamp));
  if (!seq_obj || !stamp_obj) return nullptr;
  Ref envelope(PyObject_CallFunctionObjArgs(e->envelope_type, ent->topic, source, seq_obj.get(), stamp_obj.get(), trace_id, schema, nullptr));
  if (!envelope) return nullptr;
  return PyObject_CallFunctionObjArgs(e->message_type, envelope.get(), payload, nullptr);
}

PyObject* do_emit(Executor* e, PyObject* source, PyObject* topic, PyObject* schema, PyObject* payload, PyObject* trace_id) {
  NOW_OR_FAIL(now, e, nullptr);
  const bool is_root = trace_id == Py_None;
  Ref tid(is_root ? PyObject_CallObject(e->new_trace_id, nullptr) : Py_NewRef(trace_id));
  if (!tid) return nullptr;
  Entry* ent = entry_for(e, topic);
  if (!ent) return nullptr;
  Ref msg(new_message(e, ent, source, schema, payload, tid.get()));
  if (!msg) return nullptr;
  PyObject* stats_obj = stats_for(e, ent);
  if (!stats_obj) return nullptr;
  Ref stats_ref(Py_NewRef(stats_obj));
  auto* stats = reinterpret_cast<TopicStats*>(stats_obj);
  stats->count += 1;
  stats_push(stats, now);
  set_obj(&stats->last_payload, payload);
  set_obj(&stats->last_source, source);
  Source* src = source_for(ent, source);
  if (!src) return nullptr;
  if (!src->counter) {
    Ref counter(PyObject_CallMethodObjArgs(e->runtime, s_published_counter, source, topic, nullptr));
    if (!counter) return nullptr;
    src = source_for(ent, source);  // the call ran Python, which may have added sources
    if (!src || PyDict_SetItem(stats->published_counters, source, counter.get()) < 0) return nullptr;
    if (!src->counter) src->counter = counter.release();
  }
  if (counter_bump(src->counter) < 0) return nullptr;
  e->published += 1;
  if (is_root) {
    Ref stamp(PyLong_FromLongLong(now));
    if (!stamp || PyDict_SetItem(e->trace_origin, tid.get(), stamp.get()) < 0) return nullptr;
    if (PyDict_Size(e->trace_origin) > kTraceOriginCapacity) {
      Py_ssize_t pos = 0;
      PyObject *key, *value;
      if (PyDict_Next(e->trace_origin, &pos, &key, &value)) {
        Ref oldest(Py_NewRef(key));
        if (PyDict_DelItem(e->trace_origin, oldest.get()) < 0) return nullptr;
      }
    }
  } else {
    PyObject* origin = PyDict_GetItemWithError(e->trace_origin, tid.get());
    if (origin) {
      const i64 at = PyLong_AsLongLong(origin);
      if (at == -1 && PyErr_Occurred()) return nullptr;
      if (hist_observe(stats->latency, static_cast<double>(now - at) / 1e9) < 0) return nullptr;
    } else if (PyErr_Occurred()) {
      return nullptr;
    }
  }
  for (Py_ssize_t i = 0; i < PyList_Size(e->listeners); ++i) {  // like a for loop over the live list
    PyObject* listener = PyList_GetItem(e->listeners, i);
    if (!listener) return nullptr;
    Ref keep(Py_NewRef(listener));
    Ref r(PyObject_CallFunctionObjArgs(listener, msg.get(), nullptr));
    if (!r) return nullptr;
  }
  if (static_cast<i64>(e->d->queue.size()) >= e->max_queue_size) {
    stats->dropped += 1;
    e->dropped += 1;
    Ref r(PyObject_CallMethodObjArgs(e->runtime, s_on_backpressure, topic, nullptr));
    if (!r) return nullptr;
    return msg.release();
  }
  e->enqueue_counter += 1;
  if (ent->latest) ent->latest_enqueued = e->enqueue_counter;
  e->d->queue.push_back(QItem{ent->priority, e->enqueue_counter, Py_NewRef(msg.get()), Py_NewRef(tid.get()), ent});
  std::push_heap(e->d->queue.begin(), e->d->queue.end(), QLater{});
  const i64 depth = static_cast<i64>(e->d->queue.size());
  if (depth > e->queue_depth_max) e->queue_depth_max = depth;
  return msg.release();
}

PyObject* exec_emit(PyObject* self, PyObject* const* args, Py_ssize_t nargs) {
  if (nargs != 5) {
    PyErr_SetString(PyExc_TypeError, "emit(source, topic, schema, payload, trace_id)");
    return nullptr;
  }
  return guarded([&] { return do_emit(ex(self), args[0], args[1], args[2], args[3], args[4]); });
}

PyObject* exec_make_message(PyObject* self, PyObject* const* args, Py_ssize_t nargs) {
  if (nargs != 5) {
    PyErr_SetString(PyExc_TypeError, "make_message(source, topic, schema, payload, trace_id)");
    return nullptr;
  }
  return guarded([&]() -> PyObject* {
    Entry* ent = entry_for(ex(self), args[1]);
    if (!ent) return nullptr;
    return new_message(ex(self), ent, args[0], args[2], args[3], args[4]);
  });
}

// Publish each (topic, schema, payload) of a node's output, unpacking as Python's
// `for topic, schema, payload in out` does, errors included.
int emit_outputs(Executor* e, PyObject* source, PyObject* out, PyObject* trace_id) {
  const int truthy = PyObject_IsTrue(out);
  if (truthy <= 0) return truthy;
  Ref it(PyObject_GetIter(out));
  if (!it) return -1;
  while (true) {
    Ref item(PyIter_Next(it.get()));
    if (!item) return PyErr_Occurred() ? -1 : 0;
    PyObject* parts[3];
    Ref holders[3];
    if (PyTuple_Check(item.get()) && PyTuple_Size(item.get()) == 3) {
      for (int i = 0; i < 3; ++i) parts[i] = PyTuple_GetItem(item.get(), i);
    } else {
      Ref inner(PyObject_GetIter(item.get()));
      if (!inner) {
        if (PyErr_ExceptionMatches(PyExc_TypeError)) {
          PyErr_Clear();
          Ref type_name(PyObject_GetAttr(reinterpret_cast<PyObject*>(Py_TYPE(item.get())), s_name));
          if (type_name) PyErr_Format(PyExc_TypeError, "cannot unpack non-iterable %U object", type_name.get());
        }
        return -1;
      }
      int got = 0;
      for (; got < 3; ++got) {
        holders[got].p = PyIter_Next(inner.get());
        if (!holders[got]) break;
        parts[got] = holders[got].get();
      }
      if (got < 3) {
        if (!PyErr_Occurred()) PyErr_Format(PyExc_ValueError, "not enough values to unpack (expected 3, got %d)", got);
        return -1;
      }
      Ref extra(PyIter_Next(inner.get()));
      if (extra) {
        PyErr_SetString(PyExc_ValueError, "too many values to unpack (expected 3)");
        return -1;
      }
      if (PyErr_Occurred()) return -1;
    }
    Ref keep0(Py_NewRef(parts[0])), keep1(Py_NewRef(parts[1])), keep2(Py_NewRef(parts[2]));
    Ref msg(do_emit(e, source, parts[0], parts[1], parts[2], trace_id));
    if (!msg) return -1;
  }
}

int set_current_trace(PyObject* ctx, PyObject* value) { return PyObject_SetAttr(ctx, s_current_trace, value); }

// After a node call raised: hand an Exception to runtime._node_failed, return 0; let any
// other BaseException propagate, return -1 with it set.
int node_raised(Executor* e, PyObject* slot, PyObject* where, bool* propagate) {
  *propagate = !PyErr_ExceptionMatches(PyExc_Exception);
  if (*propagate) return -1;
  PyObject *type, *value, *tb;
  PyErr_Fetch(&type, &value, &tb);
  PyErr_NormalizeException(&type, &value, &tb);
  if (tb) PyException_SetTraceback(value, tb);
  Ref t(type), v(value), b(tb);
  Ref r(PyObject_CallMethodObjArgs(e->runtime, s_node_failed, slot, value, where, nullptr));
  return r ? 0 : -1;
}

// Run `finally` work with any pending exception saved and restored around it. If the
// finally work itself fails, its error wins, as in Python.
template <class F>
int with_saved_error(F&& f) {
  PyObject *type, *value, *tb;
  PyErr_Fetch(&type, &value, &tb);
  const int rc = f();
  if (rc < 0) {
    Py_XDECREF(type);
    Py_XDECREF(value);
    Py_XDECREF(tb);
    return -1;
  }
  PyErr_Restore(type, value, tb);
  return 0;
}

int node_ok(Executor* e, PyObject* slot_obj) {
  Slot* slot = sl(slot_obj);
  NOW_OR_FAIL(now, e, -1);
  Ref stamp(PyLong_FromLongLong(now));
  if (!stamp) return -1;
  set_obj(&slot->last_ok_ns, stamp.get());
  slot->consecutive_errors = 0;
  if (slot->breaker_open_until_ns) {
    slot->breaker_open_until_ns = 0;
    Ref r(PyObject_CallMethodObjArgs(e->runtime, s_node_ok_closed, slot_obj, nullptr));
    if (!r) return -1;
  }
  return 0;
}

i64 dispatch(Executor* e);

// One delivery. Returns -1 with an exception set when it must propagate.
int deliver(Executor* e, const Route& route, PyObject* msg, PyObject* tid, Entry* ent) {
  PyObject* slot_obj = route.slot;
  Slot* slot = sl(slot_obj);
  if (slot->breaker_open_until_ns) {
    NOW_OR_FAIL(now, e, -1);
    if (now < slot->breaker_open_until_ns) {
      slot->skipped += 1;
      Ref r(PyObject_CallMethodObjArgs(e->runtime, s_on_breaker_drop, ent->topic, nullptr));
      return r ? 0 : -1;
    }
  }
  Ref ctx(Py_NewRef(slot->ctx));
  if (set_current_trace(ctx.get(), tid) < 0) return -1;
  const i64 started = steady_ns();
  Ref out;
  if (route.handler) {
    out.p = PyObject_CallFunctionObjArgs(route.handler, msg, nullptr);
  } else {
    Ref node(Py_NewRef(slot->node));
    out.p = PyObject_CallMethodObjArgs(node.get(), s_on_message, msg, ctx.get(), nullptr);
  }
  bool failed = false;
  int rc = 0;
  if (!out) {
    failed = true;
    if (!ent->where) ent->where = PyUnicode_FromFormat("on_message(%S)", ent->topic);
    if (!ent->where) return -1;
    bool propagate;
    rc = node_raised(e, slot_obj, ent->where, &propagate);
  }
  auto finally = [&] {  // ctx._current_trace = None; handler_hist.observe(...)
    if (set_current_trace(ctx.get(), Py_None) < 0) return -1;
    return hist_observe(slot->handler_hist, static_cast<double>(steady_ns() - started) / 1e9);
  };
  if (rc < 0) {
    with_saved_error(finally);
    return -1;
  }
  if (finally() < 0) return -1;
  if (failed) return 0;
  slot->handled += 1;
  e->delivered += 1;
  if (counter_bump(route.delivered) < 0) return -1;
  if (node_ok(e, slot_obj) < 0) return -1;
  return emit_outputs(e, slot->name, out.get(), tid);
}

i64 dispatch(Executor* e) {
  i64 processed = 0;
  auto& q = e->d->queue;
  while (!q.empty()) {
    if (e->hops_left <= 0) {
      if (!e->hop_limit_hit) {
        e->hop_limit_hit = 1;
        e->hop_limit_events += 1;
        Ref r(PyObject_CallMethodObjArgs(e->runtime, s_on_hop_limit, nullptr));
        if (!r) return -1;
      }
      break;
    }
    std::pop_heap(q.begin(), q.end(), QLater{});
    QItem item = q.back();
    q.pop_back();
    Ref msg(item.msg), tid(item.trace_id);  // owned from here
    Entry* ent = item.entry;
    if (ent->latest && item.order != ent->latest_enqueued) {
      PyObject* stats = stats_for(e, ent);
      if (!stats) return -1;
      reinterpret_cast<TopicStats*>(stats)->conflated += 1;
      e->conflated += 1;
      Ref n(PyLong_FromLong(1));
      Ref r(n ? PyObject_CallMethodObjArgs(e->runtime, s_on_conflated, ent->topic, n.get(), nullptr) : nullptr);
      if (!r) return -1;
      continue;
    }
    e->hops_left -= 1;
    processed += 1;
    for (size_t i = 0; i < ent->routes.size(); ++i) {
      const Route r = ent->routes[i];
      Ref ks(Py_NewRef(r.slot)), kh(Py_XNewRef(r.handler)), kd(Py_NewRef(r.delivered));
      if (deliver(e, r, msg.get(), tid.get(), ent) < 0) return -1;
    }
  }
  return processed;
}

i64 run_due_ticks(Executor* e, i64 now) {
  i64 processed = 0;
  for (size_t i = 0; i < e->d->tick_slots.size(); ++i) {
    Ref slot_ref(Py_NewRef(e->d->tick_slots[i]));
    PyObject* slot_obj = slot_ref.get();
    Slot* slot = sl(slot_obj);
    if (now < slot->next_tick_ns) continue;
    i64 period = 0;
    if (slot->period_ns && slot->period_ns != Py_None) {
      period = PyLong_AsLongLong(slot->period_ns);
      if (period == -1 && PyErr_Occurred()) return -1;
    }
    if (period == 0) period = 1;  // `slot.period_ns or 1`
    const i64 lateness = now - slot->next_tick_ns;
    if (lateness >= period) {
      slot->overruns += 1;
      slot->missed_ticks += lateness / period;
      Ref r(PyObject_CallMethodObjArgs(e->runtime, s_on_overrun, slot_obj, nullptr));
      if (!r) return -1;
      slot->next_tick_ns = now + period;
    } else {
      slot->next_tick_ns += period;
    }
    if (slot->lateness_hist && slot->lateness_hist != Py_None) {
      if (hist_observe(slot->lateness_hist, static_cast<double>(lateness) / 1e9) < 0) return -1;
    }
    if (slot->breaker_open_until_ns && now < slot->breaker_open_until_ns) {
      slot->skipped += 1;
      continue;
    }
    Ref ctx(Py_NewRef(slot->ctx)), node(Py_NewRef(slot->node));
    if (set_current_trace(ctx.get(), Py_None) < 0) return -1;
    const i64 started = steady_ns();
    Ref out(PyObject_CallMethodObjArgs(node.get(), s_tick, ctx.get(), nullptr));
    auto finally = [&] {
      if (!slot->tick_hist || slot->tick_hist == Py_None) return 0;
      return hist_observe(slot->tick_hist, static_cast<double>(steady_ns() - started) / 1e9);
    };
    if (!out) {
      bool propagate;
      if (node_raised(e, slot_obj, s_where_tick, &propagate) < 0) {
        with_saved_error(finally);
        return -1;
      }
      if (finally() < 0) return -1;
      continue;
    }
    if (finally() < 0) return -1;
    slot->ticks += 1;
    if (node_ok(e, slot_obj) < 0) return -1;
    if (emit_outputs(e, slot->name, out.get(), Py_None) < 0) return -1;
    const i64 n = dispatch(e);
    if (n < 0) return -1;
    processed += n;
  }
  return processed;
}

PyObject* exec_dispatch(PyObject* self, PyObject*) {
  return guarded([&]() -> PyObject* {
    const i64 n = dispatch(ex(self));
    return n < 0 ? nullptr : PyLong_FromLongLong(n);
  });
}

PyObject* exec_run_due_ticks(PyObject* self, PyObject* arg) {
  const i64 now = PyLong_AsLongLong(arg);
  if (now == -1 && PyErr_Occurred()) return nullptr;
  return guarded([&]() -> PyObject* {
    const i64 n = run_due_ticks(ex(self), now);
    return n < 0 ? nullptr : PyLong_FromLongLong(n);
  });
}

PyObject* exec_begin_step(PyObject* self, PyObject*) {
  ex(self)->hops_left = ex(self)->max_hops_per_step;
  ex(self)->hop_limit_hit = 0;
  Py_RETURN_NONE;
}

PyObject* exec_add_tick_slot(PyObject* self, PyObject* slot) {
  if (Py_TYPE(slot) != SlotType) {
    PyErr_SetString(PyExc_TypeError, "add_tick_slot needs a nervlynx_core_cpp.Slot");
    return nullptr;
  }
  return guarded([&] {
    ex(self)->d->tick_slots.push_back(Py_NewRef(slot));
    Py_RETURN_NONE;
  });
}

PyObject* exec_add_route(PyObject* self, PyObject* args) {
  PyObject *topic, *slot, *handler, *delivered;
  if (!PyArg_ParseTuple(args, "OOOO", &topic, &slot, &handler, &delivered)) return nullptr;
  if (Py_TYPE(slot) != SlotType) {
    PyErr_SetString(PyExc_TypeError, "add_route needs a nervlynx_core_cpp.Slot");
    return nullptr;
  }
  return guarded([&]() -> PyObject* {
    Entry* ent = entry_for(ex(self), topic);
    if (!ent) return nullptr;
    ent->routes.push_back(Route{Py_NewRef(slot), handler == Py_None ? nullptr : Py_NewRef(handler), Py_NewRef(delivered)});
    Py_RETURN_NONE;
  });
}

PyObject* exec_topic_stats(PyObject* self, PyObject* topic) {
  return guarded([&]() -> PyObject* {
    Entry* ent = entry_for(ex(self), topic);
    if (!ent) return nullptr;
    PyObject* stats = stats_for(ex(self), ent);
    return stats ? Py_NewRef(stats) : nullptr;
  });
}

PyObject* exec_next_tick_ns(PyObject* self, PyObject*) {
  const auto& slots = ex(self)->d->tick_slots;
  if (slots.empty()) Py_RETURN_NONE;
  i64 best = sl(slots[0])->next_tick_ns;
  for (auto* s : slots) best = std::min(best, sl(s)->next_tick_ns);
  return PyLong_FromLongLong(best);
}

PyObject* exec_count_conflated(PyObject* self, PyObject* args) {
  PyObject* topic;
  long long n;
  if (!PyArg_ParseTuple(args, "OL", &topic, &n)) return nullptr;
  return guarded([&]() -> PyObject* {
    Executor* e = ex(self);
    Entry* ent = entry_for(e, topic);
    PyObject* stats = ent ? stats_for(e, ent) : nullptr;
    if (!stats) return nullptr;
    reinterpret_cast<TopicStats*>(stats)->conflated += n;
    e->conflated += n;
    Ref count(PyLong_FromLongLong(n));
    if (!count) return nullptr;
    return PyObject_CallMethodObjArgs(e->runtime, s_on_conflated, topic, count.get(), nullptr);
  });
}

PyObject* exec_count_dropped(PyObject* self, PyObject* args) {
  PyObject* topic;
  long long n;
  if (!PyArg_ParseTuple(args, "OL", &topic, &n)) return nullptr;
  return guarded([&]() -> PyObject* {
    Executor* e = ex(self);
    Entry* ent = entry_for(e, topic);
    PyObject* stats = ent ? stats_for(e, ent) : nullptr;
    if (!stats) return nullptr;
    reinterpret_cast<TopicStats*>(stats)->dropped += n;
    e->dropped += n;
    Py_RETURN_NONE;
  });
}

PyObject* exec_queue_depth(PyObject* self, void*) { return PyLong_FromSize_t(ex(self)->d->queue.size()); }

PyMethodDef exec_methods[] = {
  {"emit", reinterpret_cast<PyCFunction>(reinterpret_cast<void (*)(void)>(exec_emit)), METH_FASTCALL, "Publish: count, tell listeners, queue."},
  {"make_message", reinterpret_cast<PyCFunction>(reinterpret_cast<void (*)(void)>(exec_make_message)), METH_FASTCALL, "Stamp a message without queueing it."},
  {"dispatch", exec_dispatch, METH_NOARGS, "Deliver queued messages within the step's hop budget."},
  {"run_due_ticks", exec_run_due_ticks, METH_O, "Tick every due node in registration order."},
  {"begin_step", exec_begin_step, METH_NOARGS, "Reset the hop budget."},
  {"add_tick_slot", exec_add_tick_slot, METH_O, "Register a ticking node."},
  {"add_route", exec_add_route, METH_VARARGS, "Deliver a topic to a slot."},
  {"topic_stats", exec_topic_stats, METH_O, "The TopicStats of a topic, created on first use."},
  {"next_tick_ns", exec_next_tick_ns, METH_NOARGS, "Earliest next tick, or None."},
  {"count_conflated", exec_count_conflated, METH_VARARGS, "Count superseded messages."},
  {"count_dropped", exec_count_dropped, METH_VARARGS, "Count dropped messages."},
  {nullptr, nullptr, 0, nullptr},
};
PyMemberDef exec_members[] = {
  {const_cast<char*>("topics"), T_OBJECT, offsetof(Executor, topics), READONLY, nullptr},
  INT_MEMBER(Executor, published), INT_MEMBER(Executor, delivered), INT_MEMBER(Executor, dropped),
  INT_MEMBER(Executor, conflated), INT_MEMBER(Executor, hop_limit_events), INT_MEMBER(Executor, queue_depth_max),
  {nullptr, 0, 0, 0, nullptr},
};
PyGetSetDef exec_getset[] = {
  {"queue_depth", exec_queue_depth, nullptr, "Messages waiting.", nullptr},
  {nullptr, nullptr, nullptr, nullptr, nullptr},
};
PyType_Slot exec_slots[] = {
  {Py_tp_new, reinterpret_cast<void*>(exec_new)},
  {Py_tp_init, reinterpret_cast<void*>(exec_init)},
  {Py_tp_dealloc, reinterpret_cast<void*>(exec_dealloc)},
  {Py_tp_traverse, reinterpret_cast<void*>(exec_traverse)},
  {Py_tp_clear, reinterpret_cast<void*>(exec_clear)},
  {Py_tp_methods, exec_methods},
  {Py_tp_members, exec_members},
  {Py_tp_getset, exec_getset},
  {Py_tp_doc, const_cast<char*>("Queues messages and calls nodes. Used only on the executor thread.")},
  {0, nullptr},
};
PyType_Spec exec_spec = {"nervlynx_core_cpp.Executor", sizeof(Executor), 0, Py_TPFLAGS_DEFAULT | Py_TPFLAGS_HAVE_GC, exec_slots};

// ================================================================ module

PyModuleDef module_def = {PyModuleDef_HEAD_INIT, "nervlynx_core_cpp", "The NervLynx live runtime's hot path in C++ (core interface 1).", -1, nullptr, nullptr, nullptr, nullptr, nullptr};

bool intern(PyObject** out, const char* text) {
  *out = PyUnicode_InternFromString(text);
  return *out != nullptr;
}

bool add_type(PyObject* module, PyTypeObject** out, PyType_Spec* spec) {
  *out = reinterpret_cast<PyTypeObject*>(PyType_FromSpec(spec));
  if (!*out) return false;
  const char* dot = std::strchr(spec->name, '.');
  return PyModule_AddObjectRef(module, dot + 1, reinterpret_cast<PyObject*>(*out)) == 0;
}

}  // namespace

PyMODINIT_FUNC PyInit_nervlynx_core_cpp(void) {
  Ref module(PyModule_Create(&module_def));
  if (!module) return nullptr;
  Ref time_mod(PyImport_ImportModule("time"));
  if (!time_mod) return nullptr;
  py_monotonic_ns = PyObject_GetAttrString(time_mod.get(), "monotonic_ns");
  if (!py_monotonic_ns) return nullptr;
  if (!intern(&s_tick, "tick") || !intern(&s_on_message, "on_message") || !intern(&s_inc, "inc") ||
      !intern(&s_observe, "observe") || !intern(&s_monotonic_ns, "monotonic_ns") ||
      !intern(&s_current_trace, "_current_trace") || !intern(&s_envelope, "envelope") ||
      !intern(&s_trace_id, "trace_id") || !intern(&s_node_failed, "_node_failed") ||
      !intern(&s_node_ok_closed, "_on_breaker_closed") || !intern(&s_on_overrun, "_on_overrun") ||
      !intern(&s_on_hop_limit, "_on_hop_limit") || !intern(&s_on_breaker_drop, "_on_breaker_drop") ||
      !intern(&s_on_backpressure, "_on_backpressure") || !intern(&s_on_conflated, "_on_conflated") ||
      !intern(&s_latency_hist, "_latency_hist") || !intern(&s_published_counter, "_published_counter") ||
      !intern(&s_where_tick, "tick") || !intern(&s_name, "__name__"))
    return nullptr;
  if (!add_type(module.get(), &CounterType, &counter_spec) || !add_type(module.get(), &GaugeType, &gauge_spec) ||
      !add_type(module.get(), &HistogramType, &histogram_spec) || !add_type(module.get(), &WakerType, &waker_spec) ||
      !add_type(module.get(), &SlotType, &slot_spec) || !add_type(module.get(), &TopicStatsType, &stats_spec) ||
      !add_type(module.get(), &ExecutorType, &exec_spec))
    return nullptr;
  if (PyModule_AddIntConstant(module.get(), "INTERFACE", 1) < 0) return nullptr;
  return module.release();
}
