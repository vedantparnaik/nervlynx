"""The runtime's hot path in pure Python: what a native core replaces.

This module is the reference for the interface in docs/NATIVE_CORE.md. `robot_core.core`
picks it, or a compiled module with the same names, when NervLynx starts. Only counting,
queueing, and calling nodes live here. Every safety decision (faults, breakers, e-stop,
liveness, stalls) stays in `robot_core.live`, reached through the runtime's `_on_*` methods.
"""

from __future__ import annotations

import bisect
import heapq
import math
import random
import threading
import time
from collections import deque
from typing import Any, Callable, Iterable

from robot_core.runtime import Envelope, RuntimeMessage

_RATE_WINDOW_NS = 2_000_000_000
_TRACE_ORIGIN_CAPACITY = 8192

def _quantile(sorted_values: list[float], q: float) -> float | None:
  if not sorted_values:
    return None
  idx = min(len(sorted_values) - 1, max(0, math.ceil(q * len(sorted_values)) - 1))
  return sorted_values[idx]


class Counter:
  __slots__ = ("_lock", "value")

  def __init__(self) -> None:
    self._lock = threading.Lock()
    self.value = 0.0

  def inc(self, amount: float = 1.0) -> None:
    with self._lock:
      self.value += amount


class Gauge:
  __slots__ = ("value",)

  def __init__(self) -> None:
    self.value: float = 0.0

  def set(self, value: float) -> None:
    self.value = value


class Histogram:
  """Prometheus-style cumulative buckets plus sample windows for quantiles.

  Quantiles (p50/p90/p95/p99) come from a uniform reservoir over the histogram's whole
  lifetime; the `recent_*` fields come from the last `recent_window` observations.
  """

  def __init__(
    self,
    buckets: Iterable[float] | None = None,
    *,
    reservoir_size: int = 4096,
    recent_window: int = 256,
  ) -> None:
    if buckets is None:
      from robot_core.core import LATENCY_BUCKETS_S as buckets  # here, because core imports this module
    self.buckets = tuple(sorted(float(b) for b in buckets))
    self._lock = threading.Lock()
    self._bucket_counts = [0] * (len(self.buckets) + 1)
    self._reservoir: list[float] = []
    self._reservoir_size = reservoir_size
    self._recent: deque[float] = deque(maxlen=recent_window)
    self._rng = random.Random(0x5EED)
    self.count = 0
    self.sum = 0.0
    self.min = math.inf
    self.max = -math.inf

  def observe(self, value: float) -> None:
    with self._lock:
      self._bucket_counts[bisect.bisect_left(self.buckets, value)] += 1
      self.count += 1
      self.sum += value
      if value < self.min:
        self.min = value
      if value > self.max:
        self.max = value
      self._recent.append(value)
      if len(self._reservoir) < self._reservoir_size:
        self._reservoir.append(value)
      else:
        slot = self._rng.randrange(self.count)
        if slot < self._reservoir_size:
          self._reservoir[slot] = value

  def prometheus_snapshot(self) -> tuple[list[tuple[float, int]], float, int]:
    with self._lock:
      counts = list(self._bucket_counts)
      total, count = self.sum, self.count
    cumulative: list[tuple[float, int]] = []
    running = 0
    for bound, n in zip(self.buckets + (math.inf,), counts):
      running += n
      cumulative.append((bound, running))
    return cumulative, total, count

  def summary(self) -> dict[str, Any]:
    with self._lock:
      sample = sorted(self._reservoir)
      recent = sorted(self._recent)
      count, total, lo, hi = self.count, self.sum, self.min, self.max
    if count == 0:
      return {
        "count": 0,
        "mean": None,
        "min": None,
        "max": None,
        "p50": None,
        "p90": None,
        "p95": None,
        "p99": None,
        "recent_p50": None,
        "recent_p95": None,
        "recent_max": None,
      }
    return {
      "count": count,
      "mean": total / count,
      "min": lo,
      "max": hi,
      "p50": _quantile(sample, 0.50),
      "p90": _quantile(sample, 0.90),
      "p95": _quantile(sample, 0.95),
      "p99": _quantile(sample, 0.99),
      "recent_p50": _quantile(recent, 0.50),
      "recent_p95": _quantile(recent, 0.95),
      "recent_max": recent[-1] if recent else None,
    }


# Wakes the executor's sleep from any thread. A native Waker also has
# `sleep_until_ns(target_ns)`, which SystemClock uses when it is there.
Waker = threading.Event


class Slot:
  """Per-node execution state."""

  def __init__(
    self,
    name: str,
    node: Any,
    ctx: Any,
    topics: tuple[str, ...],
    period_ns: int | None,
    critical: bool,
    stale_after_ns: int | None,
    handler_hist: Histogram,
    tick_hist: Histogram | None,
    lateness_hist: Histogram | None,
  ) -> None:
    self.name = name
    self.node = node
    self.ctx = ctx
    self.topics = topics
    self.period_ns = period_ns
    self.critical = critical
    self.stale_after_ns = stale_after_ns
    self.handler_hist = handler_hist
    self.tick_hist = tick_hist
    self.lateness_hist = lateness_hist
    self.next_tick_ns = 0
    self.ticks = 0
    self.handled = 0
    self.errors = 0
    self.consecutive_errors = 0
    self.breaker_open_until_ns = 0
    self.breaker_trips = 0
    self.overruns = 0
    self.missed_ticks = 0
    self.skipped = 0
    self.last_ok_ns: int | None = None
    self.stale = False
    self.last_error: str | None = None


class TopicStats:
  def __init__(self, latency: Histogram) -> None:
    self.count = 0
    self.dropped = 0
    self.conflated = 0
    self.recent: deque[int] = deque(maxlen=256)
    self.latency = latency
    self.published_counters: dict[str, Counter] = {}
    self.last_payload: dict[str, Any] | None = None
    self.last_source: str | None = None

  def rate_hz(self, now_ns: int) -> float:
    """Messages per second over the last couple of seconds (0 once the topic goes quiet)."""
    stamps = self.recent
    if len(stamps) < 2 or now_ns - stamps[-1] > _RATE_WINDOW_NS:
      return 0.0
    cutoff = now_ns - _RATE_WINDOW_NS
    in_window = [t for t in stamps if t >= cutoff]
    if len(in_window) < 2:
      return 0.0
    span = in_window[-1] - in_window[0]
    return (len(in_window) - 1) * 1e9 / span if span > 0 else 0.0


class Executor:
  """Queues messages and calls nodes. Used only on the executor thread.

  Nodes may call back into `emit` while `dispatch` or `run_due_ticks` is running.
  """

  def __init__(
    self,
    runtime: Any,
    clock: Any,
    new_trace_id: Callable[[], str],
    listeners: list[Callable[[RuntimeMessage], None]],
    topic_priority: dict[str, int],
    latest_topics: Iterable[str],
    max_queue_size: int,
    max_hops_per_step: int,
  ) -> None:
    self._runtime = runtime
    self._clock = clock
    self._new_trace_id = new_trace_id
    self._listeners = listeners
    self._topic_priority = dict(topic_priority)
    self._latest_topics = frozenset(latest_topics)
    self._latest_enqueued: dict[str, int] = {}
    self._max_queue_size = max_queue_size
    self._max_hops_per_step = max_hops_per_step
    self._hops_left = max_hops_per_step
    self._hop_limit_hit = False
    self._queue: list[tuple[int, int, RuntimeMessage]] = []
    self._enqueue_counter = 0
    self._sequences: dict[tuple[str, str], int] = {}
    self._trace_origin: dict[str, int] = {}
    self._tick_slots: list[Slot] = []
    self._routes: dict[str, list[tuple[Slot, Callable[..., Any] | None, Counter]]] = {}
    self.topics: dict[str, TopicStats] = {}
    self.published = 0
    self.delivered = 0
    self.dropped = 0
    self.conflated = 0
    self.hop_limit_events = 0
    self.queue_depth_max = 0

  @property
  def queue_depth(self) -> int:
    return len(self._queue)

  def add_tick_slot(self, slot: Slot) -> None:
    self._tick_slots.append(slot)

  def add_route(self, topic: str, slot: Slot, handler: Callable[..., Any] | None, delivered: Counter) -> None:
    """Deliver `topic` to `handler(msg)`, or to `slot.node.on_message(msg, slot.ctx)` when it is None."""
    self._routes.setdefault(topic, []).append((slot, handler, delivered))

  def topic_stats(self, topic: str) -> TopicStats:
    stats = self.topics.get(topic)
    if stats is None:
      stats = self.topics[topic] = TopicStats(self._runtime._latency_hist(topic))
    return stats

  def next_tick_ns(self) -> int | None:
    if not self._tick_slots:
      return None
    return min(slot.next_tick_ns for slot in self._tick_slots)

  def begin_step(self) -> None:
    self._hops_left = self._max_hops_per_step
    self._hop_limit_hit = False

  def make_message(self, source: str, topic: str, schema: str, payload: dict[str, Any], trace_id: str) -> RuntimeMessage:
    """Stamp a message with the time and its (source, topic) sequence number, without queueing it."""
    key = (source, topic)
    seq = self._sequences[key] = self._sequences.get(key, 0) + 1
    return RuntimeMessage(Envelope(topic, source, seq, self._clock.monotonic_ns(), trace_id, schema), payload)

  def emit(self, source: str, topic: str, schema: str, payload: dict[str, Any], trace_id: str | None) -> RuntimeMessage:
    """Publish: count the message, tell the listeners, and queue it. A None trace starts a new one."""
    now = self._clock.monotonic_ns()
    is_root = trace_id is None
    tid = self._new_trace_id() if trace_id is None else trace_id
    msg = self.make_message(source, topic, schema, payload, tid)
    stats = self.topic_stats(topic)
    stats.count += 1
    stats.recent.append(now)
    stats.last_payload = payload
    stats.last_source = source
    counter = stats.published_counters.get(source)
    if counter is None:
      counter = stats.published_counters[source] = self._runtime._published_counter(source, topic)
    counter.inc()
    self.published += 1
    if is_root:
      self._trace_origin[tid] = now
      if len(self._trace_origin) > _TRACE_ORIGIN_CAPACITY:
        del self._trace_origin[next(iter(self._trace_origin))]
    else:
      origin = self._trace_origin.get(tid)
      if origin is not None:
        stats.latency.observe((now - origin) / 1e9)
    for listener in self._listeners:
      listener(msg)
    if len(self._queue) >= self._max_queue_size:
      stats.dropped += 1
      self.dropped += 1
      self._runtime._on_backpressure(topic)
      return msg
    self._enqueue_counter += 1
    if topic in self._latest_topics:
      self._latest_enqueued[topic] = self._enqueue_counter
    heapq.heappush(self._queue, (self._topic_priority.get(topic, 100), self._enqueue_counter, msg))
    if len(self._queue) > self.queue_depth_max:
      self.queue_depth_max = len(self._queue)
    return msg

  def count_conflated(self, topic: str, n: int) -> None:
    self.topic_stats(topic).conflated += n
    self.conflated += n
    self._runtime._on_conflated(topic, n)

  def count_dropped(self, topic: str, n: int) -> None:
    self.topic_stats(topic).dropped += n
    self.dropped += n

  def run_due_ticks(self, now: int) -> int:
    """Tick every due node in registration order, dispatching each one's outputs right away."""
    processed = 0
    for slot in self._tick_slots:
      if now < slot.next_tick_ns:
        continue
      period = slot.period_ns or 1
      lateness = now - slot.next_tick_ns
      if lateness >= period:
        slot.overruns += 1
        slot.missed_ticks += lateness // period
        self._runtime._on_overrun(slot)
        slot.next_tick_ns = now + period
      else:
        slot.next_tick_ns += period
      if slot.lateness_hist is not None:
        slot.lateness_hist.observe(lateness / 1e9)
      if slot.breaker_open_until_ns and now < slot.breaker_open_until_ns:
        slot.skipped += 1
        continue
      slot.ctx._current_trace = None
      started = time.perf_counter_ns()
      try:
        out = slot.node.tick(slot.ctx)
      except Exception as exc:
        self._runtime._node_failed(slot, exc, "tick")
        continue
      finally:
        if slot.tick_hist is not None:
          slot.tick_hist.observe((time.perf_counter_ns() - started) / 1e9)
      slot.ticks += 1
      self._node_ok(slot)
      if out:
        for topic, schema, payload in out:
          self.emit(slot.name, topic, schema, payload, None)
      processed += self.dispatch()
    return processed

  def dispatch(self) -> int:
    """Deliver queued messages until the queue empties or the step's hop budget runs out."""
    processed = 0
    while self._queue:
      if self._hops_left <= 0:
        if not self._hop_limit_hit:
          self._hop_limit_hit = True
          self.hop_limit_events += 1
          self._runtime._on_hop_limit()
        break
      _, counter, msg = heapq.heappop(self._queue)
      topic = msg.envelope.topic
      if topic in self._latest_topics and counter != self._latest_enqueued.get(topic):
        self.count_conflated(topic, 1)
        continue
      self._hops_left -= 1
      processed += 1
      for slot, handler, delivered in self._routes.get(topic, ()):
        self._deliver(slot, handler, delivered, msg)
    return processed

  def _deliver(self, slot: Slot, handler: Callable[..., Any] | None, delivered: Counter, msg: RuntimeMessage) -> None:
    topic = msg.envelope.topic
    if slot.breaker_open_until_ns and self._clock.monotonic_ns() < slot.breaker_open_until_ns:
      slot.skipped += 1
      self._runtime._on_breaker_drop(topic)
      return
    slot.ctx._current_trace = msg.envelope.trace_id
    started = time.perf_counter_ns()
    try:
      out = handler(msg) if handler is not None else slot.node.on_message(msg, slot.ctx)
    except Exception as exc:
      self._runtime._node_failed(slot, exc, f"on_message({topic})")
      return
    finally:
      slot.ctx._current_trace = None
      slot.handler_hist.observe((time.perf_counter_ns() - started) / 1e9)
    slot.handled += 1
    self.delivered += 1
    delivered.inc()
    self._node_ok(slot)
    if out:
      for out_topic, schema, payload in out:
        self.emit(slot.name, out_topic, schema, payload, msg.envelope.trace_id)

  def _node_ok(self, slot: Slot) -> None:
    slot.last_ok_ns = self._clock.monotonic_ns()
    slot.consecutive_errors = 0
    if slot.breaker_open_until_ns:
      slot.breaker_open_until_ns = 0
      self._runtime._on_breaker_closed(slot)
