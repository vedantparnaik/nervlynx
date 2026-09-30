# NervLynx: A Contract-First Runtime Framework for Reliable and Observable Robotics Pipelines

> Status: author-proofed markdown draft (2026-08-03). Next: arXiv PDF packaging, then IEEE RA-L submission.

## Metadata

- Authors: Vedant Parnaik
- Affiliations: Independent Researcher, Los Angeles, California, USA
- Contact: vedantparnaik@gmail.com
- Target venue: IEEE Robotics and Automation Letters (RA-L)
- Preprint plan: arXiv first, then RA-L
- Manuscript type: Journal letter (system / software paper)
- Code commit at draft freeze: `cb05877df590d3a90bb52303400a08a2834d1e10` (package v0.2.0)

## Abstract

Modern robot software stacks often evolve from fast prototypes into fragile operational pathways without strict data contracts, lifecycle supervision, replayable diagnostics, or consistent operational controls. We present NervLynx, an open modular runtime framework that structures robot pipelines as contract-governed execution graphs with built-in observability and resilience primitives. NervLynx combines deterministic and asynchronous execution modes, plugin-discoverable graph composition, topic-level contract validation, trace-first debugging, checkpoint-based recovery, and operational supervision. The framework provides both a Python runtime and a C++ reference runtime path, with reproducibility and performance checks integrated into continuous integration workflows.

We evaluate NervLynx on a Raspberry Pi–based four-motor car platform and in software validation workflows. In the primary end-to-end hardware session (`e2e_car_run_20260523_214800`), the system completed a ~300 s actuation window with balanced forward/reverse motor command events across all four wheels (300 total events), periodic `/health` OK sampling (30 metrics and 30 stats snapshots), a smoke-matrix pass rate of 5/5 plus surveillance smoke PASS, deterministic replay match (3/3 events), and on-device reference-pipeline throughput of 13,194.54 msg/s over 5,000 loops (average loop 0.2274 ms; traced peak memory ~0.0025 MB). We discuss trade-offs in transport trust assumptions, plugin privilege boundaries, and deployment hardening requirements. The results suggest that a contract-first runtime can reduce integration ambiguity and improve operational confidence when moving from prototype scripts toward more structured robot software systems.

## 1. Introduction

Robotics software teams routinely ship features under real-time and integration pressure. In practice, this creates systems where sensing, planning, actuation, and telemetry are connected by loosely specified message flows, ad-hoc orchestration, and environment-specific scripts. These systems may work in demos yet fail under sustained operation due to hidden schema drift, weak lifecycle handling, and limited traceability.

NervLynx addresses this gap by framing robotics pipelines as explicitly wired runtime graphs with typed contracts, lifecycle-aware execution, and observability as first-class requirements. Rather than treating instrumentation and fault handling as bolt-ons, NervLynx embeds them into runtime primitives, including liveness watchdogs, startup dependency supervision, backpressure fault surfacing, replay tooling, and checkpoint recovery paths.

This paper makes the following contributions:

1. A contract-first runtime architecture for robotics pipelines with deterministic and asynchronous execution modes.
2. An extensible plugin and graph composition model using entry-point discovery and YAML-based wiring.
3. An operational toolkit integrating supervision, liveness checks, checkpointing, controlled chaos injection, and metrics/dashboard endpoints.
4. A cross-runtime implementation and validation strategy spanning Python and C++, with CI-backed reproducibility checks and an on-vehicle Raspberry Pi evaluation.

## 2. Background and Motivation

Prototype-first robotics development is efficient early on but commonly incurs technical debt:

- Message schema changes propagate silently across nodes.
- Runtime failures are hard to localize without end-to-end correlation.
- Startup ordering and component dependencies are encoded informally.
- Recovery semantics are inconsistent across failure classes.
- Performance regressions appear late without baseline-aware checks.

Production robotics requires stronger guarantees than ad-hoc scripting can easily provide. NervLynx is motivated by the need for a reusable runtime core where correctness and operations visibility are default properties, not optional integrations.

## 3. System Overview

NervLynx organizes execution into layered runtime concerns:

### 3.1 Contracts layer

Topic payload requirements and type expectations are defined as explicit contracts. This allows schema validation at boundaries and supports compatibility checks as contracts evolve.

### 3.2 Runtime layer

Two execution paths are provided:

- `PipelineRuntime`: deterministic, priority-aware in-process execution.
- `AsyncPipelineRuntime`: event-loop-based concurrent execution for asynchronous workloads.

Backpressure events are surfaced as explicit runtime faults for operator visibility and handling.

### 3.3 Transport layer

- `InMemoryTransport` for low-latency local testing and same-process flows.
- `ZmqJsonTransport` for local multi-process communication over ZeroMQ.

### 3.4 Plugins and graph composition

Sensor and processing nodes are discovered via entry points and wired through YAML graph configurations. This supports reusable profile-driven deployments and modular extension.

### 3.5 Operations and observability

- `RuntimeSupervisor` enforces dependency-aware startup and shutdown.
- `HealthWatchdog` detects stale or non-responsive nodes.
- `CheckpointStore` persists node state snapshots for recovery.
- `ChaosConfig` enables controlled fault injection.
- Trace, metrics, and dashboard endpoints support post-hoc and live diagnostics.

### 3.6 Security baseline

NervLynx includes payload signing/verification and topic-level access policy checks. The current threat model treats graph configs as trusted operator input and assumes external deployment hardening for transport security and host isolation.

## 4. Detailed Design

### 4.1 Dataflow and metadata propagation

Messages are carried in envelopes that include operational metadata (`topic`, `source`, `sequence`, `monotonic_time_ns`, `schema`, `trace_id`). The persistent `trace_id` enables cross-stage diagnostics and timeline reconstruction.

### 4.2 Failure handling model

The runtime explicitly models failures in:

- Liveness (stale node updates),
- Flow control (queue/backpressure conditions),
- Dependency startup ordering,
- Transient message integrity failures (via security checks).

Rather than suppressing these signals, the system emits actionable runtime fault states for test and operations workflows.

### 4.3 Recovery path

Checkpoint snapshots provide restart continuity for selected nodes. Recovery semantics are designed for pipeline-level resilience experiments and are paired with chaos-pass tooling to validate behavior under injected drop/mutate disturbances.

### 4.4 Extensibility and packaging

NervLynx exposes CLI entry points and plugin extension hooks. A scaffold command (`nervlynx init`) and reference graph packs support rapid authoring of robot-specific runtime profiles.

## 5. Implementation

NervLynx is implemented as a modular Python package (`nervlynx`, requiring Python >= 3.10) with optional developer/test dependencies and CLI tools (`robot-core`, `shuttle-stack`, `nervlynx`). Package version used in the reported car session: **0.2.0**.

The repository includes:

- `robot_core`: runtime primitives, contracts, transport, observability, CLI.
- `cpp_core`: C++ runtime reference and smoke tests.
- `shuttle`: reference fixed-route stack demonstrating shared runtime patterns.
- `deploy`: deployment profiles and scripts.
- `benchmarks`: runtime performance and deterministic replay checks.

CI validates:

- Python tests on 3.10/3.11/3.12,
- smoke matrix and contracts checks,
- contracts code generation,
- config-driven graph execution,
- chaos pass and distributed demo,
- deterministic replay fixture check,
- benchmark regression threshold enforcement,
- C++ configure/build/smoke/ctest workflows.

## 6. Evaluation Methodology

### 6.1 Research questions

RQ1: Can a contract-first runtime support functional confidence and integration discipline in representative robot pipelines?

RQ2: Does deterministic replay and trace instrumentation provide reproducible debugging signals?

RQ3: Can throughput performance be characterized under edge (on-vehicle) hardware and compared against release baselines?

RQ4: Do built-in operational controls (watchdog, supervisor, chaos, and related tooling) provide actionable resilience validation paths on a physical robot platform?

### 6.2 Experimental setup

- **Platform:** Raspberry Pi–based four-motor car with dual TB6612 motor drivers (front axle TB1, rear axle TB2), shared common ground with battery negative, PWM duty 0.45 during actuation.
- **Software:** NervLynx v0.2.0 (`robot-core` CLI), metrics on port 9108, dashboard on port 9120.
- **Canonical run ID:** `e2e_car_run_20260523_214800` (primary citation dataset).
- **Workload:** reference runtime pipeline + smoke matrix + chaos pass + deterministic replay + concurrent motor actuation (~5 min) with periodic endpoint sampling.
- **Benchmark loops:** 5,000.
- **Baseline reference (CI class):** `benchmarks/baselines/reference_runtime_v0.2.0.json` (ubuntu-latest / Python 3.11; 54,000 msg/s). On-Pi throughput is reported separately as edge performance, not as a same-hardware regression failure.

### 6.3 Metrics

- Functional pass/fail counts by pipeline check class.
- Deterministic replay equivalence against expected fixture.
- Throughput and latency summary from benchmark outputs.
- Observability sampling (`/metrics`, `/health`, `/stats`).
- Motor command-event balance (forward/reverse per wheel).
- Behavior under chaos scenarios.

### 6.4 Reporting protocol

For each metric class, we report:

1. absolute measured values from the canonical run,
2. pass/fail outcome where applicable,
3. baseline-relative context (CI desktop vs Pi edge),
4. notable limitations and mitigation notes.

## 7. Results

All primary results below are from canonical run `e2e_car_run_20260523_214800` unless noted. Artifact root: research handoff `nervlynx_research_handoff_2026-05-23/data/logs/e2e_car_run_20260523_214800/`.

### 7.1 Functional reliability

| Check | Outcome |
| --- | --- |
| Smoke surveillance | PASS (6 messages) |
| Smoke matrix overall | PASS |
| Smoke matrix: nominal | PASS (6 msgs) |
| Smoke matrix: gps_loss | PASS (6 msgs) |
| Smoke matrix: camera_drop | PASS (6 msgs) |
| Smoke matrix: imu_fault | PASS (6 msgs) |
| Smoke matrix: wifi_low | PASS (6 msgs) |
| Dashboard `/health` samples | OK across sampled window (30 stats / 30 metrics samples) |

**Primary functional checks:** surveillance smoke PASS and smoke-matrix 5/5 PASS (overall PASS). Periodic dashboard health samples returned OK during the capture window.

### 7.2 Replay reproducibility

Deterministic replay completed successfully:

- Output: `deterministic_replay_ok events=3`
- Match rate: **100%** against expected seeded fixture (no mismatches observed).

Trace inspection of the reference example run reported:

- Topics: `sensors.raw`, `perception.state`, `control.intent` (count=1 each)
- End-to-end latency for the seed flow: **0.126 ms** (3 messages)

### 7.3 Performance characterization

On-device reference runtime benchmark (Pi, 5,000 loops):

| Metric | Value |
| --- | --- |
| messages | 15,000 |
| elapsed_s | 1.1368 |
| msg_per_s | **13,194.54** |
| avg_loop_ms | 0.2274 |
| peak_mem_mb (traced) | ~0.0025 |

CI-class baseline (`reference_runtime_v0.2.0`, ubuntu-latest Python 3.11) reports 54,000 msg/s. The Pi result is lower in absolute throughput, which is expected under edge hardware constraints and is presented as **on-vehicle performance characterization**, not as a same-host CI regression failure.

Prometheus metrics observed during the session include `nervlynx_boot_total` and `nervlynx_uptime_seconds` (latest sampled uptime ≈ 91.85 s during the metrics-server window).

### 7.4 Hardware co-execution (motor actuation)

During the same ~5-minute session:

| Field | Value |
| --- | --- |
| Motor window duration | 300.11 s |
| PWM duty | 0.45 |
| Step period | 1.0 s |
| Total motor command events | 300 |
| FL (TB1 A) F/R | 38 / 38 |
| FR (TB1 B) F/R | 38 / 38 |
| RL (TB2 A) F/R | 37 / 37 |
| RR (TB2 B) F/R | 37 / 37 |

Front and rear axles both produced balanced forward/reverse **command** counts, indicating dual-driver actuation ran successfully alongside NervLynx observability capture. These counts reflect commanded events, not independently measured wheel RPM or ground-truth odometry.

### 7.5 Resilience behavior

Chaos pass with drop/mutate probabilities of **0.2 / 0.2** completed and produced `chaos_trace_messages=3`. A checkpoint CLI path (`checkpoint-demo`) is available for node state save/load; the reported car session emphasizes chaos, smoke, and replay as primary resilience evidence rather than a full checkpoint recovery stress study.

## 8. Discussion

NervLynx demonstrates a practical shift from script-centric orchestration toward runtime-governed pipeline engineering. The contract-first framing reduces ambiguity at data boundaries and improves diagnosability through consistent metadata and trace propagation.

The Raspberry Pi car evaluation shows that NervLynx observability and validation tooling can run concurrently with real motor control during a multi-minute actuation session. Absolute throughput on Pi is lower than CI desktop baselines; this is an expected edge-compute trade-off and does not contradict the CI regression gate used on same-class runners.

Operational primitives in NervLynx are not a substitute for full deployment platform hardening. Trust assumptions around plugin privilege, protected transport environments, and trusted config inputs remain important constraints. Teams adopting NervLynx in production should integrate TLS/authenticated transport, secret management, and process-level isolation according to deployment risk.

## 9. Limitations

- Current transport assumptions require external hardening for hostile network contexts.
- Threat model is baseline-level and not a full system safety/security certification.
- Primary hardware results center on one canonical Pi car session; broader hardware diversity and closed-loop sensing (encoders/IMU fusion) remain future work.
- Motor metrics are command-event counts, not encoder-verified motion measurements.
- Front/rear diagnostic runs from the same day are incomplete and are treated as debugging evidence only.
- Camera raw streams were intentionally excluded from the transferred artifact set; only camera log text is retained.
- Cross-process persistence and richer contract evolution workflows are active roadmap directions.

## 10. Conclusion

This work presents NervLynx as a modular runtime framework that combines contracts, execution control, resilience primitives, and observability into a unified robotics pipeline architecture. Software validation and an on-vehicle Raspberry Pi evaluation indicate that such runtime structuring can support reliability-oriented development and reproducible diagnostics without sacrificing extensibility. Future work will expand transport hardening, persistence strategies, richer vehicle-state metrics, and contract governance depth.

## Funding

This work is self-funded.

## Conflict of interest

The author declares no known competing financial or non-financial interests.

## Data and code availability

The codebase is publicly available at [https://github.com/vedantparnaik/nervlynx](https://github.com/vedantparnaik/nervlynx). Experiment artifacts for the primary run `e2e_car_run_20260523_214800` are archived in the research handoff package `nervlynx_research_handoff_2026-05-23` (metrics samples, smoke/chaos/replay/benchmark outputs, motor summary, and e2e report). Draft freeze commit: `cb05877df590d3a90bb52303400a08a2834d1e10`.

## Reproducibility Appendix

- Primary run ID: `e2e_car_run_20260523_214800`
- Package version recorded in run: `0.2.0`
- Git commit freeze: `cb05877df590d3a90bb52303400a08a2834d1e10`
- Archive paths:
  - Benchmark: `.../e2e_car_run_20260523_214800/benchmark_runtime.json`
  - Replay: `.../e2e_car_run_20260523_214800/replay_actual_trace.jsonl` + `deterministic_replay.out`
  - Smoke/chaos: `smoke_matrix.out`, `smoke_surveillance.out`, `chaos_pass.out`
  - Motor: `motor_summary.json`, `e2e_report.json`
  - Manifest: `capture_manifest.json`
- [ ] Include CI run URLs for multi-Python / C++ matrix at camera-ready time
- Exact command families used: `serve-metrics`, `dashboard-demo`, `run-example`, `inspect-trace`, `smoke-surveillance`, `smoke-matrix`, `chaos-pass`, `benchmark_runtime.py`, `check_deterministic_replay.py`, plus motor actuation harness

## Venue and submission strategy (locked)

1. Proofed markdown draft (this document).
2. Package PDF and post **arXiv preprint first**.
3. Submit to **IEEE Robotics and Automation Letters (RA-L)** (rolling submissions).
4. Optionally pursue a workshop short version after RA-L submission.

## Resume-safe status lines

- Now (pre-arXiv): `Parnaik, V. "NervLynx: A Contract-First Runtime Framework for Reliable and Observable Robotics Pipelines." Manuscript in preparation; arXiv preprint planned, IEEE RA-L submission planned, 2026.`
- After arXiv: `Parnaik, V. "NervLynx: A Contract-First Runtime Framework for Reliable and Observable Robotics Pipelines." arXiv preprint arXiv:[ID], 2026.`
- After RA-L submit: `Parnaik, V. "NervLynx: A Contract-First Runtime Framework for Reliable and Observable Robotics Pipelines." arXiv:[ID], submitted to IEEE Robotics and Automation Letters (RA-L), under review, 2026.`

## References (working draft)

1. Quigley, M., Gerkey, B., Conley, K., Faust, J., Foote, T., Leibs, J., Berger, E., Wheeler, R., and Ng, A. Y. "ROS: an Open-Source Robot Operating System." ICRA Workshop on Open Source Software, 2009.

2. Macenski, S., Foote, T., Gerkey, B., Lalancette, C., and Woodall, W. "Robot Operating System 2: Design, architecture, and uses in the wild." *Science Robotics*, 7(66), 2022.

3. Sigelman, B. H., Barroso, L. A., Burrows, M., Stephenson, P., Plakal, M., Beaver, D., Jaspan, S., and Shanbhag, C. "Dapper, a Large-Scale Distributed Systems Tracing Infrastructure." Google Technical Report, 2010.

4. Chandy, K. M., and Lamport, L. "Distributed Snapshots: Determining Global States of Distributed Systems." *ACM Transactions on Computer Systems*, 3(1):63-75, 1985.

5. Basiri, A., Behnam, N., de Rooij, R., Hochstein, L., Kosewski, L., Reynolds, J., and Rosenthal, C. "Chaos Engineering." *IEEE Software*, 33(3):35-41, 2016.

6. Apache Software Foundation. "Apache Avro Specification." https://avro.apache.org/docs/current/specification/ (accessed 2026-05-18).

7. Confluent. "Schema Evolution and Compatibility." https://docs.confluent.io/platform/current/schema-registry/fundamentals/schema-evolution.html (accessed 2026-05-18).

8. Hintjens, P. "ZeroMQ: Messaging for Many Applications." O'Reilly Media, 2013.

9. OpenTelemetry Authors. "OpenTelemetry Specification." https://opentelemetry.io/docs/specs/ (accessed 2026-05-18).

10. Kleppmann, M. *Designing Data-Intensive Applications: The Big Ideas Behind Reliable, Scalable, and Maintainable Systems.* O'Reilly Media, 2017.
