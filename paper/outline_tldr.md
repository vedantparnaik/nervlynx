# NervLynx Paper TL;DR Flow

This is the one-stop quick view of the paper. Full draft: `paper/paper_draft.md`.

## Status (2026-08-03)

**Proofed + results filled.** Canonical dataset: `e2e_car_run_20260523_214800`.  
Locked: Independent Researcher, arXiv first, then **IEEE RA-L**.  
Commit freeze: `cb05877df590d3a90bb52303400a08a2834d1e10`.

## 1) One-line pitch

NervLynx is an open, modular robotics runtime that turns ad-hoc robot pipelines into typed, observable, recoverable execution graphs — validated on CI and a Raspberry Pi car.

## 2) Problem

- Ad-hoc scripts → schema drift, weak lifecycle, poor replay/observability.
- Hard to move from demo to production-style ops confidence.

## 3) Core idea

Contract-governed runtime graph + ops controls (watchdog/supervisor/checkpoint/chaos) + observability (trace/metrics/dashboard) + plugin/YAML extensibility.

## 4) Contributions

1. Contract-first deterministic + async runtime.
2. Plugin + YAML graph composition.
3. Ops toolkit (supervise, health, checkpoint, chaos, metrics/dashboard).
4. Python + C++ path with CI + on-vehicle Pi evaluation.

## 5) Architecture

`Sensor Ingest -> Perception/Fusion -> Planning -> Actuation -> Uplink/Alert`

Layers: Contracts → Runtime → Transport → Plugins/Graph → Ops → Security → Replay.

## 6) Key results (canonical run)

| Item | Value |
| --- | --- |
| Motor window | ~300.11 s, duty 0.45, 300 events |
| Wheel F/R balance | FL 38/38, FR 38/38, RL 37/37, RR 37/37 |
| Smoke matrix | 5/5 PASS (+ surveillance PASS) |
| Deterministic replay | 100% match (3 events) |
| On-Pi throughput | 13,194.54 msg/s (5k loops, avg 0.2274 ms) |
| Trace e2e | 0.126 ms (3 msgs) |
| Health samples | 30 metrics + 30 stats; `/health` OK |
| Chaos | drop/mutate 0.2/0.2 → 3 messages |

## 7) Venue + resume

- Target: **IEEE RA-L**
- Pre-submit resume line: *Manuscript in preparation, planned submission to IEEE RA-L, 2026.*
- Post-submit: *Submitted to IEEE RA-L, under review, 2026.*

## 8) Remaining before submit

- [ ] You review claims/wording
- [ ] Freeze git commit hash
- [ ] Optional: arXiv post
- [ ] RA-L formatting / PaperCept upload
- [ ] LaTeX only when you ask
