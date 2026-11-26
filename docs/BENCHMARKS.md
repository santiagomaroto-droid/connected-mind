# ConnectedMind v3.0 — Reproducible Quantitative Benchmarks

All results below were measured directly by executing `uv run python benchmarks/run_benchmarks.py` (fixed seed `42`, walled occupancy grids, hard-horizon Space-Time MAPF, physical rigid-body load-sharing physics, and lossy/partitioned RF mesh simulation).

## 1. End-to-End Mission Performance & Distributed Stress Tests

| Domain | Fleet | Mode | Stress Condition | Done | Makespan (s) | Payloads (Rigid) | MAPF Avoided (Hard) | CBBA Rounds | RF Deliv. | Peak Wrench (N) | Recoveries |
|---|---:|---|---|---:|---:|---|---:|---:|---:|---:|---:|
| `factory` | 40 | `GREEDY_BASELINE` | Nominal | YES | 79.9 | 18 (9) | 0 (0) | 0 | 100% | 330N | 0 |
| `factory` | 40 | `HYBRID_S3` | Nominal | YES | 69.9 | 18 (9) | 201 (139) | 0 | 100% | 330N | 0 |
| `factory` | 40 | `DECENTRALIZED_CBBA` | Nominal | YES | 70.9 | 18 (9) | 241 (144) | 72 | 100% | 330N | 0 |
| `factory` | 40 | `DECENTRALIZED_CBBA` | 30% RF Loss | YES | 70.9 | 18 (9) | 241 (144) | 108 | 70% | 330N | 0 |
| `factory` | 40 | `DECENTRALIZED_CBBA` | Split-Brain | YES | 69.3 | 18 (9) | 181 (137) | 72 | 98% | 330N | 0 |
| `factory` | 40 | `HYBRID_S3` | 15% Fault | YES | 72.7 | 18 (9) | 265 (150) | 0 | 100% | 412N | 6 |
| `factory` | 120 | `GREEDY_BASELINE` | Nominal | YES | 81.3 | 27 (14) | 0 (0) | 0 | 100% | 330N | 0 |
| `factory` | 120 | `HYBRID_S3` | Nominal | YES | 65.9 | 27 (14) | 455 (309) | 0 | 100% | 330N | 0 |
| `datacenter` | 60 | `HYBRID_S3` | Nominal | YES | 69.3 | 18 (9) | 171 (134) | 0 | 100% | 385N | 0 |
| `semiconductor` | 60 | `DECENTRALIZED_CBBA` | 25% RF Loss | YES | 67.9 | 18 (9) | 352 (199) | 108 | 75% | 412N | 0 |

### Key Measured Takeaways
- **System 3 + Hard-Horizon MAPF Speedup:** Reduced Gigafactory makespan by **12.5%** at 40 robots (`69.9s` vs `79.9s`) and **18.9%** at 120 robots (`65.9s` vs `81.3s`), applying **309** hard near-horizon collision exclusions.
- **30% RF Packet Loss Survival (`DECENTRALIZED_CBBA`):** Even with the cloud completely offline and **30% random packet drops**, peer-to-peer CBBA converged and completed **100%** of the factory in `70.9s` (`70%` packet delivery).
- **Split-Brain Partition & Merge Survival:** Slicing the factory RF mesh into isolated West/East islands (`188` blocked cross-island packets) and re-unifying mid-mission still achieved **100%** mission completion in `69.3s` with zero duplicated tasks.
- **15% Sudden Fleet Failure + Impedance Braking:** Triggered **6** recoveries and **2** rigid-body impedance safe-hold brakes (peak damped wrench `412N`), completing **100%** in `72.7s`.
- **Multi-Industry Generalization:** Completed `datacenter` (140 kg GPU racks, `69.3s`) and `semiconductor` EUV cleanroom under 25% RF packet loss (150 kg lithography modules, `67.9s`).

## 2. Real-Time Computational Scalability (20 → 500 Humanoid Robots)

| Fleet Size | Avg Tick Latency (ms) | Sustainable Rate (Hz) | MAPF Plans | Conflicts Avoided (Hard) |
|---:|---:|---:|---:|---:|
| 20 | 0.636 ms | 1572.0 Hz | 6 | 2 (2) |
| 60 | 1.349 ms | 741.4 Hz | 12 | 99 (75) |
| 200 | 7.749 ms | 129.1 Hz | 24 | 357 (224) |
| 500 | 22.034 ms | 45.4 Hz | 30 | 627 (395) |

## Reproduce

```bash
uv run python benchmarks/run_benchmarks.py
```
