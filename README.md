# ConnectedMind v3.0 · System 3 Collective OS & 3D Digital Twin for Humanoid Fleets

**ConnectedMind** is a distributed multi-robot collective intelligence platform (**System 3**) engineered to orchestrate **20 to 500+ heterogeneous humanoid robots** above single-robot VLA stacks (e.g., **System 2 + System 1** architectures like Helix).

> *"Single-robot VLA policies solve how one humanoid manipulates the world. System 3 solves how 500 humanoids build a gigafactory, an AI data center, or a semiconductor fab together—through real walls, carrying shared rigid payloads, surviving 30% packet loss, split-brain network partitions, and total cloud outages."*

---

## Key Capabilities (v3.0)

- **Interactive 3D Digital Twin + 2D MAPF Radar ([`web/twin3d.js`](web/twin3d.js)):** Zero-dependency real-time 3D perspective viewer with 360° orbit/zoom, extruded structural walls, rising 3D zone steel framing, articulated bipedal humanoids carrying lifted 3D steel beams/GPU racks, 3D parabolic CBBA mesh arcs, and 3D split-brain partition curtains.
- **Multi-Domain Procedural & Optional LLM HTN Synthesizer ([`htn_planner.py`](connected_mind/htn_planner.py)):** 6 industrial domains (*Gigafactory*, *AI Data Center*, *Semiconductor EUV Cleanroom*, *Vertical Agritech*, *Corporate Logistics*, *Emergency Hospital Campus*) plus dynamic procedural/LLM synthesis for arbitrary objectives—strictly verified by our deterministic symbolic validator (DAG acyclicity, precondition soundness, wall clearance).
- **Lossy & Split-Brain RF Mesh + CBBA Consensus ([`network.py`](connected_mind/network.py), [`cbba.py`](connected_mind/cbba.py)):** MIT *Consensus-Based Bundle Algorithm* running over simulated RF packet loss (`0–50%`) and live **Split-Brain Island Partitions** (West/East isolated islands that coordinate locally and re-merge cleanly without task duplication).
- **Hard-Horizon Space-Time A* MAPF ([`mapf.py`](connected_mind/mapf.py)):** Two-pass collision-free navigation through walled industrial doorways with vertex and edge-swap reservation tables + deadlock watchdog.
- **Coupled Rigid-Body Transport & Impedance Safe-Hold Physics ([`orchestrator.py`](connected_mind/orchestrator.py)):** Squads of 3–5 humanoids physically carry 120–150 kg rigid payloads through corridors with live load-per-robot and internal wrench (N) telemetry + automatic impedance braking on mid-corridor faults.
- **ROS 2 / DDS-Aligned Bridge & SDK ([`ros2_bridge.py`](connected_mind/ros2_bridge.py), [`examples/external_humanoid_node.py`](examples/external_humanoid_node.py)):** Typed `RobotStateMsg` / `SkillDirectiveMsg` contracts (`GET /api/ros2/schemas`) ready to integrate ROS 2, NVIDIA Isaac Sim, MuJoCo, or physical humanoids.

## Engineering Whitepaper & Reproducible Benchmarks

- **Architecture Specification (S3 → S2 → S1):** [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md)
- **Quantitative Benchmark Report:** [`docs/BENCHMARKS.md`](docs/BENCHMARKS.md)

## Quick Start

```bash
uv sync
uv run uvicorn connected_mind.server:app --host 127.0.0.1 --port 8000
```

Open **`http://127.0.0.1:8000`** (defaults to the **3D Digital Twin**; click `🗺️ 2D` anytime for the MAPF Radar).

## Run Tests & Reproducible Benchmarks

```bash
uv run pytest -v
uv run python benchmarks/run_benchmarks.py
```
