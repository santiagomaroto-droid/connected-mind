# ConnectedMind v3.0 — System 3 Collective Architecture Specification

> **Executive Summary:** Today's frontier humanoid robotics stacks (such as Figure AI's **Helix** architecture) excel at single-robot intelligence via a two-tier **System 2 (semantic VLA reasoning, ~7–9 Hz)** + **System 1 (visuomotor whole-body control, ~200 Hz)** loop. Deploying 20, 200, or 1,000+ humanoids simultaneously across factories, AI data centers, semiconductor fabs, or farms requires a third layer above individual VLA policies: **System 3 — the Collective Fleet OS**.

---

## 1. The Three-Tier Humanoid Intelligence Stack (S3 → S2 → S1)

```mermaid
flowchart TD
    G["Natural-Language / Enterprise Mission"] --> HTN["System 3: Multi-Domain Procedural / LLM HTN Compiler + Symbolic Verifier"]
    HTN --> WM["Shared 2.5D Semantic Scene Graph + Walled Occupancy Grid"]
    HTN --> ORCH["System 3: Collective Orchestrator + Hard-Horizon Space-Time MAPF"]
    WM <--> ORCH
    ORCH <-->|"ROS 2 / DDS SkillDirectiveMsg (Hybrid Mode)"| S2A["Robot A · System 2 (VLA / CBBA Peer)"]
    ORCH <-->|"ROS 2 / DDS SkillDirectiveMsg (Hybrid Mode)"| S2B["Robot B · System 2 (VLA / CBBA Peer)"]
    ORCH <-->|"ROS 2 / DDS SkillDirectiveMsg (Hybrid Mode)"| S2C["Robot C · System 2 (VLA / CBBA Peer)"]
    S2A <-->|"Lossy / Partitionable RF Mesh Gossip (CBBA)"| S2B
    S2B <-->|"Lossy / Partitionable RF Mesh Gossip (CBBA)"| S2C
    S2A --> S1A["System 1: 200 Hz Whole-Body & Impedance Grasp Control"]
    S2B --> S1B["System 1: 200 Hz Whole-Body & Impedance Grasp Control"]
    S2C --> S1C["System 1: 200 Hz Whole-Body & Impedance Grasp Control"]
```

---

## 2. Core Engineering Subsystems (v3.0)

### 2.1 Multi-Domain Procedural & LLM HTN Synthesizer + Symbolic Verifier (`connected_mind/htn_planner.py`)
- Supports **6 industrial domains** (`factory`, `datacenter`, `semiconductor`, `agriculture`, `logistics`, `city`) plus **procedural synthesis** for arbitrary natural-language prompts—generating distinct zone topologies, structural wall layouts, physical Bills of Materials (BOM), and HTN dependency graphs.
- Includes `OpenAICompatibleLLMCompiler` (plugs into OpenAI / Gemini / Ollama when `OPENAI_API_KEY` is configured), strictly gated by our **deterministic symbolic safety verifier**:
  1. **DAG Acyclicity Proof** (Kahn's topological sort rejects cyclic task graphs).
  2. **Precondition/Effect Soundness** across the entire topological execution order.
  3. **Occupancy Grid Wall Clearance** for every pickup depot, payload, and target workcell.

### 2.2 Lossy & Partitionable RF Mesh Simulator + CBBA Consensus (`connected_mind/network.py`, `connected_mind/cbba.py`)
Industrial factory wireless is noisy and prone to cloud/router outages. ConnectedMind v3.0 simulates:
- **Configurable RF Packet Loss (`0%`–`65%`)** with distance-based attenuation on every peer-to-peer gossip packet.
- **Split-Brain Network Partitions (`x = 600`):** Physically blocks all RF packets between West and East factory islands. Each island independently reaches local CBBA consensus (`Choi, Brunet & How, MIT IEEE TRO`), keeps executing local work, and cleanly converges without duplicate task execution when islands re-merge.

### 2.3 Hard-Horizon Space-Time A* MAPF (`connected_mind/mapf.py`)
- Two-pass Prioritized Space-Time A* over a walled `OccupancyGrid2D`:
  - **Pass 1 (Hard Exclusion):** Strictly forbids vertex collisions and head-on edge swaps inside the near-horizon reservation window (`t <= 5`), eliminating doorway head-on deadlocks.
  - **Pass 2 (Graceful Fallback):** Soft reservation penalties only when completely boxed in by dense crowds.
- Paired with a stall-detection deadlock watchdog and dynamic collective-perception grid updates.

### 2.4 Coupled Rigid-Body Cooperative Transport & Impedance Load-Sharing (`connected_mind/orchestrator.py`)
Heavy industrial payloads (`120 kg STEEL_BEAM`, `140 kg SERVER_RACK`, `150 kg LITHO_MODULE`, `130 kg MED_POD`) follow a 3-stage physical protocol:
1. **`STAGING_PICKUP`:** $K$ capable humanoids navigate via MAPF to symmetric grasp anchors around the payload in the depot.
2. **`RIGID_TRANSPORT`:** Barrier sync locks all $K$ humanoids to the rigid payload moving through factory corridors while tracking live **load per robot (kg)**, **imbalance ratio**, and **internal shear/tension wrench (N)** induced by turning and load factor.
3. **Impedance Safe-Hold Brake Invariant:** If *any* carrying humanoid faults mid-corridor, System 1/3 immediately engages a damped safe-hold brake at the payload's exact physical corridor pose, broadcasts a `RECOVERY` event, dispatches a replacement unit to the open grasp slot, and resumes transport cleanly.

### 2.5 Interactive 3D Digital Twin & ROS 2 Bridge (`web/twin3d.js`, `connected_mind/ros2_bridge.py`)
- **Zero-Dependency 3D Digital Twin** (interactive 360° orbit, pitch, zoom, extruded 3D factory walls, rising 3D steel framing per zone, articulated bipedal humanoids carrying lifted 3D beams, 3D parabolic CBBA radio arcs, and 3D split-brain partition curtains) with instant toggle to the 2D MAPF Engineering Radar.
- **ROS 2 / DDS-Aligned Gateway:** Typed `RobotStateMsg` and `SkillDirectiveMsg` contracts (`GET /api/ros2/schemas`) ready to bridge external ROS 2, NVIDIA Isaac Sim, MuJoCo, or real physical humanoids (`examples/external_humanoid_node.py`).

---

## 3. Honest Current Boundaries & Next Research Milestones

To keep this engineering specification transparent for robotics reviewers:
- **Kinematics vs. Full 3D Rigid-Body Dynamics:** Our v3.0 engine models 2.5D rigid-body load sharing and internal wrench estimates in real time up to 500 robots (30+ Hz in Python); full whole-body contact-rich bipedal dynamics (ZMP/MPC footstep stabilization under external beam disturbances) belongs in System 1 inside MuJoCo / NVIDIA Isaac Lab, bridged via our `ROS2FleetBridge`.
- **Multi-Robot Tight-Corridor Optimality:** Prioritized Space-Time A* with hard near-horizon exclusion scales linearly to 500+ units in real time, trading theoretical global makespan optimality (full Conflict-Based Search) for bounded real-time control latency.
