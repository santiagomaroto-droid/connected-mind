# Outreach & Submission Kit — Figure AI / Frontier Humanoid Fleet Teams

## 1. How to Record the 45-Second Demo Video (Zero Effort)

1. Start ConnectedMind locally:
   ```bash
   uv run uvicorn connected_mind.server:app --host 127.0.0.1 --port 8000
   ```
2. Open `http://127.0.0.1:8000` in full-screen (1920×1080 or 1440×900).
3. Click **`EN`** in the top bar so all UI labels, KPIs, and 3D banners are in crisp English.
4. Start your screen recorder (OBS / Windows Game Bar `Win+Alt+R`) and click **`🎬 45s Auto-Demo`**.
   - **0–12s:** 200 humanoids building an AI Hyperscale Data Center in 3D, carrying 140 kg GPU racks with live force-sharing telemetry (`140kg · 35kg/bot · N`) while orbiting smoothly.
   - **12–24s:** Automatic **Split-Brain RF Partition** + **25% Packet Loss** — crimson 3D RF curtain + purple 3D parabolic CBBA mesh arcs appear while West & East islands continue independently without a cloud server.
   - **24–34s:** Automatic **10% Sudden Fleet Fault** — impedance safe-hold brake & autonomous replacement dispatch.
   - **34–45s:** Automatic **RF Island Re-Unification** + **Hot-Scaling to 500 Humanoids**.

---

## 2. Technical Email Template (English — Direct, Humble, No Hype)

**Subject:** Open-Source "System 3" Fleet OS Prototype (CBBA + Space-Time MAPF above S2/S1) — 45s Demo

Hi [Name / Figure Fleet Engineering Team],

I've been following Figure's work on Helix and the System 2 / System 1 split for single-robot VLA control. As humanoid fleets scale from individual units to 50, 200, or 500+ humanoids operating concurrently in a single facility, I became fascinated by the layer right above S2/S1: **System 3 (Collective Fleet OS)** — specifically how fleets survive cloud outages, RF packet loss, split-brain partitions, tight corridors, and multi-robot rigid-body transport.

I built an open-source research prototype and benchmark suite (**ConnectedMind v3.0**) to explore this layer:
- **GitHub Repo:** `<YOUR_GITHUB_URL>`
- **45s Live 3D Digital Twin Clip:** `<YOUR_VIDEO_LINK>`

**What is implemented & benchmarked (`uv run python benchmarks/run_benchmarks.py`):**
- **System 3 → S2 → S1 Architecture** with typed ROS 2 / DDS-aligned schemas (`GET /api/ros2/schemas`) and an external S2 node SDK ready to bridge Isaac Lab / MuJoCo / ROS 2.
- **Hard-Horizon Space-Time A* MAPF** on walled multi-industry floorplans (**-18.9% makespan** vs. greedy baseline at 120 humanoids; **45.4 Hz** tick rate at 500 humanoids).
- **MIT CBBA Decentralized Mesh Consensus** tested under **30% RF packet loss** and **Split-Brain West/East RF partitions** (100% mission completion with cloud completely offline).
- **Coupled Rigid-Body Transport & Impedance Safe-Hold Invariant** (120–150 kg shared payloads with mid-corridor fault braking and automatic squad replacement).

I know this is a fleet-level 2.5D/3D orchestration prototype (not whole-body contact dynamics), and I documented those exact boundaries honestly in `docs/ARCHITECTURE.md`. I'd genuinely value any technical feedback from your fleet/systems team—or the chance to discuss how this thinking could contribute to Figure's fleet-scale roadmap.

Best regards,
[Your Name]
[GitHub / LinkedIn]

---

## 3. Short LinkedIn / X DM Version

Hi [Name] — huge fan of Figure's S2/S1 work on Helix. I've been building an open-source **"System 3" Fleet OS** prototype for coordinating 20–500+ humanoids above S2/S1 (hard-horizon Space-Time MAPF, MIT CBBA surviving 30% RF loss + split-brain cloud outages, coupled rigid-body transport, ROS 2 schemas, and a 3D Digital Twin).

Here's a 45s clip + reproducible benchmarks: `<LINK>`. Would love any candid critique from someone actually building humanoid fleets!

---

## 4. Publishing Cleanly to GitHub

```bash
git init
git add .
git commit -m "ConnectedMind v3.0: System 3 Collective OS, 3D Digital Twin, CBBA Mesh & Space-Time MAPF"
git branch -M main
git remote add origin https://github.com/<YOUR_USER>/connected-mind.git
git push -u origin main
```
