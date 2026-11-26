"""Example External Humanoid System-2 / ROS 2 Bridge Client for ConnectedMind v2.0.

Demonstrates how an external physical humanoid (e.g., Figure 03 running Helix S2/S1 via ROS 2)
or an external physics simulator (Isaac Sim / MuJoCo) joins the ConnectedMind System 3 fleet,
streams pose telemetry, and executes received SkillDirectiveMsg commands.

Usage (while ConnectedMind server is running on http://127.0.0.1:8000):
    uv run python examples/external_humanoid_node.py
"""

from __future__ import annotations

import math
import time

import httpx

BASE_URL = "http://127.0.0.1:8000"
ROBOT_ID = "FIG03-ROS2-EXT-01"


def main() -> None:
    with httpx.Client(base_url=BASE_URL, timeout=5.0) as client:
        # 1. Register physical / external humanoid with System 3
        reg_payload = {
            "robot_id": ROBOT_ID,
            "model_name": "Figure-03-External",
            "manufacturer": "Figure AI",
            "s2_model": "Helix-S2-Live",
            "capabilities": ["HEAVY_LIFT", "LOGISTICS", "PRECISION"],
            "pose": {"x": 140.0, "y": 240.0, "theta": 0.0},
            "battery_pct": 98.0,
            "payload_kg": 30.0,
        }
        reg = client.post("/api/external/register", json=reg_payload)
        reg.raise_for_status()
        print(f"[S2-NODE] Registered with System 3: {reg.json()['id']}")

        x, y, theta, battery = 140.0, 240.0, 0.0, 98.0

        # 2. Closed-loop S2 <-> S3 control loop (10 Hz)
        for step in range(40):
            resp = client.post(
                "/api/external/telemetry",
                json={
                    "robot_id": ROBOT_ID,
                    "x": x,
                    "y": y,
                    "theta": theta,
                    "battery": battery,
                    "fault": False,
                },
            )
            resp.raise_for_status()
            directive = resp.json()
            action = directive["directive"]
            waypoints = directive["nav_path"]["waypoints"]

            # Follow first MAPF waypoint using local S1 controller
            if waypoints:
                wx, wy = waypoints[0]["x"], waypoints[0]["y"]
                dx, dy = wx - x, wy - y
                dist = math.hypot(dx, dy)
                if dist > 2.0:
                    step_len = min(dist, 8.0)
                    theta = math.atan2(dy, dx)
                    x += (dx / dist) * step_len
                    y += (dy / dist) * step_len
                    battery = max(10.0, battery - 0.05)

            if step % 5 == 0:
                print(
                    f"[S2-NODE] step={step:02d} directive={action:<20s} "
                    f"task={directive['task_id']} squad={directive['squad_id']} "
                    f"pos=({x:.1f},{y:.1f}) wps={len(waypoints)}"
                )
            time.sleep(0.1)


if __name__ == "__main__":
    main()
