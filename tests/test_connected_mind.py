from __future__ import annotations

import time

import pytest
from fastapi.testclient import TestClient

from connected_mind.engine import ConnectedMindEngine
from connected_mind.htn_planner import HTNPlanValidationError, HTNStrategicPlanner
from connected_mind.models import Capability, CoordinationMode, RobotStatus, TaskStatus
from connected_mind.ros2_bridge import Pose2DMsg, RobotStateMsg
from connected_mind.server import app


def test_htn_factory_completes_with_rigid_body_transport_and_wrench_physics() -> None:
    eng = ConnectedMindEngine(seed=7)
    eng.load_mission(preset_id="factory", fleet_size=24, mode=CoordinationMode.HYBRID_S3)
    eng.speed_multiplier = 2.0

    assert len(eng.world.walls) >= 6
    assert len(eng.world.payloads) >= 6

    p2_tasks = [t for t in eng.orchestrator.tasks.values() if t.phase == 2]
    assert p2_tasks and all(t.status == TaskStatus.LOCKED for t in p2_tasks)

    for _ in range(4500):
        eng.step(0.05)
        if eng.mission_completed:
            break

    m = eng.get_metrics()
    assert eng.mission_completed, f"Factory did not finish: progress={m['overall_progress']}"
    assert m["payloads_delivered"] >= 6
    assert m["rigid_transports"] >= 3
    assert m["max_wrench_n"] > 0.0
    assert "plant_certified_1" in eng.world.world_predicates


def test_lossy_cbba_mesh_35pct_packet_loss_completes_mission() -> None:
    eng = ConnectedMindEngine(seed=13)
    eng.load_mission(
        preset_id="datacenter",
        fleet_size=36,
        mode=CoordinationMode.DECENTRALIZED_CBBA,
        packet_loss=0.35,
    )
    eng.speed_multiplier = 2.0

    for _ in range(4800):
        eng.step(0.05)
        if eng.mission_completed:
            break

    m = eng.get_metrics()
    assert eng.mission_completed, f"Lossy CBBA mesh did not finish: progress={m['overall_progress']}"
    assert m["cbba_rounds"] > 0
    assert m["network"]["packets_dropped"] > 0
    assert m["network"]["delivery_pct"] < 95.0


def test_split_brain_partition_blocks_and_merges_cleanly() -> None:
    eng = ConnectedMindEngine(seed=19)
    eng.load_mission(
        preset_id="factory",
        fleet_size=40,
        mode=CoordinationMode.DECENTRALIZED_CBBA,
        partition_active=True,
    )
    eng.speed_multiplier = 2.0

    for _ in range(180):
        eng.step(0.05)

    mid = eng.get_metrics()
    assert mid["network"]["partition_active"] is True
    assert mid["cbba_rounds"] > 0

    # Re-unify islands and run to 100% completion
    eng.toggle_network_partition()
    assert eng.network.island_merges == 1

    for _ in range(4500):
        eng.step(0.05)
        if eng.mission_completed:
            break
    assert eng.mission_completed


def test_procedural_multi_domain_synthesis_creates_distinct_floorplans() -> None:
    planner = HTNStrategicPlanner(llm_compiler=None)
    p_dc = planner.build_plan(fleet_size=40, custom_objective="Construir un centro de datos IA con refrigeración líquida")
    p_ag = planner.build_plan(fleet_size=40, custom_objective="Montar una granja vertical hidropónica solar")
    p_ship = planner.build_plan(fleet_size=40, custom_objective="Construir un astillero de drones submarinos")

    assert any("GPU" in z.name for z in p_dc.zones)
    assert any("Hidropónico" in z.name for z in p_ag.zones)
    assert any("Astillero" in z.name for z in p_ship.zones)
    # Distinct wall layouts across domains
    dc_walls = [(w.x, w.y, w.width, w.height) for w in p_dc.walls]
    ag_walls = [(w.x, w.y, w.width, w.height) for w in p_ag.walls]
    assert dc_walls != ag_walls


def test_htn_symbolic_validator_rejects_cyclic_graph() -> None:
    planner = HTNStrategicPlanner(llm_compiler=None)
    plan = planner.build_plan(preset_id="semiconductor", fleet_size=20)
    plan.tasks[0].dependencies.append(plan.tasks[1].id)
    plan.tasks[1].dependencies.append(plan.tasks[0].id)
    with pytest.raises(HTNPlanValidationError):
        planner._validate_and_finalize(plan)


def test_500_robots_scale_and_hard_mapf_performance() -> None:
    eng = ConnectedMindEngine(seed=11)
    eng.load_mission(preset_id="factory", fleet_size=500)
    assert len(eng.robots) == 500

    t0 = time.perf_counter()
    for _ in range(50):
        eng.step(0.05)
    avg_tick_ms = ((time.perf_counter() - t0) * 1000.0) / 50.0

    assert avg_tick_ms < 55.0, f"500-robot hard MAPF tick too slow: {avg_tick_ms:.2f}ms"
    frame = eng.get_compact_frame()
    assert len(frame["robots"]) == 500
    assert frame["metrics"]["mapf_plans"] > 0


def test_collective_perception_updates_mapf_occupancy_grid() -> None:
    eng = ConnectedMindEngine(seed=5)
    eng.load_mission(preset_id="factory", fleet_size=40)

    sample_robot = next(iter(eng.robots.values()))
    obs = eng.add_obstacle(sample_robot.x + 18.0, sample_robot.y + 12.0, radius=32.0, immediate=False)
    assert not obs.discovered

    eng.step(0.05)
    assert obs.discovered is True
    ocx, ocy = eng.world.grid.to_cell(obs.x, obs.y)
    assert eng.world.grid.is_blocked(ocx, ocy)


def test_ros2_bridge_and_v3_network_endpoints() -> None:
    with TestClient(app) as client:
        r_schema = client.get("/api/ros2/schemas")
        assert r_schema.status_code == 200
        assert "SkillDirectiveMsg" in r_schema.json()["schemas"]

        r_reg = client.post(
            "/api/external/register",
            json=RobotStateMsg(
                robot_id="FIG03-EXT-99",
                model_name="Figure-03",
                manufacturer="Figure AI",
                s2_model="Helix-S2",
                capabilities=[Capability.HEAVY_LIFT.value, Capability.LOGISTICS.value],
                pose=Pose2DMsg(x=140.0, y=220.0, theta=0.0),
                battery_pct=96.0,
            ).model_dump(),
        )
        assert r_reg.status_code == 200

        r_loss = client.post("/api/network/packet-loss", json={"rate": 0.25})
        assert r_loss.status_code == 200
        assert r_loss.json()["network"]["packet_loss_rate"] == 0.25

        r_part = client.post("/api/network/partition")
        assert r_part.status_code == 200
        assert r_part.json()["network"]["partition_active"] is True
        assert r_part.json()["cloud_online"] is False

        r_lang = client.post("/api/control/language", json={"lang": "en"})
        assert r_lang.status_code == 200
        r_en_mis = client.post("/api/mission", json={"preset_id": "datacenter", "fleet_size": 40, "lang": "en"})
        assert r_en_mis.status_code == 200
        assert "AI Hyperscale Data Center" in r_en_mis.json()["mission"]["title"]
        assert any("Liquid Cooling Plant" in z["name"] for z in r_en_mis.json()["zones"])

        # Restore partition, packet loss & language
        client.post("/api/network/partition")
        client.post("/api/network/packet-loss", json={"rate": 0.0})
        client.post("/api/control/cloud-outage")
        client.post("/api/control/language", json={"lang": "es"})
