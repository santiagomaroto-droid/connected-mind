from __future__ import annotations

import math
import random
from typing import Any

from connected_mind.adapters import SimulatedHumanoidAdapter
from connected_mind.event_bus import CollectiveEventBus
from connected_mind.htn_planner import HTNStrategicPlanner, MissionPlan
from connected_mind.models import (
    ROBOT_ARCHETYPES,
    STATUS_CODE,
    CoordinationMode,
    Obstacle,
    Robot,
    RobotStatus,
    TaskStatus,
)
from connected_mind.network import MeshNetworkSimulator
from connected_mind.orchestrator import FleetOrchestrator
from connected_mind.ros2_bridge import ROS2FleetBridge
from connected_mind.world_model import SharedWorldModel


class ConnectedMindEngine:
    """System 3 Collective Intelligence Engine orchestrating 20 to 500+ humanoid robots."""

    def __init__(self, seed: int = 42) -> None:
        self._rng = random.Random(seed)
        self.bus = CollectiveEventBus(max_history=300)
        self.world = SharedWorldModel(width=1200.0, height=800.0)
        self.network = MeshNetworkSimulator(seed=seed + 17, partition_x=600.0)
        self.planner = HTNStrategicPlanner()
        self.orchestrator = FleetOrchestrator(self.world, self.bus, self.network)
        self.sim_adapter = SimulatedHumanoidAdapter()
        self.ros2_bridge = ROS2FleetBridge()

        self.robots: dict[str, Robot] = {}
        self.current_plan: MissionPlan | None = None
        self.sim_time: float = 0.0
        self.paused: bool = False
        self.speed_multiplier: float = 1.0
        self.mission_completed: bool = False
        self.lang: str = "es"
        self._obstacle_counter: int = 0

        self.load_mission(preset_id="factory", fleet_size=60)

    def set_language(self, lang: str) -> dict[str, Any]:
        lang = "en" if lang == "en" else "es"
        if lang == self.lang:
            return self.get_metrics()
        self.lang = lang
        self.orchestrator.lang = lang
        # Re-localize active mission title, 3D zone labels, and HTN phase/task names in-place without losing progress
        if self.current_plan is not None and self.current_plan.preset_id in self.planner.DOMAIN_SPECS:
            ref = self.planner.build_plan(
                preset_id=self.current_plan.preset_id,
                fleet_size=len(self.robots),
                lang=lang,
            )
            self.current_plan.title = ref.title
            self.current_plan.objective_text = ref.objective_text
            ref_zones = {z.id: z for z in ref.zones}
            for zid, z in self.world.zones.items():
                if zid in ref_zones:
                    z.name = ref_zones[zid].name
            ref_tasks = {t.id: t for t in ref.tasks}
            for tid, t in self.orchestrator.tasks.items():
                if tid in ref_tasks:
                    t.name = ref_tasks[tid].name
                    t.phase_name = ref_tasks[tid].phase_name
        return self.get_metrics()

    def load_mission(
        self,
        preset_id: str = "factory",
        fleet_size: int = 60,
        custom_objective: str | None = None,
        mode: CoordinationMode | None = None,
        packet_loss: float | None = None,
        partition_active: bool | None = None,
        lang: str | None = None,
    ) -> dict[str, Any]:
        if lang in ("en", "es"):
            self.lang = lang
            self.orchestrator.lang = lang
        fleet_size = max(10, min(600, int(fleet_size)))
        self.sim_time = 0.0
        self.mission_completed = False
        self._obstacle_counter = 0
        self.bus.clear()
        self.sim_adapter.reset_metrics()
        self.network.reset_stats()
        if packet_loss is not None:
            self.network.set_packet_loss(packet_loss)
        if partition_active is not None:
            self.network.partition_active = partition_active

        plan = self.planner.build_plan(
            preset_id=preset_id,
            fleet_size=fleet_size,
            custom_objective=custom_objective,
            lang=self.lang,
        )
        self.current_plan = plan
        self.world.reset(
            zones=plan.zones,
            charging_bays=plan.charging_bays,
            walls=plan.walls,
            payloads=plan.payloads,
            obstacles=[],
            initial_predicates=plan.initial_predicates,
        )
        self.orchestrator.load_tasks(plan.tasks)
        if mode is not None:
            self.orchestrator.mode = mode
            self.orchestrator.cloud_online = mode != CoordinationMode.DECENTRALIZED_CBBA
        self._spawn_fleet(fleet_size)

        self.bus.publish(
            self.sim_time,
            "MISSION",
            (
                f"System 3 v3.0 initialized: '{plan.title}' · {fleet_size} humanoids · "
                f"{len(plan.tasks)} verified HTN tasks · {len(plan.payloads)} BOM payloads · {len(plan.walls)} MAPF walls."
                if self.lang == "en"
                else f"System 3 v3.0: «{plan.title}» · {fleet_size} humanoides · "
                f"{len(plan.tasks)} tareas HTN verificadas · {len(plan.payloads)} cargas físicas · {len(plan.walls)} muros MAPF."
            ),
            severity="success",
            metadata={"validation": plan.validation_report},
        )
        return self.get_full_state()

    def _spawn_fleet(self, fleet_size: int) -> None:
        self.robots.clear()
        bays = list(self.world.charging_bays.values())
        for i in range(fleet_size):
            archetype = ROBOT_ARCHETYPES[i % len(ROBOT_ARCHETYPES)]
            bay = bays[i % len(bays)]
            angle = (i * 2.39996) % (2.0 * math.pi)
            radius = 16.0 + (i // len(bays)) * 3.4
            rx, ry = self.world.clamp_and_resolve_walls(
                bay.x + math.cos(angle) * min(radius, 92.0),
                bay.y + math.sin(angle) * min(radius, 64.0),
            )
            rid = f"H-{i + 1:03d}"
            self.robots[rid] = Robot(
                id=rid,
                model_name=archetype.model_name,
                manufacturer=archetype.manufacturer,
                s2_model=archetype.s2_model,
                color_index=archetype.color_index,
                capabilities=set(archetype.capabilities),
                x=rx,
                y=ry,
                max_speed=archetype.max_speed,
                energy_efficiency=archetype.energy_efficiency,
                payload_kg=archetype.payload_kg,
                battery=self._rng.uniform(78.0, 100.0),
            )

    def scale_fleet(self, new_size: int) -> dict[str, Any]:
        new_size = max(10, min(600, int(new_size)))
        current_count = len(self.robots)
        if new_size == current_count:
            return self.get_metrics()

        if new_size > current_count:
            bays = list(self.world.charging_bays.values())
            for i in range(current_count, new_size):
                archetype = ROBOT_ARCHETYPES[i % len(ROBOT_ARCHETYPES)]
                bay = bays[i % len(bays)]
                rx, ry = self.world.clamp_and_resolve_walls(
                    bay.x + self._rng.uniform(-48.0, 48.0),
                    bay.y + self._rng.uniform(-34.0, 34.0),
                )
                rid = f"H-{i + 1:03d}"
                self.robots[rid] = Robot(
                    id=rid,
                    model_name=archetype.model_name,
                    manufacturer=archetype.manufacturer,
                    s2_model=archetype.s2_model,
                    color_index=archetype.color_index,
                    capabilities=set(archetype.capabilities),
                    x=rx,
                    y=ry,
                    max_speed=archetype.max_speed,
                    energy_efficiency=archetype.energy_efficiency,
                    payload_kg=archetype.payload_kg,
                    battery=self._rng.uniform(86.0, 100.0),
                )
            self.bus.publish(
                self.sim_time,
                "ORCHESTRATOR",
                f"Flota escalada en caliente a {new_size} humanoides (+{new_size - current_count} nodos S2 conectados).",
                severity="success",
            )
        else:
            removable = [rid for rid in sorted(self.robots.keys(), reverse=True) if not self.robots[rid].is_external]
            for rid in removable[: current_count - new_size]:
                r = self.robots[rid]
                if r.current_task_id:
                    self.orchestrator._release_robot_from_task(r, self.sim_time, reason="reducción de flota")
                if r.charging_bay_id and r.charging_bay_id in self.world.charging_bays:
                    self.world.charging_bays[r.charging_bay_id].occupants.discard(r.id)
                del self.robots[rid]
            self.bus.publish(
                self.sim_time,
                "ORCHESTRATOR",
                f"Flota ajustada a {len(self.robots)} humanoides activos.",
                severity="info",
            )
        return self.get_metrics()

    def set_coordination_mode(self, mode: CoordinationMode) -> dict[str, Any]:
        self.orchestrator.set_mode(mode, self.sim_time)
        return self.get_metrics()

    def toggle_cloud_outage(self) -> dict[str, Any]:
        if self.orchestrator.mode == CoordinationMode.DECENTRALIZED_CBBA:
            self.orchestrator.set_mode(CoordinationMode.HYBRID_S3, self.sim_time)
        else:
            self.orchestrator.set_mode(CoordinationMode.DECENTRALIZED_CBBA, self.sim_time)
        return self.get_metrics()

    def set_packet_loss(self, rate: float) -> dict[str, Any]:
        self.network.set_packet_loss(rate)
        pct = int(round(self.network.packet_loss_rate * 100))
        self.bus.publish(
            self.sim_time,
            "NETWORK",
            f"RF degradation set: {pct}% packet loss across P2P mesh."
            if self.lang == "en"
            else f"Degradación RF configurada: {pct}% pérdida de paquetes en red mesh.",
            severity="warning" if self.network.packet_loss_rate > 0 else "info",
        )
        return self.get_metrics()

    def toggle_network_partition(self) -> dict[str, Any]:
        target = not self.network.partition_active
        if target and self.orchestrator.mode != CoordinationMode.DECENTRALIZED_CBBA:
            self.orchestrator.set_mode(CoordinationMode.DECENTRALIZED_CBBA, self.sim_time)
        merged = self.network.set_partition(target)
        if target:
            self.bus.publish(
                self.sim_time,
                "NETWORK",
                "SPLIT-BRAIN RF PARTITION ACTIVE (x=600): West & East islands isolated; local CBBA consensus active."
                if self.lang == "en"
                else "PARTICIÓN SPLIT-BRAIN ACTIVA (x=600): Isla Oeste e Isla Este incomunicadas; consenso CBBA local independiente.",
                severity="danger",
            )
        elif merged:
            self.bus.publish(
                self.sim_time,
                "NETWORK",
                "RF ISLANDS RE-UNIFIED: West-East link restored; converging CBBA tables with zero duplicate tasks."
                if self.lang == "en"
                else "ISLAS REUNIFICADAS: Enlace RF Este-Oeste restaurado; convergiendo tablas CBBA sin duplicación de tareas.",
                severity="success",
            )
        return self.get_metrics()

    def step(self, dt: float = 0.05) -> None:
        if self.paused:
            return
        eff_dt = min(0.12, dt * self.speed_multiplier)
        self.sim_time += eff_dt
        self.orchestrator.step(self.robots, self.sim_time, eff_dt)
        self.sim_adapter.step_fleet(self.robots, self.world, self.bus, self.sim_time, eff_dt)

        if not self.mission_completed and self.orchestrator.tasks:
            if all(t.status == TaskStatus.COMPLETED for t in self.orchestrator.tasks.values()):
                self.mission_completed = True
                self.bus.publish(
                    self.sim_time,
                    "MISSION",
                    (
                        f"¡MISIÓN HTN COMPLETADA en {self.sim_time:.1f}s! "
                        f"{self.orchestrator.payloads_delivered} cargas · "
                        f"{self.orchestrator.rigid_transports_completed} transportes rígidos · "
                        f"{self.world.mapf.conflicts_avoided} conflictos MAPF evitados."
                    ),
                    severity="success",
                )

    def inject_fault(self, fraction: float = 0.1) -> list[str]:
        candidates = [r for r in self.robots.values() if r.status != RobotStatus.FAULT]
        if not candidates:
            return []
        count = max(1, int(round(len(candidates) * fraction)))
        active = [
            r for r in candidates
            if r.status in (RobotStatus.CARRYING, RobotStatus.COOPERATING, RobotStatus.WORKING, RobotStatus.MOVING, RobotStatus.STAGING)
        ]
        pool = active if len(active) >= count else candidates
        targets = self._rng.sample(pool, k=min(count, len(pool)))
        faulted_ids: list[str] = []
        for r in targets:
            r.status = RobotStatus.FAULT
            r.vx = 0.0
            r.vy = 0.0
            r.path.clear()
            faulted_ids.append(r.id)
        self.bus.publish(
            self.sim_time,
            "RECOVERY",
            f"Fault injected in {len(faulted_ids)} units ({', '.join(faulted_ids[:4])}{'...' if len(faulted_ids) > 4 else ''}). Engaging impedance safe-hold brake & reassignment."
            if self.lang == "en"
            else f"Fallo inyectado en {len(faulted_ids)} unidades ({', '.join(faulted_ids[:4])}{'...' if len(faulted_ids) > 4 else ''}). Activando freno de impedancia y redistribución.",
            severity="danger",
            metadata={"faulted_ids": faulted_ids},
        )
        return faulted_ids

    def repair_all(self) -> int:
        repaired = 0
        for r in self.robots.values():
            if r.status == RobotStatus.FAULT:
                r.status = RobotStatus.IDLE
                r.battery = max(r.battery, 78.0)
                repaired += 1
        if repaired > 0:
            self.bus.publish(
                self.sim_time,
                "RECOVERY",
                f"{repaired} robots reparados y reintegrados al bus S3/CBBA.",
                severity="success",
            )
        return repaired

    def add_obstacle(
        self,
        x: float,
        y: float,
        radius: float = 42.0,
        label: str = "Bloqueo dinámico en pasillo",
        immediate: bool = False,
    ) -> Obstacle:
        self._obstacle_counter += 1
        oid = f"OBS-{self._obstacle_counter:02d}"
        cx, cy = self.world.clamp_and_resolve_walls(x, y, margin=30.0)
        obs = Obstacle(
            id=oid,
            label=label,
            x=cx,
            y=cy,
            radius=max(20.0, min(85.0, radius)),
            discovered=immediate,
            discovered_by="SYSTEM" if immediate else None,
        )
        self.world.obstacles[oid] = obs
        if immediate:
            self.world.sync_obstacles_to_grid()
            for r in self.robots.values():
                if r.path and self.world.mapf.path_intersects_blocked(r.path):
                    r.path.clear()
            self.bus.publish(
                self.sim_time,
                "PERCEPTION",
                f"Bloqueo global en ({cx:.0f}, {cy:.0f}): rejilla Space-Time MAPF replanificada.",
                severity="warning",
            )
        else:
            self.bus.publish(
                self.sim_time,
                "PERCEPTION",
                f"Peligro no cartografiado en ({cx:.0f}, {cy:.0f}): esperando detección sensorial local.",
                severity="info",
            )
        return obs

    def clear_obstacles(self) -> int:
        count = len(self.world.obstacles)
        self.world.obstacles.clear()
        self.world.sync_obstacles_to_grid()
        if count:
            self.bus.publish(
                self.sim_time,
                "PERCEPTION",
                f"Pasillos despejados: {count} peligros eliminados de la rejilla MAPF.",
                severity="info",
            )
        return count

    def get_metrics(self) -> dict[str, Any]:
        counts = {s.value: 0 for s in RobotStatus}
        total_bat = 0.0
        for r in self.robots.values():
            counts[r.status.value] += 1
            total_bat += r.battery

        total_tasks = len(self.orchestrator.tasks)
        completed_tasks = sum(1 for t in self.orchestrator.tasks.values() if t.status == TaskStatus.COMPLETED)
        active_tasks = sum(1 for t in self.orchestrator.tasks.values() if t.status == TaskStatus.IN_PROGRESS)
        overall_progress = (
            sum(t.progress_ratio for t in self.orchestrator.tasks.values()) / total_tasks
            if total_tasks > 0
            else 0.0
        )

        n = max(1, len(self.robots))
        return {
            "sim_time": round(self.sim_time, 1),
            "paused": self.paused,
            "speed_multiplier": self.speed_multiplier,
            "mission_completed": self.mission_completed,
            "coordination_mode": self.orchestrator.mode.value,
            "cloud_online": self.orchestrator.cloud_online,
            "fleet_size": len(self.robots),
            "avg_battery": round(total_bat / n, 1),
            "status_counts": counts,
            "total_tasks": total_tasks,
            "completed_tasks": completed_tasks,
            "active_tasks": active_tasks,
            "overall_progress": round(overall_progress, 4),
            "active_squads": len(self.orchestrator.squads),
            "synced_squads": sum(1 for s in self.orchestrator.squads.values() if s.synchronized),
            "payloads_delivered": self.orchestrator.payloads_delivered,
            "rigid_transports": self.orchestrator.rigid_transports_completed,
            "impedance_brakes": self.orchestrator.impedance_brakes,
            "max_wrench_n": round(self.orchestrator.max_wrench_n, 1),
            "mapf_plans": self.world.mapf.plans_computed,
            "mapf_conflicts_avoided": self.world.mapf.conflicts_avoided,
            "mapf_hard_exclusions": self.world.mapf.hard_exclusions_applied,
            "cbba_rounds": self.orchestrator.cbba.consensus_rounds,
            "cbba_gossip_msgs": self.orchestrator.cbba.gossip_messages,
            "network": self.network.stats(),
            "near_misses": self.sim_adapter.near_miss_events,
            "deadlocks_broken": self.sim_adapter.deadlocks_broken,
            "bus_messages": self.bus.total_messages,
            "recoveries": self.orchestrator.recoveries_count,
            "reassignments": self.orchestrator.reassignments_count,
        }

    def get_compact_frame(self) -> dict[str, Any]:
        packed_robots = [
            [
                r.id,
                round(r.x, 1),
                round(r.y, 1),
                STATUS_CODE[r.status],
                round(r.battery, 1),
                r.color_index,
                round(r.heading, 2),
                r.squad_id or "",
            ]
            for r in self.robots.values()
        ]
        sample_paths: list[list[list[float]]] = []
        for r in self.robots.values():
            if r.path and len(sample_paths) < 35:
                pts = [[round(r.x, 1), round(r.y, 1)]] + [[round(px, 1), round(py, 1)] for px, py in r.path[:10]]
                sample_paths.append(pts)

        return {
            "type": "frame",
            "metrics": self.get_metrics(),
            "mission": {
                "preset_id": self.current_plan.preset_id if self.current_plan else "factory",
                "title": self.current_plan.title if self.current_plan else "",
                "objective_text": self.current_plan.objective_text if self.current_plan else "",
                "validation": self.current_plan.validation_report if self.current_plan else {},
            },
            "arena": {"width": self.world.width, "height": self.world.height},
            "zones": [z.to_dict() for z in self.world.zones.values()],
            "walls": [w.to_dict() for w in self.world.walls],
            "charging_bays": [b.to_dict() for b in self.world.charging_bays.values()],
            "obstacles": [o.to_dict() for o in self.world.obstacles.values()],
            "payloads": [p.to_dict() for p in self.world.payloads.values()],
            "tasks": [t.to_dict() for t in self.orchestrator.tasks.values()],
            "squads": [s.to_dict() for s in self.orchestrator.squads.values()],
            "robots": packed_robots,
            "sample_paths": sample_paths,
            "mesh_links": [
                [round(a, 1), round(b, 1), round(c, 1), round(d, 1)]
                for a, b, c, d in self.orchestrator.cbba.last_mesh_links[:70]
            ],
            "events": self.bus.recent(30),
        }

    def get_full_state(self) -> dict[str, Any]:
        frame = self.get_compact_frame()
        frame["robots_detail"] = [r.to_detail_dict() for r in self.robots.values()]
        return frame
