from __future__ import annotations

import math

from connected_mind.cbba import CBBADecentralizedAllocator
from connected_mind.event_bus import CollectiveEventBus
from connected_mind.models import (
    CoordinationMode,
    CooperativeSquad,
    MaterialPayload,
    Robot,
    RobotStatus,
    Task,
    TaskStatus,
)
from connected_mind.network import MeshNetworkSimulator
from connected_mind.world_model import SharedWorldModel


class FleetOrchestrator:
    """System 3 Collective Orchestrator with Lossy/Partitioned CBBA, Hard MAPF, and Rigid-Body Wrench Physics."""

    LOW_BATTERY_THRESHOLD = 18.0
    CHARGED_BATTERY_THRESHOLD = 92.0
    ARRIVAL_RADIUS = 18.0
    RIGID_TRANSPORT_SPEED = 52.0
    GRAVITY = 9.81

    def __init__(self, world: SharedWorldModel, bus: CollectiveEventBus, network: MeshNetworkSimulator) -> None:
        self.world = world
        self.bus = bus
        self.network = network
        self.cbba = CBBADecentralizedAllocator(world, network)
        self.tasks: dict[str, Task] = {}
        self.squads: dict[str, CooperativeSquad] = {}
        self.mode: CoordinationMode = CoordinationMode.HYBRID_S3
        self.cloud_online: bool = True
        self.lang: str = "es"

        self._squad_counter = 0
        self._replan_budget_per_tick = 28
        self.reassignments_count = 0
        self.recoveries_count = 0
        self.payloads_delivered = 0
        self.rigid_transports_completed = 0
        self.impedance_brakes = 0
        self.max_wrench_n = 0.0

    def load_tasks(self, tasks: list[Task]) -> None:
        self.tasks = {t.id: t for t in tasks}
        self.squads.clear()
        self._squad_counter = 0
        self.reassignments_count = 0
        self.recoveries_count = 0
        self.payloads_delivered = 0
        self.rigid_transports_completed = 0
        self.impedance_brakes = 0
        self.max_wrench_n = 0.0
        self.cbba.consensus_rounds = 0
        self.cbba.gossip_messages = 0
        self.cbba.last_mesh_links = []

    def set_mode(self, mode: CoordinationMode, sim_time: float) -> None:
        self.mode = mode
        self.cloud_online = mode != CoordinationMode.DECENTRALIZED_CBBA
        if mode == CoordinationMode.DECENTRALIZED_CBBA:
            msg = (
                "S3 CLOUD OUTAGE: Switched to decentralized P2P CBBA mesh consensus across System 2 agents."
                if self.lang == "en"
                else "CORTE DE NUBE S3: Activado consenso descentralizado CBBA sobre red mesh P2P (tolerante a pérdida de paquetes)."
            )
            self.bus.publish(sim_time, "MESH_CBBA", msg, severity="warning")
        elif mode == CoordinationMode.HYBRID_S3:
            self.cbba.last_mesh_links = []
            msg = (
                "System 3 uplink restored: operating in hybrid S3 + Space-Time MAPF mode."
                if self.lang == "en"
                else "Enlace System 3 restaurado: operando en modo híbrido S3 + Space-Time MAPF."
            )
            self.bus.publish(sim_time, "ORCHESTRATOR", msg, severity="success")
        else:
            self.cbba.last_mesh_links = []
            self.bus.publish(
                sim_time,
                "ORCHESTRATOR",
                "Greedy Baseline mode active (no MAPF reservations or CBBA)."
                if self.lang == "en"
                else "Modo Baseline Greedy activado (sin reservas MAPF ni consenso CBBA).",
                severity="info",
            )

    def step(self, robots: dict[str, Robot], sim_time: float, dt: float) -> None:
        self.world.mapf.reservations.advance_time(sim_time)
        self._unlock_ready_tasks(sim_time)
        self._handle_faults_and_battery(robots, sim_time)
        self._assign_tasks(robots, sim_time)
        self._advance_execution(robots, sim_time, dt)

    def _unlock_ready_tasks(self, sim_time: float) -> None:
        unlocked_phases: set[str] = set()
        for task in self.tasks.values():
            if task.status != TaskStatus.LOCKED:
                continue
            deps_done = all(
                self.tasks[dep_id].status == TaskStatus.COMPLETED
                for dep_id in task.dependencies
                if dep_id in self.tasks
            )
            preds_ok = all(pre in self.world.world_predicates for pre in task.preconditions)
            if deps_done and preds_ok:
                task.status = TaskStatus.PENDING
                unlocked_phases.add(task.phase_name)
        for phase_name in sorted(unlocked_phases):
            self.bus.publish(
                sim_time,
                "PLANNER",
                f"Symbolic preconditions satisfied: unlocked {phase_name}."
                if self.lang == "en"
                else f"Precondiciones simbólicas satisfechas: desbloqueada {phase_name}.",
                severity="success",
            )

    def _plan_robot_path(self, robot: Robot, gx: float, gy: float) -> None:
        robot.target_x = gx
        robot.target_y = gy
        use_res = self.mode != CoordinationMode.GREEDY_BASELINE
        robot.path = self.world.mapf.plan_path(
            robot_id=robot.id,
            start_x=robot.x,
            start_y=robot.y,
            goal_x=gx,
            goal_y=gy,
            use_reservations=use_res,
        )

    def _release_robot_from_task(self, robot: Robot, sim_time: float, reason: str) -> None:
        task_id = robot.current_task_id
        if not task_id or task_id not in self.tasks:
            robot.current_task_id = None
            robot.squad_id = None
            robot.carrying_payload_id = None
            robot.path.clear()
            return

        task = self.tasks[task_id]
        if robot.id in task.assigned_robot_ids:
            task.assigned_robot_ids.remove(robot.id)

        if robot.carrying_payload_id and robot.carrying_payload_id in self.world.payloads:
            payload = self.world.payloads[robot.carrying_payload_id]
            if robot.id in payload.carrier_ids:
                payload.carrier_ids.remove(robot.id)
            robot.carrying_payload_id = None

        if task.squad_id and task.squad_id in self.squads:
            squad = self.squads[task.squad_id]
            squad.member_slots.pop(robot.id, None)
            if squad.synchronized and len(squad.member_slots) < squad.required_size:
                squad.synchronized = False
                if squad.stage == "RIGID_TRANSPORT":
                    squad.stage = "STAGING_PICKUP"
                    squad.transport_path.clear()
                    self.impedance_brakes += 1
                    if squad.payload_id and squad.payload_id in self.world.payloads:
                        pl = self.world.payloads[squad.payload_id]
                        # Transient wrench spike damped by System 1 impedance safe-hold brake
                        pl.imbalance_ratio = 0.42
                        pl.internal_wrench_n = pl.mass_kg * self.GRAVITY * 0.35
                        self.max_wrench_n = max(self.max_wrench_n, pl.internal_wrench_n)
                    self.bus.publish(
                        sim_time,
                        "RECOVERY",
                        f"FRENO DE IMPEDANCIA S1/S3: Escuadrón {squad.id} estabilizó carga en pasillo tras {reason} en {robot.id}. Reemplazo en camino.",
                        severity="warning",
                        metadata={"squad_id": squad.id, "robot_id": robot.id, "task_id": task.id},
                    )
                else:
                    self.bus.publish(
                        sim_time,
                        "RECOVERY",
                        f"Escuadrón {squad.id} pausado en espera de reemplazo ({reason} en {robot.id}) para «{task.name}».",
                        severity="warning",
                        metadata={"squad_id": squad.id, "robot_id": robot.id, "task_id": task.id},
                    )

        if task.status == TaskStatus.IN_PROGRESS and len(task.assigned_robot_ids) < task.required_robots:
            task.status = TaskStatus.PENDING

        robot.current_task_id = None
        robot.squad_id = None
        robot.target_x = None
        robot.target_y = None
        robot.path.clear()
        self.reassignments_count += 1

    def _handle_faults_and_battery(self, robots: dict[str, Robot], sim_time: float) -> None:
        for robot in robots.values():
            if robot.status == RobotStatus.FAULT:
                if robot.current_task_id is not None:
                    self._release_robot_from_task(robot, sim_time, reason="avería")
                    self.recoveries_count += 1
                if robot.charging_bay_id and robot.charging_bay_id in self.world.charging_bays:
                    self.world.charging_bays[robot.charging_bay_id].occupants.discard(robot.id)
                    robot.charging_bay_id = None
                continue

            if robot.status == RobotStatus.CHARGING:
                if robot.battery >= self.CHARGED_BATTERY_THRESHOLD:
                    if robot.charging_bay_id and robot.charging_bay_id in self.world.charging_bays:
                        self.world.charging_bays[robot.charging_bay_id].occupants.discard(robot.id)
                    robot.charging_bay_id = None
                    robot.target_x = None
                    robot.target_y = None
                    robot.path.clear()
                    robot.status = RobotStatus.IDLE
                continue

            if robot.battery <= self.LOW_BATTERY_THRESHOLD:
                if robot.current_task_id is not None:
                    self._release_robot_from_task(robot, sim_time, reason="batería baja")
                bay = self.world.nearest_available_bay(robot.x, robot.y)
                if bay is not None:
                    bay.occupants.add(robot.id)
                    robot.charging_bay_id = bay.id
                    robot.status = RobotStatus.CHARGING
                    self._plan_robot_path(robot, bay.x, bay.y)

    def _anchor_center_for_task(self, task: Task) -> tuple[float, float]:
        if task.requires_transport and task.payload_id and task.payload_id in self.world.payloads:
            payload = self.world.payloads[task.payload_id]
            return payload.x, payload.y
        return task.x, task.y

    def _formation_slot(self, cx: float, cy: float, required_robots: int, slot_index: int, heading: float = 0.0) -> tuple[float, float]:
        if required_robots <= 1:
            return cx, cy
        radius = 20.0 + min(12.0, required_robots * 1.8)
        angle = heading + (2.0 * math.pi * slot_index) / required_robots
        sx = cx + math.cos(angle) * radius
        sy = cy + math.sin(angle) * radius
        return self.world.clamp_and_resolve_walls(sx, sy)

    def _assign_tasks(self, robots: dict[str, Robot], sim_time: float) -> None:
        if self.mode == CoordinationMode.DECENTRALIZED_CBBA:
            assignments = self.cbba.run_consensus_round(
                robots=robots,
                tasks=self.tasks,
                low_battery_cutoff=self.LOW_BATTERY_THRESHOLD + 4.0,
            )
            self._commit_assignments(assignments, sim_time, source_tag="MESH_CBBA")
            return

        idle_robots = [
            r for r in robots.values()
            if r.status == RobotStatus.IDLE and r.battery > self.LOW_BATTERY_THRESHOLD + 4.0
        ]
        if not idle_robots:
            return

        candidate_tasks = [
            t for t in self.tasks.values()
            if t.status in (TaskStatus.PENDING, TaskStatus.IN_PROGRESS)
            and len(t.assigned_robot_ids) < t.required_robots
        ]
        if not candidate_tasks:
            return

        if self.mode == CoordinationMode.GREEDY_BASELINE:
            candidate_tasks.sort(key=lambda t: (t.phase, t.id))
        else:
            candidate_tasks.sort(
                key=lambda t: (
                    0 if len(t.assigned_robot_ids) > 0 else 1,
                    -t.priority,
                    t.phase,
                    -t.progress_ratio,
                )
            )

        idle_set = {r.id: r for r in idle_robots}
        assignments: dict[str, list[Robot]] = {}
        budget = self._replan_budget_per_tick

        for task in candidate_tasks:
            if not idle_set or budget <= 0:
                break
            needed = task.required_robots - len(task.assigned_robot_ids)
            if needed <= 0:
                continue
            cx, cy = self._anchor_center_for_task(task)
            scored: list[tuple[float, Robot]] = []
            for r in idle_set.values():
                dist = math.hypot(r.x - cx, r.y - cy)
                if self.mode == CoordinationMode.GREEDY_BASELINE:
                    score = dist
                else:
                    has_cap = task.required_capability in r.capabilities
                    score = (0.0 if has_cap else 450.0) + dist - r.battery * 1.1
                scored.append((score, r))
            scored.sort(key=lambda item: item[0])
            chosen = [r for _, r in scored[: min(needed, budget)]]
            if chosen:
                for r in chosen:
                    del idle_set[r.id]
                assignments[task.id] = chosen
                budget -= len(chosen)

        self._commit_assignments(assignments, sim_time, source_tag="ORCHESTRATOR")

    def _commit_assignments(
        self,
        assignments: dict[str, list[Robot]],
        sim_time: float,
        source_tag: str,
    ) -> None:
        for task_id, chosen in assignments.items():
            task = self.tasks.get(task_id)
            if task is None or not chosen:
                continue

            cx, cy = self._anchor_center_for_task(task)
            squad: CooperativeSquad | None = None
            if task.required_robots > 1:
                if task.squad_id and task.squad_id in self.squads:
                    squad = self.squads[task.squad_id]
                    squad.center_x, squad.center_y = cx, cy
                else:
                    self._squad_counter += 1
                    sid = f"SQ-{self._squad_counter:03d}"
                    squad = CooperativeSquad(
                        id=sid,
                        task_id=task.id,
                        center_x=cx,
                        center_y=cy,
                        required_size=task.required_robots,
                        stage="STAGING_PICKUP" if task.requires_transport else "INSTALLING",
                        payload_id=task.payload_id,
                    )
                    self.squads[sid] = squad
                    task.squad_id = sid

            existing_count = len(task.assigned_robot_ids)
            for idx, r in enumerate(chosen):
                if len(task.assigned_robot_ids) >= task.required_robots:
                    break
                task.assigned_robot_ids.append(r.id)
                r.current_task_id = task.id
                r.status = RobotStatus.MOVING

                slot_x, slot_y = self._formation_slot(cx, cy, task.required_robots, existing_count + idx)
                if squad is not None:
                    r.squad_id = squad.id
                    squad.member_slots[r.id] = (slot_x, slot_y)
                self._plan_robot_path(r, slot_x, slot_y)

            if len(task.assigned_robot_ids) >= task.required_robots:
                task.status = TaskStatus.IN_PROGRESS
                if squad is not None:
                    if self.lang == "en":
                        mode_txt = "via P2P CBBA mesh consensus" if source_tag == "MESH_CBBA" else "via System 3"
                        msg = f"Squad {squad.id} ({len(task.assigned_robot_ids)} humanoids) formed {mode_txt} for '{task.name}'."
                    else:
                        mode_txt = "vía consenso mesh CBBA" if source_tag == "MESH_CBBA" else "vía System 3"
                        msg = f"Escuadrón {squad.id} ({len(task.assigned_robot_ids)} robots) formado {mode_txt} para «{task.name}»."
                    self.bus.publish(
                        sim_time,
                        source_tag,
                        msg,
                        severity="info",
                        metadata={"squad_id": squad.id, "task_id": task.id},
                    )

    def _advance_execution(self, robots: dict[str, Robot], sim_time: float, dt: float) -> None:
        completed_tasks: list[Task] = []

        for task in self.tasks.values():
            if task.status == TaskStatus.COMPLETED or not task.assigned_robot_ids:
                continue

            if task.required_robots > 1:
                self._advance_cooperative_task(task, robots, sim_time, dt)
            else:
                self._advance_solo_task(task, robots, sim_time, dt)

            if task.progress >= task.work_units:
                task.progress = task.work_units
                task.status = TaskStatus.COMPLETED
                completed_tasks.append(task)

        for task in completed_tasks:
            self.world.world_predicates.update(task.effects)
            if task.payload_id and task.payload_id in self.world.payloads:
                pl = self.world.payloads[task.payload_id]
                pl.installed = True
                pl.carrier_ids.clear()
                pl.load_per_robot_kg = 0.0
                pl.internal_wrench_n = 0.0
                pl.imbalance_ratio = 0.0
                pl.x, pl.y = task.x, task.y
            if task.zone_id in self.world.zones:
                self.world.zones[task.zone_id].phase_completed += 1
            for rid in task.assigned_robot_ids:
                r = robots.get(rid)
                if r is not None:
                    r.tasks_completed += 1
                    r.current_task_id = None
                    r.squad_id = None
                    r.carrying_payload_id = None
                    r.target_x = None
                    r.target_y = None
                    r.path.clear()
                    if r.status != RobotStatus.FAULT:
                        r.status = RobotStatus.IDLE
            if task.squad_id and task.squad_id in self.squads:
                del self.squads[task.squad_id]
            task.assigned_robot_ids.clear()
            self.bus.publish(
                sim_time,
                "ORCHESTRATOR",
                f"Completed '{task.name}' · Symbolic effects asserted: {', '.join(task.effects)}."
                if self.lang == "en"
                else f"Completada «{task.name}» · Efectos simbólicos activos: {', '.join(task.effects)}.",
                severity="success",
                metadata={"task_id": task.id, "zone_id": task.zone_id},
            )

    def _advance_solo_task(self, task: Task, robots: dict[str, Robot], sim_time: float, dt: float) -> None:
        rid = task.assigned_robot_ids[0]
        r = robots.get(rid)
        if r is None or r.status == RobotStatus.FAULT:
            return

        if task.requires_transport and task.payload_id and task.payload_id in self.world.payloads:
            payload = self.world.payloads[task.payload_id]
            if r.carrying_payload_id != payload.id:
                dist_pick = math.hypot(r.x - payload.x, r.y - payload.y)
                if dist_pick <= self.ARRIVAL_RADIUS + 4.0:
                    r.carrying_payload_id = payload.id
                    r.status = RobotStatus.CARRYING
                    payload.carrier_ids = [r.id]
                    payload.load_per_robot_kg = payload.mass_kg
                    self._plan_robot_path(r, task.x, task.y)
                return
            else:
                payload.x = r.x + math.cos(r.heading) * 9.0
                payload.y = r.y + math.sin(r.heading) * 9.0
                payload.heading = r.heading
                dist_drop = math.hypot(r.x - task.x, r.y - task.y)
                if dist_drop <= self.ARRIVAL_RADIUS + 4.0:
                    task.payload_delivered = True
                    r.carrying_payload_id = None
                    r.handoffs_completed += 1
                    payload.carrier_ids.clear()
                    payload.load_per_robot_kg = 0.0
                    payload.x, payload.y = task.x, task.y
                    self.payloads_delivered += 1
                    r.status = RobotStatus.WORKING
                    r.path.clear()
                return

        dist = math.hypot(r.x - task.x, r.y - task.y)
        if dist <= self.ARRIVAL_RADIUS + 4.0:
            r.status = RobotStatus.WORKING
            cap_mult = 1.35 if task.required_capability in r.capabilities else 0.75
            task.progress += cap_mult * 2.2 * dt

    def _advance_cooperative_task(self, task: Task, robots: dict[str, Robot], sim_time: float, dt: float) -> None:
        squad = self.squads.get(task.squad_id or "")
        if squad is None:
            return

        payload: MaterialPayload | None = (
            self.world.payloads.get(task.payload_id)
            if task.payload_id and task.payload_id in self.world.payloads
            else None
        )

        # STAGE 1: STAGING_PICKUP
        if task.requires_transport and payload is not None and squad.stage == "STAGING_PICKUP":
            squad.center_x, squad.center_y = payload.x, payload.y
            arrived: list[Robot] = []
            for idx, rid in enumerate(list(task.assigned_robot_ids)):
                r = robots.get(rid)
                if r is None or r.status == RobotStatus.FAULT:
                    continue
                slot = self._formation_slot(payload.x, payload.y, task.required_robots, idx, payload.heading)
                squad.member_slots[rid] = slot
                if math.hypot(r.x - slot[0], r.y - slot[1]) <= self.ARRIVAL_RADIUS + 8.0:
                    r.status = RobotStatus.STAGING
                    r.path.clear()
                    arrived.append(r)
                elif not r.path:
                    r.status = RobotStatus.MOVING
                    self._plan_robot_path(r, slot[0], slot[1])

            if len(arrived) >= task.required_robots:
                squad.synchronized = True
                squad.stage = "RIGID_TRANSPORT"
                payload.carrier_ids = [r.id for r in arrived]
                payload.load_per_robot_kg = payload.mass_kg / len(arrived)
                payload.imbalance_ratio = 0.04
                payload.internal_wrench_n = payload.mass_kg * self.GRAVITY * 0.04
                for r in arrived:
                    r.status = RobotStatus.CARRYING
                    r.carrying_payload_id = payload.id
                squad.transport_path = self.world.mapf.plan_path(
                    robot_id=squad.id,
                    start_x=payload.x,
                    start_y=payload.y,
                    goal_x=task.x,
                    goal_y=task.y,
                    use_reservations=self.mode != CoordinationMode.GREEDY_BASELINE,
                )
                self.bus.publish(
                    sim_time,
                    "COOP_SYNC",
                    (
                        f"Rigid grasp synced on {squad.id}: {len(arrived)} humanoids load-sharing {payload.mass_kg:.0f} kg "
                        f"({payload.load_per_robot_kg:.1f} kg/bot) on '{payload.id}'."
                        if self.lang == "en"
                        else f"Agarre rígido en {squad.id}: {len(arrived)} humanoides reparten {payload.mass_kg:.0f} kg "
                        f"({payload.load_per_robot_kg:.1f} kg/robot) en «{payload.id}»."
                    ),
                    severity="info",
                    metadata={"squad_id": squad.id, "payload_id": payload.id},
                )
            else:
                squad.synchronized = False
            return

        # STAGE 2: RIGID_TRANSPORT with impedance load-sharing & wrench monitoring
        if task.requires_transport and payload is not None and squad.stage == "RIGID_TRANSPORT":
            active_carriers = [
                robots[rid]
                for rid in task.assigned_robot_ids
                if rid in robots and robots[rid].status != RobotStatus.FAULT
            ]
            if len(active_carriers) < task.required_robots:
                squad.synchronized = False
                squad.stage = "STAGING_PICKUP"
                squad.transport_path.clear()
                return

            if not squad.transport_path or self.world.mapf.path_intersects_blocked(squad.transport_path):
                squad.transport_path = self.world.mapf.plan_path(
                    robot_id=squad.id,
                    start_x=payload.x,
                    start_y=payload.y,
                    goal_x=task.x,
                    goal_y=task.y,
                    use_reservations=self.mode != CoordinationMode.GREEDY_BASELINE,
                )

            wp_x, wp_y = squad.transport_path[0]
            dx = wp_x - payload.x
            dy = wp_y - payload.y
            dist_wp = math.hypot(dx, dy)
            step_dist = self.RIGID_TRANSPORT_SPEED * dt

            prev_heading = payload.heading
            if dist_wp <= max(10.0, step_dist):
                payload.x, payload.y = wp_x, wp_y
                squad.transport_path.pop(0)
            else:
                payload.heading = math.atan2(dy, dx)
                nx = payload.x + (dx / dist_wp) * step_dist
                ny = payload.y + (dy / dist_wp) * step_dist
                payload.x, payload.y = self.world.clamp_and_resolve_walls(nx, ny)

            # Impedance wrench model: angular turn rate + battery/capability dispersion induces small internal wrench
            turn_rate = abs(math.atan2(math.sin(payload.heading - prev_heading), math.cos(payload.heading - prev_heading))) / max(dt, 0.01)
            total_cap = sum(r.payload_kg for r in active_carriers)
            payload.load_per_robot_kg = payload.mass_kg / len(active_carriers)
            load_factor = payload.mass_kg / max(1.0, total_cap)
            payload.imbalance_ratio = min(0.28, 0.03 + 0.025 * turn_rate + 0.04 * load_factor)
            payload.internal_wrench_n = payload.mass_kg * self.GRAVITY * payload.imbalance_ratio
            self.max_wrench_n = max(self.max_wrench_n, payload.internal_wrench_n)

            squad.center_x, squad.center_y = payload.x, payload.y
            for idx, r in enumerate(active_carriers):
                sx, sy = self._formation_slot(payload.x, payload.y, len(active_carriers), idx, payload.heading)
                r.x, r.y = sx, sy
                r.heading = payload.heading
                r.status = RobotStatus.CARRYING
                r.carrying_payload_id = payload.id
                squad.member_slots[r.id] = (sx, sy)

            if not squad.transport_path or math.hypot(payload.x - task.x, payload.y - task.y) <= self.ARRIVAL_RADIUS + 4.0:
                payload.x, payload.y = task.x, task.y
                payload.carrier_ids.clear()
                payload.load_per_robot_kg = 0.0
                payload.internal_wrench_n = 0.0
                payload.imbalance_ratio = 0.0
                task.payload_delivered = True
                self.payloads_delivered += 1
                self.rigid_transports_completed += 1
                squad.stage = "INSTALLING"
                squad.center_x, squad.center_y = task.x, task.y
                for r in active_carriers:
                    r.carrying_payload_id = None
                    r.handoffs_completed += 1
                    r.status = RobotStatus.COOPERATING
                self.bus.publish(
                    sim_time,
                    "COOP_SYNC",
                    f"Payload '{payload.id}' positioned by {squad.id}. Starting cooperative assembly."
                    if self.lang == "en"
                    else f"Carga «{payload.id}» posicionada por {squad.id}. Iniciando ensamblaje cooperativo.",
                    severity="success",
                    metadata={"squad_id": squad.id, "task_id": task.id},
                )
            return

        # STAGE 3: INSTALLING
        squad.center_x, squad.center_y = task.x, task.y
        arrived_members: list[Robot] = []
        for idx, rid in enumerate(list(task.assigned_robot_ids)):
            r = robots.get(rid)
            if r is None or r.status == RobotStatus.FAULT:
                continue
            slot = squad.member_slots.get(rid) or self._formation_slot(task.x, task.y, task.required_robots, idx)
            squad.member_slots[rid] = slot
            if math.hypot(r.x - slot[0], r.y - slot[1]) <= self.ARRIVAL_RADIUS + 8.0:
                if r.status == RobotStatus.MOVING:
                    r.status = RobotStatus.STAGING
                r.path.clear()
                arrived_members.append(r)
            elif not r.path and r.status == RobotStatus.MOVING:
                self._plan_robot_path(r, slot[0], slot[1])

        if len(arrived_members) >= task.required_robots:
            if not squad.synchronized:
                squad.synchronized = True
                self.bus.publish(
                    sim_time,
                    "COOP_SYNC",
                    f"Barrier sync reached on {squad.id}: {len(arrived_members)} humanoids executing '{task.name}'."
                    if self.lang == "en"
                    else f"Barrera sincronizada en {squad.id}: {len(arrived_members)} robots ejecutando juntos «{task.name}».",
                    severity="info",
                    metadata={"squad_id": squad.id, "task_id": task.id},
                )
            work_rate = 0.0
            for r in arrived_members:
                r.status = RobotStatus.COOPERATING
                cap_mult = 1.3 if task.required_capability in r.capabilities else 0.72
                work_rate += cap_mult
            synergy = 1.6 if self.mode == CoordinationMode.GREEDY_BASELINE else 2.5
            task.progress += (work_rate / task.required_robots) * synergy * dt
        else:
            squad.synchronized = False
            for r in arrived_members:
                r.status = RobotStatus.STAGING
