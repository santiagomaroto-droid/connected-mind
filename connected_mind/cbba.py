from __future__ import annotations

import math

from connected_mind.models import Robot, RobotStatus, Task, TaskStatus
from connected_mind.network import MeshNetworkSimulator
from connected_mind.world_model import SharedWorldModel


class CBBADecentralizedAllocator:
    """Consensus-Based Bundle Algorithm (CBBA, Choi et al. IEEE TRO) running over a lossy, partitionable RF mesh.

    Supports realistic industrial radio conditions:
      - Configurable packet loss (0%-65%)
      - Split-brain RF partitions (West vs. East isolated islands that converge locally and re-merge cleanly)
    """

    def __init__(self, world: SharedWorldModel, network: MeshNetworkSimulator) -> None:
        self.world = world
        self.network = network
        self.consensus_rounds: int = 0
        self.gossip_messages: int = 0
        self.last_mesh_links: list[tuple[float, float, float, float]] = []

    def compute_marginal_utility(self, robot: Robot, task: Task) -> float:
        has_cap = task.required_capability in robot.capabilities
        cap_score = 520.0 if has_cap else 80.0
        tx = task.pickup_x if task.requires_transport and task.pickup_x is not None else task.x
        ty = task.pickup_y if task.requires_transport and task.pickup_y is not None else task.y
        dist = math.hypot(robot.x - tx, robot.y - ty)
        partial_team_bonus = 185.0 if len(task.assigned_robot_ids) > 0 else 0.0
        return (
            cap_score
            + partial_team_bonus
            + task.priority * 110.0
            + robot.battery * 1.15
            - dist * 0.68
        )

    def run_consensus_round(
        self,
        robots: dict[str, Robot],
        tasks: dict[str, Task],
        low_battery_cutoff: float = 22.0,
        gossip_hops: int = 4,
    ) -> dict[str, list[Robot]]:
        idle_robots = [
            r
            for r in robots.values()
            if r.status == RobotStatus.IDLE and r.battery > low_battery_cutoff
        ]
        open_tasks = [
            t
            for t in tasks.values()
            if t.status in (TaskStatus.PENDING, TaskStatus.IN_PROGRESS)
            and len(t.assigned_robot_ids) < t.required_robots
        ]
        self.last_mesh_links = []
        if not idle_robots or not open_tasks:
            # Keep P2P mesh heartbeat links visible (strictly respecting RF partition islands)
            active_nodes = [r for r in robots.values() if r.status != RobotStatus.FAULT]
            if len(active_nodes) >= 2:
                self.world.rebuild_spatial_index(active_nodes)
                hb_links: list[tuple[float, float, float, float]] = []
                for r in active_nodes[:: max(1, len(active_nodes) // 32)]:
                    peers = self.world.nearby_robots(r, r.mesh_radio_radius, max_neighbors=2)
                    for p in peers:
                        if self.network.island_of(r.x) == self.network.island_of(p.x):
                            hb_links.append((r.x, r.y, p.x, p.y))
                            if len(hb_links) >= 48:
                                break
                    if len(hb_links) >= 48:
                        break
                self.last_mesh_links = hb_links
            return {}

        # Build auction slots
        slot_to_task: dict[str, Task] = {}
        for t in open_tasks:
            needed = t.required_robots - len(t.assigned_robot_ids)
            for s in range(needed):
                slot_to_task[f"{t.id}#slot{s}"] = t

        # Phase 1: Local System 2 utility bidding (island-aware during split-brain partitions)
        robot_choice: dict[str, str | None] = {}
        for r in idle_robots:
            r.cbba_bids.clear()
            r.cbba_winners.clear()
            r_island = self.network.island_of(r.x)
            best_slot: str | None = None
            best_u = -1e9
            for skey, t in slot_to_task.items():
                # During split-brain partition, prefer tasks accessible on local side, falling back smoothly if needed
                tx = t.pickup_x if t.requires_transport and t.pickup_x is not None else t.x
                cross_penalty = 95.0 if (self.network.partition_active and self.network.island_of(tx) != r_island) else 0.0
                u = self.compute_marginal_utility(r, t) - cross_penalty
                if u > best_u:
                    best_u = u
                    best_slot = skey
            if best_slot is not None and best_u > -500.0:
                r.cbba_bids[best_slot] = best_u
                r.cbba_winners[best_slot] = r.id
                robot_choice[r.id] = best_slot
            else:
                robot_choice[r.id] = None

        # Phase 2: Peer-to-peer RF gossip through MeshNetworkSimulator (enforcing packet loss & split-brain walls)
        all_active = [r for r in robots.values() if r.status != RobotStatus.FAULT]
        self.world.rebuild_spatial_index(all_active)

        neighbors_map: dict[str, list[Robot]] = {}
        visual_links: list[tuple[float, float, float, float]] = []

        # Group idle robots by island for fallback peer discovery when sparse
        by_island: dict[int, list[Robot]] = {0: [], 1: []}
        for r in idle_robots:
            by_island[self.network.island_of(r.x)].append(r)

        for r in idle_robots:
            peers = [
                p
                for p in self.world.nearby_robots(r, r.mesh_radio_radius, max_neighbors=8)
                if p.status == RobotStatus.IDLE
            ]
            if not peers:
                same_isl = by_island[self.network.island_of(r.x)]
                if len(same_isl) > 1:
                    idx = same_isl.index(r)
                    peers = [same_isl[(idx + 1) % len(same_isl)]]
            neighbors_map[r.id] = peers

        # Increase gossip hops slightly when packet loss is high so convergence remains robust
        eff_hops = gossip_hops + (2 if self.network.packet_loss_rate >= 0.25 else 0)

        for hop in range(eff_hops):
            self.consensus_rounds += 1
            for r in idle_robots:
                for p in neighbors_map.get(r.id, ()):
                    if not self.network.can_communicate(p, r):
                        continue
                    self.gossip_messages += 1
                    if hop == 0 and len(visual_links) < 95:
                        visual_links.append((p.x, p.y, r.x, r.y))
                    for skey, p_bid in p.cbba_bids.items():
                        p_win = p.cbba_winners.get(skey, "")
                        cur_bid = r.cbba_bids.get(skey, -1e9)
                        cur_win = r.cbba_winners.get(skey, "")
                        if p_bid > cur_bid + 1e-6 or (abs(p_bid - cur_bid) <= 1e-6 and p_win > cur_win):
                            r.cbba_bids[skey] = p_bid
                            r.cbba_winners[skey] = p_win

                chosen = robot_choice.get(r.id)
                if chosen is not None and r.cbba_winners.get(chosen) != r.id:
                    best_alt: str | None = None
                    best_alt_u = -1e9
                    for skey, t in slot_to_task.items():
                        u = self.compute_marginal_utility(r, t)
                        cur_bid = r.cbba_bids.get(skey, -1e9)
                        if u > cur_bid + 1e-6 and u > best_alt_u:
                            best_alt_u = u
                            best_alt = skey
                    if best_alt is not None:
                        r.cbba_bids[best_alt] = best_alt_u
                        r.cbba_winners[best_alt] = r.id
                        robot_choice[r.id] = best_alt
                    else:
                        robot_choice[r.id] = None

        self.last_mesh_links = visual_links

        # Phase 3: Commit winners per slot (resolving any residual split-brain duplicate claims cleanly)
        slot_winners: dict[str, tuple[float, Robot]] = {}
        for r in idle_robots:
            skey = robot_choice.get(r.id)
            if skey is None or r.cbba_winners.get(skey) != r.id:
                continue
            bid = r.cbba_bids.get(skey, -1e9)
            existing = slot_winners.get(skey)
            if existing is None or bid > existing[0] or (abs(bid - existing[0]) <= 1e-6 and r.id > existing[1].id):
                slot_winners[skey] = (bid, r)

        assignments: dict[str, list[Robot]] = {}
        for skey, (_, winner) in slot_winners.items():
            task = slot_to_task[skey]
            assignments.setdefault(task.id, []).append(winner)
        return assignments
