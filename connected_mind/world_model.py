from __future__ import annotations

import math
from collections import defaultdict

from connected_mind.mapf import OccupancyGrid2D, SpaceTimeMAPFPlanner
from connected_mind.models import (
    ChargingBay,
    MaterialPayload,
    Obstacle,
    Robot,
    RobotStatus,
    WallSegment,
    Zone,
)


class SharedWorldModel:
    """2.5D Semantic Scene Graph, Walled Occupancy Grid, Physical Materials, and MAPF Navigation."""

    def __init__(self, width: float = 1200.0, height: float = 800.0, cell_size: float = 42.0) -> None:
        self.width = width
        self.height = height
        self.cell_size = cell_size
        self.zones: dict[str, Zone] = {}
        self.charging_bays: dict[str, ChargingBay] = {}
        self.obstacles: dict[str, Obstacle] = {}
        self.walls: list[WallSegment] = []
        self.payloads: dict[str, MaterialPayload] = {}
        self.world_predicates: set[str] = set()

        self.grid = OccupancyGrid2D(width=width, height=height, cell_size=20.0)
        self.mapf = SpaceTimeMAPFPlanner(self.grid)
        self._spatial_grid: dict[tuple[int, int], list[Robot]] = defaultdict(list)

    def reset(
        self,
        zones: list[Zone],
        charging_bays: list[ChargingBay],
        walls: list[WallSegment] | None = None,
        payloads: list[MaterialPayload] | None = None,
        obstacles: list[Obstacle] | None = None,
        initial_predicates: set[str] | None = None,
    ) -> None:
        self.zones = {z.id: z for z in zones}
        self.charging_bays = {c.id: c for c in charging_bays}
        self.walls = list(walls or [])
        self.payloads = {p.id: p for p in (payloads or [])}
        self.obstacles = {o.id: o for o in (obstacles or [])}
        self.world_predicates = set(initial_predicates or set())

        self.grid.set_walls(self.walls)
        self.grid.sync_obstacles(list(self.obstacles.values()))
        self.mapf.reservations.clear()
        self.mapf.plans_computed = 0
        self.mapf.conflicts_avoided = 0
        self._spatial_grid.clear()

    def sync_obstacles_to_grid(self) -> None:
        self.grid.sync_obstacles(list(self.obstacles.values()))

    def rebuild_spatial_index(self, robots: list[Robot]) -> None:
        grid = self._spatial_grid
        grid.clear()
        inv_cell = 1.0 / self.cell_size
        for robot in robots:
            cx = int(robot.x * inv_cell)
            cy = int(robot.y * inv_cell)
            grid[(cx, cy)].append(robot)

    def nearby_robots(self, robot: Robot, radius: float, max_neighbors: int = 8) -> list[Robot]:
        inv_cell = 1.0 / self.cell_size
        cell_span = max(1, int(math.ceil(radius * inv_cell)))
        cx = int(robot.x * inv_cell)
        cy = int(robot.y * inv_cell)
        r_sq = radius * radius
        found: list[Robot] = []
        grid = self._spatial_grid
        for dx in range(-cell_span, cell_span + 1):
            for dy in range(-cell_span, cell_span + 1):
                cell = grid.get((cx + dx, cy + dy))
                if not cell:
                    continue
                for other in cell:
                    if other.id == robot.id:
                        continue
                    ddx = robot.x - other.x
                    ddy = robot.y - other.y
                    if ddx * ddx + ddy * ddy <= r_sq:
                        found.append(other)
                        if len(found) >= max_neighbors:
                            return found
        return found

    def compute_steering(self, robot: Robot, waypoint_x: float, waypoint_y: float) -> tuple[float, float, float]:
        """Follow MAPF waypoint with smooth local collision avoidance and wall clearance."""
        dx = waypoint_x - robot.x
        dy = waypoint_y - robot.y
        dist = math.hypot(dx, dy)
        if dist < 1e-4:
            return 0.0, 0.0, 0.0

        dir_x = dx / dist
        dir_y = dy / dist
        speed = robot.max_speed * min(1.0, max(0.32, dist / 20.0))
        vx = dir_x * speed
        vy = dir_y * speed

        # Known dynamic obstacle repulsion + tangential bypass
        for obs in self.obstacles.values():
            if not obs.discovered:
                continue
            odx = robot.x - obs.x
            ody = robot.y - obs.y
            odist = math.hypot(odx, ody)
            safe_r = obs.radius + 22.0
            if odist < safe_r:
                if odist < 1e-3:
                    odx, ody, odist = 1.0, 0.0, 1.0
                nx, ny = odx / odist, ody / odist
                overlap = (safe_r - odist) / safe_r
                vx += nx * robot.max_speed * 2.0 * overlap
                vy += ny * robot.max_speed * 2.0 * overlap
                tx1, ty1 = -ny, nx
                tx2, ty2 = ny, -nx
                tx, ty = (tx1, ty1) if (tx1 * dir_x + ty1 * dir_y) >= (tx2 * dir_x + ty2 * dir_y) else (tx2, ty2)
                vx += tx * robot.max_speed * 1.4 * overlap
                vy += ty * robot.max_speed * 1.4 * overlap

        # Local inter-robot separation
        sep_radius = 13.5 if robot.status in (RobotStatus.STAGING, RobotStatus.COOPERATING, RobotStatus.CARRYING) else 17.5
        neighbors = self.nearby_robots(robot, sep_radius, max_neighbors=5)
        if neighbors:
            sx = 0.0
            sy = 0.0
            for other in neighbors:
                ndx = robot.x - other.x
                ndy = robot.y - other.y
                ndist = math.hypot(ndx, ndy)
                if ndist < 1e-3:
                    ang = (hash(robot.id) & 7) * (math.pi / 4.0)
                    sx += math.cos(ang) * 18.0
                    sy += math.sin(ang) * 18.0
                elif ndist < sep_radius:
                    weight = (sep_radius - ndist) / sep_radius
                    sx += (ndx / ndist) * weight * 34.0
                    sy += (ndy / ndist) * weight * 34.0
            vx += sx
            vy += sy

        mag = math.hypot(vx, vy)
        if mag > robot.max_speed:
            scale = robot.max_speed / mag
            vx *= scale
            vy *= scale
        return vx, vy, dist

    def clamp_and_resolve_walls(self, x: float, y: float, margin: float = 16.0) -> tuple[float, float]:
        x = max(margin, min(self.width - margin, x))
        y = max(margin, min(self.height - margin, y))

        # Push out of static structural walls (AABB resolution)
        pad = 6.0
        for w in self.walls:
            left = w.x - pad
            right = w.x + w.width + pad
            top = w.y - pad
            bottom = w.y + w.height + pad
            if left < x < right and top < y < bottom:
                dl = x - left
                dr = right - x
                dt = y - top
                db = bottom - y
                m = min(dl, dr, dt, db)
                if m == dl:
                    x = left
                elif m == dr:
                    x = right
                elif m == dt:
                    y = top
                else:
                    y = bottom

        # Push out of discovered obstacles
        for obs in self.obstacles.values():
            if not obs.discovered:
                continue
            dx = x - obs.x
            dy = y - obs.y
            dist = math.hypot(dx, dy)
            min_r = obs.radius + 7.0
            if dist < min_r:
                if dist < 1e-3:
                    dx, dy, dist = 1.0, 0.0, 1.0
                x = obs.x + (dx / dist) * min_r
                y = obs.y + (dy / dist) * min_r

        return (
            max(margin, min(self.width - margin, x)),
            max(margin, min(self.height - margin, y)),
        )

    def nearest_free_world(self, x: float, y: float) -> tuple[float, float]:
        cx, cy = self.grid.nearest_free_cell(x, y)
        return self.grid.to_world(cx, cy)

    def nearest_available_bay(self, x: float, y: float) -> ChargingBay | None:
        best: ChargingBay | None = None
        best_score = float("inf")
        for bay in self.charging_bays.values():
            dist = math.hypot(bay.x - x, bay.y - y)
            score = dist + len(bay.occupants) * 24.0
            if score < best_score:
                best_score = score
                best = bay
        return best
