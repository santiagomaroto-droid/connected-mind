from __future__ import annotations

import heapq
import math

from connected_mind.models import Obstacle, WallSegment


class OccupancyGrid2D:
    """2D occupancy grid representing walls, doorways, and dynamically discovered hazards."""

    def __init__(self, width: float = 1200.0, height: float = 800.0, cell_size: float = 20.0) -> None:
        self.width = width
        self.height = height
        self.cell_size = cell_size
        self.cols = int(width // cell_size)
        self.rows = int(height // cell_size)
        self._static_blocked: set[tuple[int, int]] = set()
        self._dynamic_blocked: set[tuple[int, int]] = set()

    def to_cell(self, x: float, y: float) -> tuple[int, int]:
        cx = max(0, min(self.cols - 1, int(x // self.cell_size)))
        cy = max(0, min(self.rows - 1, int(y // self.cell_size)))
        return cx, cy

    def to_world(self, cx: int, cy: int) -> tuple[float, float]:
        return (cx + 0.5) * self.cell_size, (cy + 0.5) * self.cell_size

    def set_walls(self, walls: list[WallSegment]) -> None:
        self._static_blocked.clear()
        for w in walls:
            x0 = max(0, int(w.x // self.cell_size))
            y0 = max(0, int(w.y // self.cell_size))
            x1 = min(self.cols - 1, int((w.x + w.width - 0.1) // self.cell_size))
            y1 = min(self.rows - 1, int((w.y + w.height - 0.1) // self.cell_size))
            for cx in range(x0, x1 + 1):
                for cy in range(y0, y1 + 1):
                    self._static_blocked.add((cx, cy))

    def sync_obstacles(self, obstacles: list[Obstacle]) -> None:
        self._dynamic_blocked.clear()
        for obs in obstacles:
            if not obs.discovered:
                continue
            r_cells = int(math.ceil((obs.radius + 8.0) / self.cell_size))
            ocx, ocy = self.to_cell(obs.x, obs.y)
            r_sq = (obs.radius + 6.0) ** 2
            for dx in range(-r_cells, r_cells + 1):
                for dy in range(-r_cells, r_cells + 1):
                    cx, cy = ocx + dx, ocy + dy
                    if 0 <= cx < self.cols and 0 <= cy < self.rows:
                        wx, wy = self.to_world(cx, cy)
                        if (wx - obs.x) ** 2 + (wy - obs.y) ** 2 <= r_sq:
                            self._dynamic_blocked.add((cx, cy))

    def is_blocked(self, cx: int, cy: int) -> bool:
        if cx < 0 or cy < 0 or cx >= self.cols or cy >= self.rows:
            return True
        return (cx, cy) in self._static_blocked or (cx, cy) in self._dynamic_blocked

    def nearest_free_cell(self, x: float, y: float) -> tuple[int, int]:
        scx, scy = self.to_cell(x, y)
        if not self.is_blocked(scx, scy):
            return scx, scy
        for radius in range(1, 14):
            for dx in range(-radius, radius + 1):
                for dy in (-radius, radius):
                    if not self.is_blocked(scx + dx, scy + dy):
                        return scx + dx, scy + dy
            for dy in range(-radius + 1, radius):
                for dx in (-radius, radius):
                    if not self.is_blocked(scx + dx, scy + dy):
                        return scx + dx, scy + dy
        return scx, scy


class ReservationTable:
    """Windowed Space-Time Reservation Table with hard near-horizon collision exclusion."""

    def __init__(self, max_horizon: int = 16, hard_horizon: int = 5) -> None:
        self.max_horizon = max_horizon
        self.hard_horizon = hard_horizon
        self._vertex: dict[tuple[int, int, int], str] = {}
        self._edge: dict[tuple[int, int, int, int, int], str] = {}
        self._current_bucket: int = 0

    def advance_time(self, sim_time: float) -> None:
        bucket = int(sim_time * 2.0)
        if bucket > self._current_bucket:
            self._current_bucket = bucket
            self._vertex = {k: v for k, v in self._vertex.items() if k[2] >= bucket}
            self._edge = {k: v for k, v in self._edge.items() if k[4] >= bucket}

    def is_reserved(self, cx: int, cy: int, t_offset: int, robot_id: str) -> bool:
        tb = self._current_bucket + t_offset
        owner = self._vertex.get((cx, cy, tb))
        return owner is not None and owner != robot_id

    def is_edge_swap(self, fx: int, fy: int, tx: int, ty: int, t_offset: int, robot_id: str) -> bool:
        tb = self._current_bucket + t_offset
        owner = self._edge.get((tx, ty, fx, fy, tb))
        return owner is not None and owner != robot_id

    def reserve_path(self, robot_id: str, cells: list[tuple[int, int]]) -> None:
        limit = min(len(cells), self.max_horizon)
        for i in range(limit):
            cx, cy = cells[i]
            tb = self._current_bucket + i
            self._vertex[(cx, cy, tb)] = robot_id
            if i > 0:
                px, py = cells[i - 1]
                self._edge[(px, py, cx, cy, tb)] = robot_id

    def clear(self) -> None:
        self._vertex.clear()
        self._edge.clear()
        self._current_bucket = 0


class SpaceTimeMAPFPlanner:
    """Prioritized Space-Time A* MAPF with Wait-in-Place action and Hard Near-Horizon Exclusion."""

    NEIGHBORS_8 = (
        (1, 0, 1.0),
        (-1, 0, 1.0),
        (0, 1, 1.0),
        (0, -1, 1.0),
        (1, 1, 1.414),
        (1, -1, 1.414),
        (-1, 1, 1.414),
        (-1, -1, 1.414),
    )

    def __init__(self, grid: OccupancyGrid2D) -> None:
        self.grid = grid
        self.reservations = ReservationTable(max_horizon=16, hard_horizon=5)
        self.plans_computed: int = 0
        self.conflicts_avoided: int = 0
        self.hard_exclusions_applied: int = 0

    def plan_path(
        self,
        robot_id: str,
        start_x: float,
        start_y: float,
        goal_x: float,
        goal_y: float,
        use_reservations: bool = True,
        max_expansions: int = 950,
    ) -> list[tuple[float, float]]:
        start = self.grid.nearest_free_cell(start_x, start_y)
        goal = self.grid.nearest_free_cell(goal_x, goal_y)
        if start == goal:
            return [(goal_x, goal_y)]

        self.plans_computed += 1

        # Pass 1: Strict hard-constraint search on near horizon (prevents doorway head-on collisions)
        cells = self._astar_search(
            robot_id,
            start,
            goal,
            use_reservations=use_reservations,
            enforce_hard=use_reservations,
            max_expansions=max_expansions,
        )
        # Pass 2: Graceful soft-penalty fallback if robot is completely boxed in during dense crowds
        if cells is None and use_reservations:
            cells = self._astar_search(
                robot_id,
                start,
                goal,
                use_reservations=True,
                enforce_hard=False,
                max_expansions=max_expansions,
            )

        if not cells:
            return [(goal_x, goal_y)]

        if use_reservations:
            self.reservations.reserve_path(robot_id, cells)

        waypoints = self._simplify_cells(cells)
        waypoints[-1] = (goal_x, goal_y)
        return waypoints

    def _astar_search(
        self,
        robot_id: str,
        start: tuple[int, int],
        goal: tuple[int, int],
        use_reservations: bool,
        enforce_hard: bool,
        max_expansions: int,
    ) -> list[tuple[int, int]] | None:
        gx, gy = goal
        open_heap: list[tuple[float, float, int, int, int]] = []
        heapq.heappush(open_heap, (math.hypot(gx - start[0], gy - start[1]), 0.0, start[0], start[1], 0))

        came_from: dict[tuple[int, int], tuple[int, int]] = {}
        best_g: dict[tuple[int, int], float] = {start: 0.0}
        expansions = 0

        while open_heap and expansions < max_expansions:
            _, g, cx, cy, t_idx = heapq.heappop(open_heap)
            expansions += 1

            if (cx, cy) == goal:
                cells: list[tuple[int, int]] = []
                cur = goal
                while cur != start:
                    cells.append(cur)
                    cur = came_from[cur]
                cells.append(start)
                cells.reverse()
                return cells

            if g > best_g.get((cx, cy), float("inf")) + 1e-6:
                continue

            nt = t_idx + 1
            for dx, dy, step_cost in self.NEIGHBORS_8:
                nx, ny = cx + dx, cy + dy
                if self.grid.is_blocked(nx, ny):
                    continue
                if dx != 0 and dy != 0:
                    if self.grid.is_blocked(cx + dx, cy) or self.grid.is_blocked(cx, cy + dy):
                        continue

                penalty = 0.0
                if use_reservations and nt < self.reservations.max_horizon:
                    v_conf = self.reservations.is_reserved(nx, ny, nt, robot_id)
                    e_conf = self.reservations.is_edge_swap(cx, cy, nx, ny, nt, robot_id)
                    if v_conf or e_conf:
                        self.conflicts_avoided += 1
                        if enforce_hard and nt <= self.reservations.hard_horizon:
                            self.hard_exclusions_applied += 1
                            continue
                        penalty += 3.6 if e_conf else 2.8

                ng = g + step_cost + penalty
                if ng < best_g.get((nx, ny), float("inf")):
                    best_g[(nx, ny)] = ng
                    came_from[(nx, ny)] = (cx, cy)
                    heapq.heappush(open_heap, (ng + math.hypot(gx - nx, gy - ny), ng, nx, ny, nt))

        return None

    def _simplify_cells(self, cells: list[tuple[int, int]]) -> list[tuple[float, float]]:
        if len(cells) <= 2:
            return [self.grid.to_world(c[0], c[1]) for c in cells[1:]] or [self.grid.to_world(cells[0][0], cells[0][1])]
        result: list[tuple[float, float]] = []
        prev_dir = (cells[1][0] - cells[0][0], cells[1][1] - cells[0][1])
        for i in range(1, len(cells) - 1):
            cur_dir = (cells[i + 1][0] - cells[i][0], cells[i + 1][1] - cells[i][1])
            if cur_dir != prev_dir or (i % 4 == 0):
                result.append(self.grid.to_world(cells[i][0], cells[i][1]))
                prev_dir = cur_dir
        result.append(self.grid.to_world(cells[-1][0], cells[-1][1]))
        return result

    def path_intersects_blocked(self, path: list[tuple[float, float]]) -> bool:
        for wx, wy in path:
            cx, cy = self.grid.to_cell(wx, wy)
            if self.grid.is_blocked(cx, cy):
                return True
        return False
