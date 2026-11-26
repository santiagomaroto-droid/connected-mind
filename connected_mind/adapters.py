from __future__ import annotations

import math
from abc import ABC, abstractmethod

from connected_mind.event_bus import CollectiveEventBus
from connected_mind.models import Robot, RobotStatus
from connected_mind.world_model import SharedWorldModel


class FleetAdapter(ABC):
    """Hardware-agnostic S1/S2 execution adapter connecting System 3 to simulated or real humanoid fleets."""

    @abstractmethod
    def step_fleet(
        self,
        robots: dict[str, Robot],
        world: SharedWorldModel,
        bus: CollectiveEventBus,
        sim_time: float,
        dt: float,
    ) -> None:
        ...

    @abstractmethod
    def emergency_stop(self, robots: dict[str, Robot]) -> None:
        ...


class SimulatedHumanoidAdapter(FleetAdapter):
    """Physics, MAPF waypoint follower, deadlock resolver, and collective perception scanner for 20-500+ humanoids."""

    def __init__(self) -> None:
        self.near_miss_events: int = 0
        self.deadlocks_broken: int = 0

    def reset_metrics(self) -> None:
        self.near_miss_events = 0
        self.deadlocks_broken = 0

    def step_fleet(
        self,
        robots: dict[str, Robot],
        world: SharedWorldModel,
        bus: CollectiveEventBus,
        sim_time: float,
        dt: float,
    ) -> None:
        robot_list = list(robots.values())
        world.rebuild_spatial_index(robot_list)

        undiscovered_obstacles = [o for o in world.obstacles.values() if not o.discovered]
        obstacle_just_discovered = False

        for robot in robot_list:
            if robot.is_external:
                continue
            if robot.status == RobotStatus.FAULT:
                robot.vx = 0.0
                robot.vy = 0.0
                continue

            # Collective Perception: local sensor sweep detects uncharted hazards and broadcasts globally
            if undiscovered_obstacles:
                for obs in list(undiscovered_obstacles):
                    if math.hypot(robot.x - obs.x, robot.y - obs.y) <= robot.sensor_radius + obs.radius:
                        obs.discovered = True
                        obs.discovered_by = robot.id
                        undiscovered_obstacles.remove(obs)
                        obstacle_just_discovered = True
                        bus.publish(
                            sim_time,
                            "PERCEPTION",
                            f"{robot.id} detectó «{obs.label}» vía sensores locales: rejilla MAPF global actualizada para toda la flota.",
                            severity="warning",
                            metadata={"obstacle_id": obs.id, "robot_id": robot.id},
                        )

            # Skip individual steering for robots kinematically locked to a RigidPayload transport squad
            if robot.status == RobotStatus.CARRYING and robot.squad_id is not None:
                robot.battery = max(1.0, robot.battery - (1.35 / robot.energy_efficiency) * dt)
                continue

            # Follow MAPF waypoints for MOVING, solo CARRYING, or routing to CHARGING
            if robot.status == RobotStatus.CHARGING and robot.target_x is not None and robot.target_y is not None:
                dist_bay = math.hypot(robot.x - robot.target_x, robot.y - robot.target_y)
                if dist_bay <= 20.0:
                    robot.vx = 0.0
                    robot.vy = 0.0
                    robot.path.clear()
                    robot.battery = min(100.0, robot.battery + 19.0 * dt)
                else:
                    self._follow_path(robot, world, dt)
                    robot.battery = max(1.0, robot.battery - (0.55 / robot.energy_efficiency) * dt)
            elif robot.status in (RobotStatus.MOVING, RobotStatus.CARRYING) and robot.target_x is not None and robot.target_y is not None:
                self._follow_path(robot, world, dt)
                drain = 1.05 if robot.status == RobotStatus.CARRYING else 0.82
                robot.battery = max(1.0, robot.battery - (drain / robot.energy_efficiency) * dt)
            elif robot.status in (RobotStatus.WORKING, RobotStatus.COOPERATING):
                robot.vx = 0.0
                robot.vy = 0.0
                drain = 1.25 if robot.status == RobotStatus.COOPERATING else 1.02
                robot.battery = max(1.0, robot.battery - (drain / robot.energy_efficiency) * dt)
            elif robot.status == RobotStatus.STAGING:
                robot.vx = 0.0
                robot.vy = 0.0
                robot.battery = max(1.0, robot.battery - (0.35 / robot.energy_efficiency) * dt)
            else:
                # IDLE robots gently separate without entering walls
                neighbors = world.nearby_robots(robot, 16.0, max_neighbors=3)
                if neighbors:
                    sx = sum(robot.x - o.x for o in neighbors)
                    sy = sum(robot.y - o.y for o in neighbors)
                    mag = math.hypot(sx, sy)
                    if mag > 1e-3:
                        robot.vx = (sx / mag) * 12.0
                        robot.vy = (sy / mag) * 12.0
                        self._integrate_position(robot, world, dt)
                else:
                    robot.vx = 0.0
                    robot.vy = 0.0
                robot.battery = max(1.0, robot.battery - 0.10 * dt)

        # If a new hazard was discovered, update occupancy grid and invalidate obstructed paths
        if obstacle_just_discovered:
            world.sync_obstacles_to_grid()
            for r in robot_list:
                if r.path and world.mapf.path_intersects_blocked(r.path):
                    r.path.clear()

    def _follow_path(self, robot: Robot, world: SharedWorldModel, dt: float) -> None:
        if not robot.path and robot.target_x is not None and robot.target_y is not None:
            robot.path = world.mapf.plan_path(
                robot_id=robot.id,
                start_x=robot.x,
                start_y=robot.y,
                goal_x=robot.target_x,
                goal_y=robot.target_y,
                use_reservations=True,
            )

        if not robot.path:
            return

        # Pop reached intermediate waypoints
        while len(robot.path) > 1 and math.hypot(robot.x - robot.path[0][0], robot.y - robot.path[0][1]) <= 15.0:
            robot.path.pop(0)

        wx, wy = robot.path[0]
        prev_x, prev_y = robot.x, robot.y
        vx, vy, _ = world.compute_steering(robot, wx, wy)
        robot.vx, robot.vy = vx, vy
        self._integrate_position(robot, world, dt)

        # Track close proximity near-misses for quantitative MAPF benchmarks
        close = world.nearby_robots(robot, 7.5, max_neighbors=1)
        if close:
            self.near_miss_events += 1

        # Deadlock / local-stall watchdog: replan via Space-Time A* if stuck against traffic/corner
        moved = math.hypot(robot.x - prev_x, robot.y - prev_y)
        if moved < 0.35 and robot.target_x is not None and robot.target_y is not None:
            robot.stall_ticks += 1
            if robot.stall_ticks >= 14:
                robot.stall_ticks = 0
                self.deadlocks_broken += 1
                robot.path = world.mapf.plan_path(
                    robot_id=robot.id,
                    start_x=robot.x,
                    start_y=robot.y,
                    goal_x=robot.target_x,
                    goal_y=robot.target_y,
                    use_reservations=True,
                )
        else:
            robot.stall_ticks = 0

    def _integrate_position(self, robot: Robot, world: SharedWorldModel, dt: float) -> None:
        nx = robot.x + robot.vx * dt
        ny = robot.y + robot.vy * dt
        nx, ny = world.clamp_and_resolve_walls(nx, ny)
        robot.x = nx
        robot.y = ny
        if abs(robot.vx) > 0.5 or abs(robot.vy) > 0.5:
            robot.heading = math.atan2(robot.vy, robot.vx)

    def emergency_stop(self, robots: dict[str, Robot]) -> None:
        for robot in robots.values():
            robot.vx = 0.0
            robot.vy = 0.0
            robot.path.clear()
