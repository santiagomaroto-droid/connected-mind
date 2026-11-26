from __future__ import annotations

from typing import Any, Literal

from pydantic import BaseModel, Field

from connected_mind.models import Capability, Robot, RobotStatus


# --- ROS 2 / DDS & Helix System 3 -> System 2 -> System 1 Typed Message Contracts ---

class Pose2DMsg(BaseModel):
    """Mirrors ROS 2 geometry_msgs/msg/Pose2D."""
    x: float
    y: float
    theta: float = 0.0


class NavPathMsg(BaseModel):
    """Mirrors ROS 2 nav_msgs/msg/Path (2D floorplan projection)."""
    frame_id: str = "map"
    waypoints: list[Pose2DMsg] = Field(default_factory=list)


class RobotStateMsg(BaseModel):
    """System 2 -> System 3 telemetry contract (compatible with Open-RMF / ROS 2 fleet_msgs)."""
    robot_id: str
    model_name: str = "Figure-03-External"
    manufacturer: str = "ROS2-Bridge"
    s2_model: str = "Helix-S2-External"
    capabilities: list[str] = Field(default_factory=lambda: ["LOGISTICS", "HEAVY_LIFT"])
    pose: Pose2DMsg
    battery_pct: float = Field(default=100.0, ge=0.0, le=100.0)
    fault: bool = False
    payload_kg: float = 25.0


class SkillDirectiveMsg(BaseModel):
    """System 3 -> System 2 -> System 1 execution directive issued to a physical humanoid."""
    robot_id: str
    directive: Literal[
        "IDLE_STANDBY",
        "NAVIGATE_PATH",
        "GRASP_RIGID_PAYLOAD",
        "COUPLED_CARRY",
        "EXECUTE_MANIPULATION",
        "DOCK_CHARGE",
        "SAFE_HOLD",
    ]
    task_id: str | None = None
    squad_id: str | None = None
    payload_id: str | None = None
    target_pose: Pose2DMsg | None = None
    nav_path: NavPathMsg = Field(default_factory=NavPathMsg)
    safety_max_speed_mps: float = 1.5


class ROS2FleetBridge:
    """Protocol gateway connecting external ROS 2 / Isaac Sim / MuJoCo / real humanoid S2 nodes to System 3."""

    def __init__(self) -> None:
        self.last_directives: dict[str, SkillDirectiveMsg] = {}

    def register_robot(self, robots: dict[str, Robot], msg: RobotStateMsg) -> Robot:
        parsed_caps = {
            Capability(c) for c in msg.capabilities if c in Capability._value2member_map_
        } or {Capability.LOGISTICS}
        robot = Robot(
            id=msg.robot_id,
            model_name=msg.model_name,
            manufacturer=msg.manufacturer,
            s2_model=msg.s2_model,
            color_index=1,
            capabilities=parsed_caps,
            x=msg.pose.x,
            y=msg.pose.y,
            heading=msg.pose.theta,
            battery=msg.battery_pct,
            payload_kg=msg.payload_kg,
            status=RobotStatus.FAULT if msg.fault else RobotStatus.IDLE,
            is_external=True,
        )
        robots[msg.robot_id] = robot
        return robot

    def ingest_telemetry_and_build_directive(
        self,
        robots: dict[str, Robot],
        robot_id: str,
        x: float,
        y: float,
        theta: float,
        battery: float,
        fault: bool = False,
    ) -> SkillDirectiveMsg | None:
        robot = robots.get(robot_id)
        if robot is None:
            return None

        robot.x = x
        robot.y = y
        robot.heading = theta
        robot.battery = max(0.0, min(100.0, battery))
        if fault:
            robot.status = RobotStatus.FAULT

        directive_type = self._map_status_to_directive(robot)
        target_pose = (
            Pose2DMsg(x=robot.target_x, y=robot.target_y, theta=robot.heading)
            if robot.target_x is not None and robot.target_y is not None
            else None
        )
        nav_path = NavPathMsg(
            frame_id="map",
            waypoints=[Pose2DMsg(x=wx, y=wy) for wx, wy in robot.path[:20]],
        )
        directive = SkillDirectiveMsg(
            robot_id=robot.id,
            directive=directive_type,
            task_id=robot.current_task_id,
            squad_id=robot.squad_id,
            payload_id=robot.carrying_payload_id,
            target_pose=target_pose,
            nav_path=nav_path,
            safety_max_speed_mps=1.2 if robot.carrying_payload_id else 1.8,
        )
        self.last_directives[robot.id] = directive
        return directive

    def _map_status_to_directive(self, robot: Robot) -> Literal[
        "IDLE_STANDBY",
        "NAVIGATE_PATH",
        "GRASP_RIGID_PAYLOAD",
        "COUPLED_CARRY",
        "EXECUTE_MANIPULATION",
        "DOCK_CHARGE",
        "SAFE_HOLD",
    ]:
        if robot.status == RobotStatus.FAULT:
            return "SAFE_HOLD"
        if robot.status == RobotStatus.CHARGING:
            return "DOCK_CHARGE"
        if robot.status == RobotStatus.STAGING:
            return "GRASP_RIGID_PAYLOAD"
        if robot.status == RobotStatus.CARRYING:
            return "COUPLED_CARRY"
        if robot.status in (RobotStatus.WORKING, RobotStatus.COOPERATING):
            return "EXECUTE_MANIPULATION"
        if robot.status == RobotStatus.MOVING:
            return "NAVIGATE_PATH"
        return "IDLE_STANDBY"

    def schema_manifest(self) -> dict[str, Any]:
        """Export OpenAPI/JSON Schema contracts for ROS 2 / Helix S2 integrators."""
        return {
            "protocol": "ConnectedMind-S3-ROS2-Bridge/2.0",
            "architecture": "System 3 (Fleet Collective OS) -> System 2 (VLA Semantic Agent) -> System 1 (Reactive Motor Policy)",
            "schemas": {
                "RobotStateMsg": RobotStateMsg.model_json_schema(),
                "SkillDirectiveMsg": SkillDirectiveMsg.model_json_schema(),
            },
        }
