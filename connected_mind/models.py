from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Any


class Capability(str, Enum):
    LOGISTICS = "LOGISTICS"
    HEAVY_LIFT = "HEAVY_LIFT"
    WELDING = "WELDING"
    ELECTRICAL = "ELECTRICAL"
    PRECISION = "PRECISION"
    INSPECTION = "INSPECTION"


class RobotStatus(str, Enum):
    IDLE = "IDLE"
    MOVING = "MOVING"
    STAGING = "STAGING"
    CARRYING = "CARRYING"
    COOPERATING = "COOPERATING"
    WORKING = "WORKING"
    CHARGING = "CHARGING"
    FAULT = "FAULT"


STATUS_CODE: dict[RobotStatus, int] = {
    RobotStatus.IDLE: 0,
    RobotStatus.MOVING: 1,
    RobotStatus.STAGING: 2,
    RobotStatus.COOPERATING: 3,
    RobotStatus.WORKING: 4,
    RobotStatus.CHARGING: 5,
    RobotStatus.FAULT: 6,
    RobotStatus.CARRYING: 7,
}


class TaskStatus(str, Enum):
    LOCKED = "LOCKED"
    PENDING = "PENDING"
    IN_PROGRESS = "IN_PROGRESS"
    COMPLETED = "COMPLETED"


class MaterialType(str, Enum):
    STEEL_BEAM = "STEEL_BEAM"
    BATTERY_MODULE = "BATTERY_MODULE"
    WIRING_HARNESS = "WIRING_HARNESS"
    ROBOT_ACTUATOR = "ROBOT_ACTUATOR"
    PALLET_CRATE = "PALLET_CRATE"
    MED_POD = "MED_POD"
    SERVER_RACK = "SERVER_RACK"
    COOLING_MANIFOLD = "COOLING_MANIFOLD"
    IRRIGATION_TRUSS = "IRRIGATION_TRUSS"
    LITHO_MODULE = "LITHO_MODULE"


class CoordinationMode(str, Enum):
    HYBRID_S3 = "HYBRID_S3"
    DECENTRALIZED_CBBA = "DECENTRALIZED_CBBA"
    GREEDY_BASELINE = "GREEDY_BASELINE"


@dataclass(frozen=True)
class RobotArchetype:
    model_name: str
    manufacturer: str
    s2_model: str
    capabilities: tuple[Capability, ...]
    max_speed: float
    energy_efficiency: float
    payload_kg: float
    color_index: int


ROBOT_ARCHETYPES: tuple[RobotArchetype, ...] = (
    RobotArchetype(
        model_name="Figure-03-HD",
        manufacturer="Figure AI (Ref)",
        s2_model="Helix-S2-Heavy",
        capabilities=(Capability.HEAVY_LIFT, Capability.WELDING, Capability.LOGISTICS),
        max_speed=68.0,
        energy_efficiency=0.95,
        payload_kg=38.0,
        color_index=0,
    ),
    RobotArchetype(
        model_name="Figure-03-Gen",
        manufacturer="Figure AI (Ref)",
        s2_model="Helix-S2-Multi",
        capabilities=(Capability.LOGISTICS, Capability.HEAVY_LIFT, Capability.PRECISION),
        max_speed=74.0,
        energy_efficiency=1.02,
        payload_kg=28.0,
        color_index=1,
    ),
    RobotArchetype(
        model_name="Figure-03-Elec",
        manufacturer="Figure AI (Ref)",
        s2_model="Helix-S2-Dexterous",
        capabilities=(Capability.ELECTRICAL, Capability.PRECISION, Capability.WELDING),
        max_speed=72.0,
        energy_efficiency=1.06,
        payload_kg=22.0,
        color_index=2,
    ),
    RobotArchetype(
        model_name="Swift-L2",
        manufacturer="Heterogeneous Fleet",
        s2_model="VLA-Nav-Fast",
        capabilities=(Capability.LOGISTICS, Capability.INSPECTION),
        max_speed=84.0,
        energy_efficiency=1.15,
        payload_kg=20.0,
        color_index=3,
    ),
    RobotArchetype(
        model_name="Cogni-QA",
        manufacturer="Heterogeneous Fleet",
        s2_model="VLA-Inspect-Pro",
        capabilities=(Capability.INSPECTION, Capability.ELECTRICAL, Capability.PRECISION),
        max_speed=76.0,
        energy_efficiency=1.08,
        payload_kg=18.0,
        color_index=4,
    ),
)


@dataclass
class WallSegment:
    id: str
    x: float
    y: float
    width: float
    height: float

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "x": self.x,
            "y": self.y,
            "width": self.width,
            "height": self.height,
        }


@dataclass
class MaterialPayload:
    """Physical material object with rigid-body load sharing & impedance wrench telemetry."""
    id: str
    material_type: MaterialType
    mass_kg: float
    x: float
    y: float
    heading: float = 0.0
    length: float = 44.0
    carrier_ids: list[str] = field(default_factory=list)
    installed: bool = False
    task_id: str | None = None
    # Force-torque / impedance sharing state during coupled transport
    load_per_robot_kg: float = 0.0
    internal_wrench_n: float = 0.0
    imbalance_ratio: float = 0.0

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "material_type": self.material_type.value,
            "mass_kg": self.mass_kg,
            "x": round(self.x, 1),
            "y": round(self.y, 1),
            "heading": round(self.heading, 2),
            "length": self.length,
            "carrier_ids": list(self.carrier_ids),
            "installed": self.installed,
            "task_id": self.task_id,
            "load_per_robot_kg": round(self.load_per_robot_kg, 1),
            "internal_wrench_n": round(self.internal_wrench_n, 1),
            "imbalance_ratio": round(self.imbalance_ratio, 3),
        }


@dataclass
class Robot:
    id: str
    model_name: str
    manufacturer: str
    s2_model: str
    color_index: int
    capabilities: set[Capability]
    x: float
    y: float
    vx: float = 0.0
    vy: float = 0.0
    heading: float = 0.0
    max_speed: float = 72.0
    energy_efficiency: float = 1.0
    payload_kg: float = 25.0
    battery: float = 100.0
    status: RobotStatus = RobotStatus.IDLE
    current_task_id: str | None = None
    squad_id: str | None = None
    carrying_payload_id: str | None = None
    target_x: float | None = None
    target_y: float | None = None
    path: list[tuple[float, float]] = field(default_factory=list)
    charging_bay_id: str | None = None
    tasks_completed: int = 0
    handoffs_completed: int = 0
    is_external: bool = False
    sensor_radius: float = 105.0
    mesh_radio_radius: float = 280.0
    cbba_bids: dict[str, float] = field(default_factory=dict)
    cbba_winners: dict[str, str] = field(default_factory=dict)
    stall_ticks: int = 0

    def to_detail_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "model_name": self.model_name,
            "manufacturer": self.manufacturer,
            "s2_model": self.s2_model,
            "capabilities": sorted(c.value for c in self.capabilities),
            "x": round(self.x, 1),
            "y": round(self.y, 1),
            "battery": round(self.battery, 1),
            "status": self.status.value,
            "current_task_id": self.current_task_id,
            "squad_id": self.squad_id,
            "carrying_payload_id": self.carrying_payload_id,
            "tasks_completed": self.tasks_completed,
            "handoffs_completed": self.handoffs_completed,
            "is_external": self.is_external,
            "max_speed": self.max_speed,
            "payload_kg": self.payload_kg,
            "waypoints_remaining": len(self.path),
        }


@dataclass
class Zone:
    id: str
    name: str
    zone_type: str
    x: float
    y: float
    width: float
    height: float
    color: str
    phase_total: int = 0
    phase_completed: int = 0

    @property
    def progress(self) -> float:
        if self.phase_total <= 0:
            return 0.0
        return min(1.0, self.phase_completed / self.phase_total)

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "name": self.name,
            "zone_type": self.zone_type,
            "x": self.x,
            "y": self.y,
            "width": self.width,
            "height": self.height,
            "color": self.color,
            "progress": round(self.progress, 3),
        }


@dataclass
class ChargingBay:
    id: str
    x: float
    y: float
    capacity: int = 30
    occupants: set[str] = field(default_factory=set)

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "x": self.x,
            "y": self.y,
            "capacity": self.capacity,
            "occupants": len(self.occupants),
        }


@dataclass
class Obstacle:
    id: str
    label: str
    x: float
    y: float
    radius: float
    discovered: bool = False
    discovered_by: str | None = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "label": self.label,
            "x": round(self.x, 1),
            "y": round(self.y, 1),
            "radius": round(self.radius, 1),
            "discovered": self.discovered,
            "discovered_by": self.discovered_by,
        }


@dataclass
class Task:
    id: str
    name: str
    phase: int
    phase_name: str
    zone_id: str
    required_capability: Capability
    required_robots: int
    work_units: float
    x: float
    y: float
    dependencies: list[str] = field(default_factory=list)
    preconditions: list[str] = field(default_factory=list)
    effects: list[str] = field(default_factory=list)
    material_type: MaterialType | None = None
    pickup_x: float | None = None
    pickup_y: float | None = None
    payload_id: str | None = None
    payload_delivered: bool = False
    priority: int = 1
    status: TaskStatus = TaskStatus.LOCKED
    progress: float = 0.0
    assigned_robot_ids: list[str] = field(default_factory=list)
    squad_id: str | None = None

    @property
    def progress_ratio(self) -> float:
        if self.work_units <= 0:
            return 1.0
        return min(1.0, self.progress / self.work_units)

    @property
    def requires_transport(self) -> bool:
        return self.payload_id is not None and not self.payload_delivered

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "name": self.name,
            "phase": self.phase,
            "phase_name": self.phase_name,
            "zone_id": self.zone_id,
            "required_capability": self.required_capability.value,
            "required_robots": self.required_robots,
            "work_units": round(self.work_units, 1),
            "x": round(self.x, 1),
            "y": round(self.y, 1),
            "pickup_x": round(self.pickup_x, 1) if self.pickup_x is not None else None,
            "pickup_y": round(self.pickup_y, 1) if self.pickup_y is not None else None,
            "material_type": self.material_type.value if self.material_type else None,
            "payload_id": self.payload_id,
            "payload_delivered": self.payload_delivered,
            "dependencies": self.dependencies,
            "preconditions": self.preconditions,
            "effects": self.effects,
            "priority": self.priority,
            "status": self.status.value,
            "progress": round(self.progress_ratio, 3),
            "assigned_robot_ids": list(self.assigned_robot_ids),
            "squad_id": self.squad_id,
        }


@dataclass
class CooperativeSquad:
    id: str
    task_id: str
    center_x: float
    center_y: float
    required_size: int
    stage: str = "STAGING_PICKUP"
    payload_id: str | None = None
    transport_path: list[tuple[float, float]] = field(default_factory=list)
    member_slots: dict[str, tuple[float, float]] = field(default_factory=dict)
    synchronized: bool = False

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "task_id": self.task_id,
            "center_x": round(self.center_x, 1),
            "center_y": round(self.center_y, 1),
            "required_size": self.required_size,
            "stage": self.stage,
            "payload_id": self.payload_id,
            "member_ids": list(self.member_slots.keys()),
            "synchronized": self.synchronized,
        }


@dataclass
class CollectiveEvent:
    seq: int
    sim_time: float
    category: str
    severity: str
    message: str
    metadata: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return {
            "seq": self.seq,
            "sim_time": round(self.sim_time, 1),
            "category": self.category,
            "severity": self.severity,
            "message": self.message,
            "metadata": self.metadata,
        }
