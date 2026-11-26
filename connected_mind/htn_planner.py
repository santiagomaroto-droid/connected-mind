from __future__ import annotations

import hashlib
import json
import math
import os
import re
from collections import deque
from dataclasses import dataclass, field
from typing import Any, Protocol

from connected_mind.mapf import OccupancyGrid2D
from connected_mind.models import (
    Capability,
    ChargingBay,
    MaterialPayload,
    MaterialType,
    Task,
    TaskStatus,
    WallSegment,
    Zone,
)


@dataclass
class MissionPlan:
    preset_id: str
    title: str
    objective_text: str
    zones: list[Zone]
    walls: list[WallSegment]
    charging_bays: list[ChargingBay]
    payloads: list[MaterialPayload]
    tasks: list[Task]
    initial_predicates: set[str] = field(default_factory=set)
    validation_report: dict[str, object] = field(default_factory=dict)


class LLMGoalCompiler(Protocol):
    """Pluggable interface for compiling arbitrary natural language goals into HTN specs via an LLM."""

    def compile(self, objective_text: str, fleet_size: int) -> MissionPlan | None:
        ...


class OpenAICompatibleLLMCompiler:
    """Optional real LLM HTN compiler (OpenAI / Gemini OpenAI-compat / local Ollama) gated by symbolic verification.

    Activated automatically if OPENAI_API_KEY is present in the environment; otherwise gracefully returns None
    so the deterministic procedural multi-domain HTN synthesizer handles offline execution.
    """

    def __init__(self, api_key: str | None = None, base_url: str | None = None, model: str = "gpt-4o-mini") -> None:
        self.api_key = api_key or os.getenv("OPENAI_API_KEY")
        self.base_url = (base_url or os.getenv("OPENAI_BASE_URL", "https://api.openai.com/v1")).rstrip("/")
        self.model = os.getenv("CONNECTED_MIND_LLM_MODEL", model)

    def compile(self, objective_text: str, fleet_size: int) -> MissionPlan | None:
        if not self.api_key:
            return None
        try:
            import httpx

            prompt = (
                "You are a System 3 Robotics HTN Mission Planner. Given a user objective for a humanoid fleet, "
                "return ONLY valid JSON with keys: domain_title (str), zone_names (list of 5 short Spanish names: "
                "[depot, hall_north, hall_south, utility, qa]), rigid_payload_label (str), phase1_verb (str), "
                "phase2_verb (str), phase3_verb (str), phase4_verb (str), phase5_verb (str). "
                f"Objective: {objective_text}"
            )
            resp = httpx.post(
                f"{self.base_url}/chat/completions",
                headers={"Authorization": f"Bearer {self.api_key}", "Content-Type": "application/json"},
                json={
                    "model": self.model,
                    "messages": [{"role": "user", "content": prompt}],
                    "response_format": {"type": "json_object"},
                    "temperature": 0.2,
                },
                timeout=8.0,
            )
            resp.raise_for_status()
            spec = json.loads(resp.json()["choices"][0]["message"]["content"])
            return _synthesize_from_spec(objective_text, fleet_size, spec, source="llm")
        except Exception:
            return None


class HTNPlanValidationError(ValueError):
    """Raised when a generated HTN plan violates DAG acyclicity, spatial clearance, or precondition invariants."""


def _default_charging_bays(fleet_size: int) -> list[ChargingBay]:
    cap = max(25, fleet_size // 3)
    return [
        ChargingBay(id="CHG-NW", x=76.0, y=58.0, capacity=cap),
        ChargingBay(id="CHG-NE", x=1124.0, y=58.0, capacity=cap),
        ChargingBay(id="CHG-SW", x=76.0, y=742.0, capacity=cap),
        ChargingBay(id="CHG-SE", x=1124.0, y=742.0, capacity=cap),
    ]


def _scale_factor(fleet_size: int) -> int:
    if fleet_size >= 400:
        return 5
    if fleet_size >= 180:
        return 4
    if fleet_size >= 80:
        return 3
    if fleet_size >= 35:
        return 2
    return 1


def _slot_in_zone(zone: Zone, index: int, total: int) -> tuple[float, float]:
    cols = max(1, math.ceil(math.sqrt(total)))
    rows = max(1, math.ceil(total / cols))
    col = index % cols
    row = index // cols
    pad_x = min(46.0, zone.width * 0.20)
    pad_y = min(42.0, zone.height * 0.22)
    usable_w = max(20.0, zone.width - 2 * pad_x)
    usable_h = max(20.0, zone.height - 2 * pad_y)
    fx = 0.5 if cols == 1 else col / (cols - 1)
    fy = 0.5 if rows == 1 else row / (rows - 1)
    return (zone.x + pad_x + fx * usable_w, zone.y + pad_y + fy * usable_h)


def _procedural_layout_variant(seed_key: str, zone_names: list[str], palette: list[str]) -> tuple[list[Zone], list[WallSegment]]:
    """Generate distinct structural wall & zone geometries so arbitrary objectives produce unique floorplans."""
    h = int(hashlib.sha256(seed_key.encode("utf-8")).hexdigest()[:8], 16)
    variant = h % 3

    if variant == 0:
        # Central-Spine Twin-Bay Industrial Layout
        zones = [
            Zone("Z-DEPOT", zone_names[0], "depot", 60, 145, 190, 510, palette[0]),
            Zone("Z-A", zone_names[1], "structure", 320, 105, 385, 240, palette[1]),
            Zone("Z-B", zone_names[2], "assembly", 320, 455, 385, 240, palette[2]),
            Zone("Z-C", zone_names[3], "energy", 780, 105, 330, 240, palette[3]),
            Zone("Z-D", zone_names[4], "qa", 780, 455, 330, 240, palette[4]),
        ]
        walls = [
            WallSegment("W-1", 275, 95, 18, 70),
            WallSegment("W-2", 275, 290, 18, 210),
            WallSegment("W-3", 275, 625, 18, 80),
            WallSegment("W-4", 325, 390, 150, 18),
            WallSegment("W-5", 595, 390, 130, 18),
            WallSegment("W-6", 740, 105, 18, 70),
            WallSegment("W-7", 740, 295, 18, 205),
            WallSegment("W-8", 740, 625, 18, 75),
        ]
    elif variant == 1:
        # Three-Hall Vertical Cleanroom / Data Center Corridor Layout
        zones = [
            Zone("Z-DEPOT", zone_names[0], "depot", 65, 130, 185, 540, palette[0]),
            Zone("Z-A", zone_names[1], "structure", 315, 115, 235, 570, palette[1]),
            Zone("Z-B", zone_names[2], "assembly", 605, 115, 235, 570, palette[2]),
            Zone("Z-C", zone_names[3], "energy", 895, 115, 225, 255, palette[3]),
            Zone("Z-D", zone_names[4], "qa", 895, 430, 225, 255, palette[4]),
        ]
        walls = [
            WallSegment("W-C1", 272, 110, 18, 125),
            WallSegment("W-C2", 272, 360, 18, 190),
            WallSegment("W-C3", 568, 110, 18, 180),
            WallSegment("W-C4", 568, 420, 18, 240),
            WallSegment("W-C5", 858, 110, 18, 145),
            WallSegment("W-C6", 858, 385, 18, 175),
            WallSegment("W-C7", 895, 392, 185, 16),
        ]
    else:
        # Perimeter Ring Courtyard Layout (Modular Campus / Agritech / Shipyard)
        zones = [
            Zone("Z-DEPOT", zone_names[0], "depot", 65, 160, 185, 480, palette[0]),
            Zone("Z-A", zone_names[1], "structure", 320, 110, 345, 235, palette[1]),
            Zone("Z-B", zone_names[2], "assembly", 725, 110, 385, 235, palette[2]),
            Zone("Z-C", zone_names[3], "energy", 320, 455, 445, 235, palette[3]),
            Zone("Z-D", zone_names[4], "qa", 825, 455, 285, 235, palette[4]),
        ]
        walls = [
            WallSegment("W-R1", 275, 110, 18, 110),
            WallSegment("W-R2", 275, 355, 18, 185),
            WallSegment("W-R3", 682, 110, 18, 130),
            WallSegment("W-R4", 340, 392, 260, 16),
            WallSegment("W-R5", 730, 392, 260, 16),
            WallSegment("W-R6", 785, 470, 18, 130),
        ]

    return zones, walls


def _synthesize_from_spec(
    objective_text: str,
    fleet_size: int,
    spec: dict[str, Any],
    source: str = "procedural",
    lang: str = "es",
) -> MissionPlan:
    is_en = lang == "en"
    scale = _scale_factor(fleet_size)
    coop_size = min(5, max(2, 3 if fleet_size < 100 else 4))
    zone_names = spec.get("zone_names", [
        "BOM Depot" if is_en else "Almacén BOM",
        "North Hall" if is_en else "Nave Norte",
        "South Hall" if is_en else "Nave Sur",
        "Power Plant" if is_en else "Planta de Energía",
        "QA Center" if is_en else "Centro QA",
    ])
    palette = spec.get("palette", ["#38bdf8", "#f59e0b", "#a855f7", "#10b981", "#ec4899"])
    rigid_type = spec.get("rigid_material", MaterialType.STEEL_BEAM)
    rigid_mass = float(spec.get("rigid_mass_kg", 125.0))
    light_type = spec.get("light_material", MaterialType.BATTERY_MODULE)
    zones, walls = _procedural_layout_variant(spec.get("layout_seed", objective_text), zone_names, palette)
    zmap = {z.id: z for z in zones}

    tasks: list[Task] = []
    payloads: list[MaterialPayload] = []

    ph = "Phase" if is_en else "Fase"
    rigid_lbl = "(Rigid Body)" if is_en else "(Cuerpo Rígido)"
    p1_verb = spec.get("phase1_verb", "BOM material staging" if is_en else "Suministro BOM y preparación")
    p2_verb = spec.get("phase2_verb", "Rigid-body heavy module install" if is_en else "Transporte rígido e instalación de módulo pesado")
    p3_verb = spec.get("phase3_verb", "Power & control interconnect" if is_en else "Interconexión eléctrica y control")
    p4_verb = spec.get("phase4_verb", "Cooperative system calibration" if is_en else "Calibración cooperativa de sistemas")
    p5_verb = spec.get("phase5_verb", "QA certification & commissioning" if is_en else "Certificación QA y puesta en marcha")

    p1_ids: list[str] = []
    p1_count = 3 * scale
    for i in range(p1_count):
        tz = zmap["Z-A" if i % 2 == 0 else "Z-B"]
        tx, ty = _slot_in_zone(tz, i, p1_count)
        px, py = _slot_in_zone(zmap["Z-DEPOT"], i, p1_count)
        tid = f"P1-{i + 1:02d}"
        pid = f"BOM-{i + 1:02d}"
        p1_ids.append(tid)
        payloads.append(MaterialPayload(pid, light_type, 22.0, px, py, length=16.0, task_id=tid))
        tasks.append(
            Task(
                id=tid,
                name=f"{p1_verb} #{i + 1}",
                phase=1,
                phase_name=f"{ph} 1 · {p1_verb}",
                zone_id=tz.id,
                required_capability=Capability.LOGISTICS,
                required_robots=1,
                work_units=8.0,
                x=tx,
                y=ty,
                pickup_x=px,
                pickup_y=py,
                material_type=light_type,
                payload_id=pid,
                dependencies=[],
                preconditions=["depot_stocked"],
                effects=[f"staged_{i + 1}"],
                priority=3,
            )
        )

    p2_ids: list[str] = []
    p2_count = 3 * scale
    for i in range(p2_count):
        tz = zmap["Z-A" if i % 2 == 0 else "Z-B"]
        tx, ty = _slot_in_zone(tz, i, p2_count)
        px, py = _slot_in_zone(zmap["Z-DEPOT"], i, p2_count)
        tid = f"P2-{i + 1:02d}"
        pid = f"RIGID-{i + 1:02d}"
        p2_ids.append(tid)
        payloads.append(MaterialPayload(pid, rigid_type, rigid_mass, px, py, length=46.0, task_id=tid))
        dep_idx = i % len(p1_ids)
        tasks.append(
            Task(
                id=tid,
                name=f"{p2_verb} #{i + 1}",
                phase=2,
                phase_name=f"{ph} 2 · {p2_verb} {rigid_lbl}",
                zone_id=tz.id,
                required_capability=Capability.HEAVY_LIFT if i % 2 == 0 else Capability.WELDING,
                required_robots=coop_size,
                work_units=15.0,
                x=tx,
                y=ty,
                pickup_x=px,
                pickup_y=py,
                material_type=rigid_type,
                payload_id=pid,
                dependencies=[p1_ids[dep_idx]],
                preconditions=[f"staged_{dep_idx + 1}"],
                effects=[f"heavy_installed_{i + 1}"],
                priority=4,
            )
        )

    p3_ids: list[str] = []
    p3_count = 3 * scale
    for i in range(p3_count):
        tz = zmap["Z-C" if i % 2 == 0 else "Z-A"]
        tx, ty = _slot_in_zone(tz, i, p3_count)
        px, py = _slot_in_zone(zmap["Z-DEPOT"], i, p3_count)
        tid = f"P3-{i + 1:02d}"
        pid = f"UTIL-{i + 1:02d}"
        p3_ids.append(tid)
        payloads.append(MaterialPayload(pid, MaterialType.WIRING_HARNESS, 19.0, px, py, length=18.0, task_id=tid))
        dep_idx = i % len(p2_ids)
        tasks.append(
            Task(
                id=tid,
                name=f"{p3_verb} #{i + 1}",
                phase=3,
                phase_name=f"{ph} 3 · {p3_verb}",
                zone_id=tz.id,
                required_capability=Capability.ELECTRICAL,
                required_robots=2 if i % 2 == 0 else 1,
                work_units=11.0,
                x=tx,
                y=ty,
                pickup_x=px,
                pickup_y=py,
                material_type=MaterialType.WIRING_HARNESS,
                payload_id=pid,
                dependencies=[p2_ids[dep_idx]],
                preconditions=[f"heavy_installed_{dep_idx + 1}"],
                effects=[f"utility_live_{i + 1}"],
                priority=3,
            )
        )

    p4_ids: list[str] = []
    p4_count = 2 * scale
    for i in range(p4_count):
        tz = zmap["Z-B" if i % 2 == 0 else "Z-D"]
        tx, ty = _slot_in_zone(tz, i, p4_count)
        tid = f"P4-{i + 1:02d}"
        p4_ids.append(tid)
        d2 = i % len(p2_ids)
        d3 = i % len(p3_ids)
        tasks.append(
            Task(
                id=tid,
                name=f"{p4_verb} #{i + 1}",
                phase=4,
                phase_name=f"{ph} 4 · {p4_verb}",
                zone_id=tz.id,
                required_capability=Capability.PRECISION,
                required_robots=max(2, coop_size - 1),
                work_units=13.0,
                x=tx,
                y=ty,
                dependencies=[p2_ids[d2], p3_ids[d3]],
                preconditions=[f"heavy_installed_{d2 + 1}", f"utility_live_{d3 + 1}"],
                effects=[f"calibrated_{i + 1}"],
                priority=4,
            )
        )

    p5_count = max(2, scale)
    for i in range(p5_count):
        tz = zmap["Z-D" if i % 2 == 0 else "Z-C"]
        tx, ty = _slot_in_zone(tz, i, p5_count)
        tid = f"P5-{i + 1:02d}"
        tasks.append(
            Task(
                id=tid,
                name=f"{p5_verb} #{i + 1}",
                phase=5,
                phase_name=f"{ph} 5 · {p5_verb}",
                zone_id=tz.id,
                required_capability=Capability.INSPECTION,
                required_robots=2,
                work_units=10.0,
                x=tx,
                y=ty,
                dependencies=list(p4_ids),
                preconditions=[f"calibrated_{k + 1}" for k in range(len(p4_ids))],
                effects=[f"plant_certified_{i + 1}"],
                priority=5,
            )
        )

    return MissionPlan(
        preset_id=spec.get("preset_id", "custom"),
        title=spec.get("domain_title", f"HTN Mission ({source})"),
        objective_text=objective_text,
        zones=zones,
        walls=walls,
        charging_bays=_default_charging_bays(fleet_size),
        payloads=payloads,
        tasks=tasks,
        initial_predicates={"depot_stocked", "safety_perimeter_clear"},
    )


class HTNStrategicPlanner:
    """Multi-Domain Procedural + Optional LLM HTN Planner with Formal Symbolic Safety Verification."""

    DOMAIN_SPECS: dict[str, dict[str, Any]] = {
        "factory": {
            "preset_id": "factory",
            "domain_title": "Gigafactoría Autónoma · System 3 Collective OS",
            "layout_seed": "factory-spine-0",
            "zone_names": [
                "Almacén y Muelles (BOM)",
                "Nave Norte · Estructura y Chasis",
                "Nave Sur · Línea de Ensamblaje",
                "Subestación Eléctrica y Cómputo",
                "Validación QA y Puesta en Marcha",
            ],
            "palette": ["#38bdf8", "#f59e0b", "#a855f7", "#10b981", "#ec4899"],
            "rigid_material": MaterialType.STEEL_BEAM,
            "rigid_mass_kg": 120.0,
            "light_material": MaterialType.BATTERY_MODULE,
            "phase1_verb": "Suministro físico de anclajes",
            "phase2_verb": "Transporte rígido e izado de viga",
            "phase3_verb": "Tendido eléctrico de potencia",
            "phase4_verb": "Calibración cooperativa de celda",
            "phase5_verb": "Certificación QA y arranque",
        },
        "datacenter": {
            "preset_id": "datacenter",
            "domain_title": "Centro de Datos IA Hiperescala (Refrigeración Líquida)",
            "layout_seed": "datacenter-cleanroom-1",
            "zone_names": [
                "Muelle de Racks GPU (BOM)",
                "Sala GPU Clúster A",
                "Sala GPU Clúster B",
                "Planta de Refrigeración Líquida",
                "Núcleo de Fibra y Certificación",
            ],
            "palette": ["#38bdf8", "#22d3ee", "#818cf8", "#06b6d4", "#10b981"],
            "rigid_material": MaterialType.SERVER_RACK,
            "rigid_mass_kg": 140.0,
            "light_material": MaterialType.COOLING_MANIFOLD,
            "phase1_verb": "Despliegue de colectores de refrigeración",
            "phase2_verb": "Transporte rígido de rack GPU",
            "phase3_verb": "Interconexión óptica y alta tensión",
            "phase4_verb": "Calibración térmica de nodos",
            "phase5_verb": "Auditoría de clúster IA",
        },
        "semiconductor": {
            "preset_id": "semiconductor",
            "domain_title": "Planta de Semiconductores · Sala Blanca EUV",
            "layout_seed": "semiconductor-fab-1",
            "zone_names": [
                "Bóveda de Obleas y Óptica",
                "Sala Blanca Litografía A",
                "Sala Blanca Grabado B",
                "Planta de Vacío y Gases Puros",
                "Laboratorio de Metrología",
            ],
            "palette": ["#38bdf8", "#a855f7", "#ec4899", "#14b8a6", "#f59e0b"],
            "rigid_material": MaterialType.LITHO_MODULE,
            "rigid_mass_kg": 150.0,
            "light_material": MaterialType.ROBOT_ACTUATOR,
            "phase1_verb": "Preparación de aislamiento antivibración",
            "phase2_verb": "Transporte rígido de módulo litográfico",
            "phase3_verb": "Tendido de vacío ultra-puro",
            "phase4_verb": "Alineación láser cooperativa",
            "phase5_verb": "Certificación nanométrica QA",
        },
        "agriculture": {
            "preset_id": "agriculture",
            "domain_title": "Granja Vertical Autónoma e Invernadero Hidropónico",
            "layout_seed": "agritech-campus-2",
            "zone_names": [
                "Silo de Semillas y Nutrientes",
                "Módulo Hidropónico Norte",
                "Módulo Hidropónico Sur",
                "Domo Solar y Riego",
                "Planta de Cosecha y Control",
            ],
            "palette": ["#38bdf8", "#10b981", "#22c55e", "#eab308", "#06b6d4"],
            "rigid_material": MaterialType.IRRIGATION_TRUSS,
            "rigid_mass_kg": 108.0,
            "light_material": MaterialType.PALLET_CRATE,
            "phase1_verb": "Distribución de sustrato y sensores",
            "phase2_verb": "Transporte rígido de puente de riego",
            "phase3_verb": "Cableado climático y energía solar",
            "phase4_verb": "Calibración de dosificación agrícola",
            "phase5_verb": "Verificación fitosanitaria",
        },
        "logistics": {
            "preset_id": "logistics",
            "domain_title": "Centro Logístico Corporativo Autónomo",
            "layout_seed": "logistics-aisles-1",
            "zone_names": [
                "Muelles de Recepción",
                "Pasillos de Clasificación",
                "Consolidación Pallets Pesados",
                "Empaquetado Robotizado",
                "Expedición Autónoma",
            ],
            "palette": ["#38bdf8", "#a855f7", "#f59e0b", "#10b981", "#ec4899"],
            "rigid_material": MaterialType.STEEL_BEAM,
            "rigid_mass_kg": 115.0,
            "light_material": MaterialType.PALLET_CRATE,
            "phase1_verb": "Descarga y traslado de lote",
            "phase2_verb": "Transporte rígido de pallet pesado",
            "phase3_verb": "Empaquetado y sellado",
            "phase4_verb": "Verificación de inventario",
            "phase5_verb": "Auditoría y expedición",
        },
        "city": {
            "preset_id": "city",
            "domain_title": "Campus Modular de Emergencia · Hospital y Microrred",
            "layout_seed": "city-ring-2",
            "zone_names": [
                "Base de Módulos y Suministros",
                "Microrred Solar",
                "Hospital Modular de Emergencia",
                "Complejo Habitacional",
                "Torre de Comunicaciones",
            ],
            "palette": ["#38bdf8", "#10b981", "#ec4899", "#f59e0b", "#a855f7"],
            "rigid_material": MaterialType.MED_POD,
            "rigid_mass_kg": 130.0,
            "light_material": MaterialType.BATTERY_MODULE,
            "phase1_verb": "Despliegue de baterías y anclajes",
            "phase2_verb": "Transporte rígido de módulo clínico",
            "phase3_verb": "Energización solar y red mesh",
            "phase4_verb": "Equipamiento y pruebas de soporte",
            "phase5_verb": "Certificación clínica y habitabilidad",
        },
    }

    DOMAIN_SPECS_EN: dict[str, dict[str, Any]] = {
        "factory": {
            "domain_title": "Autonomous Gigafactory · System 3 Collective OS",
            "zone_names": [
                "Materials & BOM Depot",
                "North Hall · Body & Structure",
                "South Hall · Final Assembly",
                "HV Substation & Compute",
                "End-of-Line QA & Commissioning",
            ],
            "phase1_verb": "BOM Anchor & Staging",
            "phase2_verb": "Rigid Steel Beam Transport & Lift",
            "phase3_verb": "High-Voltage Bus Wiring",
            "phase4_verb": "Cooperative Cell Calibration",
            "phase5_verb": "QA Certification & Startup",
        },
        "datacenter": {
            "domain_title": "AI Hyperscale Data Center (Liquid-Cooled)",
            "zone_names": [
                "GPU Rack Receiving (BOM)",
                "GPU Cluster Hall A",
                "GPU Cluster Hall B",
                "Liquid Cooling Plant",
                "Fiber Spine & Certification",
            ],
            "phase1_verb": "Cooling Manifold Deployment",
            "phase2_verb": "Rigid GPU Rack Transport",
            "phase3_verb": "Optical & HV Interconnect",
            "phase4_verb": "Thermal Node Calibration",
            "phase5_verb": "AI Cluster Commissioning",
        },
        "semiconductor": {
            "domain_title": "Semiconductor Fab · EUV Cleanroom",
            "zone_names": [
                "Wafer & Optics Vault",
                "EUV Lithography Cleanroom A",
                "Etch Cleanroom B",
                "Ultra-Pure Gas & Vacuum",
                "Metrology Lab",
            ],
            "phase1_verb": "Vibration Isolation Prep",
            "phase2_verb": "Rigid Litho Module Transport",
            "phase3_verb": "Ultra-Pure Vacuum Routing",
            "phase4_verb": "Cooperative Laser Alignment",
            "phase5_verb": "Nanometer Metrology QA",
        },
        "agriculture": {
            "domain_title": "Autonomous Vertical Agritech Facility",
            "zone_names": [
                "Seed & Nutrient Vault",
                "Hydroponic Bay North",
                "Hydroponic Bay South",
                "Solar Irrigation Dome",
                "Harvest & QA Plant",
            ],
            "phase1_verb": "Substrate & Sensor Staging",
            "phase2_verb": "Rigid Irrigation Truss Install",
            "phase3_verb": "Climate & Solar Wiring",
            "phase4_verb": "Nutrient Dosing Calibration",
            "phase5_verb": "Crop Safety Verification",
        },
        "logistics": {
            "domain_title": "Autonomous Corporate Fulfillment Center",
            "zone_names": [
                "Inbound Receiving Docks",
                "Smart Sorting Aisles",
                "Heavy Pallet Consolidation",
                "Robotic Packing Wing",
                "Autonomous Outbound Dispatch",
            ],
            "phase1_verb": "Inbound Lot Transfer",
            "phase2_verb": "Rigid Heavy Pallet Transport",
            "phase3_verb": "Automated Packing & Seal",
            "phase4_verb": "Inventory Audit",
            "phase5_verb": "Fleet Dispatch Certification",
        },
        "city": {
            "domain_title": "Modular Emergency Hospital & Microgrid",
            "zone_names": [
                "Modular Supply Base",
                "Solar Microgrid Yard",
                "Emergency Modular Hospital",
                "Modular Housing Block",
                "Mesh Comms Tower",
            ],
            "phase1_verb": "Battery & Anchor Deployment",
            "phase2_verb": "Rigid Clinical Pod Transport",
            "phase3_verb": "Solar Microgrid Energization",
            "phase4_verb": "Life-Support Calibration",
            "phase5_verb": "Clinical & Safety Sign-Off",
        },
    }

    def __init__(self, llm_compiler: LLMGoalCompiler | None = None) -> None:
        self.llm_compiler = llm_compiler if llm_compiler is not None else OpenAICompatibleLLMCompiler()

    def _localized_spec(self, key: str, lang: str) -> dict[str, Any]:
        spec = dict(self.DOMAIN_SPECS.get(key, self.DOMAIN_SPECS["factory"]))
        if lang == "en" and key in self.DOMAIN_SPECS_EN:
            spec.update(self.DOMAIN_SPECS_EN[key])
        return spec

    def build_plan(
        self,
        preset_id: str = "factory",
        fleet_size: int = 60,
        custom_objective: str | None = None,
        lang: str = "es",
    ) -> MissionPlan:
        fleet_size = max(10, min(600, fleet_size))

        if custom_objective and custom_objective.strip():
            obj = custom_objective.strip()
            if self.llm_compiler is not None:
                llm_plan = self.llm_compiler.compile(obj, fleet_size)
                if llm_plan is not None:
                    try:
                        self._validate_and_finalize(llm_plan)
                        return llm_plan
                    except HTNPlanValidationError:
                        pass
            plan = self._build_dynamic_custom_plan(obj, fleet_size, lang=lang)
            self._validate_and_finalize(plan)
            return plan

        spec = self._localized_spec(preset_id, lang)
        plan = _synthesize_from_spec(spec["domain_title"], fleet_size, spec, source="preset", lang=lang)
        self._validate_and_finalize(plan)
        return plan

    def _build_dynamic_custom_plan(self, objective_text: str, fleet_size: int, lang: str = "es") -> MissionPlan:
        low = objective_text.lower()
        if any(k in low for k in ("datos", "data center", "datacenter", "servidor", "gpu", "nube", "refrigeraci", "cooling")):
            base_key = "datacenter"
        elif any(k in low for k in ("chip", "semiconductor", "oblea", "litograf", "sala blanca", "fab", "wafer")):
            base_key = "semiconductor"
        elif any(k in low for k in ("granja", "agríc", "agric", "invernadero", "cultivo", "hidrop", "riego", "farm")):
            base_key = "agriculture"
        elif any(k in low for k in ("hospital", "médic", "medic", "ciudad", "campus", "vivienda", "emergencia")):
            base_key = "city"
        elif any(k in low for k in ("almacén", "almacen", "logístic", "logistic", "empresa", "pedido", "warehouse", "fulfillment")):
            base_key = "logistics"
        else:
            base_key = "factory"

        spec = self._localized_spec(base_key, lang)
        tokens = [w for w in re.findall(r"[a-zA-ZáéíóúñÁÉÍÓÚÑ]{4,}", objective_text) if w.lower() not in {
            "construir", "montar", "gestionar", "operar", "robots", "humanoides", "para", "como", "entre", "todos", "planta", "hacer",
            "build", "operate", "manage", "humanoids", "with", "using", "autonomous", "facility",
        }]
        focus = tokens[0].capitalize() if tokens else "Industrial"
        short_title = objective_text if len(objective_text) <= 56 else objective_text[:53] + "..."

        spec["preset_id"] = "custom"
        spec["domain_title"] = f"{'Dynamic HTN' if lang == 'en' else 'HTN Dinámico'}: {short_title}"
        spec["layout_seed"] = objective_text
        if base_key == "factory" and tokens:
            spec["zone_names"] = (
                [
                    f"BOM Depot · {focus}",
                    f"Sector A · {focus} Structure",
                    f"Sector B · {focus} Integration",
                    "HV Power & Mesh Spine",
                    f"QA Validation · {focus}",
                ]
                if lang == "en"
                else [
                    f"Depósito BOM · {focus}",
                    f"Sector A · Estructura {focus}",
                    f"Sector B · Integración {focus}",
                    "Subestación de Potencia y Red",
                    f"Validación QA · {focus}",
                ]
            )
        return _synthesize_from_spec(objective_text, fleet_size, spec, source="procedural", lang=lang)

    def _validate_and_finalize(self, plan: MissionPlan) -> None:
        grid = OccupancyGrid2D()
        grid.set_walls(plan.walls)

        for t in plan.tasks:
            fx, fy = grid.to_world(*grid.nearest_free_cell(t.x, t.y))
            t.x, t.y = fx, fy
            if t.pickup_x is not None and t.pickup_y is not None:
                px, py = grid.to_world(*grid.nearest_free_cell(t.pickup_x, t.pickup_y))
                t.pickup_x, t.pickup_y = px, py
        for p in plan.payloads:
            px, py = grid.to_world(*grid.nearest_free_cell(p.x, p.y))
            p.x, p.y = px, py

        tmap = {t.id: t for t in plan.tasks}
        indegree = {t.id: 0 for t in plan.tasks}
        children: dict[str, list[str]] = {t.id: [] for t in plan.tasks}
        for t in plan.tasks:
            for dep in t.dependencies:
                if dep not in tmap:
                    raise HTNPlanValidationError(f"Unknown dependency {dep} in task {t.id}")
                indegree[t.id] += 1
                children[dep].append(t.id)

        q = deque(tid for tid, deg in indegree.items() if deg == 0)
        topo_order: list[str] = []
        while q:
            cur = q.popleft()
            topo_order.append(cur)
            for nxt in children[cur]:
                indegree[nxt] -= 1
                if indegree[nxt] == 0:
                    q.append(nxt)

        if len(topo_order) != len(plan.tasks):
            raise HTNPlanValidationError("HTN task graph contains a dependency cycle!")

        achievable = set(plan.initial_predicates)
        for tid in topo_order:
            t = tmap[tid]
            missing = [pre for pre in t.preconditions if pre not in achievable]
            if missing:
                raise HTNPlanValidationError(f"Task {tid} has unsatisfied preconditions: {missing}")
            achievable.update(t.effects)

        zmap = {z.id: z for z in plan.zones}
        for z in plan.zones:
            z.phase_total = 0
            z.phase_completed = 0
        for t in plan.tasks:
            t.status = TaskStatus.PENDING if not t.dependencies else TaskStatus.LOCKED
            if t.zone_id in zmap:
                zmap[t.zone_id].phase_total += 1

        plan.validation_report = {
            "acyclic": True,
            "symbolic_sound": True,
            "total_tasks": len(plan.tasks),
            "physical_payloads": len(plan.payloads),
            "walls": len(plan.walls),
            "predicates_verified": len(achievable),
        }
