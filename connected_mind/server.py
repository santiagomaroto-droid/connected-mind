from __future__ import annotations

import asyncio
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from connected_mind.engine import ConnectedMindEngine
from connected_mind.models import CoordinationMode
from connected_mind.ros2_bridge import RobotStateMsg

WEB_DIR = Path(__file__).resolve().parent.parent / "web"

engine = ConnectedMindEngine(seed=42)
connected_clients: set[WebSocket] = set()
_sim_task: asyncio.Task[None] | None = None


async def _simulation_loop() -> None:
    tick_dt = 0.05
    while True:
        loop_start = asyncio.get_running_loop().time()
        engine.step(tick_dt)

        if connected_clients:
            payload = engine.get_compact_frame()
            dead: list[WebSocket] = []
            for ws in list(connected_clients):
                try:
                    await ws.send_json(payload)
                except Exception:
                    dead.append(ws)
            for ws in dead:
                connected_clients.discard(ws)

        elapsed = asyncio.get_running_loop().time() - loop_start
        await asyncio.sleep(max(0.01, tick_dt - elapsed))


@asynccontextmanager
async def lifespan(_app: FastAPI):
    global _sim_task
    _sim_task = asyncio.create_task(_simulation_loop())
    try:
        yield
    finally:
        if _sim_task is not None:
            _sim_task.cancel()
            try:
                await _sim_task
            except asyncio.CancelledError:
                pass


app = FastAPI(
    title="ConnectedMind v3.0 · System 3 Collective Humanoid OS & 3D Digital Twin",
    version="3.0.0",
    lifespan=lifespan,
)

if WEB_DIR.exists():
    app.mount("/static", StaticFiles(directory=str(WEB_DIR)), name="static")


class MissionRequest(BaseModel):
    preset_id: str = Field(default="factory")
    fleet_size: int = Field(default=60, ge=10, le=600)
    custom_objective: str | None = Field(default=None)
    lang: str | None = Field(default=None)


class LanguageRequest(BaseModel):
    lang: str = Field(default="en")


class ScaleRequest(BaseModel):
    fleet_size: int = Field(ge=10, le=600)


class SpeedRequest(BaseModel):
    speed_multiplier: float = Field(ge=0.25, le=4.0)


class ModeRequest(BaseModel):
    mode: CoordinationMode


class PacketLossRequest(BaseModel):
    rate: float = Field(ge=0.0, le=0.65)


class FaultRequest(BaseModel):
    fraction: float = Field(default=0.10, ge=0.01, le=0.5)


class ObstacleRequest(BaseModel):
    x: float = Field(ge=0.0, le=1200.0)
    y: float = Field(ge=0.0, le=800.0)
    radius: float = Field(default=44.0, ge=20.0, le=85.0)
    label: str = Field(default="Bloqueo dinámico en pasillo")
    immediate: bool = Field(default=False)


class ExternalTelemetryRequest(BaseModel):
    robot_id: str
    x: float
    y: float
    theta: float = 0.0
    battery: float = 100.0
    fault: bool = False


@app.get("/")
async def index() -> FileResponse:
    return FileResponse(WEB_DIR / "index.html")


@app.get("/api/state")
async def get_state() -> dict[str, Any]:
    return engine.get_full_state()


@app.get("/api/ros2/schemas")
async def get_ros2_schemas() -> dict[str, Any]:
    return engine.ros2_bridge.schema_manifest()


@app.get("/api/robots/{robot_id}")
async def get_robot(robot_id: str) -> dict[str, Any]:
    robot = engine.robots.get(robot_id)
    if robot is None:
        raise HTTPException(status_code=404, detail=f"Robot {robot_id} not found")
    detail = robot.to_detail_dict()
    if robot.current_task_id and robot.current_task_id in engine.orchestrator.tasks:
        detail["current_task_name"] = engine.orchestrator.tasks[robot.current_task_id].name
    else:
        detail["current_task_name"] = None
    return detail


@app.post("/api/mission")
async def start_mission(req: MissionRequest) -> dict[str, Any]:
    engine.paused = False
    return engine.load_mission(
        preset_id=req.preset_id,
        fleet_size=req.fleet_size,
        custom_objective=req.custom_objective,
        lang=req.lang,
    )


@app.post("/api/control/language")
async def set_language(req: LanguageRequest) -> dict[str, Any]:
    return engine.set_language(req.lang)


@app.post("/api/fleet/scale")
async def scale_fleet(req: ScaleRequest) -> dict[str, Any]:
    return engine.scale_fleet(req.fleet_size)


@app.post("/api/control/pause")
async def toggle_pause() -> dict[str, Any]:
    engine.paused = not engine.paused
    return {"paused": engine.paused}


@app.post("/api/control/speed")
async def set_speed(req: SpeedRequest) -> dict[str, Any]:
    engine.speed_multiplier = req.speed_multiplier
    return {"speed_multiplier": engine.speed_multiplier}


@app.post("/api/control/mode")
async def set_mode(req: ModeRequest) -> dict[str, Any]:
    return engine.set_coordination_mode(req.mode)


@app.post("/api/control/cloud-outage")
async def toggle_cloud_outage() -> dict[str, Any]:
    return engine.toggle_cloud_outage()


@app.post("/api/network/packet-loss")
async def set_packet_loss(req: PacketLossRequest) -> dict[str, Any]:
    return engine.set_packet_loss(req.rate)


@app.post("/api/network/partition")
async def toggle_partition() -> dict[str, Any]:
    return engine.toggle_network_partition()


@app.post("/api/chaos/fault")
async def inject_fault(req: FaultRequest) -> dict[str, Any]:
    faulted = engine.inject_fault(req.fraction)
    return {"faulted_count": len(faulted), "faulted_ids": faulted}


@app.post("/api/chaos/repair")
async def repair_all() -> dict[str, Any]:
    repaired = engine.repair_all()
    return {"repaired_count": repaired}


@app.post("/api/world/obstacle")
async def add_obstacle(req: ObstacleRequest) -> dict[str, Any]:
    obs = engine.add_obstacle(
        x=req.x,
        y=req.y,
        radius=req.radius,
        label=req.label,
        immediate=req.immediate,
    )
    return obs.to_dict()


@app.delete("/api/world/obstacles")
async def clear_obstacles() -> dict[str, Any]:
    cleared = engine.clear_obstacles()
    return {"cleared": cleared}


@app.post("/api/external/register")
async def register_external(req: RobotStateMsg) -> dict[str, Any]:
    robot = engine.ros2_bridge.register_robot(engine.robots, req)
    engine.bus.publish(
        engine.sim_time,
        "ADAPTER",
        f"Nodo externo S2/ROS2 conectado: {robot.id} ({robot.manufacturer} · {robot.s2_model}).",
        severity="success",
    )
    return robot.to_detail_dict()


@app.post("/api/external/telemetry")
async def external_telemetry(req: ExternalTelemetryRequest) -> dict[str, Any]:
    directive = engine.ros2_bridge.ingest_telemetry_and_build_directive(
        robots=engine.robots,
        robot_id=req.robot_id,
        x=req.x,
        y=req.y,
        theta=req.theta,
        battery=req.battery,
        fault=req.fault,
    )
    if directive is None:
        raise HTTPException(status_code=404, detail=f"External robot {req.robot_id} not registered")
    return directive.model_dump()


@app.websocket("/ws")
async def websocket_stream(ws: WebSocket) -> None:
    await ws.accept()
    connected_clients.add(ws)
    try:
        await ws.send_json(engine.get_compact_frame())
        while True:
            await ws.receive_text()
    except WebSocketDisconnect:
        pass
    finally:
        connected_clients.discard(ws)


def main() -> None:
    import uvicorn

    uvicorn.run("connected_mind.server:app", host="127.0.0.1", port=8000, reload=False)


if __name__ == "__main__":
    main()
