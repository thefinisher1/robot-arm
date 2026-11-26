"""
FastAPI server for the 4-DOF Robot Arm Dashboard.

Responsibilities:
  1. Serve the static browser UI (``static/index.html``).
  2. Relay telemetry from the ESP32 (via :class:`ArmClient`) to the browser.
  3. Forward browser commands to the ESP32.
  4. Expose IK/FK solver endpoints over WebSocket.
  5. Save/load waypoint JSON files.

Usage:
    python main.py                          # connect to real hardware
    python main.py --simulate               # no hardware, fake arm
    python main.py --arm-ip 192.168.1.42    # custom ESP32 IP
"""

from __future__ import annotations

import argparse
import asyncio
import json
import logging
import os
import signal
import sys
from pathlib import Path
from typing import Any, Dict, List, Set

import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, HTMLResponse
from fastapi.staticfiles import StaticFiles

from arm_client import ArmClient, ArmState
from kinematics import (
    ArmConfig,
    CartesianPose,
    clamp_joints,
    forward_kinematics,
    home_angles,
    inverse_kinematics,
)

# ---------------------------------------------------------------------------
# Configuration (change these or pass via CLI / .env)
# ---------------------------------------------------------------------------
ARM_IP: str = os.getenv("ARM_IP", "192.168.1.100")
ARM_PORT: int = int(os.getenv("ARM_PORT", "80"))
UI_PORT: int = int(os.getenv("UI_PORT", "8000"))
L0: float = float(os.getenv("L0", "70.0"))
L1: float = float(os.getenv("L1", "105.0"))
L2: float = float(os.getenv("L2", "100.0"))
L3: float = float(os.getenv("L3", "70.0"))

WAYPOINTS_DIR = Path(__file__).parent / "waypoints"
STATIC_DIR = Path(__file__).parent / "static"

# ---------------------------------------------------------------------------
# Logging
# ---------------------------------------------------------------------------
logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s  %(name)-14s  %(levelname)-7s  %(message)s",
    datefmt="%H:%M:%S",
)
logger = logging.getLogger("main")

# ---------------------------------------------------------------------------
# FastAPI application
# ---------------------------------------------------------------------------
app = FastAPI(title="Robot Arm Dashboard")

# Arm client (assigned at startup)
arm: ArmClient
arm_config: ArmConfig

# Connected browser WebSocket clients
browser_clients: Set[WebSocket] = set()


# ---------------------------------------------------------------------------
# Events
# ---------------------------------------------------------------------------
@app.on_event("startup")
async def on_startup() -> None:
    global arm, arm_config
    arm_config = ArmConfig(L0=L0, L1=L1, L2=L2, L3=L3)
    await arm.start()
    arm.on_state_update(_broadcast_state_to_browsers)
    logger.info(
        "Dashboard ready at http://localhost:%d  |  Arm link lengths: L0=%.0f L1=%.0f L2=%.0f L3=%.0f mm",
        UI_PORT, L0, L1, L2, L3,
    )


@app.on_event("shutdown")
async def on_shutdown() -> None:
    await arm.stop()
    logger.info("Server shutting down")


# ---------------------------------------------------------------------------
# Broadcast helper
# ---------------------------------------------------------------------------
async def _broadcast_state_to_browsers(state: ArmState) -> None:
    """Forward the arm telemetry snapshot to every connected browser."""
    if not browser_clients:
        return
    payload = json.dumps(state.to_dict())
    stale: List[WebSocket] = []
    for ws in browser_clients:
        try:
            await ws.send_text(payload)
        except Exception:
            stale.append(ws)
    for ws in stale:
        browser_clients.discard(ws)


# ---------------------------------------------------------------------------
# Routes
# ---------------------------------------------------------------------------
@app.get("/")
async def index() -> FileResponse:
    return FileResponse(STATIC_DIR / "index.html", media_type="text/html")


@app.get("/config")
async def get_config() -> Dict[str, Any]:
    """Return arm configuration to the browser (link lengths, limits)."""
    return {
        "L0": arm_config.L0,
        "L1": arm_config.L1,
        "L2": arm_config.L2,
        "L3": arm_config.L3,
        "joints": [
            {
                "name": j.name,
                "min": j.min_angle,
                "max": j.max_angle,
                "home": j.home_angle,
            }
            for j in __import__("kinematics").JOINT_LIMITS
        ],
    }


# ---------------------------------------------------------------------------
# Browser WebSocket  (/ui)
# ---------------------------------------------------------------------------
@app.websocket("/ui")
async def ui_websocket(ws: WebSocket) -> None:
    """Bidirectional link between a single browser tab and the server."""
    await ws.accept()
    browser_clients.add(ws)
    logger.info("Browser client connected (%d total)", len(browser_clients))

    # Send initial state immediately
    try:
        await ws.send_text(json.dumps(arm.state.to_dict()))
    except Exception:
        pass

    try:
        while True:
            raw = await ws.receive_text()
            try:
                msg = json.loads(raw)
            except json.JSONDecodeError:
                continue

            await _handle_browser_message(ws, msg)

    except WebSocketDisconnect:
        pass
    except Exception as exc:
        logger.debug("Browser WS error: %s", exc)
    finally:
        browser_clients.discard(ws)
        logger.info("Browser client disconnected (%d remaining)", len(browser_clients))


async def _handle_browser_message(ws: WebSocket, msg: Dict[str, Any]) -> None:
    """Route a JSON message from the browser."""
    cmd = msg.get("cmd", "")

    # --- Motion / control commands (relay to arm) ---
    if cmd in ("move", "home", "enable"):
        # Clamp joints before forwarding
        if cmd == "move" and "joints" in msg:
            msg["joints"] = clamp_joints(msg["joints"])
        await arm.send_command(msg)

    # --- IK solver ---
    elif cmd == "ik_solve":
        await _handle_ik(ws, msg)

    # --- FK solver ---
    elif cmd == "fk_solve":
        await _handle_fk(ws, msg)

    # --- Waypoints ---
    elif cmd == "save_waypoints":
        await _handle_save_waypoints(ws, msg)
    elif cmd == "load_waypoints":
        await _handle_load_waypoints(ws, msg)
    elif cmd == "list_waypoints":
        await _handle_list_waypoints(ws)

    else:
        logger.debug("Unknown browser cmd: %s", cmd)


# ---------------------------------------------------------------------------
# IK / FK handlers
# ---------------------------------------------------------------------------
async def _handle_ik(ws: WebSocket, msg: Dict[str, Any]) -> None:
    try:
        target = CartesianPose(
            x=float(msg["x"]),
            y=float(msg["y"]),
            z=float(msg["z"]),
            phi=float(msg["phi"]),
        )
        current = msg.get("current_joints", list(arm.state.joints))
        joints = inverse_kinematics(target, arm_config, current_joints=current)
        await ws.send_text(json.dumps({
            "type": "ik_result",
            "success": True,
            "joints": joints,
        }))
    except (ValueError, KeyError) as exc:
        await ws.send_text(json.dumps({
            "type": "ik_result",
            "success": False,
            "error": str(exc),
        }))


async def _handle_fk(ws: WebSocket, msg: Dict[str, Any]) -> None:
    try:
        joints = msg.get("joints", list(arm.state.joints))
        pose = forward_kinematics(joints, arm_config)
        await ws.send_text(json.dumps({
            "type": "fk_result",
            "x": pose.x,
            "y": pose.y,
            "z": pose.z,
            "phi": pose.phi,
        }))
    except (ValueError, KeyError) as exc:
        await ws.send_text(json.dumps({
            "type": "fk_result",
            "error": str(exc),
        }))


# ---------------------------------------------------------------------------
# Waypoint persistence
# ---------------------------------------------------------------------------
async def _handle_save_waypoints(ws: WebSocket, msg: Dict[str, Any]) -> None:
    WAYPOINTS_DIR.mkdir(exist_ok=True)
    filename = msg.get("filename", "waypoints.json")
    # Sanitise filename
    filename = Path(filename).name
    if not filename.endswith(".json"):
        filename += ".json"
    filepath = WAYPOINTS_DIR / filename
    try:
        waypoints = msg.get("waypoints", [])
        filepath.write_text(json.dumps(waypoints, indent=2))
        await ws.send_text(json.dumps({
            "type": "waypoints_saved",
            "filename": filename,
            "count": len(waypoints),
        }))
        logger.info("Saved %d waypoints to %s", len(waypoints), filepath)
    except Exception as exc:
        await ws.send_text(json.dumps({
            "type": "waypoints_error",
            "error": str(exc),
        }))


async def _handle_load_waypoints(ws: WebSocket, msg: Dict[str, Any]) -> None:
    filename = msg.get("filename", "waypoints.json")
    filename = Path(filename).name
    filepath = WAYPOINTS_DIR / filename
    try:
        data = json.loads(filepath.read_text())
        await ws.send_text(json.dumps({
            "type": "waypoints_loaded",
            "filename": filename,
            "waypoints": data,
        }))
        logger.info("Loaded %d waypoints from %s", len(data), filepath)
    except FileNotFoundError:
        await ws.send_text(json.dumps({
            "type": "waypoints_error",
            "error": f"File not found: {filename}",
        }))
    except Exception as exc:
        await ws.send_text(json.dumps({
            "type": "waypoints_error",
            "error": str(exc),
        }))


async def _handle_list_waypoints(ws: WebSocket) -> None:
    WAYPOINTS_DIR.mkdir(exist_ok=True)
    files = sorted(f.name for f in WAYPOINTS_DIR.glob("*.json"))
    await ws.send_text(json.dumps({
        "type": "waypoints_list",
        "files": files,
    }))


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------
def main() -> None:
    global arm, ARM_IP, ARM_PORT, UI_PORT, L0, L1, L2, L3

    parser = argparse.ArgumentParser(description="4-DOF Robot Arm Dashboard")
    parser.add_argument("--arm-ip", default=ARM_IP, help="ESP32 IP address")
    parser.add_argument("--arm-port", type=int, default=ARM_PORT, help="ESP32 WebSocket port")
    parser.add_argument("--port", type=int, default=UI_PORT, help="Dashboard HTTP port")
    parser.add_argument("--simulate", action="store_true", help="Run with a simulated arm (no hardware)")
    parser.add_argument("--l0", type=float, default=L0, help="Base height (mm)")
    parser.add_argument("--l1", type=float, default=L1, help="Shoulder-to-elbow link (mm)")
    parser.add_argument("--l2", type=float, default=L2, help="Elbow-to-wrist link (mm)")
    parser.add_argument("--l3", type=float, default=L3, help="Wrist-to-end-effector link (mm)")
    args = parser.parse_args()

    ARM_IP = args.arm_ip
    ARM_PORT = args.arm_port
    UI_PORT = args.port
    L0, L1, L2, L3 = args.l0, args.l1, args.l2, args.l3

    arm = ArmClient(arm_ip=ARM_IP, arm_port=ARM_PORT, simulate=args.simulate)

    uvicorn.run(
        app,
        host="0.0.0.0",
        port=UI_PORT,
        log_level="info",
    )


if __name__ == "__main__":
    main()
