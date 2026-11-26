"""
ESP32 robotic-arm WebSocket client with auto-reconnect and built-in simulator.

This module is consumed by ``main.py``.  It is **not** meant to be run
directly.

Public API:
    ArmClient  – async context manager that connects (or simulates) the arm.
    ArmState   – frozen snapshot of the robot state broadcast to the browser.
"""

from __future__ import annotations

import asyncio
import json
import logging
import math
import time
from dataclasses import dataclass, field
from typing import Any, Awaitable, Callable, Dict, List, Optional

import websockets
from websockets.exceptions import (
    ConnectionClosedError,
    ConnectionClosedOK,
    WebSocketException,
)

from kinematics import JOINT_LIMITS, NUM_JOINTS, clamp_joints, home_angles

logger = logging.getLogger("arm_client")

# ---------------------------------------------------------------------------
# Configuration constants  (override from main.py or .env)
# ---------------------------------------------------------------------------
DEFAULT_ARM_IP: str = "192.168.1.100"
DEFAULT_ARM_PORT: int = 80
INITIAL_BACKOFF_S: float = 2.0
MAX_BACKOFF_S: float = 60.0
KEEPALIVE_INTERVAL_S: float = 1.0
MAX_COMMAND_RATE_HZ: float = 20.0
SIMULATOR_HZ: float = 50.0
SIMULATOR_BROADCAST_HZ: float = 5.0

# Firmware easing constants (replicated for simulator fidelity)
REFERENCE_SMOOTH_FACTOR: float = 0.05
DEFAULT_SPEED_PERCENT: float = 50.0

# Minimum interval between non-emergency commands
MIN_SEND_INTERVAL_S: float = 1.0 / MAX_COMMAND_RATE_HZ


# ---------------------------------------------------------------------------
# Shared state snapshot
# ---------------------------------------------------------------------------
@dataclass
class ArmState:
    """Immutable-ish snapshot of the arm's current state."""

    joints: List[float] = field(default_factory=home_angles)
    target_joints: List[float] = field(default_factory=home_angles)
    enabled: bool = False
    moving: bool = False
    speed: float = DEFAULT_SPEED_PERCENT
    connected: bool = False
    last_update: float = 0.0  # monotonic timestamp

    def to_dict(self) -> Dict[str, Any]:
        return {
            "type": "state",
            "joints": [round(a, 1) for a in self.joints],
            "target_joints": [round(a, 1) for a in self.target_joints],
            "enabled": self.enabled,
            "moving": self.moving,
            "speed": self.speed,
            "connected": self.connected,
        }


# Callback signature: async fn(state: ArmState) -> None
StateCallback = Callable[[ArmState], Awaitable[None]]


# ---------------------------------------------------------------------------
# Client
# ---------------------------------------------------------------------------
class ArmClient:
    """Manages the real-time link to the ESP32 (or runs a local simulator).

    Usage::

        client = ArmClient(arm_ip="192.168.1.100", simulate=False)
        await client.start()           # launches background tasks
        await client.send_command({"cmd": "home"})
        ...
        await client.stop()
    """

    def __init__(
        self,
        arm_ip: str = DEFAULT_ARM_IP,
        arm_port: int = DEFAULT_ARM_PORT,
        simulate: bool = False,
    ) -> None:
        self.arm_ip = arm_ip
        self.arm_port = arm_port
        self._simulate = simulate

        # Shared mutable state
        self.state = ArmState()

        # Callbacks
        self._callbacks: List[StateCallback] = []

        # Internal bookkeeping
        self._ws: Optional[websockets.WebSocketClientProtocol] = None
        self._last_target: List[float] = home_angles()
        self._last_speed: float = DEFAULT_SPEED_PERCENT
        self._last_send_time: float = 0.0
        self._tasks: List[asyncio.Task[None]] = []
        self._running: bool = False

        # Simulator internals
        self._sim_current: List[float] = home_angles()
        self._sim_target: List[float] = home_angles()
        self._sim_speed: float = DEFAULT_SPEED_PERCENT
        self._sim_enabled: bool = True
        self._sim_queue: asyncio.Queue[Dict[str, Any]] = asyncio.Queue()

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------
    def on_state_update(self, callback: StateCallback) -> None:
        """Register an async callback invoked on every telemetry update."""
        self._callbacks.append(callback)

    async def start(self) -> None:
        """Launch background tasks (connect or simulate)."""
        self._running = True
        if self._simulate:
            logger.info("Starting in SIMULATION mode (no hardware)")
            self._tasks.append(asyncio.create_task(self._simulator_loop()))
        else:
            logger.info("Connecting to ESP32 at ws://%s:%d/ws", self.arm_ip, self.arm_port)
            self._tasks.append(asyncio.create_task(self._connection_loop()))
            self._tasks.append(asyncio.create_task(self._keepalive_loop()))

    async def stop(self) -> None:
        """Gracefully shut down all background tasks."""
        self._running = False
        for t in self._tasks:
            t.cancel()
        for t in self._tasks:
            try:
                await t
            except asyncio.CancelledError:
                pass
        if self._ws is not None:
            await self._ws.close()
            self._ws = None
        logger.info("ArmClient stopped")

    async def send_command(self, cmd: Dict[str, Any]) -> None:
        """Send a JSON command to the arm (rate-limited except E-stop).

        Emergency stop (``{"cmd": "enable", "value": false}``) always bypasses
        the rate-limiter and is sent immediately.
        """
        is_estop = cmd.get("cmd") == "enable" and not cmd.get("value", True)

        # Rate-limit non-emergency commands
        if not is_estop:
            now = time.monotonic()
            if now - self._last_send_time < MIN_SEND_INTERVAL_S:
                return  # drop
            self._last_send_time = now

        # Track targets for keep-alive
        if cmd.get("cmd") == "move":
            joints = cmd.get("joints", self._last_target)
            self._last_target = list(joints)
            self._last_speed = cmd.get("speed", self._last_speed)
            # Also update ghost target for UI
            self.state.target_joints = list(joints)

        if self._simulate:
            await self._sim_queue.put(cmd)
        elif self._ws is not None:
            try:
                await self._ws.send(json.dumps(cmd))
            except WebSocketException as exc:
                logger.warning("Failed to send command: %s", exc)

    # ------------------------------------------------------------------
    # Real hardware path
    # ------------------------------------------------------------------
    async def _connection_loop(self) -> None:
        """Connect to the ESP32 WebSocket with exponential backoff."""
        backoff = INITIAL_BACKOFF_S
        uri = f"ws://{self.arm_ip}:{self.arm_port}/ws"

        while self._running:
            try:
                logger.info("Attempting connection to %s …", uri)
                async with websockets.connect(
                    uri,
                    ping_interval=5,
                    ping_timeout=10,
                    close_timeout=5,
                ) as ws:
                    self._ws = ws
                    self.state.connected = True
                    backoff = INITIAL_BACKOFF_S
                    logger.info("Connected to %s", uri)
                    await self._notify()

                    async for raw in ws:
                        try:
                            msg = json.loads(raw)
                            self._handle_esp_message(msg)
                            await self._notify()
                        except json.JSONDecodeError:
                            logger.warning("Non-JSON message from ESP32: %s", raw[:80])

            except asyncio.CancelledError:
                raise
            except Exception as exc:
                logger.warning("Connection lost (%s). Retrying in %.1fs …", exc, backoff)

            self._ws = None
            self.state.connected = False
            await self._notify()

            await asyncio.sleep(backoff)
            backoff = min(backoff * 2, MAX_BACKOFF_S)

    def _handle_esp_message(self, msg: Dict[str, Any]) -> None:
        """Process an incoming JSON message from the ESP32 firmware."""
        msg_type = msg.get("type")
        if msg_type == "state":
            self.state.joints = msg.get("joints", self.state.joints)
            self.state.enabled = msg.get("enabled", self.state.enabled)
            self.state.moving = msg.get("moving", self.state.moving)
            self.state.speed = msg.get("speed", self.state.speed)
            self.state.last_update = time.monotonic()
        elif msg_type == "ota_status":
            pass  # ignored per spec
        else:
            logger.debug("Unknown ESP32 message type: %s", msg_type)

    async def _keepalive_loop(self) -> None:
        """Resend the last target at ~1 Hz to avoid the 5 s firmware watchdog."""
        while self._running:
            await asyncio.sleep(KEEPALIVE_INTERVAL_S)
            if self._ws is not None and self.state.connected and self.state.enabled:
                cmd = {
                    "cmd": "move",
                    "joints": self._last_target,
                    "speed": self._last_speed,
                }
                try:
                    await self._ws.send(json.dumps(cmd))
                except WebSocketException:
                    pass  # connection_loop will handle reconnect

    # ------------------------------------------------------------------
    # Simulator path
    # ------------------------------------------------------------------
    async def _simulator_loop(self) -> None:
        """Run a fake arm that replicates the firmware easing filter."""
        self.state.connected = True
        self.state.enabled = True
        self._sim_enabled = True
        self._sim_current = home_angles()
        self._sim_target = home_angles()
        self.state.joints = list(self._sim_current)
        self.state.target_joints = list(self._sim_target)
        await self._notify()

        tick_interval = 1.0 / SIMULATOR_HZ
        broadcast_every = int(SIMULATOR_HZ / SIMULATOR_BROADCAST_HZ)
        tick_count = 0

        while self._running:
            await asyncio.sleep(tick_interval)

            # Drain command queue
            while not self._sim_queue.empty():
                try:
                    cmd = self._sim_queue.get_nowait()
                    self._process_sim_command(cmd)
                except asyncio.QueueEmpty:
                    break

            # Apply easing filter (identical to firmware motion.cpp)
            if self._sim_enabled:
                speed_pct = max(1.0, min(100.0, self._sim_speed))
                alpha = (speed_pct / 100.0) * (REFERENCE_SMOOTH_FACTOR * 2.0)
                alpha = max(0.005, min(0.40, alpha))

                any_moving = False
                for i in range(NUM_JOINTS):
                    diff = self._sim_target[i] - self._sim_current[i]
                    if abs(diff) < 0.5:
                        self._sim_current[i] = self._sim_target[i]
                    else:
                        self._sim_current[i] += diff * alpha
                        any_moving = True

                self.state.joints = [round(a, 1) for a in self._sim_current]
                self.state.moving = any_moving
                self.state.speed = self._sim_speed

            # Broadcast at 5 Hz
            tick_count += 1
            if tick_count >= broadcast_every:
                tick_count = 0
                self.state.last_update = time.monotonic()
                await self._notify()

    def _process_sim_command(self, cmd: Dict[str, Any]) -> None:
        """Handle a command in simulator mode."""
        action = cmd.get("cmd", "")
        if action == "move":
            joints = cmd.get("joints", self._sim_target)
            self._sim_target = clamp_joints(list(joints))
            self.state.target_joints = list(self._sim_target)
            self._sim_speed = max(1.0, min(100.0, cmd.get("speed", self._sim_speed)))
        elif action == "home":
            self._sim_target = home_angles()
            self.state.target_joints = list(self._sim_target)
            self._sim_speed = DEFAULT_SPEED_PERCENT
        elif action == "enable":
            self._sim_enabled = cmd.get("value", True)
            self.state.enabled = self._sim_enabled
        else:
            logger.debug("Simulator ignoring unknown cmd: %s", action)

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------
    async def _notify(self) -> None:
        """Invoke all registered state-update callbacks."""
        for cb in self._callbacks:
            try:
                await cb(self.state)
            except Exception:
                logger.exception("State callback error")
