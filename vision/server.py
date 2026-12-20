"""
server.py — Flask communication & UDP discovery server integrated with vision/detector.py.

* HTTP API:            GET /   GET /status   POST /start   POST /stop   (TCP 5000)
* Discovery responder: UDP 37020. The Flutter app broadcasts
  {"service": "robotic_arm", "type": "discover"} and this server replies with
  {"service": "robotic_arm", "ip": "<laptop ip on that network>", "port": 5000}
"""

import json
from pathlib import Path
import socket
import sys
import threading
from typing import Callable, Optional

from flask import Flask, jsonify, request

# Allow running both as `python vision/server.py` and `python -m vision.server`
if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from vision.config import AppConfig, ServerConfig, load_config
from vision.detector import TargetState, run as run_detector


class MissionManager:
    """Coordinates mission state, dynamic target switching, and the vision loop."""

    def __init__(
        self,
        cfg: AppConfig,
        runner: Callable[
            [AppConfig, Optional[threading.Event], Optional[TargetState]], None
        ] = run_detector,
    ) -> None:
        self._cfg = cfg
        self._runner = runner
        self._cond = threading.Condition()
        self._shutdown = False
        self._running = False
        self._stop_event: Optional[threading.Event] = None
        self._target_state: Optional[TargetState] = None
        self._last_error: Optional[str] = None

    def start(self, obj: str) -> dict:
        """Start a mission or switch the active target if already running."""
        with self._cond:
            self._last_error = None
            if self._running and self._target_state is not None:
                changed = self._target_state.set(obj)
                action = "Target updated" if changed else "Target already active"
                print(f"[START] {action}: object={obj}")
                return {
                    "message": f"{action}: {obj}",
                    "object": obj,
                    "running": True,
                }

            self._stop_event = threading.Event()
            self._target_state = TargetState(obj)
            self._running = True
            self._cond.notify_all()

        print(f"[START] Mission started: object={obj}")
        return {
            "message": f"Mission started: {obj}",
            "object": obj,
            "running": True,
        }

    def stop(self) -> dict:
        """Stop the active mission and wait for camera/serial release."""
        with self._cond:
            if not self._running:
                return {"message": "Stop request received", "running": False}
            if self._stop_event is not None:
                self._stop_event.set()
            self._cond.wait_for(lambda: not self._running, timeout=5.0)
            still_running = self._running

        print("[STOP] Mission stopped")
        return {
            "message": "Stop request received",
            "running": still_running,
        }

    def shutdown(self) -> None:
        """Stop any active mission and exit run_forever()."""
        with self._cond:
            self._shutdown = True
            if self._stop_event is not None:
                self._stop_event.set()
            self._cond.notify_all()

    def status(self) -> dict:
        """Return current mission status."""
        with self._cond:
            active_obj = (
                self._target_state.get()
                if self._running and self._target_state is not None
                else None
            )
            return {
                "service": self._cfg.server.service_id,
                "running": self._running,
                "object": active_obj,
                "error": self._last_error,
            }

    def run_forever(self) -> None:
        """Run on the main thread: wait for /start, execute vision loop, repeat until shutdown."""
        while True:
            with self._cond:
                while not self._running and not self._shutdown:
                    self._cond.wait(timeout=0.25)
                if self._shutdown:
                    return
                stop_event = self._stop_event
                target_state = self._target_state

            try:
                self._runner(self._cfg, stop_event, target_state)
            except Exception as exc:
                with self._cond:
                    self._last_error = str(exc)
                print(f"[ERROR] Vision loop stopped with error: {exc}")
            finally:
                with self._cond:
                    self._running = False
                    self._stop_event = None
                    self._target_state = None
                    self._cond.notify_all()


def create_app(
    cfg: Optional[AppConfig] = None,
    runner: Callable[
        [AppConfig, Optional[threading.Event], Optional[TargetState]], None
    ] = run_detector,
) -> tuple[Flask, MissionManager, AppConfig]:
    """Create and configure the Flask app and MissionManager."""
    app_cfg = cfg if cfg is not None else load_config()
    supported_objects = set(app_cfg.server.supported_objects)
    manager = MissionManager(app_cfg, runner=runner)

    app = Flask(__name__)

    @app.get("/")
    def health():
        return jsonify({
            "service": app_cfg.server.service_id,
            "status": "running",
            "message": "Robotic Arm server is running",
            "port": app_cfg.server.http_port,
        })

    @app.get("/status")
    def mission_status():
        return jsonify(manager.status()), 200

    @app.post("/start")
    def start_mission():
        data = request.get_json(silent=True)
        if not isinstance(data, dict):
            return jsonify({"error": "Request body must be a JSON object"}), 400

        obj = data.get("object")
        if not isinstance(obj, str) or not obj.strip():
            return jsonify({"error": "Missing or invalid 'object'"}), 400

        obj = obj.strip().lower()
        if obj not in supported_objects:
            return jsonify({"error": f"Unsupported object '{obj}'"}), 400

        result = manager.start(obj)
        return jsonify(result), 200

    @app.post("/stop")
    def stop_mission():
        result = manager.stop()
        return jsonify(result), 200

    return app, manager, app_cfg


def _local_ip_towards(peer_ip: str) -> str:
    """IP address of this machine on the interface that reaches `peer_ip`."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((peer_ip, 9))
        return s.getsockname()[0]
    finally:
        s.close()


def discovery_loop(server_cfg: ServerConfig) -> None:
    """Listen for UDP discovery broadcasts and reply with this server's IP and port."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", server_cfg.discovery_port))
    print(f"[DISCOVERY] Listening on UDP {server_cfg.discovery_port}")

    while True:
        try:
            payload, addr = sock.recvfrom(1024)
        except OSError:
            continue

        try:
            msg = json.loads(payload.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            continue
        if not isinstance(msg, dict) or msg.get("service") != server_cfg.service_id:
            continue

        try:
            ip = _local_ip_towards(addr[0])
        except OSError:
            continue

        reply = json.dumps({
            "service": server_cfg.service_id,
            "ip": ip,
            "port": server_cfg.http_port,
        })
        try:
            sock.sendto(reply.encode("utf-8"), addr)
            print(f"[DISCOVERY] {addr[0]} -> replied with {ip}:{server_cfg.http_port}")
        except OSError:
            pass
