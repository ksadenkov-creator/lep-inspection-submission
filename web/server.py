#!/usr/bin/env python3
"""Локальный сервер панели оператора Gazebo."""

import argparse
from concurrent.futures import Future, TimeoutError
from functools import partial
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
from queue import Empty, Queue
from threading import Lock, Thread
from urllib.parse import urlsplit


WEB_ROOT = Path(__file__).resolve().parent
DATA_ROOT = WEB_ROOT.parent / "data"
ACTIONS = ("start", "stop", "kill")
STATIC = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/app.js": ("app.js", "text/javascript; charset=utf-8"),
    "/style.css": ("style.css", "text/css; charset=utf-8"),
}


class PanelState:
    def __init__(self):
        self.lock = Lock()
        self.status = {"state": "waiting", "active": False, "message": ""}
        self.snapshot = {"frame_id": "aruco_map", "insulators": []}
        self.commands = Queue()
        self.ready = {}

    def read(self):
        with self.lock:
            return {"status": self.status, "snapshot": self.snapshot, "ready": self.ready}

    def update(self, field, value):
        with self.lock:
            setattr(self, field, value)


class Handler(BaseHTTPRequestHandler):
    def __init__(self, *args, panel, scene, **kwargs):
        self.panel = panel
        self.scene = scene
        super().__init__(*args, **kwargs)

    def respond(self, status, content, content_type, **headers):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(content)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy", "default-src 'self'; frame-ancestors 'none'")
        for key, value in headers.items():
            self.send_header(key, value)
        self.end_headers()
        self.wfile.write(content)

    def send_json(self, status, payload, **headers):
        content = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.respond(status, content, "application/json; charset=utf-8", **headers)

    def local_request(self):
        host = self.headers.get("Host", "")
        port = self.server.server_port
        origin = self.headers.get("Origin")
        return host in (f"127.0.0.1:{port}", f"localhost:{port}") and (
            origin is None or origin == f"http://{host}"
        )

    def do_GET(self):
        if not self.local_request():
            self.send_json(403, {"message": "Доступ разрешён только с адреса локальной панели."})
            return
        path = urlsplit(self.path).path
        if path in STATIC:
            filename, content_type = STATIC[path]
            self.respond(200, (WEB_ROOT / filename).read_bytes(), content_type)
        elif path == "/api/state":
            self.send_json(200, self.panel.read())
        elif path == "/api/scene":
            self.send_json(200, self.scene)
        elif path == "/api/snapshot":
            self.send_json(200, self.panel.read()["snapshot"], **{
                "Content-Disposition": 'attachment; filename="snapshot.json"',
            })
        else:
            self.send_json(404, {"message": "Страница не найдена."})

    def do_POST(self):
        if not self.local_request() or self.headers.get("X-Inspection-Panel") != "1":
            self.send_json(403, {"message": "Команда должна поступить из локальной панели."})
            return
        path = urlsplit(self.path).path
        action = path.removeprefix("/api/mission/")
        if not path.startswith("/api/mission/") or action not in ACTIONS:
            self.send_json(404, {"message": "Неизвестная команда."})
            return
        result = Future()
        self.panel.commands.put((action, result))
        try:
            success, message = result.result(timeout=5)
        except TimeoutError:
            cancelled = result.cancel()
            message = (
                "ROS не принял команду."
                if cancelled
                else "ROS не подтвердил команду вовремя. Проверьте состояние миссии."
            )
            self.send_json(504, {"success": False, "message": message})
            return
        self.send_json(200 if success else 409, {"success": success, "message": message})

    def log_request(self, code="-", size="-"):
        if self.path != "/api/state" or code != 200:
            super().log_request(code, size)


def build_node(panel):
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    class RosPanel(Node):
        def __init__(self):
            super().__init__("inspection_web")
            qos = QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=ReliabilityPolicy.RELIABLE,
            )
            self.create_subscription(String, "/insulators", self.set_snapshot, qos)
            self.create_subscription(String, "/mission/status", self.set_status, qos)
            self.mission_clients = {
                action: self.create_client(Trigger, f"/mission/{action}")
                for action in ACTIONS
            }
            self.create_timer(0.1, self.dispatch)

        def receive(self, message):
            try:
                body = json.loads(message.data)
            except json.JSONDecodeError:
                self.get_logger().warning("Invalid JSON in ROS inspection topic")
                return {}
            return body if isinstance(body, dict) else {}

        def set_snapshot(self, message):
            body = self.receive(message)
            if body.get("frame_id") == "aruco_map" and isinstance(body.get("insulators"), list):
                panel.update("snapshot", body)

        def set_status(self, message):
            body = self.receive(message)
            if isinstance(body.get("active"), bool):
                panel.update("status", body)

        def dispatch(self):
            ready = {action: client.service_is_ready() for action, client in self.mission_clients.items()}
            panel.update("ready", ready)
            while True:
                try:
                    action, result = panel.commands.get_nowait()
                except Empty:
                    break
                if not result.set_running_or_notify_cancel():
                    continue
                if not ready[action]:
                    result.set_result((False, "Сервис миссии недоступен."))
                    continue
                try:
                    response = self.mission_clients[action].call_async(Trigger.Request())
                    response.add_done_callback(partial(self.finish_command, result))
                except Exception as error:
                    self.get_logger().error(str(error))
                    result.set_result((False, "Не удалось передать команду в ROS."))

        def finish_command(self, result, response):
            try:
                reply = response.result()
                result.set_result((reply.success, reply.message))
            except Exception as error:
                self.get_logger().error(str(error))
                result.set_result((False, "ROS не подтвердил выполнение команды."))

    return RosPanel()


def load_scene(data):
    with (data / "sim" / "aruco_map.json").open(encoding="utf-8") as file:
        aruco_map = json.load(file)
    with (data / "wires.json").open(encoding="utf-8") as file:
        wires = json.load(file)
    if aruco_map["frame_id"] != "aruco_map" or wires["frame_id"] != "aruco_map":
        raise ValueError("Both scene files must use aruco_map")
    return {"map": aruco_map, "wires": wires["wires"]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--data-dir", type=Path, default=DATA_ROOT)
    args = parser.parse_args()
    try:
        scene = load_scene(args.data_dir)
    except (OSError, ValueError, KeyError) as error:
        parser.exit(2, f"{error}\nGenerate the world and prepare the simulator first.\n")

    import rclpy
    from rclpy.executors import ExternalShutdownException

    panel = PanelState()
    with ThreadingHTTPServer(
        ("127.0.0.1", args.port), partial(Handler, panel=panel, scene=scene)
    ) as server:
        rclpy.init()
        node = build_node(panel)
        thread = Thread(target=server.serve_forever, daemon=True)
        thread.start()
        print(f"Operator panel: http://127.0.0.1:{server.server_port}", flush=True)
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            server.shutdown()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
