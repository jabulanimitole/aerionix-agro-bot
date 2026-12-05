"""Aerionix Agro-Bot web server.

Serves the dashboard, streams the annotated Gazebo camera feeds (MJPEG), drives the
robot through the GazeboScoutNode, and sends scan results to CAIMEx.

Run (with Gazebo already running):
    source /opt/ros/jazzy/setup.bash
    cd ~/aerionix-agro-bot && python3 web/server.py
"""
import atexit
import json
import os
import signal
import subprocess
import sys
import threading
import time
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from robot.gazebo_scout import GazeboScoutNode  # noqa: E402
from robot.scout_robot import execute_command    # noqa: E402
from robot.world_model import find_world_file, load_world  # noqa: E402
from web.caimex_client import analyze_telemetry  # noqa: E402

STATIC_DIR = os.path.join(ROOT, "web", "static")
REPORTS_DIR = os.path.join(ROOT, "reports")
os.makedirs(REPORTS_DIR, exist_ok=True)

WORLD = os.environ.get("GZ_WORLD", "tomato_field")
BRIDGE = None


def start_overview_bridge():
    """Bridge the Gazebo overview camera into ROS 2 so the dashboard can show the simulation."""
    global BRIDGE
    try:
        BRIDGE = subprocess.Popen(["ros2", "run", "ros_gz_image", "image_bridge", "/overview_camera/image"],
                                  stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except Exception as exc:
        print(f"[warn] overview camera bridge not started: {exc}")


def start_pose_bridge():
    """Bridge Gazebo's robot pose into ROS so the robot always knows exactly where it is."""
    global BRIDGE
    gz_topic = f"/world/{WORLD}/dynamic_pose/info"
    try:
        BRIDGE = subprocess.Popen(
            ["ros2", "run", "ros_gz_bridge", "parameter_bridge",
             f"{gz_topic}@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
             "--ros-args", "-r", f"{gz_topic}:=/aerionix/sim_pose"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except Exception as exc:
        print(f"[warn] pose bridge not started ({exc}); using odometry instead")


def reset_robot():
    """Teleport the robot back to the start of the centre aisle (Gazebo set_pose service)."""
    GZ_NODE.stop_mission("Resetting")
    req = 'name: "%s", position: {x: %s, y: %s, z: 0.3}, orientation: {w: 1}' % (
        os.environ.get("ROBOT_NAME", "parc_robot"), os.environ.get("SPAWN_X", "-1.5"), os.environ.get("SPAWN_Y", "0.0"))
    try:
        out = subprocess.run(["gz", "service", "-s", f"/world/{WORLD}/set_pose", "--reqtype", "gz.msgs.Pose",
                              "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", req],
                             capture_output=True, text=True, timeout=6)
        ok = "true" in out.stdout
    except Exception:
        ok = False
    GZ_NODE.reset_pose()
    return ok


start_overview_bridge()
rclpy.init()
GZ_NODE = GazeboScoutNode()
threading.Thread(target=rclpy.spin, args=(GZ_NODE,), daemon=True).start()


def shutdown(*_):
    """Always leave the robot stopped, even if the server is closed with Ctrl+C."""
    try:
        GZ_NODE.publish_stop()
        time.sleep(0.2)
        if BRIDGE and BRIDGE.poll() is None:
            BRIDGE.terminate()
    except Exception:
        pass


atexit.register(shutdown)
signal.signal(signal.SIGTERM, lambda *a: (shutdown(), sys.exit(0)))


def placeholder_jpg(label):
    img = np.zeros((240, 320, 3), dtype=np.uint8)
    img[:] = (42, 23, 15)
    cv2.putText(img, label, (18, 110), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (248, 189, 56), 2)
    cv2.putText(img, "Waiting for Gazebo camera...", (18, 140), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (184, 163, 148), 1)
    _, jpg = cv2.imencode(".jpg", img)
    return jpg.tobytes()


WORLD_JSON = None

# "Robot busy" lock: while a scan runs, only the visitor who started it can stop or restart it.
# The lock is released when the scan ends, or if that visitor's page has been closed for 20 s.
OWNER = {"id": None, "seen": 0.0}
OWNER_LOCK = threading.Lock()


def client_id(raw):
    raw = str(raw or "")[:40]
    return raw if raw.replace("-", "").isalnum() else ""


def robot_busy_for(cid):
    """True if the robot is scanning for someone else whose page is still open."""
    with OWNER_LOCK:
        with GZ_NODE.lock:
            active = GZ_NODE.mission["active"]
        fresh = time.time() - OWNER["seen"] < 20
        return active and OWNER["id"] is not None and OWNER["id"] != cid and fresh


def take_robot(cid):
    with OWNER_LOCK:
        OWNER["id"], OWNER["seen"] = cid or None, time.time()


def world_json():
    """Plants, tomatoes and ridges read once from the Gazebo world file."""
    global WORLD_JSON
    if WORLD_JSON is None:
        path = find_world_file()
        try:
            WORLD_JSON = load_world(path) if path else {"ridges": [], "plants": []}
        except Exception as exc:
            print(f"[warn] could not read world file: {exc}")
            WORLD_JSON = {"ridges": [], "plants": []}
    return WORLD_JSON


class AerionixHandler(SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=STATIC_DIR, **kwargs)

    def log_message(self, fmt, *args):
        # keep the terminal readable: hide the twice-a-second status polls
        if any(k in (args[0] if args else "") for k in ("/api/gazebo/status", "/api/pose")):
            return
        super().log_message(fmt, *args)

    def send_json(self, code, obj):
        data = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        if self.path.startswith("/api/pose"):
            # lets the public GitHub page check that this robot is online
            self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(data)

    def read_body(self):
        length = int(self.headers.get("Content-Length", 0) or 0)
        if not length:
            return {}
        try:
            return json.loads(self.rfile.read(length).decode("utf-8"))
        except Exception:
            return {}

    def do_GET(self):
        if self.path.startswith("/api/world"):
            self.send_json(200, world_json())
        elif self.path.startswith("/api/pose"):
            from urllib.parse import parse_qs, urlparse
            cid = client_id(parse_qs(urlparse(self.path).query).get("c", [""])[0])
            with OWNER_LOCK:
                if cid and cid == OWNER["id"]:
                    OWNER["seen"] = time.time()
                mine = bool(cid) and cid == OWNER["id"]
            busy = robot_busy_for(cid)
            with GZ_NODE.lock:
                p = dict(GZ_NODE.pose)
                m = GZ_NODE.mission
                body = {"x": round(p["x"], 3), "y": round(p["y"], 3), "yaw": round(p["yaw"], 4), "v": round(p["v"], 3),
                        "active": m["active"], "status": m["status"], "leg": m["leg"],
                        "scan": GZ_NODE.current_scan(), "mine": mine, "busy": busy}
            self.send_json(200, body)
        elif self.path.startswith("/api/gazebo/status"):
            self.send_json(200, GZ_NODE.get_snapshot())
        elif self.path.split("?")[0] in ("/stream/left.mjpg", "/stream/right.mjpg", "/stream/overview.mjpg"):
            side = self.path.split("?")[0].split("/")[-1].split(".")[0]
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            fallback = placeholder_jpg(f"{side.upper()} CAMERA")
            last, sent_at = None, 0.0
            try:
                while True:
                    with GZ_NODE.lock:
                        GZ_NODE.viewed[side] = time.time()
                        frame = GZ_NODE.frames[side] or fallback
                    # send only new pictures (max 5/s); resend every 2 s so a closed page is noticed
                    if frame is not last or time.time() - sent_at > 2.0:
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + frame + b"\r\n")
                        last, sent_at = frame, time.time()
                    time.sleep(0.2)
            except Exception:
                pass
        else:
            super().do_GET()

    def do_POST(self):
        body = self.read_body()
        cid = client_id(body.get("client"))
        if self.path in ("/api/gazebo/start", "/api/gazebo/reset", "/api/gazebo/stop") and robot_busy_for(cid):
            self.send_json(409, {"status": "busy", "message": "Another visitor is running a scan. You can watch it live."})
        elif self.path == "/api/gazebo/start":
            route = body.get("route", "full")
            take_robot(cid)
            GZ_NODE.start_mission(route)
            self.send_json(200, {"status": "started", "route": route})
        elif self.path == "/api/gazebo/reset":
            self.send_json(200, {"status": "reset", "ok": reset_robot()})
        elif self.path == "/api/gazebo/stop":
            GZ_NODE.stop_mission()
            self.send_json(200, {"status": "stopped"})
        elif self.path == "/api/scout":
            mode = body.get("mode", "gazebo")
            question = str(body.get("question", ""))[:500]
            if mode == "gazebo":
                telemetry = GZ_NODE.get_snapshot()["telemetry"]
                command = {"action": "scout", "route": telemetry["route"], "mode": "gazebo-live"}
            else:
                command = {"action": "scout", "rows": list(range(1, 5)), "mode": "replay"}
                telemetry = execute_command(command)
            ai_result = analyze_telemetry(telemetry, farmer_question=question)
            result = {"command": command, "telemetry": telemetry, "ai": ai_result}
            stamp = time.strftime("%Y%m%d-%H%M%S")
            with open(os.path.join(REPORTS_DIR, f"scan-{stamp}.json"), "w", encoding="utf-8") as f:
                json.dump(result, f, indent=2, ensure_ascii=False)
            self.send_json(200, result)
        else:
            self.send_error(404, "Not Found")


if __name__ == "__main__":
    port = int(os.environ.get("PORT", 8000))
    server = ThreadingHTTPServer(("0.0.0.0", port), AerionixHandler)
    print(f"Aerionix Agro-Bot running at http://localhost:{port}  (Ctrl+C stops the server and the robot)")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        shutdown()
        os._exit(0)   # skip ROS teardown (avoids a harmless segfault message on exit)
