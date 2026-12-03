import json
import os
import sys
import threading
import time
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy

sys.path.insert(0, os.path.abspath("."))
from robot.gazebo_scout import GazeboScoutNode
from robot.scout_robot import execute_command
from web.caimex_client import analyze_telemetry

STATIC_DIR = os.path.join(os.path.abspath("."), "web", "static")
rclpy.init()
GZ_NODE = GazeboScoutNode()
threading.Thread(target=rclpy.spin, args=(GZ_NODE,), daemon=True).start()

def placeholder_jpg(label):
    img = np.zeros((240, 320, 3), dtype=np.uint8)
    img[:] = (24, 17, 11)
    cv2.putText(img, label, (18, 115), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (56, 189, 248), 2)
    cv2.putText(img, "Waiting for Gazebo frame...", (18, 145), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (148, 163, 184), 1)
    _, jpg = cv2.imencode(".jpg", img)
    return jpg.tobytes()

class AerionixHandler(SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=STATIC_DIR, **kwargs)

    def send_json(self, code, obj):
        data = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path == "/api/gazebo/status":
            self.send_json(200, GZ_NODE.get_snapshot())
        elif self.path in ("/stream/left.mjpg", "/stream/right.mjpg"):
            side = "left" if "left" in self.path else "right"
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            fallback = placeholder_jpg(f"{side.upper()} CAMERA")
            try:
                while True:
                    with GZ_NODE.lock:
                        frame = GZ_NODE.frames[side] or fallback
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + frame + b"\r\n")
                    time.sleep(0.08)
            except Exception:
                pass
        else:
            super().do_GET()

    def do_POST(self):
        length = int(self.headers.get("Content-Length", 0))
        body = json.loads(self.rfile.read(length).decode("utf-8")) if length else {}
        if self.path == "/api/gazebo/start":
            GZ_NODE.start_mission()
            self.send_json(200, {"status": "started", "snapshot": GZ_NODE.get_snapshot()})
        elif self.path == "/api/gazebo/stop":
            GZ_NODE.stop_mission()
            self.send_json(200, {"status": "stopped", "snapshot": GZ_NODE.get_snapshot()})
        elif self.path == "/api/scout":
            mode = body.get("mode", "gazebo")
            question = body.get("question", "")
            if mode == "gazebo":
                snap = GZ_NODE.get_snapshot()
                telemetry = snap["telemetry"]
                command = {"action": "scout", "rows": list(range(1, 5)), "mode": "gazebo-live"}
            else:
                command = {"action": "scout", "rows": list(range(1, 5)), "mode": mode}
                telemetry = execute_command(command)
            ai_result = analyze_telemetry(telemetry, farmer_question=question)
            self.send_json(200, {"command": command, "telemetry": telemetry, "ai": ai_result})
        else:
            self.send_error(404, "Not Found")

if __name__ == "__main__":
    port = int(os.environ.get("PORT", 8000))
    server = ThreadingHTTPServer(("0.0.0.0", port), AerionixHandler)
    print(f"Aerionix Agro-Bot (Gazebo + CAIMEx) running at http://localhost:{port}")
    server.serve_forever()
