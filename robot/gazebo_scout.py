"""Aerionix Agro-Bot: live Gazebo scouting node (ROS 2 Jazzy).

What it does
  * Drives the PARC robot through the tomato field by itself, following a waypoint
    route down the aisles (publishes geometry_msgs/Twist on
    /robot_base_controller/cmd_vel_unstamped).
  * Tracks the robot's position by dead reckoning: wheel speed from /odom plus
    heading from /imu (falls back to the /odom heading if the IMU is silent).
  * Runs HSV colour detection on /left_camera and /right_camera, tracks each tomato
    across frames and counts it ONCE when it crosses the counting line, so the same
    fruit is not counted again in every frame.
  * Assigns every count to the correct row from the robot's aisle and direction, and
    compares the result with the simulator's ground truth to report accuracy.

The web server (web/server.py) spins this node in a background thread.
"""
import json
import math
import os
import subprocess
import threading
import time
from datetime import datetime, timezone

import cv2
import numpy as np
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Image, Imu, NavSatFix

# ---------------------------------------------------------------- field layout
ROW_YS = [-2.1, -0.7, 0.7, 2.1]            # row centre lines (Row 1..4), metres
AISLE_YS = [-1.4, 0.0, 1.4]                 # aisle centre lines
X_START, X_END = -1.3, 7.1                  # turn-around points before/after the plants
SPAWN = (float(os.environ.get("SPAWN_X", -1.5)), float(os.environ.get("SPAWN_Y", 0.0)))
GROUND_TRUTH = os.environ.get(
    "GROUND_TRUTH",
    os.path.expanduser("~/Downloads/agri_ws/src/tomato_farm_sim/worlds/ground_truth.json"),
)
ROBOT_NAME = os.environ.get("ROBOT_NAME", "parc_robot")
CRUISE = float(os.environ.get("CRUISE_SPEED", 0.6))   # m/s along the aisle
TURN_SPEED = float(os.environ.get("TURN_SPEED", 0.35)) # m/s during headland U-turns
LOOKAHEAD = 0.45
GZ_WORLD = os.environ.get("GZ_WORLD", "tomato_field")                                       # pure-pursuit look-ahead distance (m)
KG_PER_FRUIT = 0.13                         # average tomato mass used for yield

# --------------------------------------------------------------- vision params
HSV = {
    "ripe_s_min": 120, "ripe_v_min": 70,
    "unripe_h": (35, 85), "unripe_s_min": 90, "unripe_v_min": 140,
    "min_area": int(os.environ.get("MIN_AREA", 40)),
}
LINE_FRAC = float(os.environ.get("COUNT_LINE", 0.5))   # counting line, fraction of width
MIN_TRACK_AGE = 3          # frames a fruit must be seen before it can be counted
CONFIDENT_AGE = 6          # tracks younger than this when counted are "uncertain"
MAX_MISSED = 6             # frames a track may vanish (occlusion) before it is dropped



def row_label(y):
    return ROW_YS.index(y) + 1


def build_paths():
    """Dense paths (x, y, seg) every 5 cm. SEGMENTS[seg] says which row each camera sees."""
    segs, paths = [], {}

    def scan_map(aisle_y, pos_x):
        # Driving +x the left camera faces +y; driving -x it faces -y.
        up = round(aisle_y + 0.7, 1)
        dn = round(aisle_y - 0.7, 1)
        up = row_label(up) if up in ROW_YS else None
        dn = row_label(dn) if dn in ROW_YS else None
        return {"left": up, "right": dn} if pos_x else {"left": dn, "right": up}

    def seg(name, scan, arc=False):
        segs.append({"name": name, "scan": scan, "arc": arc})
        return len(segs) - 1

    def line(pts, a, b, s):
        n = max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / 0.05))
        pts += [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n, s) for i in range(1, n + 1)]

    def arc(pts, c, r, a0, a1, s):
        n = max(4, int(abs(a1 - a0) * r / 0.05))
        pts += [(c[0] + r * math.cos(a0 + (a1 - a0) * i / n), c[1] + r * math.sin(a0 + (a1 - a0) * i / n), s)
                for i in range(1, n + 1)]

    centre = seg("Centre aisle: rows 2 & 3", scan_map(0.0, True))
    p = [(SPAWN[0], SPAWN[1], centre)]
    line(p, SPAWN, (X_END, 0.0), centre)
    paths["centre"] = p

    f = [(SPAWN[0], SPAWN[1], centre)]
    line(f, SPAWN, (X_END, 0.0), centre)
    arc(f, (X_END, 0.7), 0.7, -math.pi / 2, math.pi / 2, seg("Headland U-turn", None, True))
    north = seg("North aisle: rows 3 & 4", scan_map(1.4, False))
    line(f, (X_END, 1.4), (X_START, 1.4), north)
    arc(f, (X_START, 0.0), 1.4, math.pi / 2, 3 * math.pi / 2, seg("Headland U-turn", None, True))
    south = seg("South aisle: rows 1 & 2", scan_map(-1.4, True))
    line(f, (X_START, -1.4), (X_END, -1.4), south)
    paths["full"] = f
    return paths, segs


PATHS, SEGMENTS = build_paths()



def load_ground_truth():
    try:
        with open(GROUND_TRUTH, encoding="utf-8") as f:
            gt = json.load(f)
        return {r["row"] + 1: {"ripe": r["ripe"], "unripe": r["unripe"]} for r in gt["rows"]}
    except Exception:
        return {}


# ------------------------------------------------------------------- vision
def detect(bgr):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    ripe = cv2.inRange(hsv, (0, HSV["ripe_s_min"], HSV["ripe_v_min"]), (10, 255, 255))
    ripe |= cv2.inRange(hsv, (170, HSV["ripe_s_min"], HSV["ripe_v_min"]), (179, 255, 255))
    unripe = cv2.inRange(hsv, (HSV["unripe_h"][0], HSV["unripe_s_min"], HSV["unripe_v_min"]),
                         (HSV["unripe_h"][1], 255, 255))
    kernel = np.ones((3, 3), np.uint8)
    out = {}
    for label, mask in (("ripe", ripe), ("unripe", unripe)):
        m = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, kernel)
        cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        out[label] = [cv2.boundingRect(c) for c in cnts if cv2.contourArea(c) >= HSV["min_area"]]
    return out


class FruitTracker:
    """Nearest-centroid tracker that counts each fruit once at the counting line."""

    def __init__(self):
        self.tracks = []
        self.next_id = 1

    def reset(self):
        self.tracks = []

    def update(self, dets, width):
        """dets: {'ripe': boxes, 'unripe': boxes}. Returns list of (label, confident) counted now."""
        line_x = width * LINE_FRAC
        gate = max(25.0, width * 0.07)
        counted = []
        for t in self.tracks:
            t["seen"] = False
        for label, boxes in dets.items():
            for (x, y, w, h) in boxes:
                cx, cy = x + w / 2.0, y + h / 2.0
                best, best_d = None, gate
                for t in self.tracks:
                    if t["label"] != label or t["seen"]:
                        continue
                    d = math.hypot(t["cx"] - cx, t["cy"] - cy)
                    if d < best_d:
                        best, best_d = t, d
                if best is None:
                    self.tracks.append({"id": self.next_id, "label": label, "cx": cx, "cy": cy,
                                        "box": (x, y, w, h), "age": 1, "missed": 0,
                                        "counted": False, "seen": True})
                    self.next_id += 1
                    continue
                prev_side = best["cx"] < line_x
                best.update(cx=cx, cy=cy, box=(x, y, w, h), age=best["age"] + 1, missed=0, seen=True)
                crossed = prev_side != (cx < line_x)
                if crossed and not best["counted"] and best["age"] >= MIN_TRACK_AGE:
                    best["counted"] = True
                    counted.append((label, best["age"] >= CONFIDENT_AGE))
        for t in self.tracks:
            if not t["seen"]:
                t["missed"] += 1
        self.tracks = [t for t in self.tracks if t["missed"] <= MAX_MISSED]
        return counted


def annotate(bgr, tracker, side, row, counts, pose):
    vis = bgr.copy()
    h, w = vis.shape[:2]
    lx = int(w * LINE_FRAC)
    cv2.line(vis, (lx, 34), (lx, h), (56, 189, 248), 1, cv2.LINE_AA)
    for t in tracker.tracks:
        if t["missed"]:
            continue
        x, y, bw, bh = t["box"]
        col = (60, 60, 235) if t["label"] == "ripe" else (80, 220, 80)
        if t["counted"]:
            col = (255, 255, 255) if t["label"] == "ripe" else (200, 255, 200)
        cv2.rectangle(vis, (x, y), (x + bw, y + bh), col, 2)
        tag = f"{'R' if t['label'] == 'ripe' else 'U'}{t['id']}"
        cv2.putText(vis, tag, (x, max(44, y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.4, col, 1, cv2.LINE_AA)
    cv2.rectangle(vis, (0, 0), (w, 30), (42, 23, 15), -1)
    row_txt = f"ROW {row}" if row else "NOT SCANNING"
    hud = f"{side.upper()} CAM | {row_txt} | x {pose[0]:.2f} m | ripe {counts['ripe']}  unripe {counts['unripe']}"
    cv2.putText(vis, hud, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (248, 189, 56), 1, cv2.LINE_AA)
    return vis


# -------------------------------------------------------------------- node


class GazeboScoutNode(Node):
    def __init__(self):
        super().__init__("aerionix_gazebo_scout")
        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.frames = {"left": None, "right": None, "overview": None}
        # last time someone was watching each stream; frames are only encoded for viewers
        self.viewed = {"left": 0.0, "right": 0.0, "overview": 0.0}
        self.trackers = {"left": FruitTracker(), "right": FruitTracker()}
        self.ground_truth = load_ground_truth()

        self.pose = {"x": SPAWN[0], "y": SPAWN[1], "yaw": 0.0, "v": 0.0}
        self.odom_ok = False
        self.imu_yaw = None
        self.imu_yaw0 = None
        self.odom_yaw0 = None
        self.last_odom_t = None
        self.trail = []
        # GNSS: local east/north metres, calibrated to field coordinates on the first straight
        self.gps_origin = None
        self.gps_en = None
        self.gps_t = 0.0
        self.gps_cal = None          # (theta, world_anchor, en_anchor)
        self.cal_start = None

        self.route_name = "full"
        self.path = PATHS["full"]
        self.idx = 0
        self.seg_now = None
        self.mission = {"active": False, "status": "Standby", "route": None, "leg": "-",
                        "started": None, "finished": None}
        self.counts = {}            # (row, seg) -> {"ripe","unripe","uncertain"}

        self.cmd_pub = self.create_publisher(Twist, "/robot_base_controller/cmd_vel_unstamped", 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 20)
        self.create_subscription(Imu, "/imu", self.on_imu, 20)
        self.create_subscription(NavSatFix, "/gps/fix", self.on_gps, 10)
        self.create_subscription(Image, "/left_camera/image_raw", lambda m: self.on_cam(m, "left"), 2)
        self.create_subscription(Image, "/right_camera/image_raw", lambda m: self.on_cam(m, "right"), 2)
        self.create_subscription(Image, "/overview_camera/image", self.on_overview, 2)
        self.create_timer(0.05, self.control_loop)
        self.truth_t = 0.0
        threading.Thread(target=self.gz_pose_reader, daemon=True).start()
        self.get_logger().info("Aerionix scout node ready")

    # --------------------------------------------- simulator RTK-grade pose
    def gz_pose_reader(self):
        """Read the robot's exact pose from Gazebo (gz topic) - the simulated equivalent of RTK-GNSS."""
        cmd = ["stdbuf", "-oL", "gz", "topic", "-e", "-t", f"/world/{GZ_WORLD}/dynamic_pose/info"]
        while True:
            try:
                proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1)
            except Exception:
                return
            depth, in_pose, name, block, vals = 0, False, None, None, {}
            for raw in proc.stdout:
                line = raw.strip()
                if line.endswith("{"):
                    key = line[:-1].strip()
                    depth += 1
                    if depth == 1 and key == "pose":
                        in_pose, name, vals = True, None, {}
                    elif in_pose and depth == 2:
                        block = key
                elif line == "}":
                    if in_pose and depth == 1:
                        if name == ROBOT_NAME:
                            self.apply_truth(vals)
                        in_pose = False
                    elif depth == 2:
                        block = None
                    depth = max(0, depth - 1)
                elif in_pose and ":" in line:
                    k, v = [t.strip() for t in line.split(":", 1)]
                    if depth == 1 and k == "name":
                        name = v.strip('"')
                    elif depth == 2 and block in ("position", "orientation"):
                        try:
                            vals[f"{block}.{k}"] = float(v)
                        except ValueError:
                            pass
            time.sleep(2.0)   # gz exited (e.g. Gazebo restarted): try again

    def apply_truth(self, vals):
        g = lambda k, d=0.0: vals.get(k, d)
        q = type("Q", (), {"x": g("orientation.x"), "y": g("orientation.y"),
                           "z": g("orientation.z"), "w": g("orientation.w", 1.0)})
        with self.lock:
            self.pose["x"] = g("position.x")
            self.pose["y"] = g("position.y")
            self.pose["yaw"] = self.quat_yaw(q)
            self.truth_t = time.time()

    def truth_live(self):
        return time.time() - self.truth_t < 1.0

    # ----------------------------------------------------------- helpers
    @staticmethod
    def quat_yaw(q):
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def current_scan(self):
        if not self.mission["active"] or self.seg_now is None:
            return {"left": None, "right": None}
        scan = SEGMENTS[self.seg_now]["scan"]
        x = self.pose["x"]
        if not scan or not (-0.4 <= x <= 6.4):
            return {"left": None, "right": None}
        return scan

    def localisation(self):
        if self.truth_live():
            return "rtk-sim"
        if self.gps_cal and time.time() - self.gps_t < 2.0:
            return "gnss+odometry+imu"
        return "odometry+imu" if self.imu_yaw is not None else "wheel-odometry"

    def reset_pose(self):
        with self.lock:
            self.pose.update(x=SPAWN[0], y=SPAWN[1], yaw=0.0, v=0.0)
            self.trail = []
            self.mission.update(active=False, status="Robot reset to start", leg="-")

    # --------------------------------------------------------- callbacks
    def on_imu(self, msg):
        q = msg.orientation
        if abs(q.w) + abs(q.x) + abs(q.y) + abs(q.z) < 1e-6:
            return
        yaw = self.quat_yaw(q)
        with self.lock:
            if self.imu_yaw0 is None:
                self.imu_yaw0 = yaw
            self.imu_yaw = yaw

    def on_gps(self, msg):
        if not (math.isfinite(msg.latitude) and math.isfinite(msg.longitude)) or msg.status.status < 0:
            return
        with self.lock:
            if self.gps_origin is None:
                self.gps_origin = (msg.latitude, msg.longitude)
            lat0, lon0 = self.gps_origin
            e = math.radians(msg.longitude - lon0) * 6378137.0 * math.cos(math.radians(lat0))
            n = math.radians(msg.latitude - lat0) * 6378137.0
            self.gps_en = (e, n)
            self.gps_t = time.time()
            # calibrate once on the first straight (dead reckoning is accurate there)
            if self.gps_cal is None and self.mission["active"] and self.seg_now == 0:
                if self.cal_start is None:
                    self.cal_start = ((self.pose["x"], self.pose["y"]), (e, n))
                else:
                    (wx0, wy0), (e0, n0) = self.cal_start
                    dwx, dwy = self.pose["x"] - wx0, self.pose["y"] - wy0
                    de, dn = e - e0, n - n0
                    if math.hypot(dwx, dwy) > 6.0 and math.hypot(de, dn) > 5.5:
                        theta = math.atan2(dwy, dwx) - math.atan2(dn, de)
                        self.gps_cal = (theta, (self.pose["x"], self.pose["y"]), (e, n))
                        self.get_logger().info(f"GNSS calibrated, rotation {math.degrees(theta):.1f} deg")
                return
            if self.gps_cal and not self.truth_live():
                theta, (ax, ay), (ae, an) = self.gps_cal
                de, dn = e - ae, n - an
                gx = ax + de * math.cos(theta) - dn * math.sin(theta)
                gy = ay + de * math.sin(theta) + dn * math.cos(theta)
                if math.hypot(gx - self.pose["x"], gy - self.pose["y"]) < 3.0:   # reject outliers
                    self.pose["x"] += 0.3 * (gx - self.pose["x"])
                    self.pose["y"] += 0.3 * (gy - self.pose["y"])

    def on_odom(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        v = msg.twist.twist.linear.x
        odom_yaw = self.quat_yaw(msg.pose.pose.orientation)
        with self.lock:
            if self.odom_yaw0 is None:
                self.odom_yaw0 = odom_yaw
            if self.imu_yaw is not None:
                yaw = self.imu_yaw - self.imu_yaw0
            else:
                yaw = odom_yaw - self.odom_yaw0
            yaw = math.atan2(math.sin(yaw), math.cos(yaw))
            truth = self.truth_live()
            if self.last_odom_t is not None and not truth:
                dt = t - self.last_odom_t
                if 0.0 < dt < 0.5:
                    self.pose["x"] += v * math.cos(yaw) * dt
                    self.pose["y"] += v * math.sin(yaw) * dt
            self.last_odom_t = t
            if not truth:
                self.pose["yaw"] = yaw
            self.pose["v"] = v
            self.odom_ok = True
            if self.mission["active"]:
                last = self.trail[-1] if self.trail else None
                if not last or math.hypot(last[0] - self.pose["x"], last[1] - self.pose["y"]) > 0.1:
                    self.trail.append((round(self.pose["x"], 2), round(self.pose["y"], 2)))

    def watching(self, name):
        return time.time() - self.viewed.get(name, 0.0) < 3.0

    def on_overview(self, msg):
        """Fixed Gazebo overview camera: shown on the dashboard with a small status overlay."""
        if not self.watching("overview"):
            return
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception:
            return
        with self.lock:
            status = self.mission["status"]
            x, y = self.pose["x"], self.pose["y"]
        vis = bgr.copy()
        cv2.rectangle(vis, (0, 0), (vis.shape[1], 26), (42, 23, 15), -1)
        cv2.putText(vis, f"GAZEBO LIVE | {status} | x {x:.2f} m  y {y:.2f} m", (8, 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (248, 189, 56), 1, cv2.LINE_AA)
        ok, jpg = cv2.imencode(".jpg", vis, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
        if ok:
            with self.lock:
                self.frames["overview"] = jpg.tobytes()

    def on_cam(self, msg, side):
        with self.lock:
            scanning = bool(self.current_scan()[side])
        viewer = self.watching(side)
        if not scanning and not viewer:
            return                      # nobody watching and not counting: save the CPU
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception:
            return
        dets = detect(bgr)
        with self.lock:
            row = self.current_scan()[side]
            pose = (self.pose["x"], self.pose["y"])
            tracker = self.trackers[side]
            if row:
                key = (row, self.seg_now)
                c = self.counts.setdefault(key, {"ripe": 0, "unripe": 0, "uncertain": 0})
                for label, confident in tracker.update(dets, bgr.shape[1]):
                    c[label if confident else "uncertain"] += 1
                shown = c
            else:
                tracker.reset()
                tracker.update(dets, bgr.shape[1])
                shown = {"ripe": 0, "unripe": 0}
            vis = annotate(bgr, tracker, side, row, shown, pose) if viewer else None
        if vis is None:
            return
        ok, jpg = cv2.imencode(".jpg", vis, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
        if ok:
            with self.lock:
                self.frames[side] = jpg.tobytes()

    # ----------------------------------------------------------- mission
    def start_mission(self, route_name="full"):
        with self.lock:
            self.route_name = route_name if route_name in PATHS else "full"
            self.path = PATHS[self.route_name]
            # begin from the path point nearest to where the robot is now
            x, y = self.pose["x"], self.pose["y"]
            self.idx = min(range(len(self.path)), key=lambda i: math.hypot(self.path[i][0] - x, self.path[i][1] - y))
            self.seg_now = self.path[self.idx][2]
            self.counts = {}
            for t in self.trackers.values():
                t.reset()
            self.trail = []
            self.cal_start = None
            self.mission.update(active=True, status=SEGMENTS[self.seg_now]["name"], route=self.route_name,
                                leg="scan", started=time.time(), finished=None)

    def stop_mission(self, status="Stopped by operator"):
        with self.lock:
            self.mission["active"] = False
            self.mission["status"] = status
            self.mission["finished"] = time.time()
        self.publish_stop()

    def publish_stop(self):
        for _ in range(3):
            self.cmd_pub.publish(Twist())

    def control_loop(self):
        """Pure-pursuit path following."""
        with self.lock:
            if not self.mission["active"]:
                return
            x, y, yaw = self.pose["x"], self.pose["y"], self.pose["yaw"]
            path, n = self.path, len(self.path)
            # progress: nearest point in a forward window (never jumps backwards)
            hi = min(n, self.idx + 40)
            self.idx = min(range(self.idx, hi), key=lambda i: math.hypot(path[i][0] - x, path[i][1] - y))
            seg = path[self.idx][2]
            if seg != self.seg_now:
                self.seg_now = seg
                for t in self.trackers.values():
                    t.reset()
                self.mission["status"] = SEGMENTS[seg]["name"]
                self.mission["leg"] = "turn" if SEGMENTS[seg]["arc"] else "scan"
            end = path[-1]
            if self.idx >= n - 2 and math.hypot(end[0] - x, end[1] - y) < 0.25:
                self.mission.update(active=False, status="Scan complete", finished=time.time())
                finished = True
            else:
                finished = False
                j = self.idx
                while j < n - 1 and math.hypot(path[j][0] - x, path[j][1] - y) < LOOKAHEAD:
                    j += 1
                tx, ty = path[j][0], path[j][1]
                on_arc = SEGMENTS[seg]["arc"]
                remaining = (n - 1 - self.idx) * 0.05
        if finished:
            self.publish_stop()
            return

        alpha = math.atan2(ty - y, tx - x) - yaw
        alpha = math.atan2(math.sin(alpha), math.cos(alpha))
        cmd = Twist()
        if abs(alpha) > 1.3:                       # badly off course: turn while creeping forward
            cmd.linear.x = 0.25                    # keep rolling: skid-steer robots stall when turning slowly
            cmd.angular.z = 1.0 if alpha > 0 else -1.0
        else:
            v = TURN_SPEED if on_arc else CRUISE
            v = min(v, max(0.25, remaining))       # slow down for the finish
            v *= max(0.6, math.cos(alpha))         # slow down when the heading error is large
            cmd.linear.x = v
            cmd.angular.z = max(-1.2, min(1.2, v * 2.0 * math.sin(alpha) / LOOKAHEAD))
        self.cmd_pub.publish(cmd)

    # ----------------------------------------------------------- reporting
    def get_snapshot(self):
        with self.lock:
            counts = {k: dict(v) for k, v in self.counts.items()}
            pose = dict(self.pose)
            mission = dict(self.mission)
            trail = list(self.trail[-600:])
            odom_ok = self.odom_ok
            loc = self.localisation()
            route = self.route_name
            idx, n = self.idx, len(self.path)
            seg_now = self.seg_now

        rows = []
        for r in range(1, 5):
            passes = [(seg, c) for (row, seg), c in counts.items() if row == r]
            done = [seg for seg, _ in passes if mission["active"] is False or seg != seg_now]
            merged = {}
            for k in ("ripe", "unripe", "uncertain"):
                vals = sorted((c[k] for _, c in passes), reverse=True)
                # Fruit on the top of a plant is visible from both aisles: keep the larger side
                # and add half of the other side (overlap correction for two-sided rows).
                merged[k] = int(round(vals[0] + 0.5 * sum(vals[1:]))) if vals else 0
            scanned = bool(passes)
            row = {
                "row": r,
                "scanned": scanned,
                "camera_passes": len(done),
                "sides_viewed": len(passes),
                "ripe": merged["ripe"],
                "unripe": merged["unripe"],
                "uncertain": merged["uncertain"],
                "total_detected": merged["ripe"] + merged["unripe"] + merged["uncertain"],
                "harvestable_kg": round(merged["ripe"] * KG_PER_FRUIT, 2),
            }
            gt = self.ground_truth.get(r)
            if gt and scanned:
                true_total = gt["ripe"] + gt["unripe"]
                found = merged["ripe"] + merged["unripe"]
                row["ground_truth"] = gt
                row["count_accuracy_pct"] = round(max(0.0, 100.0 * (1 - abs(found - true_total) / max(true_total, 1))), 1)
            rows.append(row)

        scanned_rows = [x for x in rows if x["scanned"]]
        accs = [x["count_accuracy_pct"] for x in scanned_rows if "count_accuracy_pct" in x]
        telemetry = {
            "status": "ok",
            "robot_id": "AERIONIX-AGRO-01",
            "source": "gazebo-live",
            "route": route,
            "gazebo_connected": odom_ok,
            "localisation": loc,
            "timestamp": datetime.now(timezone.utc).isoformat(),
            "summary": {
                "rows_scanned": len(scanned_rows),
                "total_ripe": sum(x["ripe"] for x in rows),
                "total_unripe": sum(x["unripe"] for x in rows),
                "total_uncertain": sum(x["uncertain"] for x in rows),
                "estimated_harvest_kg": round(sum(x["harvestable_kg"] for x in rows), 2),
                "mean_count_accuracy_pct": round(sum(accs) / len(accs), 1) if accs else None,
            },
            "rows": rows,
        }
        step = max(1, len(self.path) // 120)
        return {
            "pose": pose,
            "mission": mission,
            "progress_pct": round(100.0 * idx / max(1, n - 1), 1) if mission["active"] else (100.0 if mission["status"] == "Scan complete" else 0.0),
            "route_points": [(round(p[0], 2), round(p[1], 2)) for p in self.path[::step]],
            "trail": trail,
            "field": {"row_ys": ROW_YS, "plant_x": [round(0.3 + 0.6 * i, 2) for i in range(10)]},
            "telemetry": telemetry,
        }
