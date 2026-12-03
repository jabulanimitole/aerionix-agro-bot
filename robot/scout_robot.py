import json
import random
import time
from datetime import datetime, timezone

try:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    ROS2_AVAILABLE = True
except ImportError:
    ROS2_AVAILABLE = False

REPLAY_DATASET = [
    {"row": 1, "ripe": 18, "unripe": 24, "uncertain": 2, "avg_fruit_g": 135, "notes": "High morning light, clear canopy"},
    {"row": 2, "ripe": 27, "unripe": 15, "uncertain": 3, "avg_fruit_g": 142, "notes": "Peak harvest zone near drip line 2"},
    {"row": 3, "ripe": 9,  "unripe": 34, "uncertain": 4, "avg_fruit_g": 118, "notes": "Mostly green clusters, shaded west side"},
    {"row": 4, "ripe": 22, "unripe": 19, "uncertain": 1, "avg_fruit_g": 138, "notes": "Uniform ripening, ready for tomorrow"},
]

def simulate_hsv_vision_scan(row_id: int, mode: str = "live") -> dict:
    """Simulates Aerionix Agro-Bot RGB/HSV camera ripeness thresholding along a tomato row."""
    if mode == "replay":
        base = next((r for r in REPLAY_DATASET if r["row"] == row_id), REPLAY_DATASET[0]).copy()
    else:
        rng = random.Random(int(time.time() * 100) + row_id * 17)
        ripe = rng.randint(10, 30)
        unripe = rng.randint(12, 35)
        uncertain = rng.randint(1, 5)
        base = {
            "row": row_id,
            "ripe": ripe,
            "unripe": unripe,
            "uncertain": uncertain,
            "avg_fruit_g": rng.randint(120, 148),
            "notes": "Live HSV color-threshold scan completed"
        }

    total = base["ripe"] + base["unripe"] + base["uncertain"]
    harvestable_kg = round((base["ripe"] * base["avg_fruit_g"]) / 1000.0, 2)
    confidence = round(100.0 * (1.0 - (base["uncertain"] / max(total, 1))), 1)

    return {
        "row": base["row"],
        "ripe": base["ripe"],
        "unripe": base["unripe"],
        "uncertain": base["uncertain"],
        "total_detected": total,
        "harvestable_kg": harvestable_kg,
        "vision_confidence_pct": confidence,
        "notes": base["notes"],
    }

def execute_command(command: dict) -> dict:
    """Executes JSON contract: {'action': 'scout', 'rows':, 'mode': 'live'|'replay'}."""
    action = command.get("action", "scout")
    rows = command.get("rows", [1, 2, 3, 4])
    mode = command.get("mode", "replay")

    if action != "scout":
        return {"status": "error", "message": f"Unsupported action: {action}"}

    row_results = [simulate_hsv_vision_scan(int(r), mode=mode) for r in rows]
    total_ripe = sum(r["ripe"] for r in row_results)
    total_unripe = sum(r["unripe"] for r in row_results)
    total_uncertain = sum(r["uncertain"] for r in row_results)
    total_kg = round(sum(r["harvestable_kg"] for r in row_results), 2)

    return {
        "status": "ok",
        "robot_id": "AERIONIX-AGRO-01",
        "ros2_jazzy_ready": ROS2_AVAILABLE,
        "mode": mode,
        "timestamp": datetime.now(timezone.utc).isoformat(),
        "summary": {
            "rows_scanned": len(row_results),
            "total_ripe": total_ripe,
            "total_unripe": total_unripe,
            "total_uncertain": total_uncertain,
            "estimated_harvest_kg": total_kg,
        },
        "rows": row_results,
    }

if __name__ == "__main__":
    sample_cmd = {"action": "scout", "rows": list(range(1, 5)), "mode": "replay"}
    print(json.dumps(execute_command(sample_cmd), indent=2))
