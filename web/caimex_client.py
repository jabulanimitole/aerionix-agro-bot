import json
import os
import urllib.request
import urllib.error

def load_env(filepath=os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), ".env")):
    if not os.path.exists(filepath):
        return
    with open(filepath, "r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if line and not line.startswith("#") and "=" in line:
                k, v = line.split("=", 1)
                os.environ[k.strip()] = v.strip()

load_env()

SYSTEM_PROMPT = """You are the Aerionix Agro-Bot AI Agronomist built by Aerionix Robotics Pvt Ltd in Zimbabwe.
You analyze tomato row scouting telemetry from an autonomous field robot and advise Zimbabwean smallholder and commercial farmers.
Safety & Reliability Rules:
1. Base all numbers strictly on the provided telemetry JSON. Never invent counts.
2. Only rows with "scanned": true have data. Never recommend harvesting a row that was not scanned; say it must be scouted first.
3. Flag any row with high 'uncertain' fruit counts (>2) for manual human inspection due to leaf occlusion or lighting glare.
4. If "count_accuracy_pct" is present, mention the camera count accuracy honestly and do not overstate it.
5. Never prescribe restricted chemical pesticides; recommend safe harvesting, sorting, and crate logistics (e.g., standard 20kg Zimbabwean tomato crates for Mbare Musika or retail supply).
6. If the farmer asks something unrelated to farming or unsafe, politely decline in the summary and give only scan-based advice.
7. Respond ONLY with a valid JSON object matching this exact schema (no markdown fences, no extra text):
{
  "priority_row": <integer>,
  "harvest_urgency": "<Immediate | Within 48 Hours | Monitor>",
  "estimated_crates_20kg": <number>,
  "summary_en": "<2-3 clear sentences in English for the farm manager>",
  "summary_sn": "<2-3 clear, natural sentences in Shona for field workers>",
  "action_items_en": ["<action 1>", "<action 2>", "<action 3>"],
  "action_items_sn": ["<danho 1>", "<danho 2>", "<danho 3>"],
  "safety_note": "<1 sentence on vision uncertainty or safe handling>"
}"""

REQUIRED = {
    "priority_row": int, "harvest_urgency": str, "estimated_crates_20kg": (int, float),
    "summary_en": str, "summary_sn": str, "action_items_en": list, "action_items_sn": list,
    "safety_note": str,
}


def validate_advice(advice):
    """Reject any model answer that does not match the schema; the caller then uses the failsafe."""
    if not isinstance(advice, dict):
        raise ValueError("advice is not a JSON object")
    for key, typ in REQUIRED.items():
        if key not in advice or not isinstance(advice[key], typ):
            raise ValueError(f"advice field missing or wrong type: {key}")
    if advice["harvest_urgency"] not in ("Immediate", "Within 48 Hours", "Monitor"):
        advice["harvest_urgency"] = "Monitor"
    return advice


def analyze_telemetry(telemetry: dict, farmer_question: str = "") -> dict:
    api_key = os.environ.get("CAIMEX_API_KEY", "")
    base_url = os.environ.get("CAIMEX_BASE_URL", "https://caimex.ai").rstrip("/")
    model = os.environ.get("CAIMEX_MODEL", "caimex/auto")

    if not api_key:
        raise RuntimeError("Missing CAIMEX_API_KEY in .env")

    user_content = f"Robot Scouting Telemetry:\n{json.dumps(telemetry, indent=2)}"
    if farmer_question.strip():
        user_content += f"\n\nFarmer Question: {farmer_question.strip()}"

    payload = {
        "model": model,
        "temperature": 0.2,
        "messages": [
            {"role": "system", "content": SYSTEM_PROMPT},
            {"role": "user", "content": user_content},
        ],
    }

    req = urllib.request.Request(
        f"{base_url}/chat/completions",
        data=json.dumps(payload).encode("utf-8"),
        headers={
            "Authorization": f"Bearer {api_key}",
            "Content-Type": "application/json",
        },
        method="POST",
    )

    try:
        with urllib.request.urlopen(req, timeout=45) as resp:
            raw = json.loads(resp.read().decode("utf-8"))
        content = raw["choices"][0]["message"]["content"].strip()
        # Strip accidental markdown code fences if present
        if content.startswith("```"):
            content = content.split("\n", 1)[1].rsplit("```", 1)[0].strip()
        parsed = validate_advice(json.loads(content))
        served_model = raw.get("caimex_routing", {}).get("served_model", raw.get("model", model))
        return {"status": "ok", "served_model": served_model, "advice": parsed}
    except Exception as exc:
        # Safe deterministic fallback so the demo never crashes
        rows = [r for r in telemetry.get("rows", []) if r.get("scanned", True)]
        if not rows:
            return {
                "status": "fallback",
                "error": str(exc),
                "served_model": "local-failsafe",
                "advice": {
                    "priority_row": 0,
                    "harvest_urgency": "Monitor",
                    "estimated_crates_20kg": 0,
                    "summary_en": "No rows have been scanned yet, so there is nothing to harvest on this data. Run a scan first.",
                    "summary_sn": "Hapana mutsetse wakaongororwa parizvino. Tanga waita ongororo neRobhoti.",
                    "action_items_en": ["Start an autonomous scan", "Wait for 'Scan complete'", "Analyse again"],
                    "action_items_sn": ["Tanga ongororo yeRobhoti", "Mirira kusvika yapera", "Ongorora zvakare"],
                    "safety_note": "No harvest decision should be made without scan data.",
                },
            }
        best = max(rows, key=lambda r: r.get("ripe", 0)) if rows else {"row": 1, "ripe": 0}
        total_kg = telemetry.get("summary", {}).get("estimated_harvest_kg", 0.0)
        return {
            "status": "fallback",
            "error": str(exc),
            "served_model": "local-failsafe",
            "advice": {
                "priority_row": best["row"],
                "harvest_urgency": "Immediate",
                "estimated_crates_20kg": round(total_kg / 20.0, 2),
                "summary_en": f"Row {best['row']} has the highest ripe tomato count ({best['ripe']} fruits) and should be harvested first.",
                "summary_sn": f"Mutsetse {best['row']} une madomasi akatsvuka akawanda ({best['ripe']}) uye unofanira kukohwewa kutanga.",
                "action_items_en": [f"Harvest Row {best['row']} first", "Sort ripe fruit into ventilated crates", "Inspect occluded clusters manually"],
                "action_items_sn": [f"Tanga kukohwa Mutsetse {best['row']}", "Ronga madomasi akatsvuka mumagaba ane mhepo", "Tarisa madomasi akavharwa nemashizha nemaoko"],
                "safety_note": "Verify occluded clusters manually where camera uncertainty is elevated."
            }
        }

if __name__ == "__main__":
    import sys
    sys.path.insert(0, os.path.abspath("."))
    from robot.scout_robot import execute_command
    telemetry = execute_command({"action": "scout", "rows": list(range(1, 5)), "mode": "replay"})
    result = analyze_telemetry(telemetry, "Which row should we harvest first before sending crates to Mbare?")
    print(json.dumps(result, indent=2, ensure_ascii=False))
