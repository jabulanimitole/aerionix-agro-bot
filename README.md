# Aerionix Agro-Bot — Autonomous Crop Scouting & CAIMEx AI Agronomist
**Built by Aerionix Robotics Pvt Ltd (Harare, Zimbabwe) | SME Category**

## Problem & Solution
Smallholder and commercial tomato farmers in Zimbabwe lose up to 30% of yield to late harvesting, uneven ripening, and poor crate planning for markets like Mbare Musika. **Aerionix Agro-Bot** pairs a ROS 2 Jazzy autonomous field-scouting pipeline with **CAIMEx** open-weight AI to count ripe vs. unripe fruit per row and deliver actionable harvest plans in **English and ChiShona**.

## Architecture
- `robot/scout_robot.py`: ROS 2 Jazzy (`rclpy`) & HSV vision simulation node executing JSON scouting commands (`{"action": "scout", "rows":, "mode": "live|replay"}`).
- `web/caimex_client.py`: Server-side CAIMEx API client (`caimex/auto`) with strict JSON validation, bilingual output, and deterministic failsafe.
- `web/server.py` & `web/static/index.html`: Zero-dependency web dashboard with live 2D row simulation, replay baseline, and English/Shona switcher.

## Safety & Responsible AI
- API keys are stored strictly server-side in `.env` (excluded via `.gitignore`).
- Rows with `uncertain > 2` (occluded or shaded fruit) automatically trigger mandatory human verification warnings.
- Restricted chemical pesticide recommendations are explicitly prohibited in the system prompt.
