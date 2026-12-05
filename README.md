# Aerionix Agro-Bot: Autonomous Tomato Scouting with CAIMEx AI

**Try it:** https://jabulanimitole.github.io/aerionix-agro-bot/ shows whether the live robot is online.
If it is offline, press **Request a live demo**: our computer starts the simulation automatically and the
page shows the link within one or two minutes. Recorded results are always on that page.

**Aerionix Robotics Pvt Ltd · Harare, Zimbabwe · Econet E-Novate Hackathon 2026 · SME category**

A field robot drives itself between tomato rows, counts ripe and unripe fruit with its cameras, and
CAIMEx turns the counts into a harvest plan: in English for the farm manager and in ChiShona for
field workers.

## The problem
Tomato growers supplying Mbare Musika and retailers decide *when* and *which rows* to pick by walking
the field and guessing. Picking too late means spoilage; picking too early means low prices; guessing
crate numbers means wasted transport. Smallholders and commercial farms both lose money to this.

## What it does
1. **Autonomous navigation (ROS 2 Jazzy + Gazebo).** The robot follows a route through every aisle with
   a pure-pursuit controller and headland U-turns. Localisation uses wheel odometry + IMU, corrected
   by GNSS; in simulation an RTK-grade pose from Gazebo is used when available.
2. **Computer vision (OpenCV).** Left and right cameras classify fruit as ripe (red) or unripe (green)
   with HSV colour thresholds. A tracker follows each fruit across frames and counts it **once** when
   it crosses a counting line, so the same tomato is not counted in every frame.
3. **Per-row yield.** Counts are assigned to the correct row from the robot's aisle and direction.
   Rows seen from both sides are merged with an overlap correction.
4. **Measured accuracy.** Every count is compared with the simulator's ground truth
   (`ground_truth.json`) and the accuracy is shown on the dashboard.
5. **CAIMEx AI agronomist.** The scan JSON goes to CAIMEx (`caimex/auto`, served by open-weight
   models). It returns a schema-checked JSON harvest plan: priority row, urgency, 20 kg crate
   estimate and actions in English and ChiShona.
6. **Dashboard with a live 3D digital twin.** The browser rebuilds the Gazebo field from the world file
   (4 rows, 40 plants, 280 tomatoes) and moves the robot with its real position from Gazebo. Viewers can
   rotate the view, follow the robot or switch to the real Gazebo camera. Tomatoes brighten as the cameras
   pass them. Below: counted vs. true tomatoes per row, the CAIMEx plan in English/ChiShona, and the real
   robot camera feeds with detections.
7. **Public demos from our own computer.** `./start.sh --public` opens a secure Cloudflare link and
   announces it on the GitHub page. A listener starts the demo automatically when someone requests it and
   stops it after 60 minutes.

## Architecture
```
Gazebo (tomato field + PARC robot)
   │  /odom /imu /gps/fix /left_camera /right_camera      ▲ /robot_base_controller/cmd_vel_unstamped
   ▼                                                      │
robot/gazebo_scout.py   ROS 2 node: localisation, pure-pursuit driving, OpenCV detection + tracking,
   │                    per-row counts, ground-truth accuracy
robot/world_model.py    reads the Gazebo world file for the 3D twin
   ▼
web/server.py           HTTP API (pose, world, status, scan) + camera streams, saves every analysed scan to reports/
   │
   ├── web/caimex_client.py   CAIMEx call, prompt, schema validation, rule-based failsafe
   └── web/static/index.html  dashboard
```

## Run it
Needs Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic and the `agri_ws` tomato-field workspace
(in `~/Downloads/agri_ws`, or set `AGRI_WS`).
```bash
cp .env.example .env                          # then put your CAIMEx key in .env
python3 tools/add_overview_camera.py ~/Downloads/agri_ws   # once: adds the Gazebo overview camera
./start.sh                                    # Gazebo + dashboard at http://localhost:8000
./start.sh --public                           # also opens a public link and shows it on the GitHub page
tools/demo_listener.sh                        # start the public demo automatically when requested
tools/install_autostart.sh                    # run the listener every time you log in
```
`start.sh` runs in a clean ROS environment, so other workspaces sourced in `~/.bashrc` cannot interfere.
In the dashboard choose **Centre aisle** (about 1 minute) or **Full field**, then **Start scan**. CAIMEx
analysis runs automatically when the scan finishes. **Return to start** puts the robot back.

## Safety and responsible AI
- The CAIMEx key stays on the server in `.env` (git-ignored); the browser never sees it.
- The AI may only use measured numbers; rows that were not scanned cannot be recommended for harvest.
- Rows with uncertain detections are flagged for a human check.
- The AI never recommends restricted chemicals and declines off-topic or unsafe questions.
- Every AI answer is validated against a JSON schema. If CAIMEx is unreachable or returns invalid
  JSON, a rule-based failsafe answers and the dashboard says so.
- The robot is stopped whenever a scan ends, the operator presses Stop, or the server closes.
- Accuracy against ground truth is shown openly, not hidden.
- Public demos expose only the dashboard through Cloudflare; the demo listener only ever runs
  `start.sh --public`, ignores the text of requests, and stops the demo after 60 minutes.

## Results (simulation, 4 rows, 280 fruit)
| Run | Rows | Count accuracy vs ground truth |
|---|---|---|
| Centre aisle | 2 and 3 | about 73–77% |
| Full field | 1 to 4 | about 62% |

Known limits: fruit hidden behind leaves is missed; unripe green fruit is harder to separate from
foliage than red fruit; U-turns are slow on a skid-steer robot in simulation. Next steps: a trained
detector (e.g. YOLO) on real Zimbabwean tomato photos, and field trials on a physical rover.

## Prompt design
See `prompts/NOTES.md` for the prompt iterations, failures and fixes.
