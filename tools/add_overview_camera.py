#!/usr/bin/env python3
"""Add a fixed overview camera to the tomato-field world (safe to run more than once).

Edits the world file in the agri_ws source folder and, if it is a separate copy, the
installed one too. A backup (.bak) is kept next to each edited file.
Usage: python3 tools/add_overview_camera.py [path/to/agri_ws]
"""
import glob
import os
import shutil
import sys

ws = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else "~/Downloads/agri_ws")
MARK = "aerionix_overview_cam"
CAMERA = """
    <!-- Aerionix: fixed overview camera for the web dashboard -->
    <model name="aerionix_overview_cam">
      <static>true</static>
      <pose>-4.5 0 4.0 0 0.49 0</pose>
      <link name="link">
        <sensor name="overview_camera" type="camera">
          <topic>overview_camera/image</topic>
          <update_rate>8</update_rate>
          <always_on>1</always_on>
          <camera>
            <horizontal_fov>1.0</horizontal_fov>
            <image><width>640</width><height>360</height></image>
            <clip><near>0.1</near><far>60</far></clip>
          </camera>
        </sensor>
      </link>
    </model>
"""

paths = glob.glob(os.path.join(ws, "src", "**", "worlds", "tomato_field.sdf"), recursive=True)
paths += glob.glob(os.path.join(ws, "install", "**", "worlds", "tomato_field.sdf"), recursive=True)
done = set()
for p in paths:
    real = os.path.realpath(p)
    if real in done:
        continue
    done.add(real)
    text = open(real, encoding="utf-8").read()
    if MARK in text:
        print("already has camera:", real)
        continue
    if "</world>" not in text:
        print("skipped (no </world>):", real)
        continue
    shutil.copy2(real, real + ".bak")
    text = text.replace("</world>", CAMERA + "  </world>", 1)
    open(real, "w", encoding="utf-8").write(text)
    print("camera added:", real)
if not done:
    print("No tomato_field.sdf found under", ws)
    sys.exit(1)
