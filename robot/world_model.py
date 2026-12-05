"""Read the Gazebo tomato-field world (SDF) into simple JSON for the dashboard's 3D twin."""
import math
import os
import xml.etree.ElementTree as ET


def _nums(text, n):
    vals = [float(v) for v in (text or "").split()]
    return (vals + [0.0] * n)[:n]


def _color(visual):
    d = visual.find("material/diffuse")
    r, g, b, _ = _nums(d.text if d is not None else "0.5 0.5 0.5 1", 4)
    return "#%02x%02x%02x" % tuple(int(max(0, min(1, c)) * 255) for c in (r, g, b))


def load_world(sdf_path):
    root = ET.parse(sdf_path).getroot()
    world = root.find("world")
    ridges, plants = [], []
    for model in world.findall("model"):
        name = model.get("name", "")
        mx, my, mz, _, _, myaw = _nums(model.findtext("pose"), 6)
        link = model.find("link")
        if link is None:
            continue
        if name.startswith("ridge"):
            box = link.find("visual/geometry/box/size")
            sx, sy, sz = _nums(box.text, 3)
            ridges.append({"x": mx, "y": my, "sx": sx, "sy": sy, "sz": sz, "color": _color(link.find("visual"))})
        elif name.startswith("plant"):
            c, s = math.cos(myaw), math.sin(myaw)
            plant = {"x": mx, "y": my, "foliage": None, "fruits": []}
            for vis in link.findall("visual"):
                vx, vy, vz, *_ = _nums(vis.findtext("pose"), 6)
                wx, wy = mx + c * vx - s * vy, my + s * vx + c * vy
                vname = vis.get("name", "")
                if vname == "foliage":
                    rx, ry, rz = _nums(vis.findtext("geometry/ellipsoid/radii"), 3)
                    plant["foliage"] = {"z": vz, "rx": rx, "ry": ry, "rz": rz, "color": _color(vis)}
                elif vname.startswith("fruit"):
                    r = float(vis.findtext("geometry/sphere/radius") or 0.04)
                    plant["fruits"].append({"x": round(wx, 3), "y": round(wy, 3), "z": round(vz, 3), "r": r,
                                            "ripe": "ripe" in vname and "unripe" not in vname})
            plants.append(plant)
    return {"ridges": ridges, "plants": plants}


def find_world_file():
    gt = os.environ.get("GROUND_TRUTH",
                        os.path.expanduser("~/Downloads/agri_ws/src/tomato_farm_sim/worlds/ground_truth.json"))
    p = os.path.join(os.path.dirname(gt), "tomato_field.sdf")
    return p if os.path.exists(p) else None
