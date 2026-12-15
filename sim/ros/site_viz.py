#!/usr/bin/env python3
"""Publish the construction site for RViz2 (frame `map`, latched / transient_local).

  /site_markers  visualization_msgs/MarkerArray
      ns site/<zone>   one MESH_RESOURCE per (zone, material), coloured (STL from ros/export_rviz_meshes.py)
      ns lawn          grass around the fence
      ns zones         zone outlines + labels
      ns route         waypoint spheres, numbers, LINE_STRIP route
      ns sources       plume domes (radius = sigma) at ground level, emission points, labels
  /joint_states  sensor_msgs/JointState   Go2 'home' standing pose (for robot_state_publisher)

Usage:  python3 site_viz.py --root <project dir without spaces, e.g. ~/.go2_site_link>
"""
import argparse
import json
import math
import os

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Point
from sensor_msgs.msg import JointState
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

# a few material colours nudged for contrast in flat RViz shading (rest come from Blender)
COLOR_OVERRIDE = {
    "gravel": (0.52, 0.43, 0.33), "block": (0.50, 0.47, 0.44), "concrete": (0.70, 0.70, 0.68),
    "concrete_new": (0.84, 0.84, 0.82), "mud": (0.38, 0.27, 0.17), "water": (0.22, 0.36, 0.50),
    "dirt": (0.48, 0.36, 0.24), "hoarding": (0.18, 0.52, 0.36),
}
SOURCE_COLOR = {"PM2.5": (0.72, 0.48, 0.24), "PM10": (0.50, 0.30, 0.12), "CO2": (0.55, 0.55, 0.55),
                "noise_dB": (0.60, 0.30, 0.85), "O2_pct": (0.15, 0.45, 1.0)}
ZONE_COLOR = {"completed": (0.2, 0.85, 0.4), "in_progress": (1.0, 0.65, 0.1),
              "reference": (0.3, 0.6, 1.0), "yard": (0.75, 0.75, 0.75)}
ZONE_LABEL = {"completed": "COMPLETED", "in_progress": "IN PROGRESS", "reference": "OUTSIDE REFERENCE", "yard": "YARD / ACCESS"}
GROUND_CLASSES = {"slab", "ground_gravel", "trench", "steel_plate", "ramp", "stairs"}


def rgba(c, a=1.0):
    return ColorRGBA(r=float(c[0]), g=float(c[1]), b=float(c[2]), a=float(a))


class SiteViz(Node):
    def __init__(self, root):
        super().__init__("site_viz")
        self.root = root
        self.meta = json.load(open(os.path.join(root, "site_metadata.json")))
        self.manifest = json.load(open(os.path.join(root, "ros", "meshes", "manifest.json")))
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(MarkerArray, "site_markers", latched)
        self.js_pub = self.create_publisher(JointState, "joint_states", 10)
        self.ids = 0
        self.publish_markers()
        self.create_timer(0.1, self.publish_joints)
        self.create_timer(5.0, self.publish_markers)  # re-send occasionally (cheap) in case RViz restarts

    # ------------------------------------------------------------------ helpers
    def marker(self, ns, mtype, color, alpha=1.0, pos=(0, 0, 0), scale=(1, 1, 1)):
        m = Marker()
        m.header.frame_id = "map"
        m.ns, m.id, m.type, m.action = ns, self.ids, mtype, Marker.ADD
        self.ids += 1
        m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in pos)
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = (float(v) for v in scale)
        m.color = rgba(color, alpha)
        return m

    def text(self, ns, s, pos, height, color=(1, 1, 1)):
        m = self.marker(ns, Marker.TEXT_VIEW_FACING, color, 1.0, pos, (1, 1, height))
        m.text = s
        return m

    def ground_z(self, x, y, below):
        """Top of the highest walkable surface under (x, y) that is not above `below`."""
        z = 0.0
        for o in self.meta["objects"]:
            if o["class"] not in GROUND_CLASSES:
                continue
            (x0, y0, _), (x1, y1, top) = o["bbox"]
            if x0 <= x <= x1 and y0 <= y <= y1 and top <= below + 1e-6:
                if o["class"] == "trench" or top > z:
                    z = top
        return z

    # ------------------------------------------------------------------ content
    def publish_markers(self):
        self.ids = 0
        arr = MarkerArray()
        mesh_dir = os.path.join(self.root, "ros", "meshes", "site")
        for e in self.manifest["site"]:
            c = COLOR_OVERRIDE.get(e["material"], e["rgba"][:3])
            m = self.marker("site/" + e["zone"], Marker.MESH_RESOURCE, c, e["rgba"][3])
            m.mesh_resource = "file://" + os.path.join(mesh_dir, e["file"])
            arr.markers.append(m)

        # lawn around the fence (the Blender grass is an 800 m frame; this is a 160 x 120 m one)
        X0, X1, Y0, Y1, SX, SY = -60.0, 100.0, -45.0, 75.0, 40.0, 30.0
        for (x0, x1, y0, y1) in [(X0, X1, Y0, 0), (X0, X1, SY, Y1), (X0, 0, 0, SY), (SX, X1, 0, SY)]:
            arr.markers.append(self.marker("lawn", Marker.CUBE, (0.30, 0.45, 0.20), 1.0,
                                           ((x0 + x1) / 2, (y0 + y1) / 2, -0.03), (x1 - x0, y1 - y0, 0.05)))

        # zones
        for z, d in self.meta["zones"].items():
            (x0, y0), (x1, y1) = d["bbox_xy"]
            col = ZONE_COLOR.get(z, (1, 1, 1))
            m = self.marker("zones", Marker.LINE_STRIP, col, 1.0, scale=(0.25, 0, 0))
            zz = 0.12
            m.points = [Point(x=float(x), y=float(y), z=zz) for (x, y) in [(x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)]]
            arr.markers.append(m)
            ly = y0 + 1.5 if z == "yard" else y1 - 1.5
            arr.markers.append(self.text("zones", ZONE_LABEL.get(z, z), ((x0 + x1) / 2, ly, 9.0), 1.6, col))

        # waypoints + route
        wps = self.meta["waypoints"]
        route = self.marker("route", Marker.LINE_STRIP, (0.0, 1.0, 0.6), 1.0, scale=(0.12, 0, 0))
        for i, w in enumerate(wps):
            x, y, z = w["position"]
            arr.markers.append(self.marker("route", Marker.SPHERE, (0.0, 1.0, 0.6), 0.9, (x, y, z + 0.06), (0.9, 0.9, 0.12)))  # flat: robot can stand on it
            arr.markers.append(self.text("route", str(i + 1), (x + 0.6, y + 0.6, 9.5), 1.1))  # above every plume dome (RViz depth-tests text)
            route.points.append(Point(x=float(x), y=float(y), z=float(z) + 0.08))
        rd = self.meta.get("route_display")
        if rd:  # draw the loop along open ground instead of straight through buildings
            pos = {w["id"]: w["position"] for w in wps}
            route.points = []
            for key in rd["order"]:
                for (x, y, z) in (rd["via"] if key == "via" else [pos[key]]):
                    route.points.append(Point(x=float(x), y=float(y), z=float(z) + 0.08))
        else:
            route.points.append(route.points[0])
        arr.markers.append(route)

        # pollution sources: dome centred at local ground level, dot at emission height, one label per location
        labels = {}
        for e in self.meta["environment"]["emitters"]:
            x, y, z = e["position"]
            gz = self.ground_z(x, y, z)
            col = SOURCE_COLOR.get(e["type"], (1, 1, 1))
            d = 2.0 * e["sigma_m"]
            arr.markers.append(self.marker("sources", Marker.SPHERE, col, 0.22, (x, y, gz), (d, d, d)))
            arr.markers.append(self.marker("sources", Marker.SPHERE, col, 1.0, (x, y, z), (0.35, 0.35, 0.35)))
            key = (round(x, 1), round(y, 1))
            lab = labels.setdefault(key, {"types": [], "src": e["attached_to"], "gz": gz})
            lab["types"].append(e["type"].replace("_pct", "").replace("noise_dB", "noise"))
        for (x, y), lab in labels.items():
            arr.markers.append(self.text("sources", " / ".join(lab["types"]) + "\n" + lab["src"], (x, y, 8.0), 0.8, (1.0, 0.95, 0.8)))
        self.pub.publish(arr)

    def publish_joints(self):
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        legs = ("FL", "FR", "RL", "RR")  # MJCF keyframe 'home'
        js.name = [f"{leg}_{j}_joint" for leg in legs for j in ("hip", "thigh", "calf")]
        js.position = [0.0, 0.9, -1.8] * len(legs)
        self.js_pub.publish(js)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default=os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    node = SiteViz(os.path.expanduser(args.root))
    node.get_logger().info(f"site_viz: {len(node.manifest['site'])} mesh groups from {node.root}")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception) as e:  # Ctrl-C / launch shutdown
        if not isinstance(e, KeyboardInterrupt) and rclpy.ok():
            raise


if __name__ == "__main__":
    main()
