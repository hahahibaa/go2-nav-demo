"""Export RViz-friendly meshes from the Blender scene (run on the Windows side, no trimesh needed).

    blender -b construction_site_stage2.blend -P ros/export_rviz_meshes.py

RViz drops OBJ/MTL colours, so the site is split into one binary STL per (zone collection, material),
already in world coordinates (marker pose = identity), with the material colour in manifest.json.
The Go2 meshes are written in their own local frames for the URDF (ros/go2.urdf.in).
"""
import json
import os
import re
import struct

import bpy

HERE = os.path.dirname(os.path.abspath(__file__))
SITE_DIR = os.path.join(HERE, "meshes", "site")
GO2_DIR = os.path.join(HERE, "meshes", "go2")
os.makedirs(SITE_DIR, exist_ok=True)
os.makedirs(GO2_DIR, exist_ok=True)
SKIP = {"ground_grass_01"}  # 800 m grass frame: site_viz.py draws a smaller lawn instead
COLLS = ["site_common", "zone_completed", "zone_in_progress", "zone_reference"]


def srgb(c):  # Blender colours are linear; RViz takes display values
    return [round(max(0.0, min(1.0, v)) ** (1 / 2.2), 3) for v in c[:3]]


def write_stl(path, tris):
    with open(path, "wb") as f:
        f.write(b"rviz mesh".ljust(80, b" "))
        f.write(struct.pack("<I", len(tris)))
        for (a, b, c) in tris:
            n = (b - a).cross(c - a)
            n = n.normalized() if n.length > 0 else n
            f.write(struct.pack("<12fH", n.x, n.y, n.z, a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z, 0))


def mesh_tris(ob, world=True):
    me = ob.data
    me.calc_loop_triangles()
    mw = ob.matrix_world if world else None
    verts = [(mw @ v.co) if world else v.co.copy() for v in me.vertices]
    out = {}
    for t in me.loop_triangles:
        out.setdefault(t.material_index, []).append(tuple(verts[i] for i in t.vertices))
    return out


manifest = {"site": [], "go2": {}}
groups = {}
for cname in COLLS:
    for ob in bpy.data.collections[cname].all_objects:
        if ob.type != "MESH" or ob.name in SKIP:
            continue
        for mi, tris in mesh_tris(ob).items():
            mat = ob.material_slots[mi].material if mi < len(ob.material_slots) else None
            key = (cname, mat.name if mat else "none")
            groups.setdefault(key, {"tris": [], "mat": mat})["tris"].extend(tris)
for (cname, mname), g in sorted(groups.items()):
    fn = f"{cname}__{mname}.stl"
    write_stl(os.path.join(SITE_DIR, fn), g["tris"])
    mat = g["mat"]
    col = srgb(mat.diffuse_color) if mat else [0.6, 0.6, 0.6]
    alpha = 0.55 if mname == "glass" else 1.0
    manifest["site"].append({"file": fn, "zone": cname, "material": mname, "rgba": col + [alpha], "triangles": len(g["tris"])})

# Go2: one STL per mesh datablock, local frame
for ob in bpy.data.collections["go2"].all_objects:
    if ob.type != "MESH":
        continue
    m = re.match(r"^go2_(base|[FR][LR]_(?:hip|thigh|calf))_(.+)$", ob.name)  # go2_<body>_<MJCF mesh>
    if not m or m.group(2) in manifest["go2"]:
        continue
    mname = m.group(2)
    tris = [t for ts in mesh_tris(ob, world=False).values() for t in ts]
    write_stl(os.path.join(GO2_DIR, mname + ".stl"), tris)
    manifest["go2"][mname] = len(tris)

json.dump(manifest, open(os.path.join(HERE, "meshes", "manifest.json"), "w"), indent=1)
print("RVIZ_MESHES_OK", len(manifest["site"]), "site groups,", len(manifest["go2"]), "go2 meshes")
