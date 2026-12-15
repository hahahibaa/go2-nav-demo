"""Assemble the Unitree Go2 in Blender from the MuJoCo Menagerie MJCF (go2.xml, BSD-3).

Body poses are read from the MJCF tree (pos/quat of every <body> and <geom>), and the
joints are set from the MJCF keyframe "home" (standing pose). Nothing is hand-placed.
Used by generate_site.py; can also be run alone:
    blender -b -P go2_import.py
"""
import math
import os
import xml.etree.ElementTree as ET

import bpy
from mathutils import Matrix, Quaternion, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
GO2_DIR = os.path.join(HERE, "assets", "go2_menagerie")

MAT_RGBA = {}  # filled from the MJCF <material> list


def _vec(s, default=(0.0, 0.0, 0.0)):
    return Vector([float(v) for v in s.split()]) if s else Vector(default)


def _quat(s):
    if not s:
        return Quaternion((1, 0, 0, 0))
    w, x, y, z = [float(v) for v in s.split()]
    return Quaternion((w, x, y, z)).normalized()


def _mat(name):
    key = "go2_" + name
    if key in bpy.data.materials:
        return bpy.data.materials[key]
    m = bpy.data.materials.new(key)
    try:
        m.use_nodes = True
    except Exception:
        pass
    bsdf = next(n for n in m.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
    r, g, b, a = MAT_RGBA.get(name, (0.5, 0.5, 0.5, 1))
    bsdf.inputs["Base Color"].default_value = (r, g, b, 1)
    bsdf.inputs["Roughness"].default_value = 0.35 if name != "black" else 0.5
    bsdf.inputs["Metallic"].default_value = 0.6 if name == "metal" else 0.0
    m.diffuse_color = (r, g, b, 1)
    return m


def _import_obj(path):
    before = set(bpy.data.objects)
    bpy.ops.wm.obj_import(filepath=path, forward_axis="Y", up_axis="Z")  # keep raw MJCF frame
    new = [o for o in bpy.data.objects if o not in before]
    mesh = new[0].data
    mesh.materials.clear()
    for o in new:
        bpy.data.objects.remove(o)
    return mesh


def build_go2(collection, location=(0, 0, 0), yaw_deg=0.0, keyframe="home"):
    """Build the robot under an empty 'go2_root'. Returns the root object."""
    tree = ET.parse(os.path.join(GO2_DIR, "go2.xml"))
    root_xml = tree.getroot()
    meshdir = os.path.join(GO2_DIR, root_xml.find("compiler").get("meshdir", "."))
    for m in root_xml.iter("material"):
        MAT_RGBA[m.get("name")] = tuple(float(v) for v in m.get("rgba").split())
    mesh_files = {m.get("file").rsplit(".", 1)[0]: m.get("file") for m in root_xml.find("asset").iter("mesh")}

    # joint defaults: class -> axis
    axis_by_class = {}

    def walk_defaults(node, inherited_axis):
        cls = node.get("class")
        j = node.find("joint")
        axis = _vec(j.get("axis")) if (j is not None and j.get("axis")) else inherited_axis
        if cls:
            axis_by_class[cls] = axis
        for ch in node.findall("default"):
            walk_defaults(ch, axis)

    for d in root_xml.find("default").findall("default"):
        walk_defaults(d, Vector((0, 0, 1)))

    # joint values from keyframe (qpos = 7 freejoint + 12 hinges in document order)
    joint_names = [j.get("name") for j in root_xml.find("worldbody").iter("joint")]  # hinge joints only, document order
    key = next((k for k in root_xml.iter("key") if k.get("name") == keyframe), None)
    qpos = [float(v) for v in key.get("qpos").split()] if key is not None else [0] * 19
    joint_q = dict(zip(joint_names, qpos[7:]))

    mesh_cache = {}
    go2_root = bpy.data.objects.new("go2_root", None)
    go2_root.empty_display_type = "ARROWS"
    go2_root.empty_display_size = 0.4
    collection.objects.link(go2_root)
    go2_root["sem_class"] = "robot"
    go2_root["model"] = "Unitree Go2 (MuJoCo Menagerie, BSD-3)"

    def make_body(xml_body, parent_obj, parent_class):
        cls = xml_body.get("childclass", parent_class)
        name = xml_body.get("name")
        local = Matrix.Translation(_vec(xml_body.get("pos"))) @ _quat(xml_body.get("quat")).to_matrix().to_4x4()
        j = xml_body.find("joint")
        if j is not None:
            jcls = j.get("class", cls)
            axis = _vec(j.get("axis")) if j.get("axis") else axis_by_class.get(jcls, Vector((0, 1, 0)))
            q = joint_q.get(j.get("name"), 0.0)
            local = local @ Matrix.Rotation(q, 4, axis.normalized())
        if xml_body.find("freejoint") is not None:
            local = Matrix.Identity(4)  # base pose set by go2_root
        emp = bpy.data.objects.new("go2_" + name, None)
        emp.empty_display_size = 0.05
        collection.objects.link(emp)
        emp.parent = parent_obj
        emp.matrix_parent_inverse = Matrix.Identity(4)
        emp.matrix_basis = local
        for gi, g in enumerate(xml_body.findall("geom")):
            mname = g.get("mesh")
            if not mname:
                continue  # collision primitives: skip in the visual model
            if mname not in mesh_cache:
                mesh_cache[mname] = _import_obj(os.path.join(meshdir, mesh_files[mname]))
            ob = bpy.data.objects.new(f"go2_{name}_{mname}", mesh_cache[mname])
            collection.objects.link(ob)
            if not ob.data.materials:  # meshes are shared between legs; same material each time
                ob.data.materials.append(_mat(g.get("material", "gray")))
            ob.parent = emp
            ob.matrix_parent_inverse = Matrix.Identity(4)
            ob.matrix_basis = Matrix.Translation(_vec(g.get("pos"))) @ _quat(g.get("quat")).to_matrix().to_4x4()
            ob["sem_class"] = "robot"
        for ch in xml_body.findall("body"):
            make_body(ch, emp, cls)

    for b in root_xml.find("worldbody").findall("body"):
        make_body(b, go2_root, None)

    # Put the feet exactly on the ground: lowest vertex of the assembled robot -> z = 0
    bpy.context.view_layer.update()
    zmin = min((ob.matrix_world @ Vector(c)).z
               for ob in collection.all_objects if ob.type == "MESH" and ob.name.startswith("go2_")
               for c in ob.bound_box)
    go2_root.location = (location[0], location[1], location[2] - zmin)
    go2_root.rotation_euler = (0, 0, math.radians(yaw_deg))
    go2_root["base_height_m"] = -zmin
    return go2_root


if __name__ == "__main__":
    col = bpy.data.collections.new("go2")
    bpy.context.scene.collection.children.link(col)
    r = build_go2(col)
    print("GO2 built, base height", r["base_height_m"])
