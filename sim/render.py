"""Meeting renders (Eevee, 1920x1080) -> renders/*.png

    blender -b construction_site_stage2.blend -P render.py                  # all shots
    blender -b construction_site_stage2.blend -P render.py -- --shots aerial,night --preview
    blender -b construction_site_stage2.blend -P render.py -- --flythrough  # + 10 s MP4

Shots: aerial, robot_eye, dusty, night, topdown (the overlay diagram is drawn from the
top-down render + site_metadata.json by overlay.py, run automatically if Python+matplotlib exist).
"""
import json
import math
import os
import shutil
import subprocess
import sys

import bpy
from mathutils import Vector

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "renders")
os.makedirs(OUT, exist_ok=True)
argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
PREVIEW = "--preview" in argv
SHOTS = argv[argv.index("--shots") + 1].split(",") if "--shots" in argv else ["aerial", "robot_eye", "dusty", "night", "topdown"]
FLY = "--flythrough" in argv
STAGE_TAG = os.path.splitext(os.path.basename(bpy.data.filepath))[0].replace("construction_site_", "")

sc = bpy.context.scene
vl = bpy.context.view_layer
for name in ("collision",):
    if name in vl.layer_collection.children:
        vl.layer_collection.children[name].exclude = True
sc.render.engine = "BLENDER_EEVEE"
sc.render.resolution_x, sc.render.resolution_y = 1920, 1080
sc.render.resolution_percentage = 50 if PREVIEW else 100
sc.render.image_settings.file_format = "PNG"
ee = sc.eevee


def sset(obj, attr, val):
    if hasattr(obj, attr):
        try:
            setattr(obj, attr, val)
        except Exception as e:
            print("skip", attr, e)


sset(ee, "taa_render_samples", 16 if PREVIEW else 64)
sset(ee, "use_raytracing", True)
sset(ee, "use_shadows", True)
sset(ee, "volumetric_end", 120.0)
sset(ee, "volumetric_tile_size", "4")
sset(ee, "volumetric_samples", 96)
sset(ee, "use_volumetric_shadows", True)
sset(sc.view_settings, "look", "AgX - Medium High Contrast")

world = sc.world
wnt = world.node_tree
bg = wnt.nodes["BG"]
env = next((n for n in wnt.nodes if n.type == "TEX_ENVIRONMENT"), None)
sun = bpy.data.objects["sun"]
spots = [o for o in bpy.data.objects if o.type == "LIGHT" and o.name.endswith("_spot")]
lamp_mat = bpy.data.materials["floodlight_lamp"]
lamp_bsdf = next(n for n in lamp_mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
meta = json.load(open(os.path.join(HERE, f"site_metadata_{STAGE_TAG}.json")))


def look_at(cam, target):
    d = Vector(target) - cam.location
    cam.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()


def camera(name, loc, target, lens=28.0, ortho=None):
    cd = bpy.data.cameras.get(name) or bpy.data.cameras.new(name)
    cam = bpy.data.objects.get(name) or bpy.data.objects.new(name, cd)
    if cam.name not in sc.collection.objects:
        sc.collection.objects.link(cam)
    cam.location = loc
    cd.lens = lens
    cd.clip_end = 500
    if ortho:
        cd.type = "ORTHO"
        cd.ortho_scale = ortho
        cam.rotation_euler = (0, 0, 0)
    else:
        cd.type = "PERSP"
        look_at(cam, target)
    sc.camera = cam
    return cam


def day():
    sun.hide_render = False
    if env:
        wnt.links.new(env.outputs[0], bg.inputs["Color"])
    bg.inputs["Strength"].default_value = 0.8
    for s in spots:
        s.data.energy = 0.0
    lamp_bsdf.inputs["Emission Strength"].default_value = 0.0
    sc.view_settings.exposure = 0.0
    set_dust(False)
    set_robot_light(False)


def night():
    sun.hide_render = True
    for l in list(bg.inputs["Color"].links):
        wnt.links.remove(l)
    bg.inputs["Color"].default_value = (0.006, 0.009, 0.022, 1)
    bg.inputs["Strength"].default_value = 1.0
    for s in spots:
        s.data.energy = 60000.0
        s.data.shadow_soft_size = 0.6
    lamp_bsdf.inputs["Emission Strength"].default_value = 40.0
    sc.view_settings.exposure = 0.3
    set_dust(False)
    set_robot_light(True)


# ---------------------------------------------------------------- localised dust volumes
def dust_material():
    m = bpy.data.materials.get("dust_volume")
    if m:
        return m
    m = bpy.data.materials.new("dust_volume")
    if m.node_tree is None:
        m.use_nodes = True
    nt = m.node_tree
    for n in list(nt.nodes):
        nt.nodes.remove(n)
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    vol = nt.nodes.new("ShaderNodeVolumePrincipled")
    tc = nt.nodes.new("ShaderNodeTexCoord")
    ln = nt.nodes.new("ShaderNodeVectorMath"); ln.operation = "LENGTH"
    fall = nt.nodes.new("ShaderNodeMapRange")
    fall.inputs["From Min"].default_value, fall.inputs["From Max"].default_value = 0.15, 1.0
    fall.inputs["To Min"].default_value, fall.inputs["To Max"].default_value = 1.0, 0.0
    nz = nt.nodes.new("ShaderNodeTexNoise")
    nz.inputs["Scale"].default_value = 2.2
    nz.inputs["Detail"].default_value = 6.0
    nzr = nt.nodes.new("ShaderNodeMapRange")
    nzr.inputs["From Min"].default_value, nzr.inputs["From Max"].default_value = 0.35, 0.75
    mul = nt.nodes.new("ShaderNodeMath"); mul.operation = "MULTIPLY"
    mul2 = nt.nodes.new("ShaderNodeMath"); mul2.operation = "MULTIPLY"
    mul2.inputs[1].default_value = 2.2  # base density (light dust)
    nt.links.new(tc.outputs["Object"], ln.inputs[0])
    nt.links.new(ln.outputs["Value"], fall.inputs["Value"])
    nt.links.new(tc.outputs["Object"], nz.inputs["Vector"])
    nt.links.new(nz.outputs[0], nzr.inputs["Value"])
    nt.links.new(fall.outputs[0], mul.inputs[0])
    nt.links.new(nzr.outputs[0], mul.inputs[1])
    nt.links.new(mul.outputs[0], mul2.inputs[0])
    nt.links.new(mul2.outputs[0], vol.inputs["Density"])
    vol.inputs["Color"].default_value = (0.78, 0.68, 0.52, 1)
    vol.inputs["Anisotropy"].default_value = 0.35
    nt.links.new(vol.outputs[0], out.inputs["Volume"])
    return m


def set_dust(on):
    names = []
    for e in meta["environment"]["emitters"]:
        if e["type"] in ("PM10",) and e["emission"] >= 400:
            names.append((e["id"], e["position"], e["sigma_m"]))
    for sid, pos, sigma in names:
        oname = "dust_" + sid
        ob = bpy.data.objects.get(oname)
        if ob is None:
            me = bpy.data.meshes.new(oname)
            import bmesh
            bm = bmesh.new()
            bmesh.ops.create_icosphere(bm, subdivisions=2, radius=1.0)
            bm.to_mesh(me)
            bm.free()
            me.materials.append(dust_material())
            ob = bpy.data.objects.new(oname, me)
            sc.collection.objects.link(ob)
            ob.location = (pos[0], pos[1], pos[2] + 0.6)
            r = sigma * 1.6
            ob.scale = (r, r, r * 0.45)
        ob.hide_render = not on


def set_robot_light(on):
    root = bpy.data.objects.get("go2_root")
    if root is None:
        return
    lo = bpy.data.objects.get("go2_headlight")
    if lo is None:
        ld = bpy.data.lights.new("go2_headlight", "SPOT")
        ld.energy = 150.0
        ld.spot_size = math.radians(60)
        ld.color = (0.85, 0.92, 1.0)
        lo = bpy.data.objects.new("go2_headlight", ld)
        sc.collection.objects.link(lo)
        lo.parent = root
        lo.location = (0.33, 0, 0.32)
        lo.rotation_euler = (0, math.radians(-100), 0)  # -Z of light -> +x, slightly down
    lo.hide_render = not on
    gl = bpy.data.objects.get("gate_lamp")
    if gl is None:
        gd = bpy.data.lights.new("gate_lamp", "POINT")
        gd.energy = 900.0
        gd.color = (1.0, 0.85, 0.6)
        gd.shadow_soft_size = 0.3
        gl = bpy.data.objects.new("gate_lamp", gd)
        sc.collection.objects.link(gl)
        gl.location = (0.4, meta["site"]["gate"]["y"][0] + 0.3, 3.2)
    gl.hide_render = not on


def render(name):
    path = os.path.join(OUT, name)
    sc.render.filepath = path
    bpy.ops.render.render(write_still=True)
    print("RENDERED", path)


R = meta["robot"]["position"] if meta.get("robot") else [1.6, 15.0, 0.0]
CUT = next(e["position"] for e in meta["environment"]["emitters"] if e["id"] == "src_pm10_cutting_01")
DEB = next(e["position"] for e in meta["environment"]["emitters"] if e["id"] == "src_pm10_debris_01")

if "aerial" in SHOTS:
    day()
    camera("cam_aerial", (-20.0, -22.0, 30.0), (7.0, 12.5, 0.0), lens=24)
    render(f"01_aerial_overview_{STAGE_TAG}.png")
if "robot_eye" in SHOTS:
    day()
    camera("cam_robot_eye", (R[0] - 1.45, R[1] + 0.2, 0.78), (20.0, 14.0, 0.9), lens=22)
    render(f"02_robot_eye_{STAGE_TAG}.png")
if "dusty" in SHOTS:
    day()
    set_dust(True)
    bg.inputs["Strength"].default_value = 0.6
    camera("cam_dusty", (21.5, -3.0, 6.0), ((CUT[0] + DEB[0]) / 2, (CUT[1] + DEB[1]) / 2 - 3, 1.0), lens=26)
    render(f"03_dusty_day_{STAGE_TAG}.png")
    set_dust(False)
if "night" in SHOTS:
    night()
    camera("cam_night", (R[0] - 2.6, R[1] + 1.3, 1.05), (R[0] + 4.0, R[1] - 0.6, 0.45), lens=26)
    render(f"04_night_floodlights_{STAGE_TAG}.png")
    day()
if "topdown" in SHOTS:
    day()
    sun.rotation_euler = (math.radians(25), 0, math.radians(-30))
    CX, CY, W = 9.5, 14.5, 68.0
    camera("cam_topdown", (CX, CY, 120.0), None, ortho=W)
    render(f"05_topdown_{STAGE_TAG}.png")
    json.dump({"center": [CX, CY], "ortho_scale": W, "res": [1920, 1080]},
              open(os.path.join(OUT, f"05_topdown_{STAGE_TAG}_camera.json"), "w"))
    sun.rotation_euler = (math.radians(45), 0, math.radians(-35))
    py = shutil.which("python") or shutil.which("python3")
    if py:
        r = subprocess.run([py, os.path.join(HERE, "overlay.py"), STAGE_TAG], capture_output=True, text=True)
        print("OVERLAY", r.returncode, r.stdout[-400:], r.stderr[-800:])

if FLY:
    day()
    cam = camera("cam_fly", (0, 0, 0), (0, 0, 0), lens=24)
    sc.frame_start, sc.frame_end = 1, 240
    sc.render.fps = 24
    centre = Vector((16.0, 15.0, 0.0))
    for f in range(1, 241):
        t = (f - 1) / 240.0
        ang = math.radians(-120 + 300 * t)
        cam.location = centre + Vector((32 * math.cos(ang), 26 * math.sin(ang), 16 - 6 * math.sin(math.pi * t)))
        look_at(cam, centre + Vector((0, 0, 1.0)))
        cam.keyframe_insert("location", frame=f)
        cam.keyframe_insert("rotation_euler", frame=f)
    for fc in (cam.animation_data.action.fcurves if hasattr(cam.animation_data.action, "fcurves") else []):
        for k in fc.keyframe_points:
            k.interpolation = "LINEAR"
    sset(ee, "taa_render_samples", 16)
    sc.render.resolution_x, sc.render.resolution_y, sc.render.resolution_percentage = 1280, 720, 100  # H.264 needs even sizes
    ims = sc.render.image_settings
    sset(ims, "media_type", "VIDEO")
    ims.file_format = "FFMPEG"
    ff = sc.render.ffmpeg
    ff.format = "MPEG4"
    ff.codec = "H264"
    sset(ff, "ffmpeg_preset", "REALTIME")  # Blender's fastest x264 preset (~veryfast)
    ff.constant_rate_factor = "MEDIUM"
    sc.render.filepath = os.path.join(OUT, f"06_flythrough_{STAGE_TAG}.mp4")
    bpy.ops.render.render(animation=True)
    print("RENDERED", sc.render.filepath)
