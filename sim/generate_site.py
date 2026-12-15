"""Procedural construction site for Unitree Go2 simulation work.

Run headless (re-runnable, builds everything from an empty scene):
    blender -b --factory-startup -P generate_site.py              # STAGE from below
    blender -b --factory-startup -P generate_site.py -- --stage 3 # override stage

Outputs (next to this script):
    construction_site_stage{N}.blend
    site_metadata_stage{N}.json   (+ site_metadata.json for the default stage)

Units: metres, Z up. Site interior is x in [0, 40], y in [0, 30]; gate on the west side.
"""
import json
import math
import os
import random
import sys

import bmesh
import bpy
from mathutils import Euler, Matrix, Vector, noise

# ----------------------------------------------------------------------------- parameters
STAGE = 2                  # 1 = columns only, 2 = + partial walls & scaffolding, 3 = walls mostly done
SEED = 7
SITE_X, SITE_Y = 40.0, 30.0
GATE_Y = (13.0, 17.0)      # gate opening on the west fence (x = 0)
FENCE_H = 2.4
GRID_X = [20.5, 26.5, 32.5]                 # in-progress zone column grid (6 m spacing)
GRID_Y = [4.5, 10.5, 16.5, 22.5]
SLAB_B = (19.5, 34.2, 3.5, 24.5, 0.5)       # in-progress ground slab: x0, x1, y0, y1, top z
COL_SIZE, COL_H = 0.4, 3.2                  # column section, full height above slab
TRENCH = (36.5, 37.5, 6.0, 16.0, 0.5)       # x0, x1, y0, y1, depth
RAMP_DEG = 15.0
REF_ZONE = (-22.0, -6.0, 6.0, 24.0)         # outside reference zone x0, x1, y0, y1
ADD_GO2 = True
USE_TEXTURES = True        # Poly Haven CC0 textures in assets/polyhaven (procedural fallback)

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
if "--stage" in argv:
    STAGE = int(argv[argv.index("--stage") + 1])
assert STAGE in (1, 2, 3)

HERE = os.path.dirname(os.path.abspath(__file__))
TEXDIR = os.path.join(HERE, "assets", "polyhaven")
sys.path.insert(0, HERE)
rng = random.Random(SEED)

# Surface physics (starting estimates to tune later; mu = Coulomb friction vs rubber foot)
SURFACES = {
    "concrete":    {"mu": 0.9, "traversability": "traversable"},
    "grass":       {"mu": 0.7, "traversability": "traversable"},
    "gravel":      {"mu": 0.6, "traversability": "traversable_caution"},
    "steel_plate": {"mu": 0.5, "traversability": "traversable_caution"},
    "wood":        {"mu": 0.6, "traversability": "traversable_caution"},
    "mud":         {"mu": 0.3, "traversability": "difficult"},
    "water":       {"mu": 0.35, "traversability": "difficult"},
}

# ----------------------------------------------------------------------------- scene reset
for ob in list(bpy.data.objects):
    bpy.data.objects.remove(ob, do_unlink=True)
for coll in list(bpy.data.collections):
    bpy.data.collections.remove(coll)
for block in (bpy.data.meshes, bpy.data.materials, bpy.data.lights, bpy.data.cameras, bpy.data.images):
    for d in list(block):
        block.remove(d)
scene = bpy.context.scene
scene.unit_settings.system = "METRIC"

COLLS = {}


def coll(name):
    if name not in COLLS:
        c = bpy.data.collections.new(name)
        scene.collection.children.link(c)
        COLLS[name] = c
    return COLLS[name]


for n in ["site_common", "zone_completed", "zone_in_progress", "zone_reference",
          "env_sources", "waypoints", "go2", "collision"]:
    coll(n)

# ----------------------------------------------------------------------------- materials
TEX_TILE = {"concrete": 3.0, "concrete_alt": 2.0, "gravel": 2.0, "mud": 2.5, "grass": 3.0,
            "wood": 1.5, "block": 1.6, "steel": 1.0, "dirt": 3.0}


def _principled(mat):
    if mat.node_tree is None:  # Blender < 5 needs use_nodes; 5.x materials always have a tree
        mat.use_nodes = True
    nt = mat.node_tree
    for n in list(nt.nodes):
        nt.nodes.remove(n)
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    out.location, bsdf.location = (400, 0), (100, 0)
    nt.links.new(bsdf.outputs[0], out.inputs["Surface"])
    return nt, bsdf


def mat_color(name, rgb, rough=0.6, metal=0.0, emit=None, alpha=1.0):
    m = bpy.data.materials.new(name)
    nt, bsdf = _principled(m)
    bsdf.inputs["Base Color"].default_value = (*rgb, 1)
    bsdf.inputs["Roughness"].default_value = rough
    bsdf.inputs["Metallic"].default_value = metal
    if emit:
        bsdf.inputs["Emission Color"].default_value = (*emit, 1)
        bsdf.inputs["Emission Strength"].default_value = 0.0  # switched on by render.py at night
    m.diffuse_color = (*rgb, 1)
    return m


def mat_tex(name, key, tint=(1, 1, 1), rough_mul=1.0, metal=0.0, fallback=(0.5, 0.5, 0.5)):
    diff = os.path.join(TEXDIR, f"{key}_diff.jpg")
    if not (USE_TEXTURES and os.path.exists(diff)):
        m = mat_color(name, tuple(f * t for f, t in zip(fallback, tint)), rough=0.8 * rough_mul, metal=metal)
        nt = m.node_tree  # procedural fallback: noise bump so surfaces are not flat
        bsdf = next(n for n in nt.nodes if n.type == "BSDF_PRINCIPLED")
        nz, bump = nt.nodes.new("ShaderNodeTexNoise"), nt.nodes.new("ShaderNodeBump")
        nz.inputs["Scale"].default_value = 8.0
        bump.inputs["Strength"].default_value = 0.3
        nt.links.new(nz.outputs[0], bump.inputs["Height"])
        nt.links.new(bump.outputs[0], bsdf.inputs["Normal"])
        return m
    m = bpy.data.materials.new(name)
    nt, bsdf = _principled(m)
    tc, mp = nt.nodes.new("ShaderNodeTexCoord"), nt.nodes.new("ShaderNodeMapping")
    s = 1.0 / TEX_TILE.get(key, 2.0)
    mp.inputs["Scale"].default_value = (s, s, s)
    nt.links.new(tc.outputs["UV"], mp.inputs["Vector"])

    def img(fn, noncolor):
        n = nt.nodes.new("ShaderNodeTexImage")
        n.image = bpy.data.images.load(os.path.join(TEXDIR, fn), check_existing=True)
        if noncolor:
            n.image.colorspace_settings.name = "Non-Color"
        nt.links.new(mp.outputs[0], n.inputs["Vector"])
        return n

    d = img(f"{key}_diff.jpg", False)
    if tint != (1, 1, 1):
        mul = nt.nodes.new("ShaderNodeVectorMath")
        mul.operation = "MULTIPLY"
        mul.inputs[1].default_value = tint
        nt.links.new(d.outputs[0], mul.inputs[0])
        nt.links.new(mul.outputs[0], bsdf.inputs["Base Color"])
    else:
        nt.links.new(d.outputs[0], bsdf.inputs["Base Color"])
    rp = os.path.join(TEXDIR, f"{key}_rough.jpg")
    if os.path.exists(rp):
        r = img(f"{key}_rough.jpg", True)
        if rough_mul != 1.0:
            rm = nt.nodes.new("ShaderNodeMath")
            rm.operation = "MULTIPLY"
            rm.inputs[1].default_value = rough_mul
            nt.links.new(r.outputs[0], rm.inputs[0])
            nt.links.new(rm.outputs[0], bsdf.inputs["Roughness"])
        else:
            nt.links.new(r.outputs[0], bsdf.inputs["Roughness"])
    np_ = os.path.join(TEXDIR, f"{key}_nor.jpg")
    if os.path.exists(np_):
        nm = nt.nodes.new("ShaderNodeNormalMap")
        nt.links.new(img(f"{key}_nor.jpg", True).outputs[0], nm.inputs["Color"])
        nt.links.new(nm.outputs[0], bsdf.inputs["Normal"])
    bsdf.inputs["Metallic"].default_value = metal
    m.diffuse_color = (*fallback, 1)
    return m


M = {
    "concrete": mat_tex("concrete", "concrete", fallback=(0.55, 0.55, 0.53)),
    "concrete_new": mat_tex("concrete_new", "concrete_alt", tint=(1.05, 1.05, 1.03), fallback=(0.65, 0.65, 0.63)),
    "gravel": mat_tex("gravel", "gravel", fallback=(0.45, 0.42, 0.38)),
    "mud": mat_tex("mud", "mud", tint=(0.85, 0.68, 0.5), rough_mul=0.6, fallback=(0.25, 0.18, 0.12)),
    "dirt": mat_tex("dirt", "dirt", fallback=(0.4, 0.3, 0.22)),
    "grass": mat_tex("grass", "grass", tint=(0.55, 0.95, 0.3), fallback=(0.25, 0.4, 0.15)),
    "wood": mat_tex("wood", "wood", fallback=(0.5, 0.35, 0.2)),
    "plywood": mat_tex("plywood", "wood", tint=(1.2, 1.0, 0.75), fallback=(0.7, 0.55, 0.35)),
    "block": mat_tex("block", "block", fallback=(0.6, 0.6, 0.58)),
    "steel": mat_tex("steel", "steel", metal=0.8, fallback=(0.5, 0.5, 0.52)),
    "rebar": mat_color("rebar", (0.25, 0.12, 0.06), rough=0.7, metal=0.6),
    "scaffold_pipe": mat_color("scaffold_pipe", (0.6, 0.62, 0.64), rough=0.35, metal=1.0),
    "water": mat_color("water", (0.05, 0.06, 0.06), rough=0.03),
    "glass": mat_color("glass", (0.08, 0.12, 0.16), rough=0.05, metal=0.3),
    "hoarding": mat_color("hoarding", (0.08, 0.30, 0.18), rough=0.5, metal=0.2),
    "white": mat_color("white_paint", (0.85, 0.85, 0.82), rough=0.5),
    "cabin": mat_color("cabin_paint", (0.15, 0.32, 0.55), rough=0.5),
    "yellow": mat_color("cat_yellow", (0.95, 0.65, 0.05), rough=0.45),
    "orange": mat_color("hivis_orange", (1.0, 0.3, 0.02), rough=0.6),
    "red": mat_color("barrier_red", (0.75, 0.05, 0.04), rough=0.5),
    "rubber": mat_color("rubber", (0.03, 0.03, 0.03), rough=0.8),
    "dark": mat_color("dark_metal", (0.12, 0.12, 0.13), rough=0.5, metal=0.5),
    "denim": mat_color("workwear", (0.1, 0.14, 0.25), rough=0.9),
    "skin": mat_color("skin", (0.55, 0.38, 0.28), rough=0.6),
    "helmet": mat_color("helmet", (1.0, 0.85, 0.05), rough=0.3),
    "cement_bag": mat_color("cement_bag", (0.78, 0.72, 0.6), rough=0.9),
    "lamp": mat_color("floodlight_lamp", (0.9, 0.9, 0.85), rough=0.2, emit=(1.0, 0.95, 0.85)),
    "foliage": mat_color("foliage", (0.12, 0.3, 0.08), rough=0.8),
    "bark": mat_color("bark", (0.25, 0.17, 0.1), rough=0.9),
}

# ----------------------------------------------------------------------------- mesh builder


def _mx(loc=(0, 0, 0), rot=(0, 0, 0), scale=(1, 1, 1)):
    return Matrix.Translation(loc) @ Euler(rot).to_matrix().to_4x4() @ Matrix.Diagonal((*scale, 1))


class MB:
    """Accumulates primitives (with per-part material) into one bmesh -> one object."""

    def __init__(self):
        self.bm = bmesh.new()
        self.mats = []

    def _tag(self, verts, mat):
        if mat not in self.mats:
            self.mats.append(mat)
        idx = self.mats.index(mat)
        for f in {f for v in verts for f in v.link_faces}:
            f.material_index = idx

    def box(self, size, loc, mat, rot=(0, 0, 0)):
        r = bmesh.ops.create_cube(self.bm, size=1.0, matrix=_mx(loc, rot, size))
        self._tag(r["verts"], mat)
        return self

    def box_mm(self, x0, x1, y0, y1, z0, z1, mat):  # axis-aligned from min/max
        return self.box((x1 - x0, y1 - y0, z1 - z0), ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), mat)

    def cyl(self, r, h, loc, mat, rot=(0, 0, 0), r2=None, seg=12):
        res = bmesh.ops.create_cone(self.bm, cap_ends=True, cap_tris=False, segments=seg, radius1=r,
                                    radius2=r if r2 is None else r2, depth=h, matrix=_mx(loc, rot))
        self._tag(res["verts"], mat)
        return self

    def pipe(self, p0, p1, r, mat, seg=8):
        p0, p1 = Vector(p0), Vector(p1)
        d = p1 - p0
        q = Vector((0, 0, 1)).rotation_difference(d.normalized())
        m = Matrix.Translation((p0 + p1) / 2) @ q.to_matrix().to_4x4()
        res = bmesh.ops.create_cone(self.bm, cap_ends=True, cap_tris=False, segments=seg, radius1=r,
                                    radius2=r, depth=d.length, matrix=m)
        self._tag(res["verts"], mat)
        return self

    def sphere(self, r, loc, mat, scale=(1, 1, 1), seg=12, rings=8):
        res = bmesh.ops.create_uvsphere(self.bm, u_segments=seg, v_segments=rings, radius=r,
                                        matrix=_mx(loc, (0, 0, 0), scale))
        self._tag(res["verts"], mat)
        return self

    def wedge(self, x0, x1, y0, y1, h, mat, rising="+x"):
        """Ramp/wedge: height 0 at x0 rising to h at x1 (or along y)."""
        if rising == "+x":
            pts = [(x0, y0, 0), (x1, y0, 0), (x1, y1, 0), (x0, y1, 0), (x1, y0, h), (x1, y1, h)]
        else:  # +y
            pts = [(x0, y0, 0), (x1, y0, 0), (x1, y1, 0), (x0, y1, 0), (x1, y1, h), (x0, y1, h)]
        v = [self.bm.verts.new(p) for p in pts]
        if rising == "+x":
            faces = [(0, 3, 2, 1), (0, 1, 4), (3, 5, 2), (1, 2, 5, 4), (0, 4, 5, 3)]
        else:
            faces = [(0, 3, 2, 1), (1, 2, 4), (0, 5, 3), (2, 3, 5, 4), (0, 1, 4, 5)]
        for f in faces:
            self.bm.faces.new([v[i] for i in f])
        self._tag(v, mat)
        return self

    def finish(self, name, collection, origin=None, props=None):
        bm = self.bm
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        if origin is not None:
            bmesh.ops.translate(bm, verts=bm.verts, vec=-Vector(origin))
        # box-project UVs in metres (material Mapping node sets tile size)
        uv = bm.loops.layers.uv.verify()
        for f in bm.faces:
            n = f.normal
            ax = max(range(3), key=lambda i: abs(n[i]))
            for lp in f.loops:
                c = lp.vert.co
                lp[uv].uv = (c.y, c.z) if ax == 0 else ((c.x, c.z) if ax == 1 else (c.x, c.y))
        me = bpy.data.meshes.new(name)
        bm.to_mesh(me)
        bm.free()
        for m in self.mats:
            me.materials.append(m)
        ob = bpy.data.objects.new(name, me)
        if origin is not None:
            ob.location = origin
        collection.objects.link(ob)
        tag(ob, **(props or {}))
        return ob


COUNTER = {}


def nm(cls):
    COUNTER[cls] = COUNTER.get(cls, 0) + 1
    return f"{cls}_{COUNTER[cls]:02d}"


def tag(ob, sem_class=None, zone="site", static=True, mass=None, surface=None, col="box", **extra):
    ob["sem_class"] = sem_class or ob.name.rsplit("_", 1)[0]
    ob["zone"] = zone
    ob["static"] = static
    if mass is not None:
        ob["mass_kg"] = float(mass)
    if surface:
        ob["surface"] = surface
        ob["mu"] = SURFACES[surface]["mu"]
        ob["traversability"] = SURFACES[surface]["traversability"]
    elif sem_class not in ("robot",):
        ob["traversability"] = "non_traversable"
    ob["col_type"] = col
    for k, v in extra.items():
        ob[k] = v


def single(cls, collection, build, origin=None, **props):
    mb = MB()
    build(mb)
    return mb.finish(nm(cls), collection, origin=origin, props=dict(sem_class=cls, **props))


C_COM, C_DONE, C_WIP, C_REF = coll("site_common"), coll("zone_completed"), coll("zone_in_progress"), coll("zone_reference")

# ----------------------------------------------------------------------------- ground
TX0, TX1, TY0, TY1, TD = TRENCH


def _ground(mb):  # site gravel base with a hole for the trench, top at z=0
    for (x0, x1, y0, y1) in [(0, SITE_X, 0, TY0), (0, SITE_X, TY1, SITE_Y), (0, TX0, TY0, TY1), (TX1, SITE_X, TY0, TY1)]:
        mb.box_mm(x0, x1, y0, y1, -0.8, 0.0, M["gravel"])


single("ground_gravel", C_COM, _ground, surface="gravel", col="mesh", zone="site")


def _grass(mb):  # outside ground frame around the site
    X0, X1, Y0, Y1 = -400, 400, -400, 400
    for (x0, x1, y0, y1) in [(X0, X1, Y0, 0), (X0, X1, SITE_Y, Y1), (X0, 0, 0, SITE_Y), (SITE_X, X1, 0, SITE_Y)]:
        mb.box_mm(x0, x1, y0, y1, -0.8, 0.0, M["grass"])


single("ground_grass", C_REF, _grass, surface="grass", col="mesh", zone="reference")
single("trench", C_WIP, lambda mb: mb.box_mm(TX0, TX1, TY0, TY1, -0.8, -TD, M["mud"]),
       surface="mud", zone="in_progress", trench_depth_m=TD, traversability="non_traversable")
# steel road plate bridging the trench
single("steel_plate", C_WIP, lambda mb: mb.box_mm(TX0 - 0.6, TX1 + 0.6, 10.2, 11.7, 0.0, 0.03, M["steel"]),
       surface="steel_plate", zone="in_progress", static=False, mass=900)
# spoil heap beside the trench
single("spoil", C_WIP, lambda mb: mb.wedge(TX1 + 0.7, TX1 + 1.9, 6.5, 9.8, 0.6, M["dirt"]), col="hull", zone="in_progress")

# ----------------------------------------------------------------------------- perimeter fence + gate


def fence_side(p0, p1, gap=None):
    def b(mb):
        p0v, p1v = Vector(p0), Vector(p1)
        L = (p1v - p0v).length
        d = (p1v - p0v).normalized()
        yaw = math.atan2(d.y, d.x)
        n = max(1, round(L / 2.4))
        for i in range(n):
            a, c = i * L / n, (i + 1) * L / n
            mid = p0v + d * ((a + c) / 2)
            if gap and gap[0] - 0.01 < (mid.y if abs(d.y) > 0.5 else mid.x) < gap[1] + 0.01:
                continue
            mb.box((c - a - 0.04, 0.05, FENCE_H - 0.1), (mid.x, mid.y, FENCE_H / 2 + 0.05), M["hoarding"], rot=(0, 0, yaw))
            mb.box((c - a - 0.04, 0.06, 0.25), (mid.x, mid.y, FENCE_H - 0.2), M["white"], rot=(0, 0, yaw))
            pp = p0v + d * a
            mb.box((0.08, 0.08, FENCE_H + 0.1), (pp.x, pp.y, (FENCE_H + 0.1) / 2), M["dark"])
            mb.box((0.5, 0.35, 0.15), (pp.x, pp.y, 0.075), M["concrete"])  # foot block
        mb.box((0.08, 0.08, FENCE_H + 0.1), (p1v.x, p1v.y, (FENCE_H + 0.1) / 2), M["dark"])
    return b


single("fence", C_COM, fence_side((0, 0), (SITE_X, 0)))
single("fence", C_COM, fence_side((SITE_X, 0), (SITE_X, SITE_Y)))
single("fence", C_COM, fence_side((SITE_X, SITE_Y), (0, SITE_Y)))
single("fence", C_COM, fence_side((0, 0), (0, GATE_Y[0])))
single("fence", C_COM, fence_side((0, GATE_Y[1]), (0, SITE_Y)))
for gy, sgn in ((GATE_Y[0], 1), (GATE_Y[1], -1)):  # gate leaves swung open outward
    single("gate", C_COM, lambda mb, gy=gy: (
        mb.box((1.9, 0.05, 2.0), (-0.95, gy, 1.1), M["steel"]),
        mb.box((0.12, 0.12, 2.6), (0, gy, 1.3), M["dark"])), static=False, mass=80)

# ----------------------------------------------------------------------------- completed zone (2-storey frame)
BX0, BX1, BY0, BY1 = 3.0, 15.0, 19.0, 28.0
FL = [0.3, 3.55, 6.85]  # slab tops: ground floor, first floor, roof
single("slab", C_DONE, lambda mb: mb.box_mm(2.0, 17.6, 17.0, 29.2, -0.1, 0.02, M["concrete"]),
       surface="concrete", zone="completed", note="finished apron")
single("slab", C_DONE, lambda mb: mb.box_mm(BX0, BX1, BY0, BY1, 0.0, FL[0], M["concrete_new"]),
       surface="concrete", zone="completed", col="box")
for z in FL[1:]:
    single("slab", C_DONE, lambda mb, z=z: mb.box_mm(BX0 - 0.2, BX1 + 0.2, BY0 - 0.2, BY1 + 0.2, z - 0.25, z, M["concrete_new"]),
           surface="concrete", zone="completed")
for x in (BX0, 9.0, BX1):
    for y in (BY0, 23.5, BY1):
        single("column", C_DONE, lambda mb, x=x, y=y: mb.box_mm(x - 0.2, x + 0.2, y - 0.2, y + 0.2, FL[0], FL[2] - 0.25, M["concrete_new"]),
               zone="completed", height_m=FL[2] - 0.25 - FL[0])


def wall(mb, x0, x1, y0, y1, z0, z1, openings=()):
    """Wall box with rectangular openings [(a0, a1, b0, b1)] along its long axis (a) and height (b)."""
    along_x = (x1 - x0) >= (y1 - y0)
    a0, a1 = (x0, x1) if along_x else (y0, y1)
    cuts = sorted(openings)
    segs, cur = [], a0
    for (o0, o1, h0, h1) in cuts:
        segs.append((cur, o0, z0, z1))
        segs.append((o0, o1, z0, h0))
        segs.append((o0, o1, h1, z1))
        cur = o1
    segs.append((cur, a1, z0, z1))
    for (s0, s1, b0, b1) in segs:
        if s1 - s0 < 1e-3 or b1 - b0 < 1e-3:
            continue
        if along_x:
            mb.box_mm(s0, s1, y0, y1, b0, b1, M["block"])
        else:
            mb.box_mm(x0, x1, s0, s1, b0, b1, M["block"])


T = 0.2
for (f0, f1) in ((FL[0], FL[1] - 0.25), (FL[1], FL[2] - 0.25)):
    single("wall", C_DONE, lambda mb, f0=f0, f1=f1: wall(mb, BX0, BX1, BY1 - T / 2, BY1 + T / 2, f0, f1), zone="completed", height_m=f1 - f0)
    single("wall", C_DONE, lambda mb, f0=f0, f1=f1: wall(mb, BX0 - T / 2, BX0 + T / 2, BY0, BY1, f0, f1, [(21.0, 23.0, f0 + 0.9, f0 + 2.2)]), zone="completed")
    single("wall", C_DONE, lambda mb, f0=f0, f1=f1: wall(mb, BX1 - T / 2, BX1 + T / 2, BY0, BY1, f0, f1,
                                                         [(25.6, 26.8, f0, f0 + 2.1)] if f0 > 1 else [(21.0, 23.0, f0 + 0.9, f0 + 2.2)]), zone="completed")
single("wall", C_DONE, lambda mb: wall(mb, BX0, BX1, BY0 - T / 2, BY0 + T / 2, FL[0], FL[1] - 0.25,
                                       [(4.5, 7.0, FL[0] + 0.9, FL[0] + 2.2), (8.0, 10.0, FL[0], FL[0] + 2.3), (11.0, 13.5, FL[0] + 0.9, FL[0] + 2.2)]), zone="completed")
single("wall", C_DONE, lambda mb: wall(mb, BX0, BX1, BY0 - T / 2, BY0 + T / 2, FL[1], FL[2] - 0.25,
                                       [(4.5, 7.0, FL[1] + 0.9, FL[1] + 2.2), (11.0, 13.5, FL[1] + 0.9, FL[1] + 2.2)]), zone="completed")
# window glass
for (y0, y1, x0, x1) in [(BY0 - 0.03, BY0 + 0.03, 4.5, 7.0), (BY0 - 0.03, BY0 + 0.03, 11.0, 13.5)]:
    for f in FL[:2]:
        single("window", C_DONE, lambda mb, f=f, x0=x0, x1=x1, y0=y0, y1=y1: mb.box_mm(x0, x1, y0, y1, f + 0.9, f + 2.2, M["glass"]), zone="completed")
for x in (BX0, BX1):
    for f in FL[:2]:
        single("window", C_DONE, lambda mb, f=f, x=x: mb.box_mm(x - 0.03, x + 0.03, 21.0, 23.0, f + 0.9, f + 2.2, M["glass"]), zone="completed")
# finished exterior staircase (east side): ground -> first floor, with landing + handrail
N_ST = 18
RISE, RUN, SX0, SX1, SY0 = (FL[1] - 0.02) / N_ST, 0.28, BX1 + 0.25, BX1 + 1.45, 20.4


def _stair(mb):
    for i in range(N_ST):
        mb.box_mm(SX0, SX1, SY0 + i * RUN, SY0 + (i + 1) * RUN, 0.0, 0.02 + (i + 1) * RISE, M["concrete_new"])
    yl = SY0 + N_ST * RUN
    mb.box_mm(SX0, SX1, yl, yl + 1.4, FL[1] - 0.3, FL[1], M["concrete_new"])  # landing
    mb.box_mm(SX0, SX1, yl + 0.6, yl + 1.4, 0.0, FL[1] - 0.3, M["concrete_new"])  # landing support
    for i in range(0, N_ST + 1, 3):
        y = SY0 + i * RUN + 0.1
        z = 0.02 + i * RISE
        mb.pipe((SX1 - 0.05, y, z), (SX1 - 0.05, y, z + 1.0), 0.025, M["steel"])
    mb.pipe((SX1 - 0.05, SY0 + 0.1, 1.02), (SX1 - 0.05, yl + 0.1, FL[1] + 1.0), 0.03, M["steel"])


single("stairs", C_DONE, _stair, surface="concrete", zone="completed", col="hull", steps=N_ST, rise_m=round(RISE, 3), run_m=RUN)

# ----------------------------------------------------------------------------- in-progress zone
SX0B, SX1B, SY0B, SY1B, SZ = SLAB_B
single("slab", C_WIP, lambda mb: mb.box_mm(SX0B, SX1B, SY0B, SY1B, -0.2, SZ, M["concrete"]), surface="concrete", zone="in_progress")
# ramp ~15 deg from gravel up onto the slab (west edge, opposite the gate)
RAMP_L = SZ / math.tan(math.radians(RAMP_DEG))
RAMP_Y = (12.8, 15.6)
single("ramp", C_WIP, lambda mb: mb.wedge(SX0B - RAMP_L, SX0B, RAMP_Y[0], RAMP_Y[1], SZ, M["concrete"]),
       surface="concrete", zone="in_progress", col="hull", slope_deg=RAMP_DEG, length_m=round(RAMP_L, 2))
# a few steps on the south edge
STAIR_X = (28.4, 30.6)
NS = 3


def _steps(mb):
    for i in range(NS):
        mb.box_mm(STAIR_X[0], STAIR_X[1], SY0B - (NS - i) * 0.3, SY0B, 0, (i + 1) * SZ / NS, M["concrete"])


single("stairs", C_WIP, _steps, surface="concrete", zone="in_progress", col="hull", steps=NS, rise_m=round(SZ / NS, 3), run_m=0.3)

# columns: stage-dependent heights; partial ones get rebar starters
cols = [(x, y) for y in GRID_Y for x in GRID_X]
partial_by_stage = {1: {1, 2, 4, 5, 7, 9, 10, 11}, 2: {2, 5, 9, 10}, 3: set()}[STAGE]
formwork_on = {1: [5, 9], 2: [5, 9], 3: []}[STAGE]
for i, (x, y) in enumerate(cols):
    partial = i in partial_by_stage
    h = rng.uniform(0.8, 1.9) if partial else COL_H
    c = single("column", C_WIP, lambda mb, x=x, y=y, h=h: mb.box_mm(x - COL_SIZE / 2, x + COL_SIZE / 2, y - COL_SIZE / 2, y + COL_SIZE / 2, SZ, SZ + h, M["concrete"]),
               zone="in_progress", height_m=round(h, 2), complete=not partial, grid_id=f"{'ABC'[GRID_X.index(x)]}{GRID_Y.index(y) + 1}")
    if partial:
        def _rebar(mb, x=x, y=y, h=h):
            o = COL_SIZE / 2 - 0.06
            for dx in (-o, o):
                for dy in (-o, o):
                    top = SZ + h + rng.uniform(0.7, 1.0)
                    mb.pipe((x + dx, y + dy, SZ + h - 0.2), (x + dx + rng.uniform(-0.04, 0.04), y + dy + rng.uniform(-0.04, 0.04), top), 0.012, M["rebar"], seg=6)
        single("rebar", C_WIP, _rebar, zone="in_progress", col="box", hazard="protruding_steel")
    if i in formwork_on:
        def _fw(mb, x=x, y=y, h=h):
            s = COL_SIZE / 2 + 0.03
            hh = min(1.3, COL_H - h) if partial else 1.3
            z0 = SZ + h
            for (dx, dy, sx, sy) in ((s, 0, 0.02, 2 * s + 0.04), (-s, 0, 0.02, 2 * s + 0.04), (0, s, 2 * s, 0.02), (0, -s, 2 * s, 0.02)):
                mb.box((sx, sy, hh), (x + dx, y + dy, z0 + hh / 2), M["plywood"])
            for (dx, dy) in ((1.1, 0), (-1.1, 0), (0, 1.1)):  # timber props
                mb.pipe((x + dx, y + dy, SZ), (x + dx * 0.2, y + dy * 0.2, z0 + hh * 0.8), 0.04, M["wood"], seg=6)
        single("formwork", C_WIP, _fw, zone="in_progress", col="box")

# block walls between perimeter columns of the grid
bays = []
for j in range(len(GRID_X) - 1):
    bays.append(("x", GRID_X[j], GRID_X[j + 1], GRID_Y[0]))
    bays.append(("x", GRID_X[j], GRID_X[j + 1], GRID_Y[-1]))
for k in range(len(GRID_Y) - 1):
    bays.append(("y", GRID_Y[k], GRID_Y[k + 1], GRID_X[0]))
    bays.append(("y", GRID_Y[k], GRID_Y[k + 1], GRID_X[-1]))
DOORS = {("y", 10.5, 16.5, 20.5): (RAMP_Y[0], RAMP_Y[1]), ("x", 26.5, 32.5, 4.5): STAIR_X}
if STAGE >= 2:
    for bi, (axis, a0, a1, c) in enumerate(bays):
        if STAGE == 2:
            hgt = [0.0, 1.2, 1.8, 0.6, 1.4, 0.0, 2.0, 1.0, 0.8, 1.6][bi % 10]
        else:
            hgt = 1.6 if bi in (3, 8) else COL_H - 0.3
        if hgt <= 0:
            continue
        a0i, a1i = a0 + COL_SIZE / 2, a1 - COL_SIZE / 2
        door = DOORS.get((axis, a0, a1, c))
        ops = [(door[0], door[1], SZ, SZ + 2.2)] if door else []
        if axis == "x":
            w = single("wall", C_WIP, lambda mb, a0i=a0i, a1i=a1i, c=c, hgt=hgt, ops=ops: wall(mb, a0i, a1i, c - 0.1, c + 0.1, SZ, SZ + hgt, ops),
                       zone="in_progress", height_m=hgt, complete=hgt >= COL_H - 0.3)
        else:
            w = single("wall", C_WIP, lambda mb, a0i=a0i, a1i=a1i, c=c, hgt=hgt, ops=ops: wall(mb, c - 0.1, c + 0.1, a0i, a1i, SZ, SZ + hgt, ops),
                       zone="in_progress", height_m=hgt, complete=hgt >= COL_H - 0.3)
if STAGE == 3:  # ring beam on top of the columns
    def _beams(mb):
        zt = SZ + COL_H
        for (axis, a0, a1, c) in bays:
            if axis == "x":
                mb.box_mm(a0, a1, c - 0.15, c + 0.15, zt - 0.4, zt, M["concrete_new"])
            else:
                mb.box_mm(c - 0.15, c + 0.15, a0, a1, zt - 0.4, zt, M["concrete_new"])
    single("beam", C_WIP, _beams, zone="in_progress")


def scaffold(mb, x0, x1, y0, y1, z0, lifts=3, lift_h=1.5, bay=2.0):
    """Tube-and-plank scaffold occupying a rectangle; long axis = the longer side."""
    along_x = (x1 - x0) >= (y1 - y0)
    L = (x1 - x0) if along_x else (y1 - y0)
    n = max(1, round(L / bay))
    H = lifts * lift_h + 1.0
    r = 0.024

    def P(a, b, z):  # a along length, b across (0 or 1)
        return (x0 + a, y0 + b * (y1 - y0), z) if along_x else (x0 + b * (x1 - x0), y0 + a, z)
    for i in range(n + 1):
        a = i * L / n
        for b in (0, 1):
            mb.pipe(P(a, b, z0), P(a, b, z0 + H), r, M["scaffold_pipe"])
            mb.box((0.15, 0.15, 0.02), P(a, b, z0 + 0.01), M["steel"])  # base plate
        for k in range(1, lifts + 1):
            mb.pipe(P(a, 0, z0 + k * lift_h), P(a, 1, z0 + k * lift_h), r, M["scaffold_pipe"])  # transom
    for k in range(1, lifts + 1):
        z = z0 + k * lift_h
        for b in (0, 1):
            mb.pipe(P(0, b, z), P(L, b, z), r, M["scaffold_pipe"])  # ledgers
        mb.pipe(P(0, 1, z + 1.0), P(L, 1, z + 1.0), r, M["scaffold_pipe"])  # guard rail (outer)
        if True:  # planks on every lift
            w = (y1 - y0) if along_x else (x1 - x0)
            for p in range(4):  # 4 planks across the width
                b0 = (p + 0.5) / 4
                c0, c1 = P(0.05, b0, z + 0.05), P(L - 0.05, b0, z + 0.05)
                sz = (L - 0.1, w / 4 - 0.02, 0.04) if along_x else (w / 4 - 0.02, L - 0.1, 0.04)
                mb.box(sz, ((c0[0] + c1[0]) / 2, (c0[1] + c1[1]) / 2, z + 0.05), M["wood"])
    for i in range(n):  # diagonal face bracing
        mb.pipe(P(i * L / n, 1, z0 + 0.2), P((i + 1) * L / n, 1, z0 + H - 0.5), r, M["scaffold_pipe"])


if STAGE >= 2:
    single("scaffold", C_WIP, lambda mb: scaffold(mb, 21.0, 32.0, 23.05, 24.3, SZ), zone="in_progress", col="box")
    single("scaffold", C_WIP, lambda mb: scaffold(mb, 32.9, 34.1, 5.2, 21.2, SZ), zone="in_progress", col="box")

# materials staged around the slab
def pallet_blocks(mb, x, y, layers=4):
    mb.box((1.2, 1.0, 0.14), (x, y, 0.07), M["wood"])
    mb.box((1.15, 0.95, 0.2 * layers), (x, y, 0.14 + 0.1 * layers), M["block"])


for (x, y) in [(22.0, 26.6), (23.6, 26.6), (25.2, 26.6), (23.5, 19.0)]:
    z = SZ if 19.5 < x < 34.2 and 3.5 < y < 24.5 else 0.0
    single("pallet", C_WIP, lambda mb, x=x, y=y: pallet_blocks(mb, x, y, rng.choice([3, 4, 5])), origin=(x, y, 0),
           zone="in_progress", static=False, mass=1100).location.z = z
# cement bags on a pallet
single("pallet", C_WIP, lambda mb: mb.box((1.2, 1.0, 0.14), (27.4, 26.6, 0.07), M["wood"]), zone="in_progress", static=False, mass=25)
for i in range(6):
    lx, ly, lz = 27.4 + (i % 2 - 0.5) * 0.5, 26.6 + ((i // 2) % 3 - 1) * 0.3, 0.14 + 0.06
    single("cement_bag", C_WIP, lambda mb, lx=lx, ly=ly, lz=lz: mb.box((0.48, 0.3, 0.12), (lx, ly, lz), M["cement_bag"], rot=(0, 0, rng.uniform(-0.1, 0.1))),
           zone="in_progress", static=False, mass=50)
for i in range(3):
    lx, ly = 27.2 + i * 0.3, 26.5 + rng.uniform(-0.15, 0.15)
    single("cement_bag", C_WIP, lambda mb, lx=lx, ly=ly: mb.box((0.48, 0.3, 0.12), (lx, ly, 0.38), M["cement_bag"], rot=(0, 0, 1.4 + rng.uniform(-0.2, 0.2))),
           zone="in_progress", static=False, mass=50)
# loose blocks + timber
for i in range(5):
    single("block", C_WIP, lambda mb: mb.box((0.4, 0.2, 0.2), (rng.uniform(21, 25), rng.uniform(5.5, 9), SZ + 0.1), M["block"], rot=(0, 0, rng.uniform(0, 3))),
           zone="in_progress", static=False, mass=17)
single("timber", C_WIP, lambda mb: [mb.box((3.0, 0.1, 0.05), (29.0, 26.9 + k * 0.12, 0.025 + (k % 2) * 0.05), M["wood"]) for k in range(6)],
       zone="in_progress", static=False, mass=60)
# cutting / drilling station (dust source)
CUT = (30.2, 8.0)
single("cutting_station", C_WIP, lambda mb: (
    mb.box((1.2, 0.7, 0.05), (CUT[0], CUT[1], SZ + 0.85), M["steel"]),
    [mb.pipe((CUT[0] + dx, CUT[1] + dy, SZ), (CUT[0] + dx, CUT[1] + dy, SZ + 0.83), 0.025, M["dark"]) for dx in (-0.5, 0.5) for dy in (-0.3, 0.3)],
    mb.cyl(0.18, 0.02, (CUT[0] + 0.2, CUT[1], SZ + 0.98), M["steel"], rot=(math.pi / 2, 0, 0), seg=24),
    mb.box((0.4, 0.25, 0.15), (CUT[0] - 0.2, CUT[1], SZ + 0.95), M["orange"]),
    [mb.box((0.4, 0.2, 0.2), (CUT[0] + rng.uniform(-1, 1), CUT[1] + rng.uniform(-1, 1), SZ + 0.1), M["block"], rot=(0, 0, rng.uniform(0, 3))) for _ in range(6)]),
    zone="in_progress", activity="block_cutting_drilling")
# debris pile (PM10 source)
DEB = (29.5, 27.2)


def _debris(mb):
    r = bmesh.ops.create_icosphere(mb.bm, subdivisions=3, radius=1.0, matrix=_mx((DEB[0], DEB[1], 0), (0, 0, 0), (2.4, 1.5, 0.9)))
    for v in r["verts"]:
        if v.co.z < 0.01:
            v.co.z = -0.05  # flatten the bottom
        else:
            v.co += v.normal * 0.35 * noise.noise(v.co * 1.3)
            v.co.z = max(v.co.z, 0.0)
    mb._tag(r["verts"], M["dirt"])
    for _ in range(14):
        mb.box((rng.uniform(0.2, 0.6), rng.uniform(0.15, 0.4), rng.uniform(0.1, 0.25)),
               (DEB[0] + rng.uniform(-2.2, 2.2), DEB[1] + rng.uniform(-1.3, 1.3), rng.uniform(0.1, 0.7)),
               rng.choice([M["concrete"], M["block"]]), rot=(rng.uniform(0, 1), rng.uniform(0, 1), rng.uniform(0, 3)))
    for _ in range(5):
        a = (DEB[0] + rng.uniform(-1.5, 1.5), DEB[1] + rng.uniform(-0.8, 0.8), 0.3)
        mb.pipe(a, (a[0] + rng.uniform(-0.8, 0.8), a[1] + rng.uniform(-0.8, 0.8), rng.uniform(0.4, 1.1)), 0.012, M["rebar"], seg=6)


single("debris", C_WIP, _debris, zone="in_progress", col="hull")

# puddles & mud patches (thin ground patches with their own friction)
for (x, y, rx, ry) in [(18.4, 8.0, 1.4, 0.9), (34.6, 26.2, 1.0, 0.7), (6.0, 15.2, 1.6, 1.0), (12.5, 9.5, 0.8, 0.6)]:
    single("puddle", C_WIP if x > 17 else C_COM, lambda mb, x=x, y=y, rx=rx, ry=ry: mb.cyl(1.0, 0.012, (x, y, 0.006), M["water"], seg=28) and
           [setattr(v, "co", Vector((x + (v.co.x - x) * rx, y + (v.co.y - y) * ry, v.co.z))) for v in mb.bm.verts],
           surface="water", zone="in_progress" if x > 17 else "site")
for (x, y, rx, ry) in [(37.8, 23.5, 3.0, 2.2), (35.3, 12.5, 0.9, 3.0), (3.5, 15.0, 3.0, 2.0)]:
    single("mud", C_WIP if x > 17 else C_COM, lambda mb, x=x, y=y, rx=rx, ry=ry: mb.cyl(1.0, 0.02, (x, y, 0.004), M["mud"], seg=28) and
           [setattr(v, "co", Vector((x + (v.co.x - x) * rx * (1 + 0.15 * noise.noise(v.co)), y + (v.co.y - y) * ry, v.co.z))) for v in mb.bm.verts],
           surface="mud", zone="in_progress" if x > 17 else "site")

# excavator (blocky), parked north of the trench facing -y
EXC = (37.8, 22.5)


def _excavator(mb):
    for s in (-1, 1):  # tracks
        mb.box((3.6, 0.6, 0.8), (0, s * 1.05, 0.4), M["rubber"])
        mb.box((3.0, 0.4, 0.3), (0, s * 1.05, 0.45), M["dark"])
    mb.box((2.4, 1.6, 0.35), (0, 0, 0.95), M["dark"])  # undercarriage/slew ring
    mb.box((2.9, 2.4, 1.0), (-0.3, 0, 1.6), M["yellow"])  # upper structure
    mb.box((0.8, 2.3, 1.0), (-1.75, 0, 1.55), M["dark"])  # counterweight
    mb.box((1.0, 0.95, 1.5), (0.7, 0.68, 2.85), M["yellow"])  # cab
    mb.box((0.04, 0.85, 1.0), (1.21, 0.68, 2.95), M["glass"])
    mb.box((0.9, 0.04, 0.9), (0.7, 1.16, 2.95), M["glass"])
    mb.pipe((-1.0, -0.8, 2.1), (-1.0, -0.8, 3.0), 0.06, M["dark"])  # exhaust
    mb.pipe((1.0, -0.2, 1.9), (3.2, -0.2, 3.6), 0.2, M["yellow"], seg=6)  # boom
    mb.pipe((3.2, -0.2, 3.6), (4.6, -0.2, 1.2), 0.15, M["yellow"], seg=6)  # stick
    mb.box((0.8, 0.9, 0.7), (4.6, -0.2, 0.55), M["dark"], rot=(0, 0.4, 0))  # bucket resting on ground
    mb.pipe((1.2, 0.15, 1.7), (2.7, 0.15, 3.1), 0.07, M["steel"])  # hydraulics


exc = single("excavator", C_WIP, _excavator, col="hull", zone="in_progress", mass=21000.0, static=True, note="parked")
exc.location = (EXC[0], EXC[1], 0)
exc.rotation_euler.z = -math.pi / 2

# generator (CO2 + noise source)
GEN = (17.6, 6.0)


def _gen(mb):
    mb.box((2.6, 1.2, 0.15), (0, 0, 0.075), M["dark"])
    mb.box((2.4, 1.1, 1.3), (0, 0, 0.8), M["yellow"])
    mb.box((2.42, 0.6, 0.6), (0.2, 0, 0.9), M["dark"])  # louvres
    mb.pipe((-0.9, 0.3, 1.45), (-0.9, 0.3, 2.0), 0.06, M["dark"])
    mb.pipe((-1.25, 0.0, 0.5), (-2.2, 0.0, 0.02), 0.04, M["rubber"])  # cable


g = single("generator", C_COM, _gen, zone="site", mass=1800.0)
g.location = (GEN[0], GEN[1], 0)
g.rotation_euler.z = math.pi / 2

# site cabin
CAB = (6.0, 4.0)


def _cabin(mb):
    for dx in (-2.5, 2.5):
        for dy in (-0.9, 0.9):
            mb.box((0.4, 0.4, 0.3), (dx, dy, 0.15), M["block"])
    mb.box((6.0, 2.5, 2.5), (0, 0, 1.55), M["cabin"])
    mb.box((6.2, 2.7, 0.12), (0, 0, 2.86), M["white"])
    mb.box((0.9, 0.05, 2.0), (1.6, 1.26, 1.3), M["white"])  # door
    for x in (-1.8, -0.2):
        mb.box((1.2, 0.05, 0.9), (x, 1.26, 1.9), M["glass"])
    mb.box((0.05, 1.2, 0.9), (-3.01, 0, 1.9), M["glass"])
    mb.box((1.0, 0.8, 0.3), (1.6, 1.7, 0.15), M["steel"])  # step


cab = single("cabin", C_COM, _cabin, zone="site")
cab.location = (CAB[0], CAB[1], 0)

# floodlight towers
TOWERS = [((2.5, 11.0), (14.0, 15.0)), ((18.0, 1.5), (27.0, 13.0)), ((38.5, 28.5), (28.0, 16.0))]
for (px, py), (tx, ty) in TOWERS:
    yaw = math.atan2(ty - py, tx - px)

    def _tower(mb, px=px, py=py, yaw=yaw):
        mb.box((1.6, 1.6, 0.6), (px, py, 0.3), M["concrete"])
        mb.cyl(0.12, 8.0, (px, py, 4.6), M["steel"], r2=0.08)
        mb.box((2.0, 0.15, 0.15), (px, py, 8.6), M["dark"], rot=(0, 0, yaw + math.pi / 2))
        for k in (-0.6, 0.6):
            hx, hy = px + k * math.cos(yaw + math.pi / 2), py + k * math.sin(yaw + math.pi / 2)
            mb.box((0.25, 0.7, 0.5), (hx, hy, 8.6), M["dark"], rot=(0, 0.5, yaw))
            mb.box((0.03, 0.6, 0.42), (hx + 0.13 * math.cos(yaw), hy + 0.13 * math.sin(yaw), 8.55), M["lamp"], rot=(0, 0.5, yaw))
    t = single("floodlight", C_COM, _tower, zone="site")
    t["aim"] = [tx, ty, 0.0]
    ld = bpy.data.lights.new(t.name + "_spot", "SPOT")
    ld.energy = 0.0  # off by default; render.py sets night values
    ld.spot_size = math.radians(80)
    ld.spot_blend = 0.4
    ld.color = (1.0, 0.93, 0.82)
    lo = bpy.data.objects.new(t.name + "_spot", ld)
    lo.location = (px + 0.3 * math.cos(yaw), py + 0.3 * math.sin(yaw), 8.5)
    d = Vector((tx, ty, 0)) - Vector(lo.location)
    lo.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()
    C_COM.objects.link(lo)

# workers (low-poly figures; static for now)
WORKERS = [(29.4, 6.9, 2.5, SZ), (23.0, 25.3, -1.2, 0.0), (35.7, 17.4, 0.4, 0.0), (8.8, 6.8, -1.0, 0.0)]


def _worker(mb, rgb_vest=M["orange"]):
    for s in (-0.1, 0.1):
        mb.cyl(0.075, 0.85, (0, s, 0.425), M["denim"], seg=8)
        mb.box((0.26, 0.11, 0.08), (0.05, s, 0.04), M["rubber"])
    mb.cyl(0.19, 0.6, (0, 0, 1.15), rgb_vest, seg=10)
    mb.sphere(0.19, (0, 0, 1.45), rgb_vest, scale=(1, 1, 0.5), seg=10, rings=5)
    for s in (-0.25, 0.25):
        mb.pipe((0, s, 1.42), (0.08, s * 1.05, 0.9), 0.06, M["denim"], seg=6)
    mb.sphere(0.11, (0, 0, 1.63), M["skin"], seg=10, rings=6)
    mb.sphere(0.135, (0, 0, 1.68), M["helmet"], scale=(1.05, 1, 0.75), seg=12, rings=6)


for (x, y, yaw, z) in WORKERS:
    zone = "in_progress" if x > 19 else "site"
    w = single("worker", C_WIP if x > 19 else C_COM, _worker, zone=zone, col="box", height_m=1.78, dynamic_agent=True,
               note="person: treat as dynamic obstacle in nav")
    w.location = (x, y, z)
    w.rotation_euler.z = yaw

# traffic cones & barriers
CONES = [(36.1, 5.6), (36.1, 16.4), (37.9, 5.6), (37.9, 16.4), (19.6, 7.4), (17.3, 8.9), (35.8, 25.2), (35.8, 27.2)]
for (x, y) in CONES:
    c = single("cone", C_WIP, lambda mb: (mb.box((0.38, 0.38, 0.03), (0, 0, 0.015), M["rubber"]),
                                          mb.cyl(0.15, 0.68, (0, 0, 0.37), M["orange"], r2=0.025, seg=16),
                                          mb.cyl(0.11, 0.12, (0, 0, 0.32), M["white"], r2=0.085, seg=16)),
               zone="in_progress", static=False, mass=3.0)
    c.location = (x, y, 0)
BARRIERS = [(36.1, 7.8, math.pi / 2), (36.1, 14.0, math.pi / 2), (37.9, 7.8, math.pi / 2), (37.9, 14.0, math.pi / 2),
            (17.9, 18.0, math.pi / 2), (17.9, 26.0, math.pi / 2)]
for (x, y, yaw) in BARRIERS:
    b = single("barrier", C_WIP if x > 30 else C_DONE, lambda mb: (mb.box((2.0, 0.4, 0.5), (0, 0, 0.25), M["red"]),
                                                               mb.box((1.0, 0.36, 0.42), (0, 0, 0.6), M["white"]),
                                                               mb.box((2.0, 0.3, 0.12), (0, 0, 0.88), M["red"])),
               zone="in_progress" if x > 30 else "completed", static=False, mass=45.0)
    b.location = (x, y, 0)
    b.rotation_euler.z = yaw

# ----------------------------------------------------------------------------- outside reference zone
RX0, RX1, RY0, RY1 = REF_ZONE


def _ref_marker(mb):
    for x in [RX0 + i * (RX1 - RX0) / 4 for i in range(5)]:
        for y in (RY0, RY1):
            mb.cyl(0.04, 1.0, (x, y, 0.5), M["white"], seg=8)
    for y in [RY0 + i * (RY1 - RY0) / 5 for i in range(6)]:
        for x in (RX0, RX1):
            mb.cyl(0.04, 1.0, (x, y, 0.5), M["white"], seg=8)
    for (a, b) in [((RX0, RY0), (RX1, RY0)), ((RX1, RY0), (RX1, RY1)), ((RX1, RY1), (RX0, RY1)), ((RX0, RY1), (RX0, RY0))]:
        mb.pipe((a[0], a[1], 0.9), (b[0], b[1], 0.9), 0.012, M["orange"], seg=6)


single("ref_boundary", C_REF, _ref_marker, zone="reference", col="none")
STATION = (-14.0, 21.5)
single("air_station", C_REF, lambda mb: (
    mb.box((1.2, 1.2, 0.1), (STATION[0], STATION[1], 0.05), M["concrete"]),
    mb.pipe((STATION[0], STATION[1], 0.1), (STATION[0], STATION[1], 3.0), 0.04, M["steel"]),
    mb.box((0.5, 0.35, 0.6), (STATION[0], STATION[1] - 0.25, 1.4), M["white"]),
    mb.box((0.8, 0.05, 0.5), (STATION[0], STATION[1], 3.1), M["dark"], rot=(0.6, 0, 0))),
    zone="reference", note="fixed reference air-quality monitor (baseline)")
for _ in range(14):  # trees beyond the reference zone
    x, y = rng.uniform(-45, -25), rng.uniform(-15, 45)
    h = rng.uniform(4, 7)
    single("tree", C_REF, lambda mb, x=x, y=y, h=h: (mb.cyl(0.15, h * 0.45, (x, y, h * 0.225), M["bark"], seg=8),
                                                     mb.sphere(h * 0.3, (x, y, h * 0.65), M["foliage"], scale=(1, 1, 1.2), seg=10, rings=7)),
           zone="reference", col="hull")

# ----------------------------------------------------------------------------- environmental sources
BACKGROUND = {"reference": {"PM2.5": 35.0, "PM10": 70.0, "CO2": 420.0, "noise_dB": 48.0, "O2_pct": 20.9},
              "site": {"PM2.5": 55.0, "PM10": 120.0, "CO2": 450.0, "noise_dB": 62.0, "O2_pct": 20.9}}
EMITTERS = [
    # id, type, position, emission (peak increment at source, in the type's units), sigma (m), attached object
    ("src_pm25_cutting_01", "PM2.5", (CUT[0], CUT[1], SZ + 1.0), 400.0, 4.0, "cutting_station_01"),
    ("src_pm10_cutting_01", "PM10", (CUT[0], CUT[1], SZ + 1.0), 900.0, 3.5, "cutting_station_01"),
    ("src_noise_cutting_01", "noise_dB", (CUT[0], CUT[1], SZ + 1.0), 100.0, 6.0, "cutting_station_01"),
    ("src_pm10_debris_01", "PM10", (DEB[0], DEB[1], 0.8), 500.0, 5.0, "debris_01"),
    ("src_pm25_debris_01", "PM2.5", (DEB[0], DEB[1], 0.8), 120.0, 5.0, "debris_01"),
    ("src_co2_generator_01", "CO2", (GEN[0], GEN[1], 2.0), 1500.0, 3.0, "generator_01"),
    ("src_noise_generator_01", "noise_dB", (GEN[0], GEN[1], 1.0), 95.0, 8.0, "generator_01"),
    ("src_co2_excavator_01", "CO2", (EXC[0], EXC[1], 3.0), 900.0, 4.0, "excavator_01"),
    ("src_noise_excavator_01", "noise_dB", (EXC[0], EXC[1], 1.5), 90.0, 7.0, "excavator_01"),
    ("src_pm10_excavator_01", "PM10", (EXC[0] - 1.0, EXC[1] - 4.0, 0.5), 250.0, 4.0, "excavator_01"),
    ("src_o2_trench_01", "O2_pct", ((TX0 + TX1) / 2, (TY0 + TY1) / 2, -0.3), -0.6, 1.5, "trench_01"),
]
SRC_COLOR = {"PM2.5": (0.9, 0.4, 0.1, 1), "PM10": (0.6, 0.4, 0.2, 1), "CO2": (0.6, 0.2, 0.8, 1), "noise_dB": (0.2, 0.5, 0.9, 1), "O2_pct": (0.1, 0.8, 0.8, 1)}
C_SRC = coll("env_sources")
for (sid, stype, pos, rate, sigma, attached) in EMITTERS:
    e = bpy.data.objects.new(sid, None)
    e.empty_display_type = "SPHERE"
    e.empty_display_size = sigma
    e.location = pos
    e["source_type"], e["emission"], e["sigma_m"], e["attached_to"] = stype, rate, sigma, attached
    C_SRC.objects.link(e)

# ----------------------------------------------------------------------------- patrol waypoints
WAYPOINTS = [
    ("wp_01", (1.6, 15.0, 0.014), 0, "site entrance / gate (start, facing into site)"),
    ("wp_02", (9.0, 17.8, 0.02), 90, "completed zone apron, front door"),
    ("wp_03", (16.0, 18.6, 0.02), 90, "completed zone, foot of finished staircase"),
    ("wp_04", (16.4, 14.2, 0.0), 0, "ramp approach (in-progress zone)"),
    ("wp_05", (23.5, 13.5, SZ), 0, "on slab inside column grid"),
    ("wp_06", (27.0, 7.5, SZ), -90, "near cutting / drilling area"),
    ("wp_07", (29.5, 1.8, 0.0), 0, "below the south steps"),
    ("wp_08", (35.1, 3.0, 0.0), 90, "trench south end"),
    ("wp_09", (35.1, 10.95, 0.014), 90, "trench edge by steel road plate (mud)"),
    ("wp_10", (35.2, 19.5, 0.0), 90, "corridor beside parked excavator"),
    ("wp_11", (33.0, 25.4, 0.0), 180, "debris pile / material store"),
    ("wp_12", (-12.0, 15.0, 0.0), 180, "outside reference zone (baseline air quality)"),
]
C_WP = coll("waypoints")
for (wid, pos, yaw, desc) in WAYPOINTS:
    e = bpy.data.objects.new(wid, None)
    e.empty_display_type = "SINGLE_ARROW"
    e.empty_display_size = 1.0
    e.location = pos
    e.rotation_euler = (math.pi / 2, 0, math.radians(yaw) + math.pi / 2)  # arrow points along heading
    e["yaw_deg"], e["description"] = yaw, desc
    C_WP.objects.link(e)

# ----------------------------------------------------------------------------- collision proxies
C_COL = coll("collision")
bpy.context.view_layer.update()
proxies = []
for src in [o for c in (C_COM, C_DONE, C_WIP, C_REF) for o in c.objects if o.type == "MESH"]:
    kind = src.get("col_type", "box")
    if kind == "none":
        continue
    bm = bmesh.new()
    if kind == "box":
        bb = [Vector(v) for v in src.bound_box]
        mn = Vector([min(v[i] for v in bb) for i in range(3)])
        mx = Vector([max(v[i] for v in bb) for i in range(3)])
        bmesh.ops.create_cube(bm, size=1.0, matrix=Matrix.Translation((mn + mx) / 2) @ Matrix.Diagonal((*(mx - mn), 1)))
    else:
        if kind == "hull":
            for v in src.data.vertices:
                bm.verts.new(v.co)
            hull = bmesh.ops.convex_hull(bm, input=bm.verts)
            bmesh.ops.delete(bm, geom=list({g for g in hull["geom_interior"] + hull["geom_unused"] if isinstance(g, bmesh.types.BMVert)}), context="VERTS")
        else:
            bm.from_mesh(src.data)
    me = bpy.data.meshes.new(src.name + "_col")
    bm.to_mesh(me)
    bm.free()
    ob = bpy.data.objects.new(src.name + "_col", me)
    ob.matrix_world = src.matrix_world.copy()
    ob.display_type = "WIRE"
    ob.hide_render = True
    for k in ("sem_class", "zone", "static", "mass_kg", "surface", "mu", "traversability"):
        if k in src:
            ob[k] = src[k]
    ob["proxy_of"], ob["col_type"] = src.name, kind
    C_COL.objects.link(ob)
    proxies.append(ob)

# ----------------------------------------------------------------------------- robot
go2_info = None
if ADD_GO2:
    import go2_import
    wp = WAYPOINTS[0]
    root = go2_import.build_go2(coll("go2"), location=wp[1], yaw_deg=wp[2])
    go2_info = {"root": root.name, "position": list(wp[1]), "yaw_deg": wp[2], "base_height_m": round(root["base_height_m"], 4),
                "source": "google-deepmind/mujoco_menagerie unitree_go2 (BSD-3), keyframe 'home'"}

# ----------------------------------------------------------------------------- world, lights, render defaults
world = bpy.data.worlds.get("World") or bpy.data.worlds.new("World")
scene.world = world
try:
    world.use_nodes = True
except Exception:
    pass
wnt = world.node_tree
for n in list(wnt.nodes):
    wnt.nodes.remove(n)
wout, wbg = wnt.nodes.new("ShaderNodeOutputWorld"), wnt.nodes.new("ShaderNodeBackground")
hdr = os.path.join(TEXDIR, "sky.hdr")
if USE_TEXTURES and os.path.exists(hdr):
    env = wnt.nodes.new("ShaderNodeTexEnvironment")
    env.image = bpy.data.images.load(hdr, check_existing=True)
    wnt.links.new(env.outputs[0], wbg.inputs["Color"])
else:
    sky = wnt.nodes.new("ShaderNodeTexSky")
    wnt.links.new(sky.outputs[0], wbg.inputs["Color"])
wbg.inputs["Strength"].default_value = 0.8
wbg.name = "BG"
wnt.links.new(wbg.outputs[0], wout.inputs["Surface"])
sun_d = bpy.data.lights.new("sun", "SUN")
sun_d.energy = 3.5
sun_d.angle = math.radians(1.5)
sun = bpy.data.objects.new("sun", sun_d)
sun.rotation_euler = (math.radians(45), 0, math.radians(-35))
scene.collection.objects.link(sun)

scene.render.engine = "BLENDER_EEVEE"
scene.render.resolution_x, scene.render.resolution_y = 1920, 1080

# ----------------------------------------------------------------------------- metadata json
def bbox_world(o):
    pts = [o.matrix_world @ Vector(c) for c in o.bound_box]
    return [[round(min(p[i] for p in pts), 3) for i in range(3)], [round(max(p[i] for p in pts), 3) for i in range(3)]]


objects = []
for c in (C_COM, C_DONE, C_WIP, C_REF):
    for o in c.objects:
        if o.type != "MESH":
            continue
        d = {"name": o.name, "class": o["sem_class"], "zone": o["zone"], "collection": c.name,
             "static": bool(o["static"]), "bbox": bbox_world(o), "collision": (o.name + "_col") if o.get("col_type") != "none" else None}
        for k in ("mass_kg", "surface", "mu", "traversability", "height_m", "complete", "grid_id", "slope_deg", "hazard"):
            if k in o:
                d[k] = o[k] if not hasattr(o[k], "to_list") else o[k].to_list()
        objects.append(d)

meta = {
    "site": {"name": "go2_construction_sim", "stage": STAGE, "units": "metres, Z up, yaw in degrees CCW from +x",
             "extent": {"x": [0, SITE_X], "y": [0, SITE_Y]}, "gate": {"x": 0.0, "y": list(GATE_Y)}, "seed": SEED},
    "zones": {
        "completed": {"bbox_xy": [[2.0, 17.0], [17.6, 29.2]], "collection": "zone_completed"},
        "in_progress": {"bbox_xy": [[17.6, 2.0], [40.0, 30.0]], "collection": "zone_in_progress"},
        "reference": {"bbox_xy": [[RX0, RY0], [RX1, RY1]], "collection": "zone_reference", "outside_fence": True},
        "yard": {"bbox_xy": [[0.0, 0.0], [17.6, 17.0]], "collection": "site_common"},
    },
    "surfaces": {k: dict(v, note="starting estimate; tune against real Go2 foot slip") for k, v in SURFACES.items()},
    "traversability_labels": ["traversable", "traversable_caution", "difficult", "non_traversable"],
    "environment": {
        "model": "value(p) = background[zone(p)] + sum_i emission_i * exp(-|p - pos_i|^2 / (2 sigma_i^2)); "
                 "for noise_dB combine as 10*log10(sum 10^(L/10)) instead of adding",
        "units": {"PM2.5": "ug/m3", "PM10": "ug/m3", "CO2": "ppm", "noise_dB": "dBA", "O2_pct": "% vol"},
        "background": BACKGROUND,
        "emitters": [{"id": s, "type": t, "position": [round(v, 3) for v in p], "emission": r, "sigma_m": sg, "attached_to": a}
                     for (s, t, p, r, sg, a) in EMITTERS],
        "note": "Not physically simulated; for a fake-sensor ROS 2 node. Emission values are illustrative.",
    },
    "waypoints": [{"id": w, "position": list(p), "yaw_deg": y, "description": d} for (w, p, y, d) in WAYPOINTS],
    "route_display": {"order": [w[0] for w in WAYPOINTS[:11]] + ["via", "wp_01", "wp_12", "wp_01"],
                      "via": [[33.0, 25.3, 0.0], [18.8, 25.3, 0.0], [18.6, 16.4, 0.0]],
                      "note": "Drawing order of the patrol loop: back to the gate along open ground, then out to the reference zone and back."},
    "robot": go2_info,
    "objects": objects,
}
suffix = f"_stage{STAGE}"
with open(os.path.join(HERE, f"site_metadata{suffix}.json"), "w") as f:
    json.dump(meta, f, indent=1)
if STAGE == 2:
    with open(os.path.join(HERE, "site_metadata.json"), "w") as f:
        json.dump(meta, f, indent=1)

bpy.ops.wm.save_as_mainfile(filepath=os.path.join(HERE, f"construction_site{suffix}.blend"))
print(f"SITE_OK stage={STAGE} objects={len(objects)} proxies={len(proxies)} emitters={len(EMITTERS)} waypoints={len(WAYPOINTS)}")
