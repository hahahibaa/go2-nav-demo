"""Overlay diagram: top-down render + zone labels, patrol route and pollution sources.

    python overlay.py [stage2]      (render.py calls this after the top-down shot)
Reads renders/05_topdown_<stage>.png, its camera json and site_metadata_<stage>.json.
"""
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle
from matplotlib.lines import Line2D
import matplotlib.patheffects as pe

HERE = os.path.dirname(os.path.abspath(__file__))
tag = sys.argv[1] if len(sys.argv) > 1 else "stage2"
img = plt.imread(os.path.join(HERE, "renders", f"05_topdown_{tag}.png"))
cam = json.load(open(os.path.join(HERE, "renders", f"05_topdown_{tag}_camera.json")))
meta = json.load(open(os.path.join(HERE, f"site_metadata_{tag}.json")))

(cx, cy), W = cam["center"], cam["ortho_scale"]
H = W * img.shape[0] / img.shape[1]
extent = [cx - W / 2, cx + W / 2, cy - H / 2, cy + H / 2]  # world metres

fig = plt.figure(figsize=(19.2, 10.8), dpi=100)
ax = fig.add_axes([0, 0, 1, 1])
ax.imshow(img, extent=extent, origin="upper")
ax.set_xlim(extent[0], extent[1])
ax.set_ylim(extent[2], extent[3])
ax.axis("off")
halo = [pe.withStroke(linewidth=4, foreground="black")]

ZONE_STYLE = {"completed": ("#2e9e5b", "COMPLETED"), "in_progress": ("#e8a317", "IN PROGRESS"),
              "reference": ("#3a7bd5", "OUTSIDE REFERENCE"), "yard": ("#9e9e9e", "YARD / ACCESS")}
for z, d in meta["zones"].items():
    (x0, y0), (x1, y1) = d["bbox_xy"]
    col, label = ZONE_STYLE.get(z, ("white", z))
    ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=True, facecolor=col, alpha=0.12, edgecolor=col, lw=3, ls="--"))
    ty, tva = (y0 + 0.5, "bottom") if z == "yard" else (y1 - 0.5, "top")
    ax.text(x0 + 0.4, ty, label, color="white", fontsize=15, fontweight="bold", va=tva, path_effects=halo)

COLORS = {"PM2.5": "#ff5a1f", "PM10": "#b5651d", "CO2": "#a64dff", "noise_dB": "#1f9bff", "O2_pct": "#00d0d0"}
for e in meta["environment"]["emitters"]:
    x, y = e["position"][:2]
    c = COLORS.get(e["type"], "white")
    ax.add_patch(Circle((x, y), e["sigma_m"], facecolor=c, alpha=0.18, edgecolor=c, lw=2))
    ax.add_patch(Circle((x, y), 0.35, color=c))

wps = meta["waypoints"]
rd = meta.get("route_display")
if rd:  # loop drawn along open ground (see site_metadata.json route_display)
    pos = {w["id"]: w["position"] for w in wps}
    pts = [p for k in rd["order"] for p in (rd["via"] if k == "via" else [pos[k]])]
else:
    pts = [w["position"] for w in wps] + [wps[0]["position"]]
xs, ys = [p[0] for p in pts], [p[1] for p in pts]
ax.plot(xs, ys, color="#00ff9c", lw=2.5, ls="-", alpha=0.95, zorder=5, path_effects=[pe.withStroke(linewidth=5, foreground="black")])
for i, w in enumerate(wps):
    x, y = w["position"][:2]
    ax.add_patch(Circle((x, y), 0.75, facecolor="#00ff9c", edgecolor="black", lw=1.5, zorder=6))
    ax.text(x, y, str(i + 1), ha="center", va="center", fontsize=9, fontweight="bold", color="black", zorder=7)
if meta.get("robot"):
    rx, ry = meta["robot"]["position"][:2]
    ax.annotate("Go2 start", (rx, ry), (rx - 6, ry - 6), color="white", fontsize=13, fontweight="bold",
                arrowprops=dict(arrowstyle="->", color="white", lw=2), path_effects=halo, zorder=8)

handles = [Line2D([], [], color="#00ff9c", lw=3, marker="o", markersize=10, markeredgecolor="black", label="patrol route (wp_01 to wp_12)")]
handles += [Line2D([], [], color=c, marker="o", lw=0, markersize=14, alpha=0.6, label=f"{k} source (circle = plume sigma)") for k, c in COLORS.items()]
leg = ax.legend(handles=handles, loc="lower left", bbox_to_anchor=(0.004, 0.075), fontsize=12, framealpha=0.85, facecolor="#202020", labelcolor="white", edgecolor="#555")
ax.text(extent[0] + 0.8, extent[3] - 0.8, f"Go2 construction-site sim | top-down | {tag} | grid in metres",
        color="white", fontsize=16, fontweight="bold", va="top", path_effects=halo)
# scale bar
sx, sy = extent[0] + 2, extent[2] + 2
ax.plot([sx, sx + 10], [sy, sy], color="white", lw=4, path_effects=halo)
ax.text(sx + 5, sy + 0.6, "10 m", color="white", ha="center", fontsize=12, fontweight="bold", path_effects=halo)
out = os.path.join(HERE, "renders", f"05_overlay_diagram_{tag}.png")
fig.savefig(out, dpi=100)
print("OVERLAY_OK", out)
