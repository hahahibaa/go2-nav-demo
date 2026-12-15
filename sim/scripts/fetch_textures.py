"""Download a small set of CC0 1k textures + one HDRI from Poly Haven (polyhaven.com).
Run with any Python 3:  python scripts/fetch_textures.py
Re-running skips files that already exist."""
import json, os, sys, urllib.request
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "assets", "polyhaven")
TEX = {  # material key -> Poly Haven asset id
    "concrete": "concrete_floor_worn_001", "concrete_alt": "brushed_concrete",
    "gravel": "gravel", "mud": "brown_mud_02", "grass": "sparse_grass",
    "wood": "brown_planks_05", "block": "concrete_block_wall", "steel": "metal_plate",
    "dirt": "dirt",
}
HDRI = ["kloofendal_48d_partly_cloudy_puresky", "citrus_orchard_road_puresky", "farm_field_puresky"]
MAPS = {"diff": ["Diffuse"], "nor": ["nor_gl"], "rough": ["Rough", "arm"]}
UA = {"User-Agent": "go2-construction-sim/0.1"}
def get(url):
    return urllib.request.urlopen(urllib.request.Request(url, headers=UA), timeout=60).read()
os.makedirs(OUT, exist_ok=True)
manifest = {}
for key, aid in TEX.items():
    try:
        files = json.loads(get(f"https://api.polyhaven.com/files/{aid}"))
    except Exception as e:
        print("skip", aid, e); continue
    manifest[key] = {"asset": aid}
    for short, cands in MAPS.items():
        for c in cands:
            if c in files and "1k" in files[c]:
                url = files[c]["1k"]["jpg"]["url"]
                fn = os.path.join(OUT, f"{key}_{short}.jpg")
                if not os.path.exists(fn):
                    open(fn, "wb").write(get(url))
                manifest[key][short] = os.path.basename(fn)
                break
    print("ok", key, aid, manifest[key])
for hid in HDRI:
    try:
        files = json.loads(get(f"https://api.polyhaven.com/files/{hid}"))
        url = files["hdri"]["2k"]["hdr"]["url"]
        fn = os.path.join(OUT, "sky.hdr")
        if not os.path.exists(fn):
            open(fn, "wb").write(get(url))
        manifest["hdri"] = {"asset": hid, "file": "sky.hdr"}
        print("ok hdri", hid); break
    except Exception as e:
        print("skip hdri", hid, e)
json.dump(manifest, open(os.path.join(OUT, "manifest.json"), "w"), indent=2)
