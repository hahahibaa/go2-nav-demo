import imageio, sys
from common import OUT
for n in ("lower_floor", "upper_floor", "construction_site"):
    r = imageio.get_reader(str(OUT / "videos" / f"{n}_exploration.mp4"))
    meta = r.get_meta_data()
    frames = r.count_frames()
    print(n, meta["size"], meta["fps"], frames, "frames =", round(frames / meta["fps"], 1), "s", meta.get("codec"))
    if n == "construction_site":
        for k in (60, 200):
            imageio.imwrite(str(OUT / f"vid_frame_{k}.png"), r.get_data(k))
