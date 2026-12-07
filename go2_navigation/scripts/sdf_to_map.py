#!/usr/bin/env python3
"""从 Gazebo 世界文件（SDF）直接生成 2D 占据栅格地图。

用途：场地是我们自己搭的，几何已知，没必要 SLAM 建图后再去噪。
按 world 中每个 <model> 的 pose/size/radius 光栅化，保证地图与场景严格一致。

用法：
    python3 sdf_to_map.py arena.world --out-dir . --name arena
"""

import argparse
import json
import re
from pathlib import Path
from xml.etree import ElementTree as ET

RES = 0.05
PAD = 0.5          # 地图四周留白 (m)
FREE, OCC = 254, 0


def pose_of(el):
    p = el.find("pose")
    if p is None or not p.text:
        return 0.0, 0.0, 0.0
    v = [float(x) for x in p.text.split()[:3]]
    while len(v) < 3:
        v.append(0.0)
    return v[0], v[1], v[2]


def shapes(world_xml):
    """返回 (圆列表, 矩形列表)，矩形为 (xmin, ymin, xmax, ymax)。"""
    root = ET.fromstring(world_xml)
    world = root.find("world")
    circles, rects = [], []
    for model in world.findall("model"):
        if model.find("static") is None and model.get("name") == "ground_plane":
            continue
        name = model.get("name", "?")
        if "ground" in name:
            continue
        mx, my, _ = pose_of(model)
        for link in model.findall("link"):
            for tag in ("collision", "visual"):
                for geo in link.findall(f"{tag}/geometry"):
                    box = geo.find("box")
                    if box is not None:
                        sx, sy, _ = [float(x) for x in box.find("size").text.split()[:3]]
                        rects.append((mx - sx / 2, my - sy / 2, mx + sx / 2, my + sy / 2))
                        continue
                    cyl = geo.find("cylinder")
                    if cyl is not None:
                        circles.append((mx, my, float(cyl.find("radius").text)))
                break  # 只用 collision，避免 visual 重复
            break      # 每个 model 只用第一个 link
    return circles, rects


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("world")
    ap.add_argument("--out-dir", default=".")
    ap.add_argument("--name", default="arena")
    args = ap.parse_args()

    circles, rects = shapes(Path(args.world).read_text())

    xs = [r[0] for r in rects] + [r[2] for r in rects] + [c[0] - c[2] for c in circles] + [c[0] + c[2] for c in circles]
    ys = [r[1] for r in rects] + [r[3] for r in rects] + [c[1] - c[2] for c in circles] + [c[1] + c[2] for c in circles]
    x0, x1 = min(xs) - PAD, max(xs) + PAD
    y0, y1 = min(ys) - PAD, max(ys) + PAD
    wpx = int(round((x1 - x0) / RES))
    hpx = int(round((y1 - y0) / RES))

    pixels = bytearray()
    for row in range(hpx):
        y = y0 + (hpx - row - 0.5) * RES
        for col in range(wpx):
            x = x0 + (col + 0.5) * RES
            hit = any(rx0 <= x < rx1 and ry0 <= y < ry1 for rx0, ry0, rx1, ry1 in rects) or \
                  any((x - cx) ** 2 + (y - cy) ** 2 <= r * r for cx, cy, r in circles)
            pixels.append(OCC if hit else FREE)

    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    pgm = out / f"{args.name}.pgm"
    with open(pgm, "wb") as f:
        f.write(f"P5\n# from {Path(args.world).name}\n{wpx} {hpx}\n255\n".encode())
        f.write(bytes(pixels))

    (out / f"{args.name}.yaml").write_text(
        f"image: {pgm.name}\nresolution: {RES}\norigin: [{x0:.3f}, {y0:.3f}, 0.0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"
    )

    meta = {
        "world": Path(args.world).name, "resolution": RES,
        "origin": [round(x0, 3), round(y0, 3)],
        "size_m": [round(x1 - x0, 3), round(y1 - y0, 3)],
        "pixels": [wpx, hpx],
        "boxes": len(rects), "cylinders": len(circles),
    }
    (out / f"{args.name}_map_meta.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False) + "\n")

    print(json.dumps(meta, indent=2, ensure_ascii=False))
    step = max(1, wpx // 70)
    body = bytes(pixels)
    for row in range(0, hpx, step):
        print("".join("#" if body[row * wpx + c] == OCC else "." for c in range(0, wpx, step)))


if __name__ == "__main__":
    main()
