#!/usr/bin/env python3
"""把 ASCII 迷宫同时生成 Gazebo world 与 2D 占据栅格地图。

一份定义 → 两个产物，保证场景与地图严格一致（墙的位置、厚度、尺度）。

字符约定：
    #  墙
    .  通路
    S  起点（通路）
    G  目标（通路）
    N  狭道单元：通路，但在上下两侧各加一条薄墙，把 1.2 m 收到 0.85 m

用法：
    python3 maze_gen.py maze.txt --out-dir .
"""

import argparse
import json
import struct
from collections import deque
from pathlib import Path

CELL = 1.2          # 单元边长 (m)
WALL_T = 0.10       # 墙厚 (m)
WALL_H = 0.8        # 墙高 (m)
RES = 0.05          # 地图分辨率 (m/px)
NARROW_GAP = 0.85   # 狭道净宽 (m)
FREE, OCC, UNKNOWN = 254, 0, 205


def load(path):
    rows = [line.rstrip("\n") for line in Path(path).read_text().splitlines() if line.strip("\n")]
    if not rows:
        raise SystemExit("迷宫为空")
    w = len(rows[0])
    if any(len(r) != w for r in rows):
        raise SystemExit("迷宫各行列数不一致")
    return rows


def find(rows, ch):
    hits = [(r, c) for r, row in enumerate(rows) for c, v in enumerate(row) if v == ch]
    if len(hits) != 1:
        raise SystemExit(f"字符 {ch} 必须恰好出现一次，实际 {len(hits)} 次")
    return hits[0]


def reachable(rows, start, goal):
    h, w = len(rows), len(rows[0])
    seen = {start}
    queue = deque([start])
    while queue:
        r, c = queue.popleft()
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nr, nc = r + dr, c + dc
            if 0 <= nr < h and 0 <= nc < w and (nr, nc) not in seen and rows[nr][nc] in ".SGN":
                seen.add((nr, nc))
                queue.append((nr, nc))
    return goal in seen


def wall_rects(rows):
    """返回 (xmin, ymin, xmax, ymax) 轴对齐矩形，行号已翻转为 y 向上。"""
    h = len(rows)
    rects = []
    for r, row in enumerate(rows):
        y0 = (h - 1 - r) * CELL
        c = 0
        while c < len(row):
            if row[c] == "#":
                start = c
                while c < len(row) and row[c] == "#":
                    c += 1
                rects.append((start * CELL, y0, c * CELL, y0 + CELL))
            else:
                c += 1
    # 狭道：在 N 单元两侧加薄墙；走廊方向按上下/左右邻居自动判断
    for r, row in enumerate(rows):
        for c, v in enumerate(row):
            if v != "N":
                continue
            y0 = (h - 1 - r) * CELL
            strip = (CELL - NARROW_GAP) / 2.0
            x0, x1 = c * CELL, (c + 1) * CELL
            above = rows[r - 1][c] if r > 0 else "#"
            below = rows[r + 1][c] if r + 1 < h else "#"
            vertical = above in ".SGN" and below in ".SGN"
            if vertical:
                rects.append((x0, y0, x0 + strip, y0 + CELL))
                rects.append((x1 - strip, y0, x1, y0 + CELL))
            else:
                rects.append((x0, y0, x1, y0 + strip))
                rects.append((x0, y0 + CELL - strip, x1, y0 + CELL))
    return rects


def inside(x, y, rects):
    for x0, y0, x1, y1 in rects:
        if x0 <= x < x1 and y0 <= y < y1:
            return True
    return False


def cell_center(rows, rc):
    r, c = rc
    return ((c + 0.5) * CELL, (len(rows) - 1 - r + 0.5) * CELL)


def write_world(rows, rects, path, name):
    models = []
    for i, (x0, y0, x1, y1) in enumerate(rects):
        cx, cy, cz = (x0 + x1) / 2, (y0 + y1) / 2, WALL_H / 2
        sx, sy = x1 - x0, y1 - y0
        models.append(f"""    <model name="wall_{i}">
      <static>true</static>
      <pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{sx:.3f} {sy:.3f} {WALL_H:.3f}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{sx:.3f} {sy:.3f} {WALL_H:.3f}</size></box></geometry>
          <material><ambient>0.6 0.6 0.65 1</ambient><diffuse>0.6 0.6 0.65 1</diffuse></material>
        </visual>
      </link>
    </model>""")
    text = f"""<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="default">
    <physics type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
    <scene><ambient>0.7 0.7 0.7 1</ambient><background>0.9 0.9 0.95 1</background></scene>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry>
          <material><script><uri>file://media/materials/scripts/gazebo.material</uri><name>Gazebo/Grey</name></script></material>
        </visual>
      </link>
    </model>
{chr(10).join(models)}
  </world>
</sdf>
"""
    Path(path).write_text(text)
    return len(rects)


def write_pgm(rows, rects, path):
    h_cells, w_cells = len(rows), len(rows[0])
    wpx = int(round(w_cells * CELL / RES))
    hpx = int(round(h_cells * CELL / RES))
    pixels = bytearray()
    for py in range(hpx):
        y = (hpx - py - 0.5) * RES
        for px in range(wpx):
            x = (px + 0.5) * RES
            in_map = 0 <= x < w_cells * CELL and 0 <= y < h_cells * CELL
            pixels.append(OCC if inside(x, y, rects) else (FREE if in_map else UNKNOWN))
    with open(path, "wb") as f:
        f.write(f"P5\n# generated by maze_gen.py\n{wpx} {hpx}\n255\n".encode())
        f.write(bytes(pixels))
    return wpx, hpx


def write_yaml(path, map_name, wpx, hpx):
    Path(path).write_text(
        f"image: {map_name}\n"
        f"resolution: {RES}\n"
        f"origin: [0.0, 0.0, 0.0]\n"
        f"negate: 0\n"
        f"occupied_thresh: 0.65\n"
        f"free_thresh: 0.196\n"
    )
    return wpx * RES, hpx * RES


def ascii_preview(path, cols=60):
    data = Path(path).read_bytes()
    header_end = data.index(b"255\n") + 4
    body = data[header_end:]
    head = data[:header_end].split()
    w, h = int(head[-3]), int(head[-2])
    step = max(1, w // cols)
    out = []
    for y in range(0, h, step):
        out.append("".join(
            "#" if body[y * w + x] == OCC else ("." if body[y * w + x] == FREE else " ")
            for x in range(0, w, step)))
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("maze")
    ap.add_argument("--out-dir", default=".")
    ap.add_argument("--name", default="maze")
    args = ap.parse_args()

    rows = load(args.maze)
    start, goal = find(rows, "S"), find(rows, "G")
    if not reachable(rows, start, goal):
        raise SystemExit("起点到目标不可达，检查迷宫")

    rects = wall_rects(rows)
    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)

    n_walls = write_world(rows, rects, out / f"{args.name}.world", args.name)
    wpx, hpx = write_pgm(rows, rects, out / f"{args.name}.pgm")
    size_x, size_y = write_yaml(out / f"{args.name}.yaml", f"{args.name}.pgm", wpx, hpx)

    sx, sy = cell_center(rows, start)
    gx, gy = cell_center(rows, goal)
    meta = {
        "cell": CELL, "wall_thickness": WALL_T, "wall_height": WALL_H,
        "resolution": RES, "width_m": size_x, "height_m": size_y,
        "start": {"x": round(sx, 3), "y": round(sy, 3), "heading": 0.0},
        "goal": {"x": round(gx, 3), "y": round(gy, 3)},
        "cells": {"rows": len(rows), "cols": len(rows[0])},
        "wall_boxes": n_walls,
    }
    (out / f"{args.name}_meta.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False) + "\n")

    print(json.dumps(meta, indent=2, ensure_ascii=False))
    print("\n地图预览：")
    print(ascii_preview(out / f"{args.name}.pgm"))


if __name__ == "__main__":
    main()
