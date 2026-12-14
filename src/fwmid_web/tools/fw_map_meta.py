#!/usr/bin/env python3
"""建图目录（~/maps/new_*）存完图后：写 map_meta.json（尺寸、分辨率、空地面积、3D 点数）+ site_thumb.png（手机网页缩略图）。
  fw_map_meta.py <目录>          （2026-11-01 手机网页建图；fw_map.sh save 调它）"""
import json
import os
import sys
import time

import cv2
import numpy as np


def pcd_points(p):
    try:
        with open(p, "rb") as f:
            for _ in range(15):
                ln = f.readline().decode("ascii", "replace").strip()
                if ln.startswith("POINTS"):
                    return int(ln.split()[1])
    except (OSError, ValueError, IndexError):
        pass
    return None


def main(d):
    d = os.path.abspath(os.path.expanduser(d))
    meta = {"dir": os.path.basename(d), "t": round(time.time(), 1)}
    ypath, pgm = os.path.join(d, "site.yaml"), os.path.join(d, "site.pgm")
    if os.path.isfile(ypath) and os.path.isfile(pgm):
        y = {}
        for ln in open(ypath, encoding="utf-8"):
            if ":" in ln:
                k, v = ln.split(":", 1)
                y[k.strip()] = v.strip()
        res = float(y.get("resolution", "0.05"))
        org = [float(v) for v in y.get("origin", "[0,0,0]").strip("[] ").split(",")[:2]]
        img = cv2.imread(pgm, cv2.IMREAD_GRAYSCALE)
        if img is not None:
            h, w = img.shape
            free, occ = int((img >= 250).sum()), int((img <= 50).sum())
            meta.update(w=w, h=h, res=res, origin=org, size_m=[round(w * res, 1), round(h * res, 1)],
                        free_m2=round(free * res * res, 1), occupied_cells=occ)
            rgba = np.zeros((h, w, 4), np.uint8)
            rgba[img >= 250] = (245, 245, 245, 255)
            rgba[img <= 50] = (40, 40, 40, 255)
            unk = (img > 50) & (img < 250)
            rgba[unk] = (170, 170, 170, 60)
            ys, xs = np.where(img >= 250)
            if len(xs):                                   # 缩略图只截有图的那块（四周留 1 m）
                pad = int(1.0 / res)
                x0, x1 = max(0, xs.min() - pad), min(w, xs.max() + pad + 1)
                y0, y1 = max(0, ys.min() - pad), min(h, ys.max() + pad + 1)
                rgba = rgba[y0:y1, x0:x1]
            k = 480.0 / max(rgba.shape[:2])
            if k < 1:
                rgba = cv2.resize(rgba, (max(1, int(rgba.shape[1] * k)), max(1, int(rgba.shape[0] * k))), interpolation=cv2.INTER_AREA)
            cv2.imwrite(os.path.join(d, "site_thumb.png"), cv2.cvtColor(rgba, cv2.COLOR_RGBA2BGRA))
    meta["points_3d"] = pcd_points(os.path.join(d, "site_3d.pcd"))
    meta["has2d"] = os.path.isfile(pgm) and os.path.isfile(ypath)
    meta["has3d"] = os.path.isfile(os.path.join(d, "site_3d.pcd"))
    tmp = os.path.join(d, "map_meta.json.tmp")
    json.dump(meta, open(tmp, "w", encoding="utf-8"), ensure_ascii=False)
    os.replace(tmp, os.path.join(d, "map_meta.json"))
    print(json.dumps(meta, ensure_ascii=False))


if __name__ == "__main__":
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(2)
    main(sys.argv[1])
