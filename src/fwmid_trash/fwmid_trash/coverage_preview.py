#!/usr/bin/env python3
"""操作区多边形小工具（外接框 / 点在区内 / 点到边界距离）。
11-06（59 车）用户："会生成的路线的部分删掉"——原来这里的覆盖路线生成（车道、圆弧掉头、相机视野排道、预览节点）已删除，
巡逻只按网页上点的巡逻路径点走；只留下操作区判断还在用的这 3 个函数。
"""
import math

import numpy as np


def poly_bbox(poly):
    xs, ys = [p[0] for p in poly], [p[1] for p in poly]
    return [min(xs), max(xs), min(ys), max(ys)]


def poly_contains(poly, X, Y):
    """点在多边形内（射线法）；X、Y 可以是标量或 numpy 数组"""
    X, Y = np.asarray(X, float), np.asarray(Y, float)
    inside = np.zeros(np.broadcast(X, Y).shape, bool)
    for i in range(len(poly)):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % len(poly)]
        if y1 == y2:
            continue
        inside ^= ((y1 > Y) != (y2 > Y)) & (X < x1 + (Y - y1) * (x2 - x1) / (y2 - y1))
    return inside


def poly_dist(poly, x, y):
    """点到多边形边界的最短距离"""
    d = float("inf")
    for i in range(len(poly)):
        (ax, ay), (bx, by) = poly[i], poly[(i + 1) % len(poly)]
        vx, vy = bx - ax, by - ay
        L2 = vx * vx + vy * vy
        t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((x - ax) * vx + (y - ay) * vy) / L2))
        d = min(d, math.hypot(x - ax - t * vx, y - ay - t * vy))
    return d
