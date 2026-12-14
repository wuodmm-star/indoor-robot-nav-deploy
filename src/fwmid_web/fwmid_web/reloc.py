"""2D 全局重定位 + 定位可信度（2026-10-17，用户："定位错误""算法不是可以自动定位吗"）。
车上 hdl 不会自己找初始位置；试过开源的 lidarloc（三次：偏 30 cm / 偏 4 m / 车挪走后不跟）和 hdl_global_localization
（ROS2 版 hdl 一直等不到它的服务，卡在启动）都不行，所以用这个：一帧 2D 激光在 2D 导航地图上找最对得上的 (x, y, 朝向)，
打分 = 激光点到最近墙格距离的似然（exp(-d²/2σ²)）平均。先粗（0.4 m / 5°，σ 0.3 m）后细（0.1 m / 2° → 0.025 m / 0.5°，σ 0.1 m）。
10-17 本机用车上实拍 4 次：每次都唯一（第一名 0.88~0.90，第二名 0.63~0.84），发给 hdl 后激光点 74~83% 在墙 10 cm 内。"""
import math

import cv2
import numpy as np


class Reloc:
    def __init__(self, occ, res, ox, oy):
        """occ：占据栅格（bool，第 0 行 = y 最大，和 PNG 一样）"""
        self.res, self.ox, self.oy = res, ox, oy
        self.H, self.W = occ.shape
        self.dist = cv2.distanceTransform((~occ).astype(np.uint8), cv2.DIST_L2, 5) * res
        self.fine = np.exp(-self.dist ** 2 / (2 * 0.10 ** 2)).astype(np.float32)
        self.coarse = np.exp(-self.dist ** 2 / (2 * 0.30 ** 2)).astype(np.float32)
        self.free = (~occ) & (self.dist >= 0.25)

    def lookup(self, field, x, y, yaw, P):
        c, s = np.cos(yaw)[:, None], np.sin(yaw)[:, None]
        mx = x[:, None] + c * P[:, 0] - s * P[:, 1]; my = y[:, None] + s * P[:, 0] + c * P[:, 1]
        j = ((mx - self.ox) / self.res).astype(np.int32); i = self.H - 1 - ((my - self.oy) / self.res).astype(np.int32)
        ok = (i >= 0) & (i < self.H) & (j >= 0) & (j < self.W)
        v = np.zeros(mx.shape, np.float32); v[ok] = field[i[ok], j[ok]]
        return v

    def score(self, x, y, yaw, P, field=None):
        x, y, yaw = (np.atleast_1d(np.asarray(v, float)) for v in (x, y, yaw))
        return self.lookup(self.fine if field is None else field, x, y, yaw, P).mean(1)

    def health(self, x, y, yaw, P):
        """当前定位下激光点到墙的距离：(10 cm 内的比例, 中位数 m)"""
        c, s = math.cos(yaw), math.sin(yaw)
        mx = x + c * P[:, 0] - s * P[:, 1]; my = y + s * P[:, 0] + c * P[:, 1]
        j = ((mx - self.ox) / self.res).astype(np.int32); i = self.H - 1 - ((my - self.oy) / self.res).astype(np.int32)
        ok = (i >= 0) & (i < self.H) & (j >= 0) & (j < self.W)
        if not ok.any():
            return 0.0, 9.9
        d = self.dist[i[ok], j[ok]]
        return float(np.mean(d < 0.10)), float(np.median(d))

    def search(self, P):
        """P：base_link 系的激光点（N×2）。返回 [(得分, x, y, yaw), ...]（各不相同的前几名，从好到差）"""
        rng = np.random.default_rng(0)
        Pc = P[rng.choice(len(P), min(200, len(P)), replace=False)]
        Pf = P[rng.choice(len(P), min(500, len(P)), replace=False)]
        ii, jj = np.nonzero(self.free)
        sel = (ii % 8 == 0) & (jj % 8 == 0); ii, jj = ii[sel], jj[sel]
        cx = self.ox + (jj + 0.5) * self.res; cy = self.oy + (self.H - 1 - ii + 0.5) * self.res
        best = []
        for yw in np.radians(np.arange(0, 360, 5)):
            sc = np.concatenate([self.lookup(self.coarse, cx[k:k + 3000], cy[k:k + 3000], np.full(len(cx[k:k + 3000]), yw), Pc).mean(1)
                                 for k in range(0, len(cx), 3000)])
            for t in np.argsort(sc)[-6:]:
                best.append((float(sc[t]), float(cx[t]), float(cy[t]), float(yw)))
        best.sort(reverse=True)
        out = []
        for _, x0, y0, w0 in best[:60]:
            for step, half, astep, ahalf in ((0.1, 0.3, 2.0, 6.0), (0.025, 0.1, 0.5, 2.0)):
                g = np.mgrid[-half:half + 1e-6:step, -half:half + 1e-6:step, -ahalf:ahalf + 1e-6:astep].reshape(3, -1)
                xs, ys, ws = x0 + g[0], y0 + g[1], w0 + np.radians(g[2])
                s2 = self.score(xs, ys, ws, Pf); k = int(np.argmax(s2))
                x0, y0, w0 = float(xs[k]), float(ys[k]), float(ws[k])
            out.append((float(s2[k]), x0, y0, w0))
        out.sort(reverse=True)
        uniq = []
        for s_, x, y, w in out:       # 去重：1.5 m 内且朝向差 < 30° 算同一个
            if not any(math.hypot(x - a, y - b) < 1.5 and abs(math.atan2(math.sin(w - c), math.cos(w - c))) < math.radians(30) for _, a, b, c in uniq):
                uniq.append((s_, x, y, w))
        return uniq[:5]
