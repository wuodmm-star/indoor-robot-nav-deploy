"use strict";
// 操作区几何小工具（网页各页面共用）：区域格式规整 / 合不合格 / 文字描述 / 发给网页服务的格式 / 画图顶点。
// 区域三种写法：140 = [x0, x1, y0, y1]（正框）；59 = [中心x, 中心y, 长, 宽, 角度(弧度)]（斜框）；多边形 [[x, y], ...]（≥ 3 点）。
// 11-06（59 车）用户："会生成的路线的部分删掉"、"现在运行的点巡逻途径点为主"：原来这里的多区顺序扫控制器、圈数、按车道切剩余区域、起始角都删了，
// 巡逻只按保存到机器人的巡逻路径点走（/trash/mission）。
(function (root) {
  const ZONE_MIN = 0.5, ZONE_MAX = 60.0;     // 同网页服务 zoneSet 的边长限制
  const wrap = a => Math.atan2(Math.sin(a), Math.cos(a));
  const isPoly = z => Array.isArray(z) && z.length >= 3 && z.every(p => Array.isArray(p) && p.length === 2 && p.every(Number.isFinite));
  function polyBBox(P) { const X = P.map(p => p[0]), Y = P.map(p => p[1]); return [Math.min(...X), Math.max(...X), Math.min(...Y), Math.max(...Y)]; }
  function inPoly(P, x, y) {   // 射线法
    let r = false;
    for (let i = 0, j = P.length - 1; i < P.length; j = i++) {
      const [xi, yi] = P[i], [xj, yj] = P[j];
      if ((yi > y) !== (yj > y) && x < xi + (y - yi) * (xj - xi) / (yj - yi)) r = !r;
    }
    return r;
  }
  function polyCrosses(P) {    // 不相邻的两条边交叉（拖角拖过了对面的边）
    const n = P.length, cr = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    for (let i = 0; i < n; i++) for (let k = i + 2; k < n; k++) {
      if (i === 0 && k === n - 1) continue;
      const a = P[i], b = P[(i + 1) % n], c = P[k], d = P[(k + 1) % n];
      if ((cr(c, d, a) > 0) !== (cr(c, d, b) > 0) && (cr(a, b, c) > 0) !== (cr(a, b, d) > 0)) return true;
    }
    return false;
  }
  function normZone(z) {
    if (isPoly(z)) return z.map(p => [p[0], p[1]]);
    if (!Array.isArray(z) || !z.every(Number.isFinite)) return null;
    if (z.length === 4) { const r = [Math.min(z[0], z[1]), Math.max(z[0], z[1]), Math.min(z[2], z[3]), Math.max(z[2], z[3])];
                          return r[1] > r[0] && r[3] > r[2] ? r : null; }
    if (z.length === 5) return z[2] > 0 && z[3] > 0 ? [z[0], z[1], z[2], z[3], wrap(z[4])] : null;
    return null;
  }
  function toQ(z) {
    const n = normZone(z);
    if (!n) return null;
    if (isPoly(n)) {
      let best = -1, a = 0;
      n.forEach((p, i) => { const q = n[(i + 1) % n.length], L = Math.hypot(q[0] - p[0], q[1] - p[1]);
                            if (L > best + 1e-9) { best = L; a = Math.atan2(q[1] - p[1], q[0] - p[0]); } });
      const c = Math.cos(a), s = Math.sin(a), U = n.map(p => c * p[0] + s * p[1]), V = n.map(p => -s * p[0] + c * p[1]);
      const u0 = Math.min(...U), u1 = Math.max(...U), v0 = Math.min(...V), v1 = Math.max(...V), um = (u0 + u1) / 2, vm = (v0 + v1) / 2;
      return { cx: c * um - s * vm, cy: s * um + c * vm, w: u1 - u0, h: v1 - v0, yaw: a, four: false, poly: n };
    }
    return n.length === 4 ? { cx: (n[0] + n[1]) / 2, cy: (n[2] + n[3]) / 2, w: n[1] - n[0], h: n[3] - n[2], yaw: 0, four: true }
                          : { cx: n[0], cy: n[1], w: n[2], h: n[3], yaw: n[4], four: false };
  }
  const toMap = (Q, u, v) => { const c = Math.cos(Q.yaw), s = Math.sin(Q.yaw); return [Q.cx + c * u - s * v, Q.cy + s * u + c * v]; };
  function rectProblem(z) {   // "" = 能用
    const Q = toQ(z);
    if (!Q) return "不是有效的区域";
    if (Q.poly) {   // 同网页服务 poly_problem + 外接正框边长
      const P = Q.poly, n = P.length;
      if (n < 3 || n > 40) return "多边形要 3~40 个点";
      let A = 0; P.forEach((p, i) => { const q = P[(i + 1) % n]; A += p[0] * q[1] - q[0] * p[1]; });
      if (polyCrosses(P)) return "多边形的边交叉了（拖角时别拖过对面的边）";   // 先查交叉：交叉的"蝴蝶结"两半面积正负抵消
      if (Math.abs(A) / 2 < 0.25) return "多边形太小（面积不到 0.25 平方米）";
      const b = polyBBox(P), dx = b[1] - b[0], dy = b[3] - b[2];
      return dx >= ZONE_MIN && dx <= ZONE_MAX && dy >= ZONE_MIN && dy <= ZONE_MAX ? ""
        : `外接框边长要 ${ZONE_MIN}~${ZONE_MAX} 米（现在 ${dx.toFixed(2)} × ${dy.toFixed(2)} 米）`;
    }
    return Q.w >= ZONE_MIN && Q.w <= ZONE_MAX && Q.h >= ZONE_MIN && Q.h <= ZONE_MAX ? ""
      : `边长要 ${ZONE_MIN}~${ZONE_MAX} 米（现在 ${Q.w.toFixed(2)} × ${Q.h.toFixed(2)} 米）`;
  }
  const normRect = normZone;   // 旧名字（index.html 在用）
  function fmtRect(z) {
    const n = normZone(z);
    if (!n) return "（无效区域）";
    if (isPoly(n)) { const b = polyBBox(n); return `多边形 ${n.length} 个点（外接 x ${b[0].toFixed(2)}~${b[1].toFixed(2)}、y ${b[2].toFixed(2)}~${b[3].toFixed(2)}，${(b[1] - b[0]).toFixed(1)} × ${(b[3] - b[2]).toFixed(1)} m）`; }
    if (n.length === 4) return `x ${n[0].toFixed(2)}~${n[1].toFixed(2)}、y ${n[2].toFixed(2)}~${n[3].toFixed(2)}（${(n[1] - n[0]).toFixed(1)} × ${(n[3] - n[2]).toFixed(1)} m）`;
    return `中心 (${n[0].toFixed(2)}, ${n[1].toFixed(2)})、${n[2].toFixed(1)} × ${n[3].toFixed(1)} m、${(n[4] * 57.2958).toFixed(0)}°`;
  }
  function zoneBody(z) {   // POST /api/zone 的内容：多边形带外接正框 zone + 顶点 poly（网页服务 zoneSet）；矩形照旧只有 zone
    const n = normZone(z);
    return n && isPoly(n) ? { zone: polyBBox(n), poly: n } : { zone: z };
  }
  function zonePoints(z) {   // 画图用的顶点（矩形 4 个角，逆时针）
    const n = normZone(z);
    if (!n) return [];
    if (isPoly(n)) return n;
    if (n.length === 4) return [[n[0], n[2]], [n[1], n[2]], [n[1], n[3]], [n[0], n[3]]];
    const Q = toQ(n); return [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([a, b]) => toMap(Q, a * Q.w / 2, b * Q.h / 2));
  }

  const FWZones = { normZone, normRect, rectProblem, fmtRect, isPoly, inPoly, polyBBox, zoneBody, zonePoints };
  if (typeof module !== "undefined" && module.exports) module.exports = FWZones; else root.FWZones = FWZones;
})(typeof window !== "undefined" ? window : globalThis);
