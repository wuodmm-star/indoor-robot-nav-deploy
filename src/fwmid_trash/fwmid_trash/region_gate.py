"""Strict target-center polygon gate, independent of robot/hardware libraries."""
import math


def validate_polygon(vertices):
    try:
        polygon = tuple(tuple(float(v) for v in p) for p in vertices)
    except (TypeError, ValueError) as exc:
        raise ValueError('outside patrol region: invalid polygon') from exc
    if len(polygon) < 3 or any(len(p) != 2 or not all(math.isfinite(v) for v in p) for p in polygon):
        raise ValueError('outside patrol region: invalid polygon')
    area = sum(a[0]*b[1]-b[0]*a[1] for a,b in zip(polygon, polygon[1:]+polygon[:1]))
    if abs(area) < 1e-10:
        raise ValueError('outside patrol region: degenerate polygon')
    return polygon


def contains(polygon, point):
    x,y = map(float, point)
    if not math.isfinite(x) or not math.isfinite(y):
        return False
    inside = False
    for (ax,ay),(bx,by) in zip(polygon, polygon[1:]+polygon[:1]):
        # Numerical boundary tolerance only; no physical margin outside the zone.
        cross = (x-ax)*(by-ay)-(y-ay)*(bx-ax)
        if abs(cross) <= 1e-10 and min(ax,bx)<=x<=max(ax,bx) and min(ay,by)<=y<=max(ay,by):
            return True
        if (ay>y)!=(by>y) and x < ax+(y-ay)*(bx-ax)/(by-ay):
            inside = not inside
    return inside


def require_inside(point, polygon):
    if polygon is not None and not contains(polygon, point):
        raise ValueError('outside patrol region: final detected target is outside strict boundary')


def filter_candidates(candidates, polygon, center_of):
    """Filter before score/hint selection; do not silently accept missing depth."""
    kept, rejected = [], []
    for item in candidates:
        try:
            point = tuple(float(v) for v in center_of(item))
            if len(point) != 2 or not all(math.isfinite(v) for v in point):
                raise ValueError("invalid center")
        except Exception:
            rejected.append((item, "boundary_unknown"))
            continue
        if contains(polygon, point):
            kept.append(item)
        else:
            rejected.append((item, "outside_patrol_region"))
    return kept, rejected
