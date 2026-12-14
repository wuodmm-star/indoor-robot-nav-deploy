"""Robot-owned waypoint plan and trash queue. No ROS or motion side effects."""
import copy
import json
import math
import os
from pathlib import Path
import threading
import time
import uuid


def inside(zone, x, y):
    return zone[0] <= x <= zone[1] and zone[2] <= y <= zone[3]


def validate_plan(data):
    zone = [float(v) for v in data['zone']]
    if len(zone) != 4 or not all(math.isfinite(v) for v in zone):
        raise ValueError('区域必须是四个有限数')
    if not (.5 <= zone[1]-zone[0] <= 60 and .5 <= zone[3]-zone[2] <= 60):
        raise ValueError('区域边长须为 0.5～60 米')
    points = data.get('waypoints', [])
    if not isinstance(points, list) or not 1 <= len(points) <= 200:
        raise ValueError('请按顺序设置 1～200 个巡逻点')
    result = []
    for i, point in enumerate(points):
        if len(point) != 2:
            raise ValueError('巡逻点须为 [x, y]')
        x, y = map(float, point)
        if not all(map(math.isfinite, (x, y))) or not inside(zone, x, y):
            raise ValueError('第 %d 个巡逻点不在区域内' % (i+1))
        if result and math.hypot(x-result[-1][0], y-result[-1][1]) < .05:
            raise ValueError('相邻巡逻点至少间隔 5 cm')
        result.append([x, y])
    return dict(zone=zone, waypoints=result, enabled=True, revision=uuid.uuid4().hex)


def atomic_json(path, value):
    path = Path(path); path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_suffix('.%s.tmp' % threading.get_ident())
    temp.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False), encoding='utf-8')
    os.replace(temp, path)


class TrashQueue:
    TERMINAL = {'completed', 'failed', 'rejected', 'observed', 'cleared'}

    def __init__(self, path=None, merge_radius=.30):
        self.path, self.merge_radius = path, merge_radius
        self.lock = threading.RLock()
        self.items = []
        self.error = None
        if path:
            try:
                self.items = json.loads(Path(path).read_text())
                for item in self.items:
                    if item['status'] == 'active':
                        item.update(status='retry', reason='进程重启，等待重新定位目标')
            except (OSError, ValueError, KeyError, TypeError):
                self.items = []

    def save(self):
        if self.path:
            try:
                atomic_json(self.path, self.items); self.error = None
            except OSError as exc:
                self.error = str(exc)

    def reset(self):
        with self.lock:
            self.items = []; self.save()

    def observe(self, x, y, label, score=0., observed_only=False):
        with self.lock:
            matches = [(math.hypot(x-q['x'], y-q['y']), q) for q in self.items if q['status'] != 'cleared']
            matches = [pair for pair in matches if pair[0] <= self.merge_radius]
            if matches:
                q = min(matches, key=lambda pair: pair[0])[1]
                if q['status'] not in self.TERMINAL:
                    q.update(x=float(x), y=float(y), last_seen=time.time(), score=float(score))
                    self.save()
                return copy.deepcopy(q)
            q = dict(id=uuid.uuid4().hex[:8], x=float(x), y=float(y), label=str(label),
                     score=float(score), status='observed' if observed_only else 'pending',
                     attempts=0, reason='只看不抓' if observed_only else '等待抓取',
                     first_seen=time.time(), last_seen=time.time())
            self.items.append(q); self.save()
            return copy.deepcopy(q)

    def update(self, ident, **fields):
        with self.lock:
            for q in self.items:
                if q['id'] == ident:
                    q.update(fields); self.save(); return copy.deepcopy(q)

    def get(self, ident):
        with self.lock:
            return next((copy.deepcopy(q) for q in self.items if q['id'] == ident), None)

    def sync_candidate(self, key, candidate, task_id=None, observed_only=False):
        """Use B2's object identity, never re-merge distinct boxes by distance."""
        with self.lock:
            q = next((q for q in self.items if q['id'] == task_id or q.get('candidate_key') == key), None)
            state = 'observed' if observed_only else ('pending' if candidate.status == '待清理' else 'seen')
            if q is None:
                q = dict(id=uuid.uuid4().hex[:8], attempts=0, first_seen=candidate.first_t,
                         status=state, reason='等待抓取' if state == 'pending' else '等待再次确认')
                self.items.append(q)
            elif q['status'] == 'seen' and state == 'pending':
                q.update(status=state, reason='两次确认或同帧顺带确认')
            elif candidate.retries > q.get('candidate_retries', 0) and state == 'pending':
                q.update(status='pending', attempts=0, reason='未找到后高分重新确认，仅复活一次')
            q.update(candidate_key=key, candidate_id=candidate.id, candidate_retries=candidate.retries,
                     x=candidate.x, y=candidate.y, label=candidate.label, score=candidate.best_score,
                     hits=candidate.hits, min_hits=2, last_seen=candidate.last_t)
            self.save(); return copy.deepcopy(q)

    def nearest_live(self, x, y, radius=.30):
        with self.lock:
            choices = [(math.hypot(x-q['x'], y-q['y']), q) for q in self.items
                       if q['status'] not in self.TERMINAL]
            choices = [(d,q) for d,q in choices if d <= radius]
            return copy.deepcopy(min(choices, key=lambda pair: pair[0])[1]) if choices else None

    def near(self, x, y):
        with self.lock:
            candidates = [q for q in self.items if q['status'] != 'cleared' and math.hypot(x-q['x'], y-q['y']) <= self.merge_radius]
            return copy.deepcopy(min(candidates, key=lambda q: math.hypot(x-q['x'], y-q['y']))) if candidates else None

    def snapshot(self):
        with self.lock:
            return copy.deepcopy(self.items)

    def pending(self):
        return [q for q in self.snapshot() if q['status'] in ('pending', 'retry')]
