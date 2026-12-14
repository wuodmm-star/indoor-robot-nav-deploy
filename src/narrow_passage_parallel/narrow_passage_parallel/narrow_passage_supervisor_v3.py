"""Local-only temporal, holonomic planning, mode, and recovery components.

This module emits candidate poses/twists for bench testing. It is not wired to
the robot ROS graph or a production cmd_vel topic.
"""

from dataclasses import dataclass
from typing import Optional
import math

import numpy as np

# 既支持作为 ROS 包内的模块运行（相对导入），也支持作为独立脚本/测试运行（同目录绝对导入）
if __package__:
    from .narrow_passage_core_v3 import GateConfig, GateResult, detect_narrow_gate
else:
    from narrow_passage_core_v3 import GateConfig, GateResult, detect_narrow_gate


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class TemporalBoundaryFilter:
    """Exponential smoother for registered gate centerlines.

    Safety status is never smoothed. A missing/unsafe/stale observation resets
    the path so an old favorable boundary cannot remain executable.
    """

    def __init__(self, alpha: float = 0.35, max_gap_s: float = 0.50,
                 samples: int = 25):
        if not 0.0 < alpha <= 1.0 or samples < 2:
            raise ValueError("alpha must be in (0,1] and samples >= 2")
        self.alpha = alpha
        self.max_gap_s = max_gap_s
        self.samples = samples
        self._path: Optional[np.ndarray] = None
        self._stamp: Optional[float] = None

    def reset(self) -> None:
        self._path = None
        self._stamp = None

    def update(self, centerline: Optional[np.ndarray], stamp_s: float,
               safety_ok: bool = True) -> Optional[np.ndarray]:
        if centerline is None or not safety_ok:
            self.reset()
            return None
        points = np.asarray(centerline, dtype=float)
        if points.ndim != 2 or points.shape[1] < 2 or len(points) < 2:
            raise ValueError("points must be an N x D array with N >= 2 and D >= 2")
        u = np.linspace(0.0, 1.0, self.samples)
        current = np.column_stack([np.interp(u, np.linspace(0, 1, len(points)), points[:, k])
                                   for k in range(points.shape[1])])
        if (self._path is None or self._stamp is None or
                self._path.shape != current.shape or stamp_s <= self._stamp or
                stamp_s - self._stamp > self.max_gap_s):
            filtered = current
        else:
            filtered = (1.0 - self.alpha) * self._path + self.alpha * current
            filtered[0], filtered[-1] = current[0], current[-1]
        self._path, self._stamp = filtered.copy(), float(stamp_s)
        return filtered.copy()

    def update_boundaries(self, left: Optional[np.ndarray], right: Optional[np.ndarray],
                          stamp_s: float, safety_ok: bool = True
                          ) -> Optional[tuple[np.ndarray, np.ndarray]]:
        """Smooth both observed edges with the same temporal weights."""
        if left is None or right is None or not safety_ok:
            self.reset()
            return None
        left, right = np.asarray(left, dtype=float), np.asarray(right, dtype=float)
        if left.ndim != 2 or right.ndim != 2 or left.shape[1] != 2 or right.shape[1] != 2:
            raise ValueError("left and right boundaries must be N x 2")
        # Build corresponding left/right samples along normalized path length.
        count = max(len(left), len(right))
        u = np.linspace(0.0, 1.0, count)
        l = np.column_stack([np.interp(u, np.linspace(0, 1, len(left)), left[:, k])
                             for k in range(2)])
        r = np.column_stack([np.interp(u, np.linspace(0, 1, len(right)), right[:, k])
                             for k in range(2)])
        joined = np.column_stack((l, r))
        filtered = self.update(joined, stamp_s, safety_ok)
        return filtered[:, :2], filtered[:, 2:]


@dataclass
class HolonomicWaypoint:
    x: float
    y: float
    yaw: float
    t: float
    phase: str
    vx: float
    vy: float
    omega: float


class Holonomic4D4TPlanner:
    """Plan an SE(2)+time passage using independent forward/lateral/yaw DOFs.

    Lateral centering happens at the staging pose with vx=0. Translation down
    the passage follows the measured centerline and does not use yaw to steer.
    """

    def __init__(self, max_forward: float = 0.18, max_lateral: float = 0.10,
                 max_yaw_rate: float = 0.20, staging_distance: float = 0.45,
                 dt: float = 0.10):
        self.max_forward = max_forward
        self.max_lateral = max_lateral
        self.max_yaw_rate = max_yaw_rate
        self.staging_distance = staging_distance
        self.dt = dt

    def plan(self, centerline: np.ndarray, *, start_x: float = 0.0, start_y: float = 0.0,
             start_yaw: float = 0.0, max_points: int = 160) -> list[HolonomicWaypoint]:
        line = np.asarray(centerline, dtype=float)
        if line.ndim != 2 or line.shape[1] != 2 or len(line) < 2:
            raise ValueError("centerline must be N x 2")
        axis = line[-1] - line[0]
        length = float(np.linalg.norm(axis))
        if length <= 1e-6:
            raise ValueError("centerline length must be positive")
        axis /= length
        normal = np.array([-axis[1], axis[0]])
        gate_yaw = math.atan2(axis[1], axis[0])
        # Keep the full footprint's circumscribed radius plus 0.10 m margin
        # behind the opening while yaw is aligned at the staging pose.
        footprint_radius = math.hypot(0.35, 0.30)
        staging = max(self.staging_distance, footprint_radius + 0.10)
        stage_center = line[0] - axis * staging
        start = np.array([start_x, start_y], dtype=float)
        cross_track = float(np.dot(start - line[0], normal))
        stage_pose = stage_center + normal * cross_track
        out: list[HolonomicWaypoint] = []
        t = 0.0

        def add(x, y, yaw, phase, vx, vy, omega):
            nonlocal t
            out.append(HolonomicWaypoint(float(x), float(y), float(yaw), t,
                                         phase, float(vx), float(vy), float(omega)))
            t += self.dt

        # Reach the staging pose in the open approach area. Commands are
        # holonomic body-frame velocities; robot yaw remains fixed.
        delta_stage = stage_pose - start
        body_dx = delta_stage[0] * math.cos(start_yaw) + delta_stage[1] * math.sin(start_yaw)
        body_dy = -delta_stage[0] * math.sin(start_yaw) + delta_stage[1] * math.cos(start_yaw)
        n = max(1,
                int(math.ceil(abs(body_dx) / max(self.max_forward * self.dt, 1e-6))),
                int(math.ceil(abs(body_dy) / max(self.max_lateral * self.dt, 1e-6))))
        for i in range(1, n + 1):
            pose_next = start + delta_stage * i / n
            delta = delta_stage / n / self.dt
            vx_body = delta[0] * math.cos(start_yaw) + delta[1] * math.sin(start_yaw)
            vy_body = -delta[0] * math.sin(start_yaw) + delta[1] * math.cos(start_yaw)
            add(pose_next[0], pose_next[1], start_yaw, "STAGE_APPROACH",
                vx_body, vy_body, 0.0)

        # Reorient while stationary at the staging point, then sidestep with
        # vx=0 in the gate-aligned frame. This avoids a differential arc through
        # the jambs and applies the robot's lateral DOF before the crossing.
        yaw = float(start_yaw)
        err = _wrap(gate_yaw - yaw)
        n = max(1, int(math.ceil(abs(err) / max(self.max_yaw_rate * self.dt, 1e-6))))
        for i in range(1, n + 1):
            yaw_next = start_yaw + err * i / n
            omega = float(np.clip(_wrap(yaw_next - yaw) / self.dt,
                                  -self.max_yaw_rate, self.max_yaw_rate))
            add(stage_pose[0], stage_pose[1], _wrap(yaw_next), "YAW_ALIGN", 0.0, 0.0, omega)
            yaw = yaw_next

        # Use pure lateral motion to center before entering the opening.
        lateral_delta = stage_center - stage_pose
        lateral_distance = float(np.linalg.norm(lateral_delta))
        n = max(1, int(math.ceil(lateral_distance / max(self.max_lateral * self.dt, 1e-6))))
        for i in range(1, n + 1):
            pose_next = stage_pose + lateral_delta * i / n
            delta = lateral_delta / n / self.dt
            vx_body = float(np.dot(delta, axis))
            vy_body = float(np.dot(delta, normal))
            add(pose_next[0], pose_next[1], gate_yaw, "LATERAL_ALIGN",
                vx_body, vy_body, 0.0)

        # Include the staging-to-opening approach segment so the sampled 4D
        # setpoints stay velocity-bounded and never jump from the staging pose
        # directly onto the first detected gate point.
        route = np.vstack((stage_center, line))
        segment = np.linalg.norm(np.diff(route, axis=0), axis=1)
        arc = np.concatenate(([0.0], np.cumsum(segment)))
        total = float(arc[-1])
        if total <= 1e-6:
            raise ValueError("centerline length must be positive")
        count = min(max_points, max(2, int(math.ceil(total / (self.max_forward*self.dt)))))
        for s in np.linspace(0.0, total, count)[1:]:
            x = float(np.interp(s, arc, route[:, 0]))
            y = float(np.interp(s, arc, route[:, 1]))
            ds = total / (count - 1)
            vx = min(self.max_forward, ds / self.dt)
            add(x, y, gate_yaw, "FORWARD_CROSS", vx, 0.0, 0.0)
        return out


class NarrowModeHysteresis:
    """Frame-count hysteresis around narrow-gate entry/exit thresholds."""

    NORMAL = "NORMAL"
    NARROW = "NARROW_GATE"

    def __init__(self, enter_frames: int = 3, exit_frames: int = 5,
                 confidence_enter: float = 0.65, width_hysteresis: float = 0.05):
        self.enter_frames = enter_frames
        self.exit_frames = exit_frames
        self.confidence_enter = confidence_enter
        self.width_hysteresis = width_hysteresis
        self.mode = self.NORMAL
        self._enter_count = 0
        self._exit_count = 0

    def update(self, *, active: bool, width_m: float, required_width_m: float,
               confidence: float, status: str) -> str:
        if self.mode == self.NORMAL:
            eligible = (active and status not in ("NO_GATE", "WAITING_MAP_OR_LIDAR")
                        and confidence >= self.confidence_enter
                        and width_m >= required_width_m + self.width_hysteresis)
            self._enter_count = self._enter_count + 1 if eligible else 0
            if self._enter_count >= self.enter_frames:
                self.mode, self._exit_count = self.NARROW, 0
        else:
            # Keep narrow behavior around the threshold; safety BLOCKED and
            # GLASS_UNCERTAIN statuses remain hard stops independent of mode.
            keep = active and width_m >= required_width_m - self.width_hysteresis
            self._exit_count = 0 if keep else self._exit_count + 1
            if self._exit_count >= self.exit_frames:
                self.mode, self._enter_count = self.NORMAL, 0
        return self.mode


@dataclass
class RecoveryCommand:
    state: str
    vx: float = 0.0
    vy: float = 0.0
    omega: float = 0.0
    duration_s: float = 0.0


class FailureRecovery:
    """Bounded stop -> tiny in-place correction -> guarded reverse recovery."""

    STOP = "STOP"
    MICRO_ADJUST = "MICRO_ADJUST"
    REVERSE = "REVERSE"
    RETRY = "RETRY"
    ABORT = "ABORT"

    def __init__(self, max_retries: int = 2):
        self.max_retries = max_retries
        self.retries = 0
        self.state: Optional[str] = None

    def trigger(self) -> None:
        self.state = self.STOP

    def step(self, *, action_complete: bool = False,
             backward_corridor_clear: bool = False) -> RecoveryCommand:
        if self.state is None:
            return RecoveryCommand(self.RETRY)
        if self.state == self.STOP:
            self.state = self.MICRO_ADJUST
            return RecoveryCommand(self.STOP)
        if self.state == self.MICRO_ADJUST:
            if action_complete:
                if not backward_corridor_clear:
                    self.state = self.ABORT
                else:
                    self.state = self.REVERSE
                    return RecoveryCommand(self.REVERSE, vx=-0.08, duration_s=0.50)
            else:
                return RecoveryCommand(self.MICRO_ADJUST, vy=0.04, duration_s=0.25)
        if self.state == self.REVERSE:
            if action_complete:
                self.retries += 1
                self.state = self.RETRY if self.retries <= self.max_retries else self.ABORT
            else:
                if not backward_corridor_clear:
                    self.state = self.ABORT
                else:
                    return RecoveryCommand(self.REVERSE, vx=-0.08, duration_s=0.50)
        return RecoveryCommand(self.state)


@dataclass
class NarrowPassageV3Output:
    detection: GateResult
    mode: str
    filtered_centerline: Optional[np.ndarray]
    motion_plan: list[HolonomicWaypoint]
    execution_ready: bool


class NarrowPassageV3:
    """Glue the glass precheck, geometry, temporal path, mode, and planner.

    This remains a pure local algorithm interface. A ROS adapter may call it
    with registered grids and localization data, but this class publishes no
    ROS messages and sends no motion commands.
    """

    def __init__(self, config: GateConfig = GateConfig()):
        self.config = config
        self.boundary_filter = TemporalBoundaryFilter()
        self.mode_latch = NarrowModeHysteresis()
        self.planner = Holonomic4D4TPlanner()
        self.recovery = FailureRecovery()

    def trigger_failure_recovery(self) -> None:
        self.recovery.trigger()

    def recovery_step(self, *, action_complete: bool = False,
                      backward_corridor_clear: bool = False) -> RecoveryCommand:
        """Advance bounded recovery; caller must validate the reverse corridor."""
        return self.recovery.step(action_complete=action_complete,
                                  backward_corridor_clear=backward_corridor_clear)

    def update(self, static_occupancy: np.ndarray, raw_lidar_obstacles: np.ndarray,
               *, stamp_s: float, speed_mps: float = 0.0,
               glass_region_mask: Optional[np.ndarray] = None,
               glass_open_verified: bool = False,
               glass_confidence: float = 0.0,
               glass_verifier_fresh: bool = False,
               confirmed_lidar_obstacles: Optional[np.ndarray] = None,
               start_x: float = 0.0, start_y: float = 0.0,
               start_yaw: float = 0.0) -> NarrowPassageV3Output:
        result = detect_narrow_gate(
            static_occupancy, raw_lidar_obstacles, self.config,
            confirmed_lidar_obstacles=confirmed_lidar_obstacles,
            glass_region_mask=glass_region_mask,
            glass_open_verified=glass_open_verified,
            glass_confidence=glass_confidence,
            glass_verifier_fresh=glass_verifier_fresh,
            speed_mps=speed_mps,
        )
        required = self.config.footprint_width + 2.0 * result.effective_margin_m
        mode = self.mode_latch.update(
            active=result.active, width_m=result.width_m,
            required_width_m=required, confidence=result.confidence,
            status=result.status,
        )
        safe = result.status == "PASSABLE" and result.passable
        edges = self.boundary_filter.update_boundaries(
            result.left_boundary, result.right_boundary, stamp_s, safe
        )
        if edges is None:
            filtered = None
        else:
            result.left_boundary, result.right_boundary = edges
            filtered = 0.5 * (result.left_boundary + result.right_boundary)
            result.centerline = filtered
        plan = []
        if safe and filtered is not None:
            plan = self.planner.plan(filtered, start_x=start_x,
                                     start_y=start_y, start_yaw=start_yaw)
        return NarrowPassageV3Output(
            detection=result, mode=mode, filtered_centerline=filtered,
            motion_plan=plan,
            execution_ready=(mode == NarrowModeHysteresis.NARROW and safe),
        )
