"""ROS-independent handoff state machine.
横110cm。长80cm
宽容模式（2026-10-14 现场要求）
------------------------------
原来有三处"一帧不对就永久锁死"，实测被测量噪声反复打断，必须人工复位。现在：

  1. dropout_frames 默认 3 → 10（≈0.5 s @20Hz）：无论 VERIFYING 还是 NARROW_TAKEOVER，
     连续 10 帧不可过才转 BLOCKED_HOLD，中间恢复 PASSABLE 就清零。
  2. VERIFYING 也纳入容忍：接管【之前】短暂不可过只是把 pass 计数清零重来，
     不再立刻锁死（那会儿车还没动，停车没意义，锁死却要人工复位）。
  3. BLOCKED_HOLD 变成【可自动重试】：停 blocked_retry_s 秒（默认 2.0 s）后
     自动回到 APPROACHING（或 NORMAL_LOCAL），不再必须人工 /narrow_passage/reset。

安全语义仍然保留：
  * NARROW_TAKEOVER 期间出现 BLOCKED / UNCERTAIN / GLASS_UNCERTAIN / LIDAR_STALE
    （即"真危险"）依然【立刻】转 BLOCKED_HOLD，不等容忍计数；
  * BLOCKED_HOLD 期间仲裁器输出零速（command_source == "zero"），车一定停。
"""

import time


class NarrowPassageHandoff:
    NORMAL_LOCAL = "NORMAL_LOCAL"
    APPROACHING = "APPROACHING_NARROW"
    VERIFYING = "VERIFYING_PASSABILITY"
    NARROW_TAKEOVER = "NARROW_TAKEOVER"
    VERIFYING_EXIT = "VERIFYING_EXIT"
    BLOCKED_HOLD = "BLOCKED_HOLD"

    # 「没有任何可用门信息」的状态。NORMAL_LOCAL 看到这些【不能】进入 APPROACHING。
    # （修复：原来排除名单里没有 LIDAR_STALE，启动竞态会让接管锁死。）
    NO_GATE_INFO = (
        "NO_GATE",
        "WAITING_MAP_OR_LIDAR",
        "LIDAR_STALE",
        "WAITING",
        "TF_OR_MAP_UNAVAILABLE",
    )

    # 「真危险」——接管期间命中这些立刻停，不走容忍计数
    DANGER = ("BLOCKED", "UNCERTAIN", "GLASS_UNCERTAIN", "LIDAR_STALE")

    def __init__(self, required_width_m=0.70, pass_frames=5, exit_frames=5,
                 dropout_frames=20, blocked_retry_s=2.0):
        self.required_width_m = required_width_m
        self.pass_frames = pass_frames
        self.exit_frames = exit_frames
        self.dropout_frames = max(1, int(dropout_frames))
        self.blocked_retry_s = float(blocked_retry_s)
        self.state = self.NORMAL_LOCAL
        self._pass_count = 0
        self._exit_count = 0
        self._dropout_count = 0
        self._blocked_since = None

    def _enter_blocked(self, now):
        self.state = self.BLOCKED_HOLD
        self._blocked_since = now
        self._pass_count = 0
        self._dropout_count = 0

    def _leave_blocked(self, active):
        self.state = self.APPROACHING if active else self.NORMAL_LOCAL
        self._pass_count = self._exit_count = self._dropout_count = 0
        self._blocked_since = None

    def update(self, *, status, active, width_m, staging_reached=False,
               exit_clear=False, reset=False, now_s=None):
        now = time.monotonic() if now_s is None else float(now_s)

        if self.state == self.NORMAL_LOCAL:
            if active and status not in self.NO_GATE_INFO:
                self.state = self.APPROACHING
        elif self.state == self.APPROACHING:
            if staging_reached:
                self.state = self.VERIFYING
                self._pass_count = 0
                self._dropout_count = 0
        elif self.state == self.VERIFYING:
            # 宽容 ②：接管之前短暂不可过只是清零重来，不锁死
            if status in self.DANGER or status == "NO_GATE":
                self._dropout_count += 1
                self._pass_count = 0
                if self._dropout_count >= self.dropout_frames:
                    self._enter_blocked(now)
            elif active and status == "PASSABLE" and width_m >= self.required_width_m:
                self._dropout_count = 0
                self._pass_count += 1
                if self._pass_count >= self.pass_frames:
                    self.state = self.NARROW_TAKEOVER
            else:
                self._dropout_count = 0
                self._pass_count = 0
        elif self.state == self.NARROW_TAKEOVER:
            # 真危险：立刻停（不等容忍计数，安全语义不变）
            if status in self.DANGER:
                self._enter_blocked(now)
            # 只是丢了门：容忍 dropout_frames 帧
            elif status != "PASSABLE":
                self._dropout_count += 1
                if self._dropout_count >= self.dropout_frames:
                    self._enter_blocked(now)
            else:
                self._dropout_count = 0
                if exit_clear and not active:
                    self.state = self.VERIFYING_EXIT
                    self._exit_count = 0
        elif self.state == self.VERIFYING_EXIT:
            if exit_clear and not active:
                self._exit_count += 1
                if self._exit_count >= self.exit_frames:
                    self.state = self.NORMAL_LOCAL
            else:
                self.state = self.NARROW_TAKEOVER
                self._exit_count = 0
        elif self.state == self.BLOCKED_HOLD:
            # 宽容 ③：超时自动重试，不再必须人工 reset
            if reset:
                self._leave_blocked(active)
            elif (self.blocked_retry_s > 0 and self._blocked_since is not None
                  and now - self._blocked_since >= self.blocked_retry_s):
                self._leave_blocked(active)
        return self.state

    @property
    def command_source(self):
        if self.state in (self.NORMAL_LOCAL, self.APPROACHING):
            return "nav2"
        if self.state == self.NARROW_TAKEOVER:
            return "narrow"
        if self.state == self.VERIFYING:
            return "nav2"      # 宽容：接管尚未发生，别把 Nav2 掐断
        return "zero"
