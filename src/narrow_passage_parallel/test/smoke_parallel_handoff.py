"""ROS smoke test for command-source selection in a private test domain."""
import rclpy
from geometry_msgs.msg import PoseStamped, Twist, Vector3
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import Bool, String


class Smoke(Node):
    def __init__(self):
        super().__init__('parallel_handoff_smoke')
        self.pubs = {
            'nav': self.create_publisher(Twist, '/cmd_vel_nav2', 10),
            'status': self.create_publisher(String, '/narrow_passage/status', 10),
            'active': self.create_publisher(Bool, '/narrow_passage/active', 10),
            'width': self.create_publisher(String, '/narrow_passage/width', 10),
            'staging': self.create_publisher(Bool, '/narrow_passage/staging_reached', 10),
            'exit': self.create_publisher(Bool, '/narrow_passage/exit_clear', 10),
            'reset': self.create_publisher(Bool, '/narrow_passage/reset', 10),
            'path': self.create_publisher(Path, '/narrow_passage/reference_path', 10),
        }
        self.mode, self.cmd, self.modes = '', Twist(), []
        self.create_subscription(String, '/narrow_passage/control_mode',
                                 self.on_mode, 10)
        self.create_subscription(Twist, '/cmd_vel', lambda m: setattr(self, 'cmd', m), 10)
        self.phase, self.start = 0, self.get_clock().now()
        self.create_timer(0.05, self.tick)

    def publish_common(self, status, active, staging=False, exit_clear=False, reset=False):
        nav = Twist()
        nav.linear = Vector3(x=0.12)
        self.pubs['nav'].publish(nav)
        self.pubs['status'].publish(String(data=status))
        self.pubs['active'].publish(Bool(data=active))
        self.pubs['width'].publish(String(data='1.000 m'))
        self.pubs['staging'].publish(Bool(data=staging))
        self.pubs['exit'].publish(Bool(data=exit_clear))
        self.pubs['reset'].publish(Bool(data=reset))

    def make_path(self):
        msg = Path(); msg.header.frame_id = 'base_link'
        for x in (0.4, 0.8, 1.2):
            p = PoseStamped(); p.header = msg.header
            p.pose.position.x, p.pose.position.y = x, 0.20
            p.pose.orientation.w = 1.0
            msg.poses.append(p)
        return msg

    def on_mode(self, msg):
        self.mode = msg.data
        if not self.modes or self.modes[-1] != msg.data:
            self.modes.append(msg.data)

    def tick(self):
        elapsed = (self.get_clock().now() - self.start).nanoseconds * 1e-9
        if self.phase == 0:
            self.publish_common('NO_GATE', False, reset=True)
            if elapsed > 0.7:
                if self.mode != 'NORMAL_LOCAL' or abs(self.cmd.linear.x - 0.12) > 0.01:
                    self.fail(f'normal forwarding failed: mode={self.mode}, vx={self.cmd.linear.x}')
                    return
                self.next_phase()
        elif self.phase == 1:
            self.publish_common('PASSABLE', True)
            if elapsed > 0.5:
                if self.mode != 'APPROACHING_NARROW':
                    self.fail(f'Nav2 approach state missing: {self.mode}'); return
                self.next_phase()
        elif self.phase == 2:
            self.publish_common('PASSABLE', True, staging=True)
            self.pubs['path'].publish(self.make_path())
            if elapsed > 0.8:
                if self.mode != 'NARROW_TAKEOVER':
                    self.fail(f'narrow takeover not entered: {self.mode}'); return
                if abs(self.cmd.linear.x) > 0.01 or self.cmd.linear.y < 0.08:
                    self.fail(f'narrow command was not selected: vx={self.cmd.linear.x}, vy={self.cmd.linear.y}')
                    return
                self.next_phase()
        elif self.phase == 3:
            self.publish_common('BLOCKED', True, staging=True)
            self.pubs['path'].publish(self.make_path())
            if elapsed > 0.35:
                if self.mode != 'BLOCKED_HOLD' or abs(self.cmd.linear.x) > 1e-4 or abs(self.cmd.linear.y) > 1e-4:
                    self.fail(f'blocked did not hard-stop: mode={self.mode}, cmd={self.cmd}')
                    return
                self.next_phase()
        elif self.phase == 4:
            self.publish_common('PASSABLE', True, staging=True, reset=True)
            self.pubs['path'].publish(self.make_path())
            if elapsed > 0.5:
                if self.mode != 'NARROW_TAKEOVER':
                    self.fail(f'narrow control did not resume after explicit reset: {self.mode}')
                    return
                self.next_phase()
        elif self.phase == 5:
            self.publish_common('PASSABLE', False, exit_clear=True)
            if 0.05 < elapsed < 0.12:
                if self.mode != 'VERIFYING_EXIT' or abs(self.cmd.linear.x) > 1e-4 or abs(self.cmd.linear.y) > 1e-4:
                    self.fail(f'exit verification did not hold: mode={self.mode}, cmd={self.cmd}')
                    return
            if elapsed > 0.5:
                if self.mode != 'NORMAL_LOCAL' or abs(self.cmd.linear.x - 0.12) > 0.01:
                    self.fail(f'Nav2 control was not restored after exit: mode={self.mode}, vx={self.cmd.linear.x}, modes={self.modes}')
                    return
                self.get_logger().info('PASS: Nav2 -> staging -> narrow lateral takeover -> blocked stop -> verified Nav2 return')
                rclpy.shutdown()

    def next_phase(self):
        self.phase += 1
        self.start = self.get_clock().now()

    def fail(self, message):
        self.get_logger().error('FAIL: ' + message)
        rclpy.shutdown()


def main():
    rclpy.init()
    node = Smoke()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
