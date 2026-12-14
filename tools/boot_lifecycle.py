"""Bounded lifecycle requests without a ROS CLI discovery daemon."""
import sys
import time

import rclpy
from rclpy.node import Node
from lifecycle_msgs.srv import ChangeState, GetState
from lifecycle_msgs.msg import Transition

rclpy.init(args=[])
node = Node('boot_lifecycle_check')
deadline = time.monotonic() + 6
def call(kind, suffix, request):
    client = node.create_client(kind, sys.argv[1].rstrip('/') + suffix)
    remaining = lambda: max(0.0, deadline - time.monotonic())
    if not client.wait_for_service(timeout_sec=remaining()):
        raise RuntimeError('service unavailable')
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=remaining())
    if not future.done() or future.result() is None:
        raise RuntimeError('service timeout')
    return future.result()

try:
    state = call(GetState, '/get_state', GetState.Request()).current_state.label
    if len(sys.argv) > 2 and sys.argv[2] == 'activate' and state == 'inactive':
        request = ChangeState.Request()
        request.transition.id = Transition.TRANSITION_ACTIVATE
        if not call(ChangeState, '/change_state', request).success:
            raise RuntimeError('activation rejected')
        state = 'active'
    print(state)
except Exception as exc:
    print('unknown')
    print(str(exc), file=sys.stderr)
    sys.exit(1)
finally:
    node.destroy_node()
    rclpy.shutdown()
