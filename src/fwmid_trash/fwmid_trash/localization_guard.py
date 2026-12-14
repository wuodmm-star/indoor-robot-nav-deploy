"""Typed, fail-closed localization checks shared by patrol and grasp alignment."""
import math
import rclpy.time


class LocalizationUnavailable(RuntimeError):
    pass


def fresh_transform(node, target, source='base_link', max_age=.5):
    try:
        transform=node.tf.lookup_transform(target,source,rclpy.time.Time())
    except Exception as exc:
        raise LocalizationUnavailable('%s→%s 定位不可用：%s' % (target,source,exc)) from exc
    stamp=transform.header.stamp
    age=node.get_clock().now().nanoseconds/1e9-stamp.sec-stamp.nanosec/1e9
    if not math.isfinite(age) or age < -.2 or age > max_age:
        raise LocalizationUnavailable('%s→%s 定位数据年龄 %.3f s（允许 -0.2～%.2f s）' %
                                      (target,source,age,max_age))
    v,q=transform.transform.translation,transform.transform.rotation
    if not all(math.isfinite(x) for x in (v.x,v.y,v.z,q.x,q.y,q.z,q.w)):
        raise LocalizationUnavailable('%s→%s 定位含非有限值' % (target,source))
    return transform
