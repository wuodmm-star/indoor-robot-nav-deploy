"""C++ TF 缓存的 Python 外壳（2026-10-28 降负载）：替 picker 里的 tf2_ros Buffer + TransformListener。
Python TransformListener 每条 /tf 都在 Python 里反序列化 + 走一遍多线程执行器，待命空转就占 ~15% 一个核；
这里由 fwmid_tf_cpp 的 C++ 库在自己的线程里收 /tf，Python 只在查的时候调一下（ctypes，调用期间释放 GIL）。
只实现 picker 用到的两个方法，参数和返回值同 tf2_ros.Buffer：
  lookup_transform(target, source, time, timeout=None) → TransformStamped
  transform(PointStamped, target_frame, timeout=None) → PointStamped"""
import atexit
import ctypes
import os

import rclpy.time
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
import tf2_geometry_msgs
from tf2_ros import TransformException


class CppTfError(TransformException):
    pass


class CppTfBuffer:
    def __init__(self, node_name):
        lib = ctypes.CDLL(os.path.join(get_package_prefix("fwmid_tf_cpp"), "lib", "libfwmid_tf_cpp.so"))
        lib.ctf_create.restype = ctypes.c_void_p
        lib.ctf_create.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_int]
        lib.ctf_destroy.argtypes = [ctypes.c_void_p]
        lib.ctf_lookup.restype = ctypes.c_int
        lib.ctf_lookup.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_char_p, ctypes.c_int32, ctypes.c_uint32, ctypes.c_double,
                                   ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_int64), ctypes.c_char_p, ctypes.c_int]
        err = ctypes.create_string_buffer(512)
        self.h = lib.ctf_create(node_name.encode(), err, len(err))
        if not self.h:
            raise RuntimeError("C++ TF 缓存起不来：%s" % err.value.decode(errors="replace"))
        self.lib = lib
        atexit.register(self.close)

    def close(self):
        if self.h:
            h, self.h = self.h, None
            self.lib.ctf_destroy(h)

    def lookup_transform(self, target_frame, source_frame, time, timeout=None):
        t = time.to_msg() if isinstance(time, rclpy.time.Time) else time          # rclpy Time 或消息里的 builtin Time
        to = timeout.nanoseconds * 1e-9 if timeout is not None else 0.0
        out, st, err = (ctypes.c_double * 7)(), ctypes.c_int64(), ctypes.create_string_buffer(512)
        if not self.h or self.lib.ctf_lookup(self.h, target_frame.encode(), source_frame.encode(), t.sec, t.nanosec, to,
                                             out, ctypes.byref(st), err, len(err)) != 0:
            raise CppTfError(err.value.decode(errors="replace") or "C++ TF 缓存已关闭")
        m = TransformStamped()
        m.header.frame_id, m.child_frame_id = target_frame, source_frame
        m.header.stamp = rclpy.time.Time(nanoseconds=st.value).to_msg()
        tr, q = m.transform.translation, m.transform.rotation
        tr.x, tr.y, tr.z, q.x, q.y, q.z, q.w = out
        return m

    def transform(self, object_stamped, target_frame, timeout=None):
        """只支持 PointStamped（picker 只用这个）"""
        t = self.lookup_transform(target_frame, object_stamped.header.frame_id, object_stamped.header.stamp, timeout)
        return tf2_geometry_msgs.do_transform_point(object_stamped, t)
