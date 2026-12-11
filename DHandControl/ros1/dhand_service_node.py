#!/usr/bin/env python3
"""ROS 1 service bridge for the existing MH6 driver."""

from pathlib import Path
import sys
import threading

import rospkg
import rospy
from std_srvs.srv import Trigger

from dhand_ros.srv import MoveFingers, MovePalms


class HandServices:
    def __init__(self, hand):
        self.hand = hand
        self.lock = threading.Lock()
        self.closed = False

    def call(self, operation, *args):
        # last_move_result belongs to the driver and is shared by all callbacks.
        with self.lock:
            if self.closed:
                return False, "手部服务正在关闭"
            try:
                success = operation(*args)
            except Exception as exc:
                rospy.logerr("MH6 %s: %s", operation.__name__, exc)
                return False, f"{operation.__name__} 异常，执行结果未知：{exc}"
            result = self.hand.last_move_result
            message = result["status"]
            if "firmware_status" in result:
                message += f' (0x{result["firmware_status"]:02X})'
            if "error" in result:
                message += f' {result["error"]}'
            if result.get("execution_uncertain"):
                message += "；执行结果未知"
            return success, message

    def move_fingers(self, req):
        return self.call(self.hand.move_fingers, req.ids, req.positions)

    def move_palms(self, req):
        return self.call(self.hand.move_palms, req.ids, req.positions, req.times_ms)

    def free_all(self, _req):
        return self.call(self.hand.free_all)

    def clear_all_errors(self, _req):
        with self.lock:
            if self.closed:
                return False, "手部服务正在关闭"
            # The driver can open the port for a clear even with motion disabled.
            if not self.hand.motion_enabled:
                return False, "MOTION_LOCKED"
            for finger_id in range(1, 6):
                try:
                    self.hand.clear_error(finger_id)
                except Exception as exc:
                    rospy.logwarn("F%d 清错异常：%s", finger_id, exc)
            return True, "已依次尝试清除 F1–F5 的错误"

    def close(self):
        with self.lock:
            self.closed = True
            self.hand.stop_persistent_connection()


def main():
    rospy.init_node("dhand")
    package = Path(rospkg.RosPack().get_path("dhand_ros"))
    sys.path.insert(0, str(package / "scripts"))
    from modbus_dev import DexHandControl

    enabled = rospy.get_param("~enable_motion", False)
    port = rospy.get_param("~port", "/dev/ttyUSB0")
    hand = DexHandControl(port=port, baudrate=115200, timeout=0.15,
                          hardware_config=rospy.get_param("~hardware_config", None),
                          enable_motion=enabled)
    if enabled and not hand.start_persistent_connection():
        raise RuntimeError(f"无法打开手部串口 {port}")
    bridge = HandServices(hand)
    rospy.on_shutdown(bridge.close)
    rospy.Service("~move_fingers", MoveFingers, bridge.move_fingers)
    rospy.Service("~move_palms", MovePalms, bridge.move_palms)
    rospy.Service("~free_all", Trigger, bridge.free_all)
    rospy.Service("~clear_all_errors", Trigger, bridge.clear_all_errors)
    rospy.loginfo("MH6 services ready (enable_motion=%s, port=%s)", enabled, port)
    rospy.spin()


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, RuntimeError, ImportError) as error:
        rospy.logfatal("%s", error)
        sys.exit(1)
