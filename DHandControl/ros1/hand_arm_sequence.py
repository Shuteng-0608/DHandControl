#!/usr/bin/env python3
"""在机械手主机上编排 MH6 手和 ARIS 右臂的 ROS1 服务调用。"""

from concurrent.futures import ThreadPoolExecutor
import sys

import rospy
from dhand_ros.srv import MoveFingers, MovePalms
from dualarm.srv import DmvjService
from std_srvs.srv import Trigger


# arm_pos.txt 中的右臂串联关节角，按 J1–J7 排列，单位为度。
ARM_JOINTS_DEG = {
    "1": [
        -23.3110872832, -2.8400441755, 2.6450297773, 90.7028365953,
        -84.0841728145, 0.7387632619, -19.8305028727,
    ],
    "2": [
        -7.9104431926, -2.8345508121, 1.8045451881, 75.5039772393,
        -84.0869194962, 0.5320794760, -19.6312930302,
    ],
    "2.5": [
        10.0144013473, -2.4252952442, 1.5271303400, 57.1751101537,
        -84.0951595412, 0.6324459354, -21.0984558898,
    ],
    "3": [
        18.0374584881, -1.1233681354, 1.8237719598, 41.9598153492,
        -92.7334733748, 5.4427331462, -31.4552308680,
    ],
    "3.2": [
        -3.5596994367, -0.2114698229, 1.8210252781, 65.3393058040,
        -92.7362200564, 4.7053886323, -30.2727992566,
    ],
    "3.3": [
        -17.1118267673, -0.2032297779, 1.3843028935, 79.5048429345,
        -92.7362200564, 4.3851001903, -29.8273630007,
    ],
    "4": [
        -36.8714546589, -2.1204135795, 2.1423870328, 113.5745312786,
        -86.2348245575, 2.0496578629, -10.1349943640,
    ],
}


def run_sequence(robot):
    """依次执行示教的手臂联合动作，每次启动只运行一轮。"""
    def move_arm(pos):
        rospy.loginfo("右臂开始执行 pos %s", pos)
        robot.dmvj(ARM_JOINTS_DEG[pos], vel=0.2, acc=0.1, jerk=1.0)
        rospy.loginfo("右臂运动计划完成 pos %s", pos)

    move_arm("1")
    move_arm("2")

    rospy.loginfo("机械手 pos 0")
    robot.move_palms([1, 2, 3, 4], [0, 750, 432, 200], [5000, 2875, 1625, 5000])
    rospy.sleep(2.0)

    rospy.loginfo("机械手 pos 1")
    robot.free_all()
    rospy.sleep(2.0)

    # 两个服务并发调用。两边均成功返回后才进入臂 pos 3。
    with ThreadPoolExecutor(max_workers=1) as worker:
        arm_result = worker.submit(move_arm, "2.5")
        rospy.loginfo("机械手 pos 2")
        robot.move_palms([1, 2, 3, 4], [247, 120, 500, 100], [3000, 3000, 3000, 3000])
        arm_result.result()

    move_arm("3")
    rospy.loginfo("机械手 pos 3")
    robot.move_fingers([1, 2, 3, 4], [20, 1800, 1800, 1800])
    rospy.sleep(0.3)
    robot.move_fingers([5], [1200])
    rospy.sleep(1.5)

    rospy.loginfo("机械手 pos 4")
    robot.move_palms([1, 2, 3, 4], [0, 590, 432, 200], [2000, 1062, 650, 2000])
    rospy.sleep(1.5)

    move_arm("3.2")
    move_arm("3.3")
    move_arm("4")


class HandArm:
    def __init__(self):
        self._fingers = rospy.ServiceProxy("/dhand/move_fingers", MoveFingers)
        self._palms = rospy.ServiceProxy("/dhand/move_palms", MovePalms)
        self._free = rospy.ServiceProxy("/dhand/free_all", Trigger)
        self._clear_errors = rospy.ServiceProxy("/dhand/clear_all_errors", Trigger)
        self._arm = rospy.ServiceProxy("/aris_node/dmvj_srv", DmvjService)

    @staticmethod
    def _call(service, **fields):
        # 只在执行到这一步时等待相应的服务。5 秒只限制发现服务的时间。
        service.wait_for_service(timeout=5.0)
        if rospy.is_shutdown():
            raise rospy.ROSInterruptException("节点正在关闭")
        response = service(**fields)
        if not response.success:
            raise rospy.ServiceException(f"{service.resolved_name}: {response.message}")
        return response

    def move_fingers(self, ids, positions):
        """按 ID 指定 F1–F5 的绝对整数位置。"""
        return self._call(self._fingers, ids=ids, positions=positions)

    def move_palms(self, ids, positions, times_ms):
        """按 ID 指定 M1–M4 的绝对整数位置和运动时间（毫秒）。"""
        return self._call(self._palms, ids=ids, positions=positions, times_ms=times_ms)

    def free_all(self):
        """使全手九路执行器回到各自的配置初始位。"""
        return self._call(self._free)

    def clear_all_errors(self):
        """依次尝试清除 F1–F5 的错误，单指失败时继续。"""
        return self._call(self._clear_errors)

    def dmvj(self, target_joints_deg, *, vel=0.0, acc=0.0, jerk=0.0):
        """右臂 J1–J7 串联关节角（度）。0 表示使用服务端对应的运动参数默认值。"""
        return self._call(self._arm, target_joints_deg=target_joints_deg,
                          vel=vel, acc=acc, jerk=jerk)


if __name__ == "__main__":
    rospy.init_node("hand_arm_sequence")
    try:
        run_sequence(HandArm())
    except rospy.ROSInterruptException:
        pass
    except (rospy.ROSException, rospy.ServiceException) as error:
        rospy.logerr("联合动作序列中止：%s", error)
        sys.exit(1)
