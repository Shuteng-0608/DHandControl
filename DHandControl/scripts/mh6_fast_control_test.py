#!/usr/bin/env python3
"""建立持久连接并清错，在 main 中直接编写测试指令。"""
import time

from modbus_dev import DexHandControl
# from mh6_finger_guard_status import decode as decode_guard_status


def main():
    mh6 = None
    try:
        mh6 = DexHandControl(
            port="/dev/ttyUSB0", baudrate=115200, timeout=0.15,
            enable_motion=True,  # 需要发送位置指令时，手动改为 True
        )
        if not mh6.start_persistent_connection():
            raise RuntimeError("串口连接失败")

        # 开机固定流程：清除五个手指的错误；失败时不进入测试。
        for finger_id in range(1, 6):
            if not mh6.clear_error(finger_id):
                raise RuntimeError(f"F{finger_id} 清错失败，停止测试")
        print("持久连接已建立，五指清错完成。")

        # mh6.free_all()  # 释放所有手指，避免误伤
        # mh6.move_palms([2, 4], [200, 600], [1000, 1000])  # 测试用 %%%%%%%%

        # mh6.move_palms([1, 2, 3, 4], [500, 400, 470, 400], [1000, 1000, 1000, 1000])  # 测试用
        # 移动手掌
        # mh6.move_palms([1, 2, 3, 4], [247, 200, 500, 500], [1000, 1000, 1000, 1000])  # 测试用

        # 移动手指



        # pos1
        # mh6.move_palms([2, 4], [520, 480], [1000, 1000])  # 测试用
        # time.sleep(0.5)
        # mh6.move_fingers([1, 2, 3, 4, 5], [1000, 1500, 1600, 1600, 1500])  # 测试用



        # mh6.move_fingers([1, 2, 3, 4, 5], [50, 1200, 1200, 1200, 1200])  # 测试用
        # mh6.move_fingers([1, 2, 3, 4, 5], [600, 1600, 1600, 1600, 1600])  # 测试用




        # mh6.move_palms([4], [380], [1000])  # 测试用
        # time.sleep(0.5)
        # mh6.move_fingers([1, 2, 3], [1200, 1800, 1800])  # 测试用
        mh6.free_all()  # 释放所有手指，避免误伤





        # ===== 在这里编写你的测试代码 =====
        # finger_id = 2
        # target_position = 300  # 在这里修改目标，允许范围 20～1950
        # sent = mh6.move_fingers([finger_id], [target_position])
        # print(f"F{finger_id} 目标位置：{target_position}；接口返回：{sent}")
        # print("发送结果：", mh6.last_move_result)

        # time.sleep(2)  # 单次目标持续有效，不需要循环发送
        # # 使用同一持久连接读取 ESP32 缓存，不另开串口、不发送其他运动。
        # with mh6.transaction_lock:
        #     response = mh6.client.read_holding_registers(address=80, count=86, device_id=1)
        #     mh6._ensure_ok(response, "读取五指保护状态")
        # guard = decode_guard_status(list(response.registers))
        # print("五指保护启用：", guard["armed"], "配置有效：", guard["configured"])
        # print(f"F{finger_id} 保护反馈：", guard["fingers"][f"F{finger_id}"])
        # if not sent:
        #     raise RuntimeError("位置指令发送失败，见上述发送结果和保护反馈")
        # ================================

        return 0
    except KeyboardInterrupt:
        print("测试中断，关闭连接。")
        return 130
    except (ValueError, RuntimeError, OSError) as exc:
        print(f"ERROR: {exc}")
        return 1
    finally:
        if mh6 is not None:
            mh6.stop_persistent_connection()


if __name__ == "__main__":
    raise SystemExit(main())
