# MH6 灵巧手 ROS1 服务

桥接节点运行在连接机械手的主机上，使用 `mh6` 环境里的 Python 调用原有 `DexHandControl`。每次调用只提交一个请求，并发调用会依次访问串口。

## 在 pangu 上启动

实机源码位于 `/home/pangu/pangu/src/DHandControl/DHandControl`。手部和机械臂的 ROS 服务类型都已生成在主工作空间 `~/pangu/devel` 中。

在启动节点和调用服务的两个终端中都执行以下命令。

```bash
conda activate mh6
source ~/pangu/devel/setup.bash
export ROS_MASTER_URI=http://192.168.8.52:8888
export ROS_HOSTNAME=192.168.8.52
```

先在第一个终端启动锁定模式。此模式不打开串口，有效的运动请求会返回 `success: false` 和 `MOTION_LOCKED`。

```bash
roslaunch dhand_ros services.launch
```

在第二个终端检查接口。以下命令只查询服务名和参数类型。

```bash
rosservice list | grep '^/dhand/'
rosservice type /dhand/move_fingers | rossrv show
rosservice type /dhand/move_palms | rossrv show
rosservice type /dhand/free_all | rossrv show
rosservice type /dhand/clear_all_errors | rossrv show
```

准备进行实机测试时，在第一个终端用 Ctrl+C 退出锁定模式，再启动以下命令。节点打开串口后等待请求，启动和退出均不清错、不复位、不发送运动命令。

```bash
roslaunch dhand_ros services.launch enable_motion:=true port:=/dev/ttyUSB0
```

## 调用

以下三条命令分别用于测试手指、手掌和全手复位。实机模式下每一条都会请求运动，可在第二个终端按需单独执行。

| 服务 | 类型 | 参数和动作 |
| --- | --- | --- |
| `/dhand/move_fingers` | `dhand_ros/MoveFingers` | `ids` 为 1–5，从拇指到小指。`positions` 是对应电缸的绝对整数位置。可只指定部分手指。 |
| `/dhand/move_palms` | `dhand_ros/MovePalms` | `ids` 为 1–4，对应 M1–M4。`positions` 为绝对舵机位置。`times_ms` 为每个舵机的运动时间，单位为毫秒。 |
| `/dhand/free_all` | `std_srvs/Trigger` | 空请求。五个手指与四个手掌执行器返回各自的 `initial_position`，手掌运动时间为 2000 ms。 |
| `/dhand/clear_all_errors` | `std_srvs/Trigger` | 空请求。依次对 F1–F5 各尝试清错一次，单指失败时继续。锁定模式下返回 `MOTION_LOCKED`。 |

```bash
rosservice call /dhand/move_fingers '{ids: [1], positions: [50]}'
rosservice call /dhand/move_palms '{ids: [2], positions: [490], times_ms: [1000]}'
rosservice call /dhand/free_all '{}'
```

同一请求中的数组按下标配对，长度必须相等，且 ID 唯一。位置限位与复位值读取自节点所在机器的 `config/mh6_hardware.json`。运动服务返回 `success` 和 `message`。成功表示驱动收到了固件确认，服务不等待物理到位。若回复提示“执行结果未知”，应先核对手的实际状态再决定下一步。

要单独给五指清错，执行 `rosservice call /dhand/clear_all_errors '{}'`。此服务的 `success: true` 表示五指均已尝试，单指的清错结果不会中断循环。

## 从同网段机器调用

调用端需要安装 ROS1，编译同一份 `dhand_ros` 服务定义并 source 其工作空间。将 `ROS_MASTER_URI` 设为 `http://192.168.8.52:8888`，将 `ROS_HOSTNAME` 设为调用端自己可被 pangu 访问的 IP。即可在调用端执行上面的 `rosservice` 命令，或在 ROS 节点中用相同类型创建 service client。

## 手和右臂的联合动作

在 pangu 上编辑 `/home/pangu/pangu/src/DHandControl/DHandControl/ros1/hand_arm_sequence.py` 的 `run_sequence(robot)`。启动脚本即开始执行右臂的七个示教点，顺序为 pos 1 → 2 → 2.5 → 3 → 3.2 → 3.3 → 4。每个点等待 ARIS 报告运动计划完成后再执行下一点，整个序列只运行一次。

| 可用方法 | 入参 | 成功响应的时机 |
| --- | --- | --- |
| `robot.move_fingers(ids, positions)` | 手指 ID 列表和对应的绝对位置 | 手部固件确认 |
| `robot.move_palms(ids, positions, times_ms)` | 手掌舵机 ID、对应的绝对位置和时间（毫秒） | 手部固件确认 |
| `robot.free_all()` | 无参数，全手回到配置初始位 | 手部固件确认 |
| `robot.clear_all_errors()` | 无参数，依次尝试清除 F1–F5 的错误 | 五次尝试完成 |
| `robot.dmvj(target_joints_deg)` | 右臂 J1–J7 串联关节角，单位为度。可用关键字覆盖 `vel`、`acc`、`jerk`，其服务端默认值分别为 0.2、0.1、1.0 | ARIS 报告本次运动计划完成 |

每个方法都会等待本次服务响应。需要等手指或手掌实际到位再动右臂时，请在动作序列中安排相应的等待或反馈判断。服务不可达、通信异常或服务返回失败都会中止当前序列。

使用上文的 `mh6` 环境和 ROS Master 设置。待你编排完成，在所需服务已由相应主机启动后，在 pangu 上运行：

```bash
rosrun dhand_ros hand_arm_sequence.py
```

pangu 的主工作空间使用仓库的 `ros1_interfaces/dualarm` 生成客户端需要的 `dualarm/DmvjService`。若机械臂侧修改服务定义，请同步这份 `.srv` 并重新编译。两台主机可用 `rossrv md5 dualarm/DmvjService` 核对接口版本。

## 重新编译

若修改了服务定义，可在 pangu 主工作空间中重新生成接口。该工作空间的 Catkin 构建名单已包含 `aiui`、`dhand_ros` 和 `dualarm`。

```bash
source /opt/ros/noetic/setup.bash
cd ~/pangu
catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3 dhand_ros_generate_messages dualarm_generate_messages
```

Noetic 使用系统 Python 生成接口。节点保留 `#!/usr/bin/env python3`，启动时使用已激活的 `mh6` 环境。远端该环境已有 `pymodbus` 和 `pyserial`，本次补充了 `rospkg`、`netifaces` 及其依赖。
